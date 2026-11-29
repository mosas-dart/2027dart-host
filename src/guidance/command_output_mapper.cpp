#include <mosas/guidance/command_output_mapper.hpp>
#include "rotation_validation.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace mosas::guidance {
namespace {
/**
 * @brief 在离散过载网格上选择满足物理上限、最接近连续指令的向内量化结果。
 * @param y 镖体系 Y 指令，成功时写回量化值。
 * @param z 镖体系 Z 指令，成功时写回量化值。
 * @param step 量化步长，单位 g；0 表示不量化。
 * @param config 两级物理上限和重力配置。
 * @param trace 保留连续限幅标志，并记录量化导致的限幅。
 * @return 步长合法且存在满足上限的有限量化值时为 true。
 * @note 最近舍入超限时，每轴最多向零减一个 LSB 即覆盖必要的向内候选，工作量固定。
 */
bool quantize_overload(double& y, double& z, double step,
    const CommandMappingConfig& config, domain::CommandMappingTrace& trace) noexcept {
    if (step == 0.0) return true;
    if (step < 0.0 || !std::isfinite(step)) return false;
    const double scale = 1.0 / step;
    const double scaled_y = std::abs(y) * scale, scaled_z = std::abs(z) * scale;
    if (!std::isfinite(scale) || !std::isfinite(scaled_y) || !std::isfinite(scaled_z))
        return false;
    const double rounded_y = std::round(scaled_y), rounded_z = std::round(scaled_z);
    const auto signed_value = [scale](double index, double original) {
        return index == 0.0 ? 0.0 : std::copysign(index / scale, original); // 协议整数没有负零。
    };
    const double nearest_magnitude = std::hypot(rounded_y / scale, rounded_z / scale);
    const bool overload_limited = nearest_magnitude > config.maximum_command_overload;
    const bool acceleration_limited = nearest_magnitude * config.gravity > config.maximum_command_acceleration;
    trace.overload_limited |= overload_limited;
    trace.acceleration_limited |= acceleration_limited;
    if (!overload_limited && !acceleration_limited) {
        // 保留协议的半 LSB 舍入语义，不让浮点误差在等距候选间改选。
        y = signed_value(rounded_y, y);
        z = signed_value(rounded_z, z);
        return true;
    }
    double best_error = std::numeric_limits<double>::infinity();
    double best_y = 0.0, best_z = 0.0;
    for (int inward_y = 0; inward_y <= 1; ++inward_y) {
        for (int inward_z = 0; inward_z <= 1; ++inward_z) {
            const double candidate_y = signed_value(std::max(0.0, rounded_y - inward_y), y);
            const double candidate_z = signed_value(std::max(0.0, rounded_z - inward_z), z);
            const double magnitude = std::hypot(candidate_y, candidate_z);
            if (magnitude > config.maximum_command_overload ||
                magnitude * config.gravity > config.maximum_command_acceleration) continue;
            const double error = std::hypot(candidate_y - y, candidate_z - z);
            if (error < best_error) {
                best_error = error;
                best_y = candidate_y;
                best_z = candidate_z;
            }
        }
    }
    if (!std::isfinite(best_error)) return false;
    y = best_y;
    z = best_z;
    return true;
}
}

bool CommandOutputMapper::valid_config(const CommandMappingConfig& c) noexcept {
    return valid_control_channel(c.control_channel) && std::isfinite(c.gravity) && c.gravity > 0 &&
           std::isfinite(c.maximum_command_overload) && c.maximum_command_overload >= 0 &&
           !std::isnan(c.maximum_command_acceleration) && c.maximum_command_acceleration >= 0 &&
           valid_debug_config(c.debug);
}

void CommandOutputMapper::reset_debug_state_locked() const noexcept {
    last_generation_.reset();
    first_target_detected_time_ns_.reset();
}

void CommandOutputMapper::reset() noexcept {
    std::lock_guard<std::mutex> lock(debug_mutex_);
    reset_debug_state_locked();
}

domain::CommandMappingResult CommandOutputMapper::map(const domain::BallisticOverloadG& request,
    const domain::CommandOutputContext& c) const noexcept {
    using Reason = domain::GuidanceInvalidReason;
    domain::CommandMappingResult result;
    auto& command = result.command;
    auto& trace = result.trace;
    command.source_frame_id = c.source_frame_id;
    command.generation = c.generation;
    // 来源时间属于回执匹配键；调试计时只读取最新 IMU，不能改写图像来源。
    command.source_time = c.source_time;
    const bool debug = config_.debug.mode != GuidanceDebugMode::disabled;
    const bool launch_delay = config_.debug.mode == GuidanceDebugMode::launch_delay;
    // 发射位独立于视觉邮箱；正常模式的识别和过载仍须来自发射后图像。
    command.launched = c.latest_state &&
        c.latest_state->launch.phase == domain::LaunchPhase::launched &&
        c.generation == c.active_generation;
    command.target_found = !debug && c.launched && c.target_found;
    trace.emit_time_ns = c.emit_time_ns;
    const auto reject = [&](Reason reason) {
        command.valid = false;
        command.invalid_reason = reason;
        command.overload_g = {};
        trace.valid = false;
        trace.unlimited_body_overload.reset();
        trace.body_overload = {};
        trace.body_acceleration = {};
        trace.ballistic_acceleration = {};
        trace.command_overload = {};
        trace.command_phase = {};
        return result;
    };
    if (c.generation != c.active_generation) {
        command.launched = command.target_found = false;
        return reject(Reason::generation_mismatch);
    }
    if (c.latest_state && (c.latest_state->launch.generation != c.active_generation ||
        c.latest_state->launch.phase != domain::LaunchPhase::launched)) {
        command.launched = command.target_found = false;
        return reject(c.latest_state->launch.generation != c.active_generation
                          ? Reason::generation_mismatch : Reason::launch_not_confirmed);
    }
    if (!command.launched) {
        command.launched = command.target_found = false;
        return reject(Reason::launch_not_confirmed);
    }
    if (!c.output_enabled) return reject(Reason::output_disabled);
    if (!valid()) return reject(Reason::invalid_configuration);

    // ==========================================
    // 调试模式分支（发射后延时或识别后发送固定指令）
    // ==========================================
    if (debug) {
        std::lock_guard<std::mutex> lock(debug_mutex_);
        if (last_generation_ != c.generation) {
            reset_debug_state_locked();
            last_generation_ = c.generation;
        }

        if (!c.latest_state->time.is_valid()) {
            command.target_found = !launch_delay && first_target_detected_time_ns_.has_value();
            return reject(Reason::launch_not_confirmed);
        }

        bool triggered = false;
        if (launch_delay) {
            const auto& launch_time = c.latest_state->launch.transition_time;
            if (!launch_time.is_valid())
                return reject(Reason::launch_not_confirmed);
            const int64_t delay_ns = static_cast<int64_t>(config_.debug.trigger_delay_ms) * 1'000'000LL;
            const int64_t elapsed_ns = c.latest_state->time.monotonic_ns - launch_time.monotonic_ns;
            if (elapsed_ns >= delay_ns) {
                if (config_.debug.duration_ms > 0) {
                    const int64_t duration_ns = static_cast<int64_t>(config_.debug.duration_ms) * 1'000'000LL;
                    triggered = (elapsed_ns < delay_ns + duration_ns);
                } else {
                    triggered = true;
                }
            }
        } else if (config_.debug.mode == GuidanceDebugMode::target_detected) {
            // 识别须来自发射后图像；首帧速率无效不影响识别触发，起点和持续时间均沿用最新 IMU 时间。
            if (c.launched && c.target_found && !first_target_detected_time_ns_) {
                first_target_detected_time_ns_ = c.latest_state->time.monotonic_ns;
            }
            if (first_target_detected_time_ns_) {
                const int64_t elapsed_ns = c.latest_state->time.monotonic_ns - *first_target_detected_time_ns_;
                if (elapsed_ns >= 0) {
                    if (config_.debug.duration_ms > 0) {
                        const int64_t duration_ns = static_cast<int64_t>(config_.debug.duration_ms) * 1'000'000LL;
                        triggered = (elapsed_ns < duration_ns);
                    } else {
                        triggered = true;
                    }
                }
            }
        }

        if (c.latest_state && c.latest_state->attitude.valid) {
            trace.attitude = c.latest_state->attitude;
        }

        if (!triggered) {
            // 延迟等待不受视觉影响；识别模式触发后保留原有识别锁存语义。
            command.target_found = first_target_detected_time_ns_.has_value();
            return reject(Reason::debug_inactive);
        }

        // 定时触发或识别触发时，识别标志位置 1，确保下位机正确执行指令
        command.target_found = true;

        double y = config_.debug.pitch_overload_g;
        double z = config_.debug.yaw_overload_g;
        select_control_channel(config_.control_channel, y, z);
        trace.unlimited_body_overload = domain::DartOverloadG{0, y, z};

        const auto limit = [&](double maximum) {
            const double magnitude = std::hypot(y, z);
            if (magnitude <= maximum) return false;
            if (maximum == 0) y = z = 0;
            else { const double scale = maximum / magnitude; y *= scale; z *= scale; }
            return true;
        };

        trace.overload_limited = limit(config_.maximum_command_overload);
        trace.acceleration_limited = limit(config_.maximum_command_acceleration / config_.gravity);
        if (!quantize_overload(y, z, c.overload_step_g, config_, trace)) return reject(Reason::algorithm_rejected);
        trace.body_overload = {0, y, z};
        trace.body_acceleration = {0, y * config_.gravity, z * config_.gravity};
        trace.command_overload.value = std::hypot(y, z);
        trace.command_phase.value = trace.command_overload.value == 0 ? 0 : std::atan2(z, y);
        trace.valid = command.valid = true;
        command.invalid_reason = Reason::none;
        command.overload_g = trace.body_overload;
        return result;
    }

    // ==========================================
    // 正常 PNG 制导分支
    // ==========================================
    if (!c.launched) return reject(Reason::launch_not_confirmed);
    if (!c.request_valid) return reject(c.invalid_reason == Reason::none ? Reason::algorithm_rejected : c.invalid_reason);
    if (request.x != 0 || !std::isfinite(request.y) || !std::isfinite(request.z))
        return reject(Reason::algorithm_rejected);
    trace.raw_navigation_overload = request;
    if (!c.latest_state || !c.latest_state->attitude.valid) return reject(Reason::invalid_attitude);
    trace.attitude = c.latest_state->attitude;
    const auto& m = trace.attitude.navigation_from_dart.matrix();
    if (!detail::valid_rotation(m)) return reject(Reason::invalid_attitude);
    const double horizontal = std::hypot(m[4], m[5]);
    const double cosine = horizontal > 1e-6 ? m[4] / horizontal : 1.0;
    const double sine = horizontal > 1e-6 ? -m[5] / horizontal : 0.0;
    double y = cosine * request.y + sine * request.z;
    double z = -sine * request.y + cosine * request.z;
    select_control_channel(config_.control_channel, y, z);
    if (!std::isfinite(std::hypot(y, z))) return reject(Reason::algorithm_rejected);
    trace.unlimited_body_overload = domain::DartOverloadG{0, y, z};
    const auto limit = [&](double maximum) {
        const double magnitude = std::hypot(y, z);
        if (magnitude <= maximum) return false;
        if (maximum == 0) y = z = 0;
        else { const double scale = maximum / magnitude; y *= scale; z *= scale; }
        return true;
    };
    trace.overload_limited = limit(config_.maximum_command_overload);
    trace.after_overload_limit = {0, cosine * y - sine * z, sine * y + cosine * z};
    trace.acceleration_limited = limit(config_.maximum_command_acceleration / config_.gravity);
    if (!quantize_overload(y, z, c.overload_step_g, config_, trace)) return reject(Reason::algorithm_rejected);
    trace.body_overload = {0, y, z};
    trace.body_acceleration = {0, y * config_.gravity, z * config_.gravity};
    const double by = cosine * y - sine * z;
    const double bz = sine * y + cosine * z;
    trace.ballistic_acceleration = {0, by * config_.gravity, bz * config_.gravity};
    if (!std::isfinite(trace.body_acceleration.y) || !std::isfinite(trace.body_acceleration.z) ||
        !std::isfinite(trace.ballistic_acceleration.y) || !std::isfinite(trace.ballistic_acceleration.z))
        return reject(Reason::algorithm_rejected);
    trace.command_overload.value = std::hypot(y, z);
    trace.command_phase.value = trace.command_overload.value == 0 ? 0 : std::atan2(bz, by);
    trace.valid = command.valid = true;
    command.invalid_reason = Reason::none;
    command.overload_g = trace.body_overload;
    return result;
}
}
