#include "frame_processor.hpp"

#include "imu_pipeline.hpp"
#include "launch_generation_coordinator.hpp"
#include "output_dispatcher.hpp"
#include "runtime_value_helpers.hpp"

#include <cmath>
#include <sstream>
#include <utility>

namespace mosas::runtime {
namespace {

/**
 * @brief 格式化 IMU 来源诊断，用于相机曝光时刻匹配失败的日志。
 * @param diagnostics 来源诊断快照；不可用时仅输出不可用标记。
 * @return 可直接附加到日志的诊断文本。
 */
std::string format_imu_source_diagnostics(
    const ImuSourceDiagnostics& diagnostics) {
    if (!diagnostics.available) {
        return "imu_source_diagnostics=unavailable";
    }

    std::ostringstream message;
    message << "imu_source={pending_bytes=";
    if (diagnostics.pending_bytes_valid) {
        message << diagnostics.pending_bytes
                << ", pending_frames=" << diagnostics.pending_frame_count;
    } else {
        message << "N/A, pending_frames=N/A";
    }
    message << ", buffered_bytes=" << diagnostics.buffered_bytes
            << ", latest_receive_timestamp_ns="
            << diagnostics.latest_receive_timestamp_ns
            << ", delivered_frames=" << diagnostics.delivered_sample_count
            << ", parse_error_count=" << diagnostics.parse_error_count
            << ", backlog_event_count=" << diagnostics.backlog_event_count
            << ", received_chunks=" << diagnostics.received_chunk_count
            << ", dropped_chunks=" << diagnostics.dropped_chunk_count
            << ", sequence_gaps=" << diagnostics.sequence_gap_count
            << ", crc_errors=" << diagnostics.crc_error_count
            << ", dropped_samples=" << diagnostics.dropped_sample_count
            << ", queued_chunks=" << diagnostics.queued_chunk_count << '/'
            << diagnostics.chunk_queue_capacity << ", realtime_priority="
            << (diagnostics.receive_realtime_priority_applied ? "applied"
                                                             : "not_applied")
            << ", priority_error="
            << (diagnostics.receive_priority_error ? "true" : "false") << "}";
    return message.str();
}

/**
 * @brief 将导航系 LOS 方向投影成 CSV 与画面共用的仰角、方位角。
 * @param direction 曝光时刻的导航系观测或滤波方向，不能传入镖体系方向。
 * @param overlay 写入角度和有效位；无效方向或仰角极点不伪造方位角。
 * @return 本次角度投影的有效性原因码。
 */
domain::GuidanceInvalidReason set_inertial_los_overlay(const domain::DirectionNavigationUnit& direction,
                             domain::GuidanceOverlay& overlay) noexcept {
    overlay.line_of_sight_valid = false;
    overlay.line_of_sight_q_y = {};
    overlay.line_of_sight_q_z = {};
    if (!std::isfinite(direction.x) || !std::isfinite(direction.y) ||
        !std::isfinite(direction.z)) {
        return domain::GuidanceInvalidReason::invalid_los;
    }
    const double horizontal = std::hypot(direction.x, direction.z);
    const double norm = std::hypot(horizontal, direction.y);
    if (!std::isfinite(norm) || norm < 1e-12) {
        return domain::GuidanceInvalidReason::invalid_los;
    }
    if (horizontal < 1e-6 * norm) {
        return domain::GuidanceInvalidReason::los_pole;
    }
    overlay.line_of_sight_valid = true;
    overlay.line_of_sight_q_y.value = std::atan2(direction.y, horizontal);
    overlay.line_of_sight_q_z.value = std::atan2(direction.z, direction.x);
    return domain::GuidanceInvalidReason::none;
}

/**
 * @brief 同步帧结果及命令的无效状态。
 * @param result 当前帧。
 * @param reason 无效原因。
 */
void mark_guidance_invalid(ProcessedFrame& result,
                           domain::GuidanceInvalidReason reason) {
    result.guidance.valid = false;
    result.guidance.invalid_reason = reason;
    result.guidance.command.valid = false;
    result.guidance.command.invalid_reason = reason;
}

/**
 * @brief 为新快照建立默认无效状态，失败分支仍保留本帧来源。
 * @param result 新建帧快照。
 */
void initialize_frame_snapshot(ProcessedFrame& result) {
    const auto& frame = result.frame;
    result.vision_detection.observation.source_frame_id = frame.source_frame_id;
    result.vision_detection.observation.time = frame.time;
    result.vision_detection.observation.reason =
        domain::ObservationReason::not_found;
    result.flight_state.time = frame.time;
    result.flight_state.imu_sample.time = frame.time;
    result.guidance.command.source_frame_id = frame.source_frame_id;
    result.guidance.command.source_time = frame.time;
    mark_guidance_invalid(result, domain::GuidanceInvalidReason::not_evaluated);
}

}  // namespace

FrameProcessor::FrameProcessor(
    std::unique_ptr<ports::IVisionDetector> vision_detector,
    std::unique_ptr<ports::ILosEstimator> los_estimator,
    std::unique_ptr<ports::ILosRateFilter> los_rate_filter,
    std::unique_ptr<ports::IGuidanceLaw> guidance_law,
    RuntimeSupervisorConfig config, ImuPipeline& imu_pipeline,
    CommandSink& command_sink,
    LaunchGenerationCoordinator& generation_coordinator,
    OutputDispatcher& output_dispatcher, FrameProcessingCallbacks callbacks)
    : vision_detector_(std::move(vision_detector)),
      los_estimator_(std::move(los_estimator)),
      los_rate_filter_(std::move(los_rate_filter)),
      guidance_law_(std::move(guidance_law)),
      config_(std::move(config)),
      imu_pipeline_(imu_pipeline),
      hard_sync_engine_(imu_pipeline_.hard_sync_engine()),
      command_sink_(command_sink),
      generation_coordinator_(generation_coordinator),
      output_dispatcher_(output_dispatcher),
      callbacks_(std::move(callbacks)) {}

bool FrameProcessor::valid() const noexcept {
    return vision_detector_ != nullptr && los_estimator_ != nullptr &&
           los_rate_filter_ != nullptr && guidance_law_ != nullptr &&
           hard_sync_engine_ != nullptr;
}

void FrameProcessor::reset_algorithms() noexcept {
    if (vision_detector_ != nullptr) {
        vision_detector_->reset();
    }
    if (los_rate_filter_ != nullptr) {
        los_rate_filter_->reset();
    }
}

void FrameProcessor::begin_run() noexcept {
    state_ = {};
}

void FrameProcessor::log_imu_match_failure(
    const hard_sync::SyncAlignedPose& aligned,
    const TimestampNs camera_timestamp_ns, const bool frame_discarded) {
    ++state_.imu_match_failure_count;
    const auto now = std::chrono::steady_clock::now();
    if (now >= state_.next_imu_match_log) {
        std::ostringstream message;
        message << "警告: 相机帧无法匹配可用 IMU 状态(累计 "
                << state_.imu_match_failure_count
                << " 次): 状态=" << static_cast<int>(aligned.status)
                << ", camera_timestamp_ns=" << camera_timestamp_ns
                << ", matched_trig_seq=" << aligned.matched_trig_seq
                << ", "
                << format_imu_source_diagnostics(imu_pipeline_.diagnostics())
                << (frame_discarded ? "；本帧未建立时间戳已丢弃"
                                    : "；视觉/引导 overlay 将保持 N/A");
        log(message.str());
        state_.next_imu_match_log = now + std::chrono::seconds(1);
    }
    state_.imu_match_failure_active = true;
}

bool FrameProcessor::process(CameraFrame frame, CameraSource& camera_source) {
    // 切代后的首个 IMU 尚未重置并发布新状态时，不允许旧引擎姿态配上新代际。
    if (!imu_pipeline_.synchronized_generation()) return true;
    ProcessedFrame result{};
    result.frame = std::move(frame);
    const auto aligned =
        hard_sync_engine_->align_camera_frame(result.frame.trigger_event);
    if (!aligned.time.is_valid()) {
        if (aligned.status !=
            hard_sync::AlignStatus::discarded_pre_trigger_dirty_frame) {
            log_imu_match_failure(aligned, -1, true);
        }
        reset_rate_segment();
        return true;
    }
    result.frame.time = aligned.time;

    const auto processing_started = std::chrono::steady_clock::now();
    const auto prepare_started = std::chrono::steady_clock::now();
    const SourceResult prepare_result = camera_source.prepare(&result.frame);
    if (prepare_result.status != SourceStatus::ok) {
        if (prepare_result.status == SourceStatus::timeout) {
            reset_rate_segment();
            return submit_neutral_command(result);
        }
        if (prepare_result.status != SourceStatus::cancelled ||
            !callbacks_.stop_requested()) {
            report_fault(detail::format_source_error(
                "camera source", "prepare", prepare_result));
        }
        return false;
    }
    record_timing(TimingStage::prepare,
                  std::chrono::steady_clock::now() - prepare_started);

    initialize_frame_snapshot(result);
    auto action = check_alignment(result, aligned);
    std::optional<std::uint64_t> generation;
    if (action == FrameAction::proceed) {
        generation = generation_coordinator_.current();
        update_flight_state(result, aligned, *generation);
        domain::DartLineOfSight line_of_sight{};
        action = process_observation(result, line_of_sight);
        if (action == FrameAction::proceed) {
            calculate_guidance(result, line_of_sight, aligned);
            action = result.guidance.valid ? FrameAction::publish
                                           : FrameAction::publish_neutral;
        }
    }
    if (action == FrameAction::discard) {
        return true;
    }
    if (action == FrameAction::publish_neutral &&
        !submit_neutral_command(result, generation)) {
        return false;
    }
    if (result.guidance.valid && !submit_guidance_command(result)) {
        return false;
    }
    return enqueue_processed_frame(result, processing_started);
}

FrameProcessor::FrameAction FrameProcessor::check_alignment(
    ProcessedFrame& result, const hard_sync::SyncAlignedPose& aligned) {
    const auto timestamp_ns = result.frame.time.monotonic_ns;
    if (state_.has_frame_timestamp &&
        timestamp_ns <= state_.previous_frame_timestamp_ns) {
        std::ostringstream details;
        details << "camera_timestamp_ns=" << timestamp_ns
                << ", previous_camera_timestamp_ns="
                << state_.previous_frame_timestamp_ns;
        log_output_diagnostic("相机帧时间戳不递增", details.str());
        mark_guidance_invalid(result, domain::GuidanceInvalidReason::non_increasing_timestamp);
        reset_rate_segment();
        return FrameAction::publish_neutral;
    }
    if (aligned.status ==
        hard_sync::AlignStatus::discarded_pre_trigger_dirty_frame) {
        reset_rate_segment();
        return FrameAction::discard;
    }
    if (aligned.status == hard_sync::AlignStatus::attitude_not_initialized) {
        const auto latest = imu_pipeline_.latest_state();
        if (latest && latest->attitude.valid) {
            log_output_diagnostic(
                "姿态历史无法匹配相机曝光时刻",
                "camera_timestamp_ns=" + std::to_string(timestamp_ns));
        }
        reset_rate_segment();
        result.attitude_invalid_reason = latest && latest->attitude.valid
            ? domain::GuidanceInvalidReason::attitude_history_unavailable
            : domain::GuidanceInvalidReason::imu_initializing;
        mark_guidance_invalid(result, result.attitude_invalid_reason);
        return FrameAction::publish_neutral;
    }
    if (aligned.status != hard_sync::AlignStatus::ok) {
        const auto latest = imu_pipeline_.latest_state();
        result.attitude_invalid_reason = latest && latest->time.monotonic_ns > timestamp_ns
            ? domain::GuidanceInvalidReason::attitude_history_unavailable
            : domain::GuidanceInvalidReason::imu_history_unavailable;
        mark_guidance_invalid(result, result.attitude_invalid_reason);
        if (latest.has_value() && latest->time.monotonic_ns > timestamp_ns) {
            log_output_diagnostic(
                "姿态历史无法匹配相机曝光时刻",
                "camera_timestamp_ns=" + std::to_string(timestamp_ns));
        } else {
            log_imu_match_failure(aligned, timestamp_ns, false);
        }
        reset_rate_segment();
        return FrameAction::publish_neutral;
    }
    if (state_.imu_match_failure_active) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= state_.next_imu_match_log) {
            std::ostringstream message;
            message << "IMU 角速度插值匹配已恢复: camera_timestamp_ns="
                    << timestamp_ns
                    << ", matched_trig_seq=" << aligned.matched_trig_seq
                    << ", trig_imu_seq=" << aligned.trig_imu_seq;
            log(message.str());
            state_.next_imu_match_log = now + std::chrono::seconds(1);
        }
        state_.imu_match_failure_active = false;
    }
    return FrameAction::proceed;
}

void FrameProcessor::update_flight_state(
    ProcessedFrame& result, const hard_sync::SyncAlignedPose& aligned,
    std::uint64_t generation) {
    if (state_.rate_generation.has_value() &&
        *state_.rate_generation != generation) {
        reset_rate_segment();
    }
    state_.rate_generation = generation;

    const bool is_launched =
        aligned.mode == hard_sync::AttitudeMode::dynamic_integration;
    const auto& rotation_matrix = aligned.r_w_from_b;
    const double horizontal = std::hypot(rotation_matrix[0], rotation_matrix[6]);
    const double pitch_rad = std::atan2(rotation_matrix[3], horizontal);
    const double roll_rad =
        horizontal < 1e-12
            ? std::atan2(rotation_matrix[7], rotation_matrix[8])
            : std::atan2(-rotation_matrix[5], rotation_matrix[4]);

    auto& flight = result.flight_state;
    flight.imu_sample.angular_velocity = {
        aligned.gyro_unbiased_rad_s.x,
        aligned.gyro_unbiased_rad_s.y,
        aligned.gyro_unbiased_rad_s.z};
    flight.attitude.time = result.frame.time;
    flight.attitude.navigation_from_dart =
        domain::Rotation3<domain::NavigationFrameTag, domain::DartFrameTag>(
            aligned.r_w_from_b);
    flight.attitude.pitch_rad.value = pitch_rad;
    flight.attitude.roll_rad.value = roll_rad;
    flight.attitude.corrected_angular_velocity = flight.imu_sample.angular_velocity;
    flight.attitude.valid = true;
    result.attitude_invalid_reason = domain::GuidanceInvalidReason::invalid_attitude;
    flight.speed_mps.value = aligned.speed_mps;
    flight.launch.phase = is_launched ? domain::LaunchPhase::launched
                                     : domain::LaunchPhase::pre_launch;
    flight.launch.transition_time = aligned.launch_transition_time;
    flight.launch.generation = generation;
    flight.launch.reason = is_launched ? domain::LaunchReason::threshold_confirmed
                                      : domain::LaunchReason::not_started;
    result.overlay.attitude_valid = true;
    result.overlay.attitude_pitch.value = pitch_rad;
    result.overlay.attitude_roll.value = roll_rad;
    result.overlay.launch_phase = flight.launch.phase;
}

FrameProcessor::FrameAction FrameProcessor::process_observation(
    ProcessedFrame& result, domain::DartLineOfSight& line_of_sight) {
    const bool is_launched =
        result.flight_state.launch.phase == domain::LaunchPhase::launched;
    const auto vision_started = std::chrono::steady_clock::now();
    result.vision_detection = vision_detector_->detect(
        result.frame.image.view(), result.frame.source_frame_id, result.frame.time);
    result.vision_detection.observation.source_frame_id = result.frame.source_frame_id;
    result.vision_detection.observation.time = result.frame.time;
    record_timing(TimingStage::vision,
                  std::chrono::steady_clock::now() - vision_started);
    if (!result.vision_detection.observation.valid) {
        const bool target_not_found = result.vision_detection.observation.reason ==
                                      domain::ObservationReason::not_found;
        mark_guidance_invalid(result, target_not_found
                                          ? domain::GuidanceInvalidReason::no_target
                                          : result.vision_detection.observation.reason == domain::ObservationReason::invalid_frame
                                              ? domain::GuidanceInvalidReason::invalid_frame
                                              : domain::GuidanceInvalidReason::stale_input);
        reset_rate_segment();
        // 健康未检出不刷新邮箱；图像/观测异常仍必须覆盖旧控制量。
        return !target_not_found && is_launched ? FrameAction::publish_neutral
                                               : FrameAction::publish;
    }

    const auto line_of_sight_started = std::chrono::steady_clock::now();
    line_of_sight = los_estimator_->estimate(
        result.vision_detection, config_.camera_intrinsics, config_.dart_from_camera);
    record_timing(TimingStage::line_of_sight,
                  std::chrono::steady_clock::now() - line_of_sight_started);
    if (!line_of_sight.valid) {
        result.los_invalid_reason = domain::GuidanceInvalidReason::invalid_los;
        mark_guidance_invalid(result, result.los_invalid_reason);
        log_output_diagnostic("视线向量计算无效",
                              "camera_timestamp_ns=" +
                                  std::to_string(result.frame.time.monotonic_ns));
        reset_rate_segment();
        return is_launched ? FrameAction::publish_neutral : FrameAction::publish;
    }
    // 触发前及建基准帧直接旋转观测向量，仅在显示端提取导航系角度。
    result.los_invalid_reason = set_inertial_los_overlay(
        result.flight_state.attitude.navigation_from_dart.apply(line_of_sight.direction),
        result.overlay);
    if (!is_launched) {
        // 触发前图像仍可识别目标，但不建立飞行滤波状态或计算制导。
        result.los_rate_invalid_reason = domain::GuidanceInvalidReason::launch_not_confirmed;
        mark_guidance_invalid(result, result.los_rate_invalid_reason);
        reset_rate_segment();
        return FrameAction::publish;
    }
    return FrameAction::proceed;
}

domain::LosRateEstimate FrameProcessor::update_los_rate(
    ProcessedFrame& result, const domain::DartLineOfSight& line_of_sight) {
    const auto timestamp_ns = result.frame.time.monotonic_ns;
    const auto& flight = result.flight_state;
    if (!state_.has_frame_timestamp) {
        // 只重建角度基准；距离使用实际曝光时间，跨越丢帧继续积分，不使用占位 dt。
        const auto initial_rate = los_rate_filter_->update(
            {line_of_sight, flight.attitude, 1.0,
             flight.launch.generation, flight.speed_mps});
        result.los_rate_invalid_reason = initial_rate.valid
            ? domain::GuidanceInvalidReason::los_initializing : initial_rate.invalid_reason;
        mark_guidance_invalid(result, result.los_rate_invalid_reason);
        if (!initial_rate.valid) {
            std::ostringstream details;
            details << "camera_timestamp_ns=" << timestamp_ns << ", dt_seconds=1.0";
            log_output_diagnostic("首帧视线角速度暂不可用", details.str());
        }
        state_.previous_frame_timestamp_ns = timestamp_ns;
        state_.has_frame_timestamp = true;
        return {};
    }

    const auto previous_timestamp_ns = state_.previous_frame_timestamp_ns;
    const double dt_seconds =
        static_cast<double>(timestamp_ns - previous_timestamp_ns) * 1e-9;
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0) {
        result.los_rate_invalid_reason = domain::GuidanceInvalidReason::invalid_timestep;
        mark_guidance_invalid(result, result.los_rate_invalid_reason);
        std::ostringstream details;
        details << "camera_timestamp_ns=" << timestamp_ns
                << ", previous_camera_timestamp_ns=" << previous_timestamp_ns
                << ", dt_seconds=" << dt_seconds;
        log_output_diagnostic("视线角速度时间步长无效", details.str());
        reset_rate_segment();
        return {};
    }
    state_.previous_frame_timestamp_ns = timestamp_ns;
    const auto rate = los_rate_filter_->update(
        {line_of_sight, flight.attitude, dt_seconds,
         flight.launch.generation, flight.speed_mps});
    if (!rate.valid) {
        result.los_rate_invalid_reason = rate.invalid_reason;
        mark_guidance_invalid(result, result.los_rate_invalid_reason);
        std::ostringstream details;
        details << "camera_timestamp_ns=" << timestamp_ns
                << ", dt_seconds=" << dt_seconds;
        log_output_diagnostic("视线角速度暂不可用", details.str());
    }
    return rate;
}

void FrameProcessor::calculate_guidance(
    ProcessedFrame& result, const domain::DartLineOfSight& line_of_sight,
    const hard_sync::SyncAlignedPose& aligned) {
    const auto rate = update_los_rate(result, line_of_sight);
    if (!rate.valid) {
        return;
    }
    // 有效滤波帧的角度与角速率来自同一状态，保留杆臂修正，不显示原始机体角。
    result.los_invalid_reason = set_inertial_los_overlay(
        rate.vector.valid ? rate.vector.direction : domain::DirectionNavigationUnit{},
        result.overlay);
    result.overlay.line_of_sight_rate_valid = rate.angular_velocity.valid;
    result.los_rate_invalid_reason = domain::GuidanceInvalidReason::invalid_rate;
    result.overlay.line_of_sight_rate_q_y = rate.angular_velocity.q_y;
    result.overlay.line_of_sight_rate_q_z = rate.angular_velocity.q_z;

    domain::GuidanceInput input{};
    input.source_frame_id = result.frame.source_frame_id;
    input.time = result.frame.time;
    input.vector_los = rate.vector;
    input.speed_mps = result.flight_state.speed_mps;
    const auto guidance_started = std::chrono::steady_clock::now();
    result.guidance = guidance_law_->calculate(input);
    auto& guidance = result.guidance;
    guidance.command.generation = result.flight_state.launch.generation;
    guidance.command.source_frame_id = result.frame.source_frame_id;
    guidance.command.source_time = result.frame.time;
    guidance.command.launched = true;
    guidance.command.target_found = result.vision_detection.observation.valid;
    if (guidance.valid) {
        guidance.invalid_reason = domain::GuidanceInvalidReason::none;
    } else if (guidance.invalid_reason == domain::GuidanceInvalidReason::none) {
        guidance.invalid_reason = domain::GuidanceInvalidReason::algorithm_rejected;
    }
    guidance.command.valid = guidance.valid;
    guidance.command.invalid_reason = guidance.invalid_reason;
    record_timing(TimingStage::guidance,
                  std::chrono::steady_clock::now() - guidance_started);
    if (!guidance.valid) {
        std::ostringstream details;
        details << "camera_timestamp_ns=" << result.frame.time.monotonic_ns
                << ", matched_trig_seq=" << aligned.matched_trig_seq
                << ", trig_imu_seq=" << aligned.trig_imu_seq;
        log_output_diagnostic("制导算法输出无效", details.str());
    }
}

void FrameProcessor::reset_rate_segment() {
    // 无有效观测时只中断 LOS 角状态；完整 reset 留给新会话，避免距离回跳。
    los_rate_filter_->update({});
    state_.has_frame_timestamp = false;
}

void FrameProcessor::log_output_diagnostic(
    const std::string& reason, const std::string& details) {
    ++state_.output_diagnostic_count;
    const auto now = std::chrono::steady_clock::now();
    if (now >= state_.next_output_diagnostic_log) {
        std::ostringstream message;
        message << "警告: 视觉/引导输出存在 N/A(累计 "
                << state_.output_diagnostic_count
                << " 次): 原因=" << reason << ", " << details;
        log(message.str());
        state_.next_output_diagnostic_log = now + std::chrono::seconds(1);
    }
}

bool FrameProcessor::submit_neutral_command(
    ProcessedFrame& result, std::optional<std::uint64_t> generation) {
    if (!generation.has_value()) {
        const auto state = imu_pipeline_.latest_state();
        if (!state.has_value() ||
            state->launch.phase != domain::LaunchPhase::launched ||
            result.frame.time.monotonic_ns < state->launch.transition_time.monotonic_ns) {
            // 历史图像可能早于最新 IMU 的触发确认，不能借用未来状态下发。
            return true;
        }
        generation = state->launch.generation;
    }

    bool generation_is_current = false;
    bool sent = true;
    generation_coordinator_.with_generation([&](std::uint64_t active_generation) {
        generation_is_current = active_generation == *generation;
        if (generation_is_current && !callbacks_.stop_requested() &&
            !callbacks_.faulted()) {
            // 此路径仅在所选判据已触发后提交；零过载不清除状态标志。
            auto neutral = detail::make_neutral_command(
                result.frame.time, *generation, true,
                result.vision_detection.observation.valid);
            neutral.source_frame_id = result.frame.source_frame_id;
            neutral.invalid_reason = result.guidance.invalid_reason;
            result.pending_command_emission = command_sink_.track_emission(neutral);
            sent = command_sink_.try_submit(neutral);
        }
    });
    if (!generation_is_current) {
        result.output_missing_reason = domain::GuidanceInvalidReason::generation_mismatch;
    }
    if (generation_is_current && !sent) {
        report_fault("guidance command submit failed");
        return false;
    }
    return true;
}

bool FrameProcessor::submit_guidance_command(ProcessedFrame& result) {
    if (callbacks_.faulted() || callbacks_.stop_requested()) {
        return true;
    }
    const auto command_started = std::chrono::steady_clock::now();
    bool generation_is_current = false;
    bool sent = true;
    generation_coordinator_.with_generation([&](std::uint64_t active_generation) {
        generation_is_current = active_generation == result.guidance.command.generation;
        if (generation_is_current && !callbacks_.stop_requested()) {
            result.pending_command_emission =
                command_sink_.track_emission(result.guidance.command);
            sent = command_sink_.try_submit(result.guidance.command);
        }
    });
    record_timing(TimingStage::command,
                  std::chrono::steady_clock::now() - command_started);
    if (!generation_is_current) {
        result.output_missing_reason = domain::GuidanceInvalidReason::generation_mismatch;
    }
    if (generation_is_current && !sent) {
        report_fault("guidance command submit failed");
        return false;
    }
    return true;
}

bool FrameProcessor::enqueue_processed_frame(
    ProcessedFrame& result,
    std::chrono::steady_clock::time_point processing_started) {
    // 距离独立于角速率有效位：角度建基准帧也显示当前补偿距离，无效观测不残留旧值。
    const auto rate_sample = los_rate_filter_->sample();
    result.overlay.lever_arm_distance_valid = rate_sample.lever_arm_distance_valid;
    result.overlay.lever_arm_distance_m = rate_sample.lever_arm_distance_m;
    processing_fps_meter_.record();
    record_timing(TimingStage::processing_total,
                  std::chrono::steady_clock::now() - processing_started);
    return output_dispatcher_.enqueue(std::move(result));
}

double FrameProcessor::processing_fps() const {
    return processing_fps_meter_.snapshot();
}

RuntimeTiming FrameProcessor::timing() const {
    std::lock_guard<std::mutex> lock(timing_mutex_);
    const auto to_stage = [](const TimingDistribution& distribution) {
        const auto summary = distribution.summary();
        constexpr double kNanosecondsPerMillisecond = 1e6;
        return RuntimeTimingStage{
            summary.samples,
            summary.minimum_ns / kNanosecondsPerMillisecond,
            summary.average_ns / kNanosecondsPerMillisecond,
            summary.p50_ns / kNanosecondsPerMillisecond,
            summary.p95_ns / kNanosecondsPerMillisecond,
            summary.p99_ns / kNanosecondsPerMillisecond,
            summary.maximum_ns / kNanosecondsPerMillisecond};
    };
    RuntimeTiming result{};
    result.prepare = to_stage(prepare_timing_);
    result.vision = to_stage(vision_timing_);
    result.line_of_sight = to_stage(line_of_sight_timing_);
    result.guidance = to_stage(guidance_timing_);
    result.command = to_stage(command_timing_);
    result.processing_total = to_stage(processing_total_timing_);
    return result;
}

void FrameProcessor::record_timing(
    TimingStage stage, std::chrono::steady_clock::duration duration) noexcept {
    const auto duration_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
    if (duration_ns < 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(timing_mutex_);
    TimingDistribution* distribution = nullptr;
    switch (stage) {
        case TimingStage::prepare:
            distribution = &prepare_timing_;
            break;
        case TimingStage::vision:
            distribution = &vision_timing_;
            break;
        case TimingStage::line_of_sight:
            distribution = &line_of_sight_timing_;
            break;
        case TimingStage::guidance:
            distribution = &guidance_timing_;
            break;
        case TimingStage::command:
            distribution = &command_timing_;
            break;
        case TimingStage::processing_total:
            distribution = &processing_total_timing_;
            break;
    }
    distribution->record_ns(static_cast<std::uint64_t>(duration_ns));
}

void FrameProcessor::report_fault(std::string message) noexcept {
    if (!callbacks_.report_fault) {
        return;
    }
    try {
        callbacks_.report_fault(std::move(message));
    } catch (...) {
    }
}

void FrameProcessor::log(const std::string& message) const {
    if (callbacks_.log) {
        callbacks_.log(message);
    }
}

}  // namespace mosas::runtime
