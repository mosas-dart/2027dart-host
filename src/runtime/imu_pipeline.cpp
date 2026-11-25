#include "imu_pipeline.hpp"

#include "launch_generation_coordinator.hpp"
#include "runtime_value_helpers.hpp"

#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

namespace mosas::runtime {
namespace {

bool is_finite(double value) noexcept { return std::isfinite(value); }

bool is_finite(const common::math::Vector3& value) noexcept {
    return is_finite(value.x) && is_finite(value.y) && is_finite(value.z);
}

}  // namespace

ImuPipeline::ImuPipeline(
    std::unique_ptr<ImuSource> source,
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine,
    LaunchGenerationCoordinator& generation_coordinator,
    ImuPipelineCallbacks callbacks)
    : source_(std::move(source)),
      hard_sync_engine_(std::move(hard_sync_engine)),
      generation_coordinator_(generation_coordinator),
      callbacks_(std::move(callbacks)) {}

ImuPipeline::~ImuPipeline() = default;

bool ImuPipeline::valid() const noexcept {
    return source_ != nullptr && hard_sync_engine_ != nullptr;
}

SourceResult ImuPipeline::start_source() {
    if (source_ == nullptr) {
        return {SourceStatus::fatal, "imu source is null"};
    }
    return source_->start();
}

void ImuPipeline::reset() noexcept {
    if (hard_sync_engine_ != nullptr) {
        hard_sync_engine_->reset_to_static_calib();
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_.reset();
}

void ImuPipeline::start_worker() {
    if (worker_.joinable()) {
        throw std::logic_error("IMU pipeline worker is already running");
    }
    worker_ = std::thread(&ImuPipeline::worker_loop, this);
}

void ImuPipeline::cancel_source() noexcept {
    if (source_ != nullptr) {
        source_->cancel();
    }
}

void ImuPipeline::join_worker() noexcept {
    if (worker_.joinable()) {
        worker_.join();
    }
}

void ImuPipeline::stop_source() noexcept {
    if (source_ != nullptr) {
        source_->stop();
    }
}

std::optional<ImuStateSnapshot> ImuPipeline::latest_state() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!latest_state_ || !latest_state_->time.is_valid()) return std::nullopt;
    return latest_state_;
}

std::optional<ImuStateSnapshot> ImuPipeline::latest_output_state() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return latest_state_;
}

ImuSourceDiagnostics ImuPipeline::diagnostics() const noexcept {
    return source_ == nullptr ? ImuSourceDiagnostics{} : source_->diagnostics();
}

void ImuPipeline::report_fault(std::string message) noexcept {
    if (!callbacks_.report_fault) {
        return;
    }
    try {
        callbacks_.report_fault(std::move(message));
    } catch (...) {
    }
}

void ImuPipeline::worker_loop() noexcept {
    try {
        std::uint64_t estimator_generation =
            generation_coordinator_.current();
        while (!callbacks_.stop_requested ||
               !callbacks_.stop_requested()) {
            ImuAngularVelocitySample sample{};
            if (!source_->try_pop(&sample)) {
                if (!source_->wait_for_data()) {
                    if (callbacks_.stop_requested &&
                        callbacks_.stop_requested()) {
                        return;
                    }
                    report_fault("imu source stopped while waiting for data");
                    return;
                }
                continue;
            }
            if (!is_finite(sample.acceleration) ||
                !is_finite(sample.angular_velocity) ||
                !std::isfinite(sample.servo_control_p_normalized) ||
                !std::isfinite(sample.servo_control_y_normalized) ||
                !std::isfinite(sample.outer_loop_y_rad_s) ||
                !std::isfinite(sample.outer_loop_p_rad_s)) {
                report_fault("imu source returned an invalid kinematic sample");
                return;
            }

            domain::ImuKinematicSample domain_sample{};
            domain_sample.acceleration = {sample.acceleration.x,
                                          sample.acceleration.y,
                                          sample.acceleration.z};
            domain_sample.angular_velocity = {sample.angular_velocity.x,
                                               sample.angular_velocity.y,
                                               sample.angular_velocity.z};
            domain_sample.servo_control_p_normalized =
                sample.servo_control_p_normalized;
            domain_sample.servo_control_y_normalized =
                sample.servo_control_y_normalized;
            domain_sample.outer_loop_y_rad_s = sample.outer_loop_y_rad_s;
            domain_sample.outer_loop_p_rad_s = sample.outer_loop_p_rad_s;
            domain_sample.imu_index = sample.imu_index;
            domain_sample.last_trig_seq = sample.last_trig_seq;
            domain_sample.trigger_flag = sample.trigger_flag;

            hard_sync::ImuSyncPacket packet{};
            packet.imu_seq = sample.imu_index;
            packet.last_trig_seq = sample.last_trig_seq;
            packet.gyro_rad_s[0] = sample.angular_velocity.x;
            packet.gyro_rad_s[1] = sample.angular_velocity.y;
            packet.gyro_rad_s[2] = sample.angular_velocity.z;
            packet.acc_mps2[0] = sample.acceleration.x;
            packet.acc_mps2[1] = sample.acceleration.y;
            packet.acc_mps2[2] = sample.acceleration.z;
            packet.host_rx_ms = static_cast<double>(sample.received_timestamp_ns) / 1e6;

            domain::FlightStateSnapshot snapshot{};
            bool accepted = false;
            generation_coordinator_.with_generation(
                [&](std::uint64_t active_generation) {
                    if (active_generation != estimator_generation) {
                        hard_sync_engine_->reset_to_static_calib();
                        estimator_generation = active_generation;
                        std::lock_guard<std::mutex> lock(state_mutex_);
                        latest_state_.reset();
                    }
                    accepted = hard_sync_engine_->on_imu_packet(packet);
                    if (!accepted) return;
                    const auto latest_pose = hard_sync_engine_->latest_imu_pose();
                    const auto mode = latest_pose ? latest_pose->mode : hard_sync_engine_->diagnostics().mode;
                    const bool is_launched = mode == hard_sync::AttitudeMode::dynamic_integration;
                    snapshot.launch.phase = is_launched ? domain::LaunchPhase::launched
                                                        : domain::LaunchPhase::pre_launch;
                    snapshot.launch.generation = estimator_generation;
                    snapshot.launch.reason = is_launched ? domain::LaunchReason::threshold_confirmed
                                                         : domain::LaunchReason::not_started;
                    if (!latest_pose) return;
                    domain_sample.time = latest_pose->time;
                    snapshot.time = domain_sample.time;
                    snapshot.imu_sample = domain_sample;
                    snapshot.attitude.time = domain_sample.time;
                    snapshot.attitude.navigation_from_dart =
                        domain::Rotation3<domain::NavigationFrameTag,
                                          domain::DartFrameTag>(
                            latest_pose->r_w_from_b);
                    const auto& m = latest_pose->r_w_from_b;
                    const double horizontal = std::hypot(m[0], m[6]);
                    snapshot.attitude.pitch_rad = {
                        std::atan2(m[3], horizontal)};
                    if (horizontal < 1e-12) {
                        snapshot.attitude.roll_rad = {
                            std::atan2(m[7], m[8])};
                    } else {
                        snapshot.attitude.roll_rad = {
                            std::atan2(-m[5], m[4])};
                    }
                    snapshot.attitude.corrected_angular_velocity = {
                        latest_pose->gyro_unbiased_rad_s.x,
                        latest_pose->gyro_unbiased_rad_s.y,
                        latest_pose->gyro_unbiased_rad_s.z};
                    snapshot.attitude.valid =
                        (latest_pose->status == hard_sync::AlignStatus::ok ||
                         latest_pose->status == hard_sync::AlignStatus::
                             discarded_pre_trigger_dirty_frame);

                    snapshot.launch.transition_time = latest_pose->launch_transition_time;
                    snapshot.speed_mps = {latest_pose->speed_mps};

                    snapshot.imu_sample.angular_velocity =
                        snapshot.attitude.corrected_angular_velocity;
                });
            if (!accepted) continue;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                latest_state_ = snapshot;
            }
            // 首帧前仅发送发射状态，不发布或记录临时采样时间。
            if (!snapshot.time.is_valid()) continue;
            if (callbacks_.try_record_sample &&
                !callbacks_.try_record_sample(domain_sample)) {
                report_fault("failed to record IMU sample");
                return;
            }
        }
    } catch (const std::exception& exception) {
        report_fault(exception.what());
    } catch (...) {
        report_fault("unknown exception in imu worker");
    }
}

}  // namespace mosas::runtime
