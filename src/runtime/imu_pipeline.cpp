#include "imu_pipeline.hpp"

#include "launch_generation_coordinator.hpp"
#include "runtime_value_helpers.hpp"

#include <mosas/runtime/rotation_matrix3.hpp>
#include <mosas/runtime/vector3.hpp>

#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

namespace mosas::runtime {
namespace {

bool is_finite(double value) noexcept { return std::isfinite(value); }

bool is_finite(const Vector3& value) noexcept {
    return is_finite(value.x) && is_finite(value.y) && is_finite(value.z);
}

Vector3 to_runtime_vector(
    const domain::AngularVelocityDartRadPerSec& value) {
    return {value.x, value.y, value.z};
}

RotationMatrix3 to_runtime_rotation(
    const domain::Rotation3<domain::NavigationFrameTag,
                            domain::DartFrameTag>& rotation) {
    const auto& matrix = rotation.matrix();
    return {matrix[0], matrix[1], matrix[2], matrix[3], matrix[4],
            matrix[5], matrix[6], matrix[7], matrix[8]};
}

}  // namespace

ImuPipeline::ImuPipeline(
    std::unique_ptr<ImuSource> source,
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine,
    std::size_t history_capacity,
    LaunchGenerationCoordinator& generation_coordinator,
    ImuPipelineCallbacks callbacks)
    : source_(std::move(source)),
      hard_sync_engine_(std::move(hard_sync_engine)),
      generation_coordinator_(generation_coordinator),
      callbacks_(std::move(callbacks)),
      angular_velocity_history_(history_capacity),
      attitude_history_(history_capacity) {}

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
    const auto epoch = acquisition_state().epoch;
    angular_velocity_history_.reset();
    attitude_history_.reset();
    fallback_imu_seq_ = 0;
    if (hard_sync_engine_ != nullptr) {
        hard_sync_engine_->reset_to_static_calib();
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_.reset();
    acquisition_epoch_.store(epoch);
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
    const auto sync = acquisition_state();
    if (!sync.ready || sync.epoch != acquisition_epoch_.load()) return std::nullopt;
    return latest_state_;
}

std::optional<ImuAngularVelocityLookup> ImuPipeline::angular_velocity_at(
    TimestampNs timestamp_ns) const noexcept {
    const auto sync = acquisition_state();
    if (!sync.ready || sync.epoch != acquisition_epoch_.load()) return std::nullopt;
    const auto result = angular_velocity_history_.find_interpolated(timestamp_ns);
    const auto after = acquisition_state();
    return after.ready && after.epoch == sync.epoch ? result : std::nullopt;
}

std::optional<AttitudeLookup> ImuPipeline::attitude_at(
    TimestampNs timestamp_ns) const noexcept {
    const auto sync = acquisition_state();
    if (!sync.ready || sync.epoch != acquisition_epoch_.load()) return std::nullopt;
    const auto result = attitude_history_.find_interpolated(timestamp_ns);
    const auto after = acquisition_state();
    return after.ready && after.epoch == sync.epoch ? result : std::nullopt;
}

std::size_t ImuPipeline::angular_velocity_history_size() const noexcept {
    return angular_velocity_history_.size();
}

ImuSourceDiagnostics ImuPipeline::diagnostics() const noexcept {
    return source_ == nullptr ? ImuSourceDiagnostics{} : source_->diagnostics();
}

domain::AcquisitionSync::State ImuPipeline::acquisition_state() const noexcept {
    return callbacks_.acquisition_sync ? callbacks_.acquisition_sync->state()
                                       : domain::AcquisitionSync::State{0, true, false};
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
            const auto before = acquisition_state();
            if (before.epoch != acquisition_epoch_.load()) {
                if (callbacks_.acquisition_reset) callbacks_.acquisition_reset();
                reset();
                estimator_generation = generation_coordinator_.current();
            }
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
            const auto sync = acquisition_state();
            if (!sync.ready || sync.epoch != acquisition_epoch_.load() ||
                (source_->uses_sequence_time() && sample.acquisition_epoch != sync.epoch)) continue;
            if (sample.timestamp_ns < 0 || !is_finite(sample.acceleration) ||
                !is_finite(sample.angular_velocity) ||
                !std::isfinite(sample.servo_control_p_normalized) ||
                !std::isfinite(sample.servo_control_y_normalized) ||
                !std::isfinite(sample.outer_loop_y_rad_s) ||
                !std::isfinite(sample.outer_loop_p_rad_s)) {
                report_fault("imu source returned an invalid kinematic sample");
                return;
            }

            domain::ImuKinematicSample domain_sample{};
            domain_sample.time = detail::resolve_sensor_time(sample.timestamp_ns, sample.sensor_time);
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
            domain_sample.trigger_flag = sample.trigger_flag;

            hard_sync::ImuSyncPacket packet{};
            packet.imu_seq = sample.imu_index.value_or(fallback_imu_seq_++);
            packet.last_trig_seq = static_cast<std::uint16_t>(sample.trigger_flag);
            packet.gyro_rad_s[0] = sample.angular_velocity.x;
            packet.gyro_rad_s[1] = sample.angular_velocity.y;
            packet.gyro_rad_s[2] = sample.angular_velocity.z;
            packet.acc_mps2[0] = sample.acceleration.x;
            packet.acc_mps2[1] = sample.acceleration.y;
            packet.acc_mps2[2] = sample.acceleration.z;
            packet.host_rx_ms = static_cast<double>(sample.timestamp_ns) / 1e6;
            packet.raw_sample = &domain_sample;

            domain::FlightStateSnapshot snapshot{};
            const char* history_error = nullptr;
            generation_coordinator_.with_generation(
                [&](std::uint64_t active_generation) {
                    if (active_generation != estimator_generation) {
                        hard_sync_engine_->reset_to_static_calib();
                        estimator_generation = active_generation;
                    }
                    hard_sync_engine_->on_imu_packet(packet);
                    const auto latest_pose = hard_sync_engine_->latest_imu_pose();

                    snapshot.time = domain_sample.time;
                    snapshot.imu_sample = domain_sample;
                    if (latest_pose.has_value()) {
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
                            (latest_pose->status ==
                                 hard_sync::AlignStatus::ok ||
                             latest_pose->status ==
                                 hard_sync::AlignStatus::
                                     discarded_pre_trigger_dirty_frame);

                        const bool is_launched =
                            (latest_pose->mode ==
                             hard_sync::AttitudeMode::dynamic_integration);
                        snapshot.launch.phase =
                            is_launched ? domain::LaunchPhase::launched
                                        : domain::LaunchPhase::pre_launch;
                        snapshot.launch.generation = estimator_generation;
                        snapshot.launch.reason =
                            is_launched ? domain::LaunchReason::
                                              threshold_confirmed
                                        : domain::LaunchReason::not_started;
                        if (is_launched) {
                            snapshot.launch.transition_time.monotonic_ns =
                                latest_pose->launch_transition_time_ns >= 0
                                    ? latest_pose->launch_transition_time_ns
                                    : domain_sample.time.monotonic_ns;
                            snapshot.launch.transition_time.source =
                                domain_sample.time.source;
                        } else {
                            snapshot.launch.transition_time = {};
                            snapshot.launch.transition_time.source =
                                domain_sample.time.source;
                        }
                        snapshot.speed_mps = {latest_pose->speed_mps};
                    } else {
                        snapshot.attitude.valid = false;
                        snapshot.launch.generation = estimator_generation;
                    }

                    if (snapshot.launch.phase == domain::LaunchPhase::launched &&
                        callbacks_.acquisition_sync &&
                        !callbacks_.acquisition_sync->latch_launch(sync.epoch))
                        return;

                    snapshot.imu_sample.angular_velocity =
                        snapshot.attitude.corrected_angular_velocity;

                    const ImuAngularVelocitySample corrected_sample{
                        sample.timestamp_ns, sample.acceleration,
                        to_runtime_vector(
                            snapshot.attitude.corrected_angular_velocity),
                        sample.servo_control_p_normalized,
                        sample.servo_control_y_normalized, sample.sensor_time};
                    if (!angular_velocity_history_.push(corrected_sample)) {
                        history_error =
                            "imu angular velocity timestamp is not increasing";
                    }
                    if (history_error == nullptr && snapshot.attitude.valid &&
                        !attitude_history_.push(
                            {sample.timestamp_ns,
                             snapshot.attitude.pitch_rad.value,
                             snapshot.attitude.roll_rad.value,
                             snapshot.speed_mps.value,
                             to_runtime_rotation(
                                 snapshot.attitude.navigation_from_dart),
                             snapshot.launch.phase ==
                                 domain::LaunchPhase::launched,
                             snapshot.launch.transition_time.monotonic_ns,
                             estimator_generation})) {
                        history_error =
                            "imu attitude/speed state is invalid or timestamp is not increasing";
                    }
                });
            const auto after = acquisition_state();
            if (!after.ready || after.epoch != sync.epoch) continue;
            if (history_error != nullptr) {
                report_fault(history_error);
                return;
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                latest_state_ = snapshot;
            }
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
