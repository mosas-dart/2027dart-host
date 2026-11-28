#include "imu_pipeline.hpp"

#include "launch_generation_coordinator.hpp"

#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

namespace mosas::runtime {
namespace {

constexpr double kPoleHorizontalEpsilon = 1e-12;

bool is_finite(double value) noexcept { return std::isfinite(value); }

bool is_finite(const common::math::Vector3& value) noexcept {
    return is_finite(value.x) && is_finite(value.y) && is_finite(value.z);
}

bool is_valid_sample(const ImuAngularVelocitySample& sample) noexcept {
    return is_finite(sample.acceleration) &&
           is_finite(sample.angular_velocity) &&
           is_finite(sample.servo_control_p_normalized) &&
           is_finite(sample.servo_control_y_normalized) &&
           is_finite(sample.outer_loop_y_rad_s) &&
           is_finite(sample.outer_loop_p_rad_s);
}

domain::ImuKinematicSample to_domain_sample(
    const ImuAngularVelocitySample& sample) noexcept {
    domain::ImuKinematicSample domain_sample{};
    domain_sample.acceleration = {
        sample.acceleration.x, sample.acceleration.y, sample.acceleration.z};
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
    domain_sample.received_timestamp_ns = sample.received_timestamp_ns;
    return domain_sample;
}

hard_sync::ImuSyncPacket to_sync_packet(
    const ImuAngularVelocitySample& sample) noexcept {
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
    return packet;
}

void populate_attitude_from_pose(const hard_sync::SyncAlignedPose& pose,
                                 domain::AttitudeState& attitude) noexcept {
    const auto& m = pose.r_w_from_b;
    const double horizontal = std::hypot(m[0], m[6]);

    attitude.time = pose.time;
    attitude.navigation_from_dart =
        domain::Rotation3<domain::NavigationFrameTag, domain::DartFrameTag>(m);
    attitude.pitch_rad = {std::atan2(m[3], horizontal)};
    // 接近 +/-90° 俯仰奇异点时 roll/yaw 退化，按 yaw=0 抽取等效滚转角。
    attitude.roll_rad = {horizontal < kPoleHorizontalEpsilon
                             ? std::atan2(m[7], m[8])
                             : std::atan2(-m[5], m[4])};
    attitude.corrected_angular_velocity = {pose.gyro_unbiased_rad_s.x,
                                           pose.gyro_unbiased_rad_s.y,
                                           pose.gyro_unbiased_rad_s.z};
    attitude.valid =
        (pose.status == hard_sync::AlignStatus::ok ||
         pose.status ==
             hard_sync::AlignStatus::discarded_pre_trigger_dirty_frame);
}

domain::FlightStateSnapshot build_flight_snapshot(
    const domain::ImuKinematicSample& domain_sample,
    const hard_sync::SyncAlignedPose& pose, std::uint64_t generation) noexcept {
    domain::FlightStateSnapshot snapshot{};
    const bool is_launched = pose.mode == hard_sync::AttitudeMode::dynamic_integration;
    snapshot.launch.phase = is_launched ? domain::LaunchPhase::launched
                                        : domain::LaunchPhase::pre_launch;
    snapshot.launch.generation = generation;
    snapshot.launch.reason = is_launched
                                 ? domain::LaunchReason::threshold_confirmed
                                 : domain::LaunchReason::not_started;
    snapshot.time = domain_sample.time;
    snapshot.imu_sample = domain_sample;
    populate_attitude_from_pose(pose, snapshot.attitude);
    if (snapshot.attitude.valid) {
        snapshot.imu_sample.angular_velocity = snapshot.attitude.corrected_angular_velocity;
    }
    snapshot.launch.transition_time = pose.launch_transition_time;
    snapshot.speed_mps = {pose.speed_mps};
    return snapshot;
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
    received_sample_count_.store(0, std::memory_order_release);
    if (hard_sync_engine_ != nullptr) {
        hard_sync_engine_->reset_to_static_calib();
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_.reset();
    synchronized_generation_.store(generation_coordinator_.current(), std::memory_order_release);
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
    if (latest_state_ && latest_state_->launch.generation != generation_coordinator_.current()) {
        return std::nullopt;
    }
    return latest_state_;
}

bool ImuPipeline::synchronized_generation() const noexcept {
    return synchronized_generation_.load(std::memory_order_acquire) == generation_coordinator_.current();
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

void ImuPipeline::begin_state_reporting(std::uint64_t generation) {
    initialization_reported_ = false;
    launch_reported_ = false;
    if (callbacks_.log) {
        callbacks_.log("等待 IMU 静止初始化，请保持设备静止；未发射时相机等待下位机触发: generation=" +
                       std::to_string(generation));
    }
}

void ImuPipeline::report_state(const domain::FlightStateSnapshot& snapshot) {
    if (!callbacks_.log) return;
    if (snapshot.attitude.valid && !initialization_reported_) {
        initialization_reported_ = true;
        callbacks_.log("IMU 静止初始化完成: generation=" + std::to_string(snapshot.launch.generation) +
                       ", imu_timestamp_ns=" + std::to_string(snapshot.time.monotonic_ns));
    }
    if (snapshot.launch.phase == domain::LaunchPhase::launched && !launch_reported_) {
        launch_reported_ = true;
        callbacks_.log("发射确认: generation=" + std::to_string(snapshot.launch.generation) +
                       ", imu_timestamp_ns=" + std::to_string(snapshot.launch.transition_time.monotonic_ns) +
                       ", imu_index=" + std::to_string(snapshot.imu_sample.imu_index));
    }
}

bool ImuPipeline::stop_requested() const noexcept {
    return callbacks_.stop_requested && callbacks_.stop_requested();
}

bool ImuPipeline::try_acquire_sample(ImuAngularVelocitySample& sample) noexcept {
    while (!stop_requested()) {
        if (source_->try_pop(&sample)) {
            return true;
        }
        if (!source_->wait_for_data()) {
            if (!stop_requested()) {
                report_fault("imu source stopped while waiting for data");
            }
            return false;
        }
    }
    return false;
}

bool ImuPipeline::process_sample(const ImuAngularVelocitySample& sample,
                                 std::uint64_t& estimator_generation) {
    domain::ImuKinematicSample domain_sample = to_domain_sample(sample);
    const hard_sync::ImuSyncPacket packet = to_sync_packet(sample);

    domain::FlightStateSnapshot snapshot{};
    bool accepted = false;
    bool generation_changed = false;
    generation_coordinator_.with_generation([&](std::uint64_t active_generation) {
        if (active_generation != estimator_generation) {
            hard_sync_engine_->reset_to_static_calib();
            estimator_generation = active_generation;
            generation_changed = true;
            std::lock_guard<std::mutex> lock(state_mutex_);
            latest_state_.reset();
            synchronized_generation_.store(active_generation, std::memory_order_release);
        }
        accepted = hard_sync_engine_->on_imu_packet(packet);
        if (!accepted) {
            return;
        }

        // 接受样本后引擎必须提供有效采样时间；姿态尚未初始化不影响记录原始数据。
        const auto pose = hard_sync_engine_->latest_imu_pose().value();
        domain_sample.time = pose.time;
        domain_sample.generation = active_generation;
        snapshot = build_flight_snapshot(domain_sample, pose, estimator_generation);
        // 状态发布也属于代际屏障，禁止切代后才写回上一轮已发射快照。
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_state_ = snapshot;
    });
    if (generation_changed) {
        begin_state_reporting(estimator_generation);
    }
    if (!accepted) {
        return true;
    }

    received_sample_count_.fetch_add(1, std::memory_order_release);
    report_state(snapshot);

    if (callbacks_.try_record_sample &&
        !callbacks_.try_record_sample(domain_sample)) {
        report_fault("failed to record IMU sample");
        return false;
    }
    return true;
}

void ImuPipeline::worker_loop() noexcept {
    try {
        std::uint64_t estimator_generation = generation_coordinator_.current();
        begin_state_reporting(estimator_generation);
        while (true) {
            ImuAngularVelocitySample sample{};
            if (!try_acquire_sample(sample)) {
                return;
            }
            if (!is_valid_sample(sample)) {
                report_fault("imu source returned an invalid kinematic sample");
                return;
            }
            if (!process_sample(sample, estimator_generation)) {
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
