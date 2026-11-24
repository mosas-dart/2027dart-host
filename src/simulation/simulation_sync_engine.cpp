#include <mosas/simulation/simulation_sync_engine.hpp>
#include <algorithm>
#include <utility>

namespace mosas::adapters {
SimulationSyncEngine::SimulationSyncEngine(std::shared_ptr<SimulationSession> session,
    std::unique_ptr<ports::IFlightStateEstimator> estimator, hard_sync::Mat3d body_from_camera)
    : session_(std::move(session)), estimator_(std::move(estimator)), body_from_camera_(body_from_camera) {}

bool SimulationSyncEngine::on_imu_packet(const hard_sync::ImuSyncPacket& packet) noexcept {
    domain::ImuKinematicSample sample;
    sample.time = domain::make_simulation_time(session_->imu_time(packet.imu_seq));
    sample.acceleration = {packet.acc_mps2[0], packet.acc_mps2[1], packet.acc_mps2[2]};
    sample.angular_velocity = {packet.gyro_rad_s[0], packet.gyro_rad_s[1], packet.gyro_rad_s[2]};
    sample.imu_index = packet.imu_seq;
    const std::lock_guard<std::mutex> lock(mutex_);
    auto snapshot = estimator_->update(sample);
    snapshot.time = sample.time;
    snapshot.imu_sample = sample;
    history_.push_back(std::move(snapshot));
    if (history_.size() > 256) history_.pop_front();
    return true;
}

hard_sync::SyncAlignedPose SimulationSyncEngine::snapshot_to_pose(
    const domain::FlightStateSnapshot& snapshot) noexcept {
    hard_sync::SyncAlignedPose pose;
    pose.time = snapshot.time;
    pose.r_w_from_b = snapshot.attitude.navigation_from_dart.matrix();
    pose.gyro_unbiased_rad_s = {snapshot.attitude.corrected_angular_velocity.x,
                              snapshot.attitude.corrected_angular_velocity.y,
                              snapshot.attitude.corrected_angular_velocity.z};
    pose.speed_mps = snapshot.speed_mps.value;
    pose.launch_transition_time = snapshot.launch.transition_time;
    pose.mode = snapshot.launch.phase == domain::LaunchPhase::launched
        ? hard_sync::AttitudeMode::dynamic_integration : hard_sync::AttitudeMode::static_calib;
    pose.status = snapshot.attitude.valid ? hard_sync::AlignStatus::ok
                                         : hard_sync::AlignStatus::attitude_not_initialized;
    return pose;
}

hard_sync::SyncAlignedPose SimulationSyncEngine::align_camera_frame(
    const hard_sync::CameraTriggerEvent& event) noexcept {
    const auto target = session_->camera_time(event.hw_frame_cnt);
    hard_sync::SyncAlignedPose invalid;
    if (!target) return invalid;
    invalid.time = domain::make_simulation_time(*target);
    const std::lock_guard<std::mutex> lock(mutex_);
    if (history_.empty() || *target < history_.front().time.monotonic_ns ||
        *target > history_.back().time.monotonic_ns) {
        invalid.status = hard_sync::AlignStatus::imu_ring_out_of_range_or_timeout;
        return invalid;
    }
    const auto it = std::lower_bound(history_.begin(), history_.end(), *target,
        [](const auto& snapshot, auto time) { return snapshot.time.monotonic_ns < time; });
    if (it->time.monotonic_ns == *target) return snapshot_to_pose(*it);
    const auto& previous = *(it - 1);
    const auto& current = *it;
    if (!previous.attitude.valid || !current.attitude.valid ||
        previous.launch.phase != current.launch.phase) {
        invalid.status = hard_sync::AlignStatus::attitude_not_initialized;
        return invalid;
    }
    const double alpha = static_cast<double>(*target - previous.time.monotonic_ns) /
                         static_cast<double>(current.time.monotonic_ns - previous.time.monotonic_ns);
    auto pose = snapshot_to_pose(current);
    pose.time = invalid.time;
    pose.speed_mps = previous.speed_mps.value + alpha * (current.speed_mps.value - previous.speed_mps.value);
    pose.gyro_unbiased_rad_s = {
        previous.attitude.corrected_angular_velocity.x + alpha * (current.attitude.corrected_angular_velocity.x - previous.attitude.corrected_angular_velocity.x),
        previous.attitude.corrected_angular_velocity.y + alpha * (current.attitude.corrected_angular_velocity.y - previous.attitude.corrected_angular_velocity.y),
        previous.attitude.corrected_angular_velocity.z + alpha * (current.attitude.corrected_angular_velocity.z - previous.attitude.corrected_angular_velocity.z)};
    if (alpha < 0.5) pose.r_w_from_b = previous.attitude.navigation_from_dart.matrix();
    return pose;
}

void SimulationSyncEngine::reset_to_static_calib() noexcept {
    const std::lock_guard<std::mutex> lock(mutex_);
    estimator_->reset();
    history_.clear();
}
std::optional<hard_sync::SyncAlignedPose> SimulationSyncEngine::latest_imu_pose() const noexcept {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (history_.empty()) return std::nullopt;
    return snapshot_to_pose(history_.back());
}
hard_sync::Mat3d SimulationSyncEngine::r_body_from_cam() const noexcept { return body_from_camera_; }
hard_sync::HardSyncDiagnostics SimulationSyncEngine::diagnostics() const noexcept {
    const std::lock_guard<std::mutex> lock(mutex_);
    hard_sync::HardSyncDiagnostics result;
    if (!history_.empty()) {
        const auto pose = snapshot_to_pose(history_.back());
        result.attitude_initialized = history_.back().attitude.valid;
        result.mode = pose.mode;
    }
    return result;
}
} // namespace mosas::adapters
