#include <mosas/runtime/flight_state_estimator.hpp>

#include <cmath>

namespace mosas::runtime {
namespace {

using common::math::Quaternion;
using common::math::RotationMatrix3;
using common::math::Vector3;

constexpr double kEpsilon = 1e-12;
constexpr TimestampNs kGyroBiasCalibrationNs = 1'000'000'000;

bool finite(double value) noexcept { return std::isfinite(value); }

}  // namespace

FlightStateEstimator::FlightStateEstimator(
    const FlightStateEstimatorConfig& config)
    : config_(valid_config(config) ? config : FlightStateEstimatorConfig{}) {
    reset();
}

bool FlightStateEstimator::valid_config(
    const FlightStateEstimatorConfig& config) noexcept {
    if (config.launch_detection_mode != LaunchDetectionMode::acceleration &&
        config.launch_detection_mode != LaunchDetectionMode::two_stage) {
        return false;
    }

    if (!finite(config.gravity_mps2) || config.gravity_mps2 <= 0.0 ||
        !finite(config.launch_speed_mps) || config.launch_speed_mps <= 0.0) {
        return false;
    }

    if (!finite(config.stationary_acceleration_tolerance_mps2) ||
        config.stationary_acceleration_tolerance_mps2 <= 0.0 ||
        !finite(config.gyro_stationary_threshold_rad_s) ||
        config.gyro_stationary_threshold_rad_s <= 0.0 ||
        !finite(config.accel_filter_alpha) ||
        config.accel_filter_alpha <= 0.0 || config.accel_filter_alpha > 1.0 ||
        config.stationary_confirm_ns < 200'000'000) {
        return false;
    }

    if (!finite(config.launch_ax_threshold_mps2) ||
        config.launch_ax_threshold_mps2 <= 0.0 || config.launch_confirm_ns <= 0) {
        return false;
    }

    if (!finite(config.launch_release_acceleration_max_mps2) ||
        config.launch_release_acceleration_max_mps2 <= 0.0 ||
        config.launch_release_acceleration_max_mps2 >=
            config.gravity_mps2 - config.stationary_acceleration_tolerance_mps2 ||
        config.launch_release_confirm_ns <= 0 ||
        config.launch_release_timeout_ns <= config.launch_release_confirm_ns) {
        return false;
    }

    return config.maximum_sample_gap_ns > 0;
}

bool FlightStateEstimator::finite_vector(const Vector3& value) noexcept {
    return finite(value.x) && finite(value.y) && finite(value.z);
}

double FlightStateEstimator::vector_norm(const Vector3& value) noexcept {
    return std::hypot(std::hypot(value.x, value.y), value.z);
}

Quaternion FlightStateEstimator::delta_from_body_rate(
    const Vector3& angular_velocity, double dt_seconds) noexcept {
    const double half_angle_x = 0.5 * angular_velocity.x * dt_seconds;
    const double half_angle_y = 0.5 * angular_velocity.y * dt_seconds;
    const double half_angle_z = 0.5 * angular_velocity.z * dt_seconds;
    const double half_angle =
        std::sqrt(half_angle_x * half_angle_x + half_angle_y * half_angle_y +
                  half_angle_z * half_angle_z);
    if (!finite(half_angle)) {
        return {};
    }
    if (half_angle < kEpsilon) {
        return Quaternion{1.0, half_angle_x, half_angle_y, half_angle_z}.normalized();
    }

    const double scale = std::sin(half_angle) / half_angle;
    return Quaternion{std::cos(half_angle), half_angle_x * scale,
                      half_angle_y * scale, half_angle_z * scale}.normalized();
}

RotationMatrix3 FlightStateEstimator::to_matrix(
    const Quaternion& value) noexcept {
    const auto matrix = value.to_matrix();
    return {matrix[0], matrix[1], matrix[2],
            matrix[3], matrix[4], matrix[5],
            matrix[6], matrix[7], matrix[8]};
}

double FlightStateEstimator::pitch_from_matrix(
    const RotationMatrix3& matrix) noexcept {
    return std::atan2(matrix.m10, std::hypot(matrix.m00, matrix.m20));
}

double FlightStateEstimator::roll_from_matrix(
    const RotationMatrix3& matrix) noexcept {
    return std::atan2(-matrix.m12, matrix.m11);
}

domain::FlightStateSnapshot FlightStateEstimator::make_snapshot(
    const domain::ImuKinematicSample& sample,
    TimestampNs timestamp_ns, bool valid) const noexcept {
    const RotationMatrix3 matrix = to_matrix(orientation_);
    domain::FlightStateSnapshot snapshot{};
    snapshot.time = sample.time;
    snapshot.imu_sample = sample;
    snapshot.imu_sample.angular_velocity = {
        corrected_angular_velocity_.x, corrected_angular_velocity_.y,
        corrected_angular_velocity_.z};

    snapshot.attitude.time = sample.time;
    snapshot.attitude.time.monotonic_ns = timestamp_ns;
    snapshot.attitude.navigation_from_dart =
        domain::Rotation3<domain::NavigationFrameTag, domain::DartFrameTag>(
            {matrix.m00, matrix.m01, matrix.m02,
             matrix.m10, matrix.m11, matrix.m12,
             matrix.m20, matrix.m21, matrix.m22});
    snapshot.attitude.pitch_rad.value = pitch_from_matrix(matrix);
    snapshot.attitude.roll_rad.value = roll_from_matrix(matrix);
    snapshot.attitude.corrected_angular_velocity =
        snapshot.imu_sample.angular_velocity;
    snapshot.attitude.valid = valid;
    snapshot.speed_mps.value = speed_mps_;

    const bool launched = launch_stage_ == LaunchStage::triggered;
    snapshot.launch.phase = launched ? domain::LaunchPhase::launched
                                    : domain::LaunchPhase::pre_launch;
    snapshot.launch.reason = launched ? domain::LaunchReason::threshold_confirmed
                                     : domain::LaunchReason::not_started;
    if (launch_timestamp_ns_ >= 0) {
        snapshot.launch.transition_time = sample.time;
        snapshot.launch.transition_time.monotonic_ns = launch_timestamp_ns_;
        if (sample.time.source == domain::TimestampSource::simulation) {
            snapshot.launch.transition_time.source_time_ns = launch_timestamp_ns_;
        }
    }
    return snapshot;
}

bool FlightStateEstimator::is_stationary(
    const Vector3& acceleration,
    const Vector3& angular_velocity) const noexcept {
    const double acceleration_norm = vector_norm(acceleration);
    const double angular_velocity_norm = vector_norm(angular_velocity);
    return finite(acceleration_norm) && finite(angular_velocity_norm) &&
           std::abs(acceleration_norm - config_.gravity_mps2) <=
               config_.stationary_acceleration_tolerance_mps2 &&
           angular_velocity_norm <= config_.gyro_stationary_threshold_rad_s;
}

void FlightStateEstimator::accumulate_initial_gyro_bias(
    const Vector3& angular_velocity, TimestampNs timestamp_ns) noexcept {
    if (has_gyro_bias_) {
        return;
    }

    gyro_bias_sum_.x += angular_velocity.x;
    gyro_bias_sum_.y += angular_velocity.y;
    gyro_bias_sum_.z += angular_velocity.z;
    ++gyro_bias_sample_count_;
    if (timestamp_ns - stationary_start_ns_ >= kGyroBiasCalibrationNs) {
        const double count = static_cast<double>(gyro_bias_sample_count_);
        gyro_bias_ = {gyro_bias_sum_.x / count, gyro_bias_sum_.y / count,
                      gyro_bias_sum_.z / count};
        has_gyro_bias_ = true;
    }
}

bool FlightStateEstimator::update_prelaunch_attitude(
    const Vector3& acceleration) noexcept {
    const Vector3 up_force = config_.accelerometer_specific_force
                                 ? acceleration
                                 : Vector3{-acceleration.x, -acceleration.y,
                                           -acceleration.z};
    const double norm = vector_norm(up_force);
    if (!finite(norm) || norm < kEpsilon) {
        return false;
    }

    const double pitch_rad =
        std::atan2(up_force.x, std::hypot(up_force.y, up_force.z));
    const double roll_rad = std::atan2(-up_force.z, up_force.y);
    if (!finite(pitch_rad) || !finite(roll_rad)) {
        return false;
    }
    // 重力只用于滚转和俯仰初始化，航向保持初始值。
    orientation_ = Quaternion::from_euler(roll_rad, pitch_rad, 0.0);
    return true;
}

void FlightStateEstimator::reset_launch_detection() noexcept {
    launch_stage_ = LaunchStage::awaiting_acceleration;
    launch_candidate_start_ns_ = -1;
    acceleration_confirmed_ns_ = -1;
    stationary_start_ns_ = -1;
    has_launch_baseline_ = false;
}

void FlightStateEstimator::update_launch_state(
    double current_ax, double acceleration_norm,
    TimestampNs timestamp_ns) noexcept {
    if (launch_stage_ == LaunchStage::awaiting_release &&
        timestamp_ns - acceleration_confirmed_ns_ >
            config_.launch_release_timeout_ns) {
        // 过期加速证据不能让后续跌落成为一次发射，必须重新静止校准。
        reset_launch_detection();
        return;
    }

    const bool awaiting_acceleration =
        launch_stage_ == LaunchStage::awaiting_acceleration;
    const bool threshold_met =
        awaiting_acceleration
            ? current_ax - launch_baseline_x_ >= config_.launch_ax_threshold_mps2
            : acceleration_norm <= config_.launch_release_acceleration_max_mps2;
    if (!threshold_met) {
        launch_candidate_start_ns_ = -1;
        return;
    }
    if (launch_candidate_start_ns_ < 0) {
        launch_candidate_start_ns_ = timestamp_ns;
    }
    const TimestampNs confirmation_ns =
        awaiting_acceleration ? config_.launch_confirm_ns
                              : config_.launch_release_confirm_ns;
    if (timestamp_ns - launch_candidate_start_ns_ < confirmation_ns) {
        return;
    }

    launch_candidate_start_ns_ = -1;
    if (awaiting_acceleration &&
        config_.launch_detection_mode == LaunchDetectionMode::two_stage) {
        launch_stage_ = LaunchStage::awaiting_release;
        acceleration_confirmed_ns_ = timestamp_ns;
    } else {
        launch_stage_ = LaunchStage::triggered;
        launch_timestamp_ns_ = timestamp_ns;
    }
}

domain::FlightStateSnapshot FlightStateEstimator::update(
    const domain::ImuKinematicSample& sample) noexcept {
    const auto timestamp_ns = sample.time.monotonic_ns;
    const Vector3 acceleration{
        sample.acceleration.x, sample.acceleration.y, sample.acceleration.z};
    const Vector3 angular_velocity{
        sample.angular_velocity.x, sample.angular_velocity.y,
        sample.angular_velocity.z};

    // 旧样本不属于当前连续段，即使载荷损坏也不能撤销当前检测证据。
    if (timestamp_ns >= 0 && timestamp_ns <= last_timestamp_ns_) {
        return make_snapshot(
            sample, last_timestamp_ns_, last_state_.attitude.valid);
    }

    const double acceleration_norm = vector_norm(acceleration);
    const bool was_launched = launch_stage_ == LaunchStage::triggered;
    if (timestamp_ns < 0 || !finite_vector(acceleration) ||
        !finite(acceleration_norm) || !finite_vector(angular_velocity)) {
        if (!was_launched) {
            reset_launch_detection();
        }
        has_timestamp_ = false;
        return make_snapshot(
            sample, last_timestamp_ns_, last_state_.attitude.valid);
    }

    // 断流只撤销触发前的校准证据；触发后保持发射状态，但不跨段积分。
    const bool continuous =
        has_timestamp_ && timestamp_ns - last_timestamp_ns_ <=
                              config_.maximum_sample_gap_ns;
    if (has_timestamp_ && !continuous && !was_launched) {
        reset_launch_detection();
    }

    bool attitude_valid = last_state_.attitude.valid;
    const bool stationary =
        launch_stage_ == LaunchStage::awaiting_acceleration &&
        is_stationary(acceleration, angular_velocity);
    if (stationary) {
        if (stationary_start_ns_ < 0) {
            // 新连续段从当前样本初始化，不能混入上次姿态或冲击前的重力。
            stationary_start_ns_ = timestamp_ns;
            filtered_acceleration_ = acceleration;
            gyro_bias_sum_ = {0.0, 0.0, 0.0};
            gyro_bias_sample_count_ = 0;
        } else {
            const double alpha = config_.accel_filter_alpha;
            filtered_acceleration_.x =
                alpha * acceleration.x + (1.0 - alpha) * filtered_acceleration_.x;
            filtered_acceleration_.y =
                alpha * acceleration.y + (1.0 - alpha) * filtered_acceleration_.y;
            filtered_acceleration_.z =
                alpha * acceleration.z + (1.0 - alpha) * filtered_acceleration_.z;
        }

        accumulate_initial_gyro_bias(angular_velocity, timestamp_ns);

        // 姿态和基线保持原确认窗；首次零偏独立等待完整 1 s。
        if (timestamp_ns - stationary_start_ns_ >=
                config_.stationary_confirm_ns &&
            update_prelaunch_attitude(filtered_acceleration_)) {
            attitude_valid = true;
            launch_baseline_x_ = filtered_acceleration_.x;
            has_launch_baseline_ = true;
        }
    } else {
        // 扰动只撤销静止候选，不篡改已经锁定的姿态和基线。
        stationary_start_ns_ = -1;
    }

    corrected_angular_velocity_ = {
        angular_velocity.x - gyro_bias_.x,
        angular_velocity.y - gyro_bias_.y,
        angular_velocity.z - gyro_bias_.z};

    if (!was_launched && has_launch_baseline_ && has_gyro_bias_ && attitude_valid) {
        update_launch_state(acceleration.x, acceleration_norm, timestamp_ns);
    }

    // 只从触发确认的下一连续帧开始积分；不回补所选判据的确认窗口。
    if (was_launched && continuous && attitude_valid) {
        const double dt_seconds =
            static_cast<double>(timestamp_ns - last_timestamp_ns_) * 1e-9;
        const Quaternion delta =
            delta_from_body_rate(corrected_angular_velocity_, dt_seconds);
        orientation_ = orientation_.multiply(delta).normalized();
        const double pitch_rad = pitch_from_matrix(to_matrix(orientation_));
        const double longitudinal_acceleration =
            acceleration.x - config_.gravity_mps2 * std::sin(pitch_rad);
        speed_mps_ += longitudinal_acceleration * dt_seconds;
    }

    // 只有接受的新样本才推进估计时间和积分连续性。
    last_timestamp_ns_ = timestamp_ns;
    has_timestamp_ = true;
    last_state_ = make_snapshot(sample, timestamp_ns, attitude_valid);
    return last_state_;
}

void FlightStateEstimator::reset() noexcept {
    orientation_ = {};
    gyro_bias_ = {0.0, 0.0, 0.0};
    gyro_bias_sum_ = {0.0, 0.0, 0.0};
    gyro_bias_sample_count_ = 0;
    filtered_acceleration_ = {0.0, 0.0, 0.0};
    corrected_angular_velocity_ = {0.0, 0.0, 0.0};
    speed_mps_ = config_.launch_speed_mps;

    launch_baseline_x_ = 0.0;
    reset_launch_detection();
    last_timestamp_ns_ = -1;
    has_gyro_bias_ = false;
    has_timestamp_ = false;
    launch_timestamp_ns_ = -1;

    last_state_ = make_snapshot({}, -1, false);
}

}  // namespace mosas::runtime
