#include <mosas/runtime/attitude_estimator.hpp>

#include <cmath>

namespace mosas::runtime {
namespace {

constexpr double kEpsilon = 1e-12;

bool finite(double value) noexcept { return std::isfinite(value); }

}  // namespace

AttitudeEstimator::AttitudeEstimator(const AttitudeEstimatorConfig& config)
    : config_(valid_config(config) ? config : AttitudeEstimatorConfig{}) {
    reset();
}

bool AttitudeEstimator::valid_config(
    const AttitudeEstimatorConfig& config) noexcept {
    return (config.launch_detection_mode == LaunchDetectionMode::acceleration ||
            config.launch_detection_mode == LaunchDetectionMode::two_stage) &&
           finite(config.gravity_mps2) && config.gravity_mps2 > 0.0 &&
           finite(config.launch_speed_mps) && config.launch_speed_mps > 0.0 &&
           finite(config.stationary_acceleration_tolerance_mps2) &&
           config.stationary_acceleration_tolerance_mps2 > 0.0 &&
           finite(config.gyro_stationary_threshold_rad_s) &&
           config.gyro_stationary_threshold_rad_s > 0.0 &&
           finite(config.gyro_bias_filter_alpha) &&
           config.gyro_bias_filter_alpha > 0.0 &&
           config.gyro_bias_filter_alpha <= 1.0 &&
           finite(config.accel_filter_alpha) &&
           config.accel_filter_alpha > 0.0 &&
           config.accel_filter_alpha <= 1.0 &&
           config.stationary_confirm_ns >= 200'000'000 &&
           finite(config.launch_ax_threshold_mps2) &&
           config.launch_ax_threshold_mps2 > 0.0 &&
           config.launch_confirm_ns > 0 &&
           finite(config.launch_release_acceleration_max_mps2) &&
           config.launch_release_acceleration_max_mps2 > 0.0 &&
           config.launch_release_acceleration_max_mps2 <
               config.gravity_mps2 -
                   config.stationary_acceleration_tolerance_mps2 &&
           config.launch_release_confirm_ns > 0 &&
           config.launch_release_timeout_ns > config.launch_release_confirm_ns &&
           config.maximum_sample_gap_ns > 0;
}

bool AttitudeEstimator::finite_vector(const Vector3& value) noexcept {
    return finite(value.x) && finite(value.y) && finite(value.z);
}

double AttitudeEstimator::vector_norm(const Vector3& value) noexcept {
    return std::hypot(std::hypot(value.x, value.y), value.z);
}

common::Quaternion AttitudeEstimator::delta_from_body_rate(
    const Vector3& angular_velocity, double dt_seconds) noexcept {
    const double half_angle_x = 0.5 * angular_velocity.x * dt_seconds;
    const double half_angle_y = 0.5 * angular_velocity.y * dt_seconds;
    const double half_angle_z = 0.5 * angular_velocity.z * dt_seconds;
    const double angle = std::sqrt(half_angle_x * half_angle_x +
                                   half_angle_y * half_angle_y +
                                   half_angle_z * half_angle_z);
    if (!finite(angle)) {
        return {};
    }
    if (angle < kEpsilon) {
        return common::Quaternion{1.0, half_angle_x, half_angle_y, half_angle_z}.normalized();
    }
    const double scale = std::sin(angle) / angle;
    return common::Quaternion{std::cos(angle), half_angle_x * scale,
                              half_angle_y * scale, half_angle_z * scale}.normalized();
}

RotationMatrix3 AttitudeEstimator::to_matrix(
    const common::Quaternion& value) noexcept {
    const auto matrix = value.to_matrix();
    return {matrix[0], matrix[1], matrix[2],
            matrix[3], matrix[4], matrix[5],
            matrix[6], matrix[7], matrix[8]};
}

double AttitudeEstimator::pitch_from_matrix(
    const RotationMatrix3& matrix) noexcept {
    return std::atan2(matrix.m10, std::hypot(matrix.m00, matrix.m20));
}

double AttitudeEstimator::roll_from_matrix(
    const RotationMatrix3& matrix) noexcept {
    return std::atan2(-matrix.m12, matrix.m11);
}

AttitudeEstimate AttitudeEstimator::make_estimate(
    TimestampNs timestamp_ns, bool valid) const noexcept {
    const RotationMatrix3 matrix = to_matrix(orientation_);
    const double pitch = pitch_from_matrix(matrix);
    const double roll = roll_from_matrix(matrix);
    AttitudeEstimate estimate{};
    estimate.timestamp_ns = timestamp_ns;
    estimate.body_to_navigation = matrix;
    estimate.pitch_rad = pitch;
    estimate.roll_rad = roll;
    estimate.speed_mps = speed_mps_;
    estimate.launched = launch_stage_ == LaunchStage::triggered;
    estimate.valid = valid;
    estimate.launch_timestamp_ns = launch_timestamp_ns_;
    estimate.corrected_angular_velocity = corrected_angular_velocity_;
    return estimate;
}

bool AttitudeEstimator::is_stationary(
    const Vector3& acceleration,
    const Vector3& angular_velocity) const noexcept {
    const double acceleration_norm = vector_norm(acceleration);
    const double angular_velocity_norm = vector_norm(angular_velocity);
    return finite(acceleration_norm) && finite(angular_velocity_norm) &&
           std::abs(acceleration_norm - config_.gravity_mps2) <=
               config_.stationary_acceleration_tolerance_mps2 &&
           angular_velocity_norm <= config_.gyro_stationary_threshold_rad_s;
}

void AttitudeEstimator::update_gyro_bias(
    const Vector3& angular_velocity) noexcept {
    if (!has_gyro_bias_) {
        gyro_bias_ = angular_velocity;
        has_gyro_bias_ = true;
        return;
    }

    const double alpha = config_.gyro_bias_filter_alpha;
    gyro_bias_.x = alpha * angular_velocity.x +
                   (1.0 - alpha) * gyro_bias_.x;
    gyro_bias_.y = alpha * angular_velocity.y +
                   (1.0 - alpha) * gyro_bias_.y;
    gyro_bias_.z = alpha * angular_velocity.z +
                   (1.0 - alpha) * gyro_bias_.z;
}

bool AttitudeEstimator::update_prelaunch_attitude(
    const Vector3& acceleration) noexcept {
    const Vector3 up_force = config_.accelerometer_specific_force
                                 ? acceleration
                                 : Vector3{-acceleration.x, -acceleration.y,
                                           -acceleration.z};
    const double norm = std::hypot(
        std::hypot(up_force.x, up_force.y), up_force.z);
    if (!finite(norm) || norm < kEpsilon) {
        return false;
    }

    const double pitch = std::atan2(
        up_force.x, std::hypot(up_force.y, up_force.z));
    const double roll = std::atan2(-up_force.z, up_force.y);
    if (!finite(pitch) || !finite(roll)) {
        return false;
    }
    // 重力只用于滚转和俯仰初始化，航向保持初始值。
    orientation_ = common::Quaternion::from_euler(roll, pitch, 0.0);
    return true;
}

void AttitudeEstimator::reset_launch_detection() noexcept {
    launch_stage_ = LaunchStage::awaiting_acceleration;
    launch_candidate_start_ns_ = -1;
    acceleration_confirmed_ns_ = -1;
    stationary_start_ns_ = -1;
    has_launch_baseline_ = false;
}

void AttitudeEstimator::update_launch_state(
    double current_ax, double acceleration_norm,
    TimestampNs timestamp_ns) noexcept {
    if (launch_stage_ == LaunchStage::awaiting_release &&
        timestamp_ns - acceleration_confirmed_ns_ >
            config_.launch_release_timeout_ns) {
        // 过期加速证据不能让后续跌落成为一次发射，必须重新静止校准。
        reset_launch_detection();
        return;
    }
    const bool accelerating =
        launch_stage_ == LaunchStage::awaiting_acceleration;
    const bool threshold_met =
        accelerating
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
        accelerating ? config_.launch_confirm_ns
                     : config_.launch_release_confirm_ns;
    if (timestamp_ns - launch_candidate_start_ns_ < confirmation_ns) {
        return;
    }
    launch_candidate_start_ns_ = -1;
    if (accelerating &&
        config_.launch_detection_mode == LaunchDetectionMode::two_stage) {
        launch_stage_ = LaunchStage::awaiting_release;
        acceleration_confirmed_ns_ = timestamp_ns;
    } else {
        launch_stage_ = LaunchStage::triggered;
        launch_timestamp_ns_ = timestamp_ns;
    }
}

AttitudeEstimate AttitudeEstimator::update(
    const domain::ImuKinematicSample& sample) noexcept {
    const auto timestamp_ns = sample.time.monotonic_ns;
    const Vector3 acceleration{sample.acceleration.x, sample.acceleration.y, sample.acceleration.z};
    const Vector3 angular_velocity{sample.angular_velocity.x, sample.angular_velocity.y, sample.angular_velocity.z};
    // 旧样本不属于当前连续段，即使载荷损坏也不能撤销当前检测证据。
    if (timestamp_ns >= 0 && timestamp_ns <= last_timestamp_ns_) {
        return last_estimate_;
    }
    const double acceleration_norm = vector_norm(acceleration);
    const bool was_launched = launch_stage_ == LaunchStage::triggered;
    if (timestamp_ns < 0 || !finite_vector(acceleration) ||
        !finite(acceleration_norm) || !finite_vector(angular_velocity)) {
        if (!was_launched) {
            reset_launch_detection();
        }
        has_timestamp_ = false;
        return last_estimate_;
    }

    const bool continuous =
        has_timestamp_ && timestamp_ns - last_timestamp_ns_ <=
                              config_.maximum_sample_gap_ns;
    if (has_timestamp_ && !continuous && !was_launched) {
        reset_launch_detection();
    }

    bool attitude_valid = last_estimate_.valid;
    const bool stationary =
        launch_stage_ == LaunchStage::awaiting_acceleration &&
        is_stationary(acceleration, angular_velocity);
    if (stationary) {
        if (stationary_start_ns_ < 0) {
            // 新连续段从当前样本初始化，不能混入上次姿态或冲击前的重力。
            stationary_start_ns_ = timestamp_ns;
            filtered_acceleration_ = acceleration;
        } else {
            const double alpha = config_.accel_filter_alpha;
            filtered_acceleration_.x = alpha * sample.acceleration.x +
                                       (1.0 - alpha) * filtered_acceleration_.x;
            filtered_acceleration_.y = alpha * sample.acceleration.y +
                                       (1.0 - alpha) * filtered_acceleration_.y;
            filtered_acceleration_.z = alpha * sample.acceleration.z +
                                       (1.0 - alpha) * filtered_acceleration_.z;
        }

        // 姿态、零偏和发射基线共用确认窗，首帧不能绕过静止确认。
        if (timestamp_ns - stationary_start_ns_ >=
                config_.stationary_confirm_ns &&
            update_prelaunch_attitude(filtered_acceleration_)) {
            attitude_valid = true;
            update_gyro_bias(angular_velocity);
            launch_baseline_x_ = filtered_acceleration_.x;
            has_launch_baseline_ = true;
        }
    } else {
        // 扰动只撤销静止候选，不篡改已经锁定的姿态和基线。
        stationary_start_ns_ = -1;
    }
    corrected_angular_velocity_ = {
        sample.angular_velocity.x - gyro_bias_.x,
        sample.angular_velocity.y - gyro_bias_.y,
        sample.angular_velocity.z - gyro_bias_.z};

    if (!was_launched && has_launch_baseline_ && attitude_valid) {
        update_launch_state(sample.acceleration.x, acceleration_norm,
                            timestamp_ns);
    }

    // 只从触发确认的下一连续帧开始积分；不回补所选判据的确认窗口。
    if (was_launched && continuous && attitude_valid) {
        const double dt_seconds =
            static_cast<double>(timestamp_ns - last_timestamp_ns_) * 1e-9;
        orientation_ = orientation_.multiply(
            delta_from_body_rate(corrected_angular_velocity_, dt_seconds)).normalized();
        const double pitch = pitch_from_matrix(to_matrix(orientation_));
        speed_mps_ += (sample.acceleration.x -
                       config_.gravity_mps2 * std::sin(pitch)) * dt_seconds;
    }

    last_timestamp_ns_ = timestamp_ns;
    has_timestamp_ = true;
    last_estimate_ = make_estimate(timestamp_ns, attitude_valid);
    return last_estimate_;
}

void AttitudeEstimator::reset() noexcept {
    orientation_ = {};
    gyro_bias_ = {0.0, 0.0, 0.0};
    filtered_acceleration_ = {0.0, 0.0, 0.0};
    corrected_angular_velocity_ = {0.0, 0.0, 0.0};
    speed_mps_ = config_.launch_speed_mps;
    launch_baseline_x_ = 0.0;
    reset_launch_detection();
    last_timestamp_ns_ = -1;
    has_gyro_bias_ = false;
    has_timestamp_ = false;
    launch_timestamp_ns_ = -1;
    last_estimate_ = make_estimate(-1, false);
}

}  // namespace mosas::runtime
