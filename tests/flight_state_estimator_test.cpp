#include <mosas/runtime/flight_state_estimator.hpp>

#include "test_support.hpp"

#include <limits>
#include <type_traits>

namespace {

using mosas::domain::LaunchPhase;

using namespace mosas::runtime;
static_assert(std::is_base_of_v<mosas::ports::IFlightStateEstimator, FlightStateEstimator>);
static_assert(!std::is_abstract_v<FlightStateEstimator>);
constexpr TimestampNs kMs = 1'000'000;
constexpr double kGravity = 9.80665;

/** @param pitch 俯仰角，单位 rad。 @return 无滚转时的静止比力，单位 m/s²。 */
mosas::domain::AccelerationDartMps2 gravity_at(double pitch) {
    return {kGravity * std::sin(pitch), kGravity * std::cos(pitch), 0.0};
}

/** @brief 验证两种模式的首次姿态和基线必须等待完整静止窗口。 @return 通过时为 0。 */
int verify_stationary_persistence() {
    for (const auto mode : {LaunchDetectionMode::acceleration, LaunchDetectionMode::two_stage}) {
        FlightStateEstimatorConfig config;
        config.launch_detection_mode = mode;
        FlightStateEstimator estimator(config);
        for (TimestampNs ms = 0; ms < 200; ms += 5) {
            const auto state = estimator.update({{ms * kMs}, gravity_at(0.6), {}, 0.0, 0.0});
            CHECK(!state.attitude.valid && state.launch.phase != LaunchPhase::launched);
            CHECK_NEAR(state.attitude.pitch_rad.value, 0.0, 1e-12);
        }
        CHECK(!estimator.update({{200 * kMs - 1}, gravity_at(0.6), {}, 0.0, 0.0}).attitude.valid);
        const auto aligned = estimator.update({{200 * kMs}, gravity_at(0.6), {}, 0.0, 0.0});
        CHECK(aligned.attitude.valid);
        CHECK_NEAR(aligned.attitude.pitch_rad.value, 0.6, 1e-12);
        estimator.reset();
        for (TimestampNs ms = 0; ms <= 20; ms += 5) {
            CHECK(!estimator.update({{ms * kMs}, gravity_at(0.6), {}, 0.0, 0.0}).attitude.valid);
        }
        for (TimestampNs ms = 25; ms <= 60; ms += 5) {
            const auto state = estimator.update({{ms * kMs}, {30.0, 0.0, 0.0}, {}, 0.0, 0.0});
            CHECK(!state.attitude.valid && state.launch.phase != LaunchPhase::launched);
        }
    }
    return 0;
}

/** @brief 验证初始零偏取完整 1 s 均值，之后冻结，完整重置后重新标定。 @return 通过时为 0。 */
int verify_initial_gyro_bias() {
    for (const auto mode : {LaunchDetectionMode::acceleration, LaunchDetectionMode::two_stage}) {
        FlightStateEstimatorConfig config;
        config.launch_detection_mode = mode;
        FlightStateEstimator estimator(config);
        for (TimestampNs ms = 0; ms <= 1000; ms += 5) {
            const double x = 0.02 * ms / 1000.0;
            const auto state = estimator.update({{ms * kMs}, gravity_at(0.4), {x, -0.01, 0.03}, 0.0, 0.0});
            CHECK(state.attitude.valid == (ms >= 200));
            CHECK_NEAR(state.imu_sample.angular_velocity.x, ms < 1000 ? x : 0.01, 1e-12);
            CHECK_NEAR(state.imu_sample.angular_velocity.y, ms < 1000 ? -0.01 : 0.0, 1e-12);
            CHECK_NEAR(state.imu_sample.angular_velocity.z, ms < 1000 ? 0.03 : 0.0, 1e-12);
        }
        for (TimestampNs ms = 1005; ms <= 1500; ms += 5) {
            const auto state = estimator.update({{ms * kMs}, gravity_at(0.6), {0.02, 0.0, 0.01}, 0.0, 0.0});
            CHECK_NEAR(state.attitude.corrected_angular_velocity.x, 0.01, 1e-12);
            CHECK_NEAR(state.attitude.corrected_angular_velocity.y, 0.01, 1e-12);
            CHECK_NEAR(state.attitude.corrected_angular_velocity.z, -0.02, 1e-12);
        }
        // 运动、无效样本和断流后的静止重确认只更新姿态，不重估零偏。
        estimator.update({{1505 * kMs}, gravity_at(0.6), {0.1, 0.0, 0.0}, 0.0, 0.0});
        estimator.update({{1510 * kMs}, {}, {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, 0.0, 0.0});
        for (TimestampNs ms = 1600; ms <= 2600; ms += 5) {
            const auto state = estimator.update({{ms * kMs}, gravity_at(0.6), {0.02, 0.0, 0.01}, 0.0, 0.0});
            CHECK_NEAR(state.imu_sample.angular_velocity.z, -0.02, 1e-12);
        }
        for (TimestampNs ms = 2605; ms <= 2625; ms += 5)
            estimator.update({{ms * kMs}, {40.0, 0.0, 0.0}, {}, 0.0, 0.0});
        estimator.update({{2630 * kMs}, {}, {}, 0.0, 0.0});
        CHECK(estimator.update({{2640 * kMs}, {}, {}, 0.0, 0.0}).launch.phase == LaunchPhase::launched);
        estimator.reset();
        for (TimestampNs ms = 0; ms < 1000; ms += 5) {
            const auto state = estimator.update({{ms * kMs}, gravity_at(0.4), {0.02, 0.0, 0.01}, 0.0, 0.0});
            CHECK_NEAR(state.imu_sample.angular_velocity.z, 0.01, 1e-12);
        }
        CHECK_NEAR(estimator.update({{1000 * kMs - 1}, gravity_at(0.4), {0.02, 0.0, 0.01}, 0.0, 0.0}).imu_sample.angular_velocity.z, 0.01, 1e-12);
        CHECK_NEAR(estimator.update({{1000 * kMs}, gravity_at(0.4), {0.02, 0.0, 0.01}, 0.0, 0.0}).imu_sample.angular_velocity.z, 0.0, 1e-12);
    }
    return 0;
}

/** @brief 零偏完成前禁止两种发射触发，中断后均值和 1 s 窗口重新累计。 @return 通过时为 0。 */
int verify_interrupted_gyro_bias() {
    for (const auto mode : {LaunchDetectionMode::acceleration, LaunchDetectionMode::two_stage}) {
        FlightStateEstimatorConfig config;
        config.launch_detection_mode = mode;
        for (int interruption = 0; interruption < 4; ++interruption) {
            FlightStateEstimator estimator(config);
            for (TimestampNs ms = 0; ms < 600; ms += 5)
                estimator.update({{ms * kMs}, gravity_at(0.4), {0.0, 0.0, 0.03}, 0.0, 0.0});
            TimestampNs start_ms = 605;
            if (interruption == 0) {
                for (TimestampNs ms = 600; ms <= 620; ms += 5)
                    CHECK(estimator.update({{ms * kMs}, {40.0, 0.0, 0.0}, {}, 0.0, 0.0}).launch.phase == LaunchPhase::pre_launch);
                for (TimestampNs ms = 625; ms <= 640; ms += 5)
                    CHECK(estimator.update({{ms * kMs}, {}, {}, 0.0, 0.0}).launch.phase == LaunchPhase::pre_launch);
                start_ms = 645;
            } else if (interruption == 1) {
                estimator.update({{600 * kMs}, gravity_at(0.4), {0.051, 0.0, 0.0}, 0.0, 0.0});
            } else if (interruption == 2) {
                estimator.update({{600 * kMs}, {}, {std::numeric_limits<double>::infinity(), 0.0, 0.0}, 0.0, 0.0});
            } else {
                start_ms = 630;
            }
            for (TimestampNs ms = start_ms; ms < start_ms + 1000; ms += 5) {
                const auto state = estimator.update({{ms * kMs}, gravity_at(0.4), {0.0, 0.0, 0.01}, 0.0, 0.0});
                CHECK_NEAR(state.imu_sample.angular_velocity.z, 0.01, 1e-12);
            }
            const auto calibrated = estimator.update({{(start_ms + 1000) * kMs}, gravity_at(0.4), {0.0, 0.0, 0.01}, 0.0, 0.0});
            CHECK_NEAR(calibrated.imu_sample.angular_velocity.z, 0.0, 1e-12);
        }
    }
    return 0;
}

/** @brief 验证 EMA 在矢量域求均值，扰动后重新确认且不继承旧 EMA。 @return 通过时为 0。 */
int verify_filtered_lock() {
    for (const auto mode : {LaunchDetectionMode::acceleration, LaunchDetectionMode::two_stage}) {
        FlightStateEstimatorConfig config;
        config.launch_detection_mode = mode;
        config.accel_filter_alpha = 0.5;
        FlightStateEstimator estimator(config);
        for (TimestampNs ms = 0; ms < 200; ms += 5)
            estimator.update({{ms * kMs}, gravity_at(0.4), {}, 0.0, 0.0});
        const auto aligned = estimator.update({{200 * kMs}, gravity_at(0.8), {}, 0.0, 0.0});
        CHECK(aligned.attitude.valid);
        CHECK_NEAR(aligned.attitude.pitch_rad.value, 0.6, 1e-12);
        // 原始角速度模长超限，即使比力模长仍为 g，也必须立即冻结。
        const auto disturbed = estimator.update({{205 * kMs}, gravity_at(0.9), {0.04, 0.04, 0.0}, 0.0, 0.0});
        CHECK_NEAR(disturbed.attitude.pitch_rad.value, aligned.attitude.pitch_rad.value, 1e-12);
        for (TimestampNs ms = 210; ms < 410; ms += 5) {
            const auto pending = estimator.update({{ms * kMs}, gravity_at(0.9), {}, 0.0, 0.0});
            CHECK(pending.attitude.valid);
            CHECK_NEAR(pending.attitude.pitch_rad.value, aligned.attitude.pitch_rad.value, 1e-12);
        }
        CHECK_NEAR(estimator.update({{410 * kMs}, gravity_at(0.9), {}, 0.0, 0.0}).attitude.pitch_rad.value, 0.9, 1e-12);
        const auto impulse = estimator.update({{415 * kMs}, {0.0, kGravity + 1.0, 0.0}, {}, 0.0, 0.0});
        CHECK_NEAR(impulse.attitude.pitch_rad.value, 0.9, 1e-12);
        for (TimestampNs ms = 420; ms < 620; ms += 5)
            CHECK_NEAR(estimator.update({{ms * kMs}, gravity_at(0.4), {}, 0.0, 0.0}).attitude.pitch_rad.value, 0.9, 1e-12);
        CHECK_NEAR(estimator.update({{620 * kMs}, gravity_at(0.4), {}, 0.0, 0.0}).attitude.pitch_rad.value, 0.4, 1e-12);

        // 已锁定后无效样本、断流同样要求新的完整窗口，但不清除姿态。
        estimator.update({{625 * kMs}, {}, {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, 0.0, 0.0});
        for (TimestampNs ms = 630; ms < 830; ms += 5)
            CHECK_NEAR(estimator.update({{ms * kMs}, gravity_at(0.7), {}, 0.0, 0.0}).attitude.pitch_rad.value, 0.4, 1e-12);
        CHECK_NEAR(estimator.update({{830 * kMs}, gravity_at(0.7), {}, 0.0, 0.0}).attitude.pitch_rad.value, 0.7, 1e-12);
        for (TimestampNs ms = 900; ms < 1100; ms += 5)
            CHECK_NEAR(estimator.update({{ms * kMs}, gravity_at(0.2), {}, 0.0, 0.0}).attitude.pitch_rad.value, 0.7, 1e-12);
        CHECK_NEAR(estimator.update({{1100 * kMs}, gravity_at(0.2), {}, 0.0, 0.0}).attitude.pitch_rad.value, 0.2, 1e-12);
    }
    return 0;
}

/** @brief 未锁定时验证冲击、超限转动、无效样本和断流均中断确认。 @return 通过时为 0。 */
int verify_interrupted_calibration() {
    for (int interruption = 0; interruption < 4; ++interruption) {
        FlightStateEstimator estimator;
        for (TimestampNs ms = 0; ms < 200; ms += 5)
            CHECK(!estimator.update({{ms * kMs}, gravity_at(0.4), {}, 0.0, 0.0}).attitude.valid);
        TimestampNs start_ms = 205;
        if (interruption == 0)
            CHECK(!estimator.update({{200 * kMs}, gravity_at(0.8), {0.0, 0.0, 0.051}, 0.0, 0.0}).attitude.valid);
        else if (interruption == 1)
            CHECK(!estimator.update({{200 * kMs}, {0.0, kGravity + 1.0, 0.0}, {}, 0.0, 0.0}).attitude.valid);
        else if (interruption == 2)
            CHECK(!estimator.update({{200 * kMs}, {}, {std::numeric_limits<double>::infinity(), 0.0, 0.0}, 0.0, 0.0}).attitude.valid);
        else
            start_ms = 230;
        for (TimestampNs ms = start_ms; ms < start_ms + 200; ms += 5)
            CHECK(!estimator.update({{ms * kMs}, gravity_at(0.8), {}, 0.0, 0.0}).attitude.valid);
        const auto aligned = estimator.update({{(start_ms + 200) * kMs}, gravity_at(0.8), {}, 0.0, 0.0});
        CHECK(aligned.attitude.valid);
        CHECK_NEAR(aligned.attitude.pitch_rad.value, 0.8, 1e-12);
    }
    // 重复/回退的损坏样本不属于当前连续段，不能清除已有证据。
    FlightStateEstimator estimator;
    for (TimestampNs ms = 0; ms < 200; ms += 5)
        estimator.update({{ms * kMs}, gravity_at(0.6), {}, 0.0, 0.0});
    for (const auto ms : {190, 195})
        estimator.update({{ms * kMs}, {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, {}, 0.0, 0.0});
    CHECK(estimator.update({{200 * kMs}, gravity_at(0.6), {}, 0.0, 0.0}).attitude.valid);
    return 0;
}

/** @brief 验证配置范围和延长确认窗，禁止用零时长绕过静止确认。 @return 通过时为 0。 */
int verify_calibration_config() {
    FlightStateEstimatorConfig config;
    CHECK_NEAR(config.gyro_stationary_threshold_rad_s, 0.05, 1e-12);
    for (const auto duration : {-1, 0, 199'999'999}) {
        config.stationary_confirm_ns = duration;
        CHECK(!FlightStateEstimator::valid_config(config));
    }
    config.stationary_confirm_ns = 300 * kMs;
    for (const auto alpha : {0.0, -0.1, 1.01, std::numeric_limits<double>::quiet_NaN()}) {
        config.accel_filter_alpha = alpha;
        CHECK(!FlightStateEstimator::valid_config(config));
    }
    config.accel_filter_alpha = 1.0;
    CHECK(FlightStateEstimator::valid_config(config));
    FlightStateEstimator estimator(config);
    for (TimestampNs ms = 0; ms < 300; ms += 5)
        CHECK(!estimator.update({{ms * kMs}, gravity_at(0.6), {}, 0.0, 0.0}).attitude.valid);
    CHECK(estimator.update({{300 * kMs}, gravity_at(0.6), {}, 0.0, 0.0}).attitude.valid);
    return 0;
}

/** @brief 验证飞行状态估计器的确认窗口、触发帧冻结和触发后积分及异常保护。 @return 通过时为 0。 */
int verify_estimator_and_integration() {
    FlightStateEstimatorConfig config;
    config.launch_detection_mode = LaunchDetectionMode::two_stage;
    config.launch_speed_mps = 16.0;
    FlightStateEstimator estimator(config);
    const auto sample_at = [](TimestampNs ms, mosas::domain::AccelerationDartMps2 acceleration, mosas::common::math::Vector3 gyro = {}) {
        mosas::domain::ImuKinematicSample sample{};
        sample.time.monotonic_ns = ms * kMs;
        sample.time.source_domain = mosas::domain::ClockDomain::monotonic;
        sample.time.source = mosas::domain::TimestampSource::hardware_sync;
        sample.time.quality = mosas::domain::TimestampQuality::estimated;
        sample.acceleration = {acceleration.x, acceleration.y, acceleration.z};
        sample.angular_velocity = {gyro.x, gyro.y, gyro.z};
        return sample;
    };
    for (TimestampNs ms = 0; ms < 200; ms += 5)
        CHECK(!estimator.update(sample_at(ms, gravity_at(0.4))).attitude.valid);
    const auto aligned = estimator.update(sample_at(200, gravity_at(0.4)));
    CHECK(aligned.attitude.valid);
    CHECK_NEAR(aligned.attitude.pitch_rad.value, 0.4, 1e-12);
    for (TimestampNs ms = 205; ms <= 1000; ms += 5)
        estimator.update(sample_at(ms, gravity_at(0.4)));
    for (const auto ms : {1010, 1030})
        CHECK(estimator.update(sample_at(ms, {30.0, 0.0, 0.0})).launch.phase == LaunchPhase::pre_launch);
    estimator.update(sample_at(1040, {1.0, 0.0, 0.0}));
    const auto launched = estimator.update(sample_at(1050, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}));
    CHECK(launched.launch.phase == LaunchPhase::launched);
    CHECK(launched.launch.reason == mosas::domain::LaunchReason::threshold_confirmed);
    CHECK(launched.launch.transition_time.monotonic_ns == 1050 * kMs);
    CHECK_NEAR(launched.attitude.pitch_rad.value, 0.4, 1e-12);
    CHECK_NEAR(launched.speed_mps.value, 16.0, 1e-12);
    const auto flight = estimator.update(sample_at(1060, {2.0, 0.0, 0.0}, {0.0, 0.0, 1.0}));
    CHECK_NEAR(flight.attitude.pitch_rad.value, 0.41, 1e-12);
    CHECK_NEAR(flight.speed_mps.value, 16.0 + (2.0 - kGravity * std::sin(0.41)) * 0.01, 1e-12);
    const auto balanced = estimator.update(sample_at(1070, {kGravity * std::sin(0.41), 0.0, 0.0}));
    CHECK_NEAR(balanced.speed_mps.value, flight.speed_mps.value, 1e-12);
    CHECK_NEAR(estimator.update(sample_at(1060, {100.0, 0.0, 0.0})).speed_mps.value, flight.speed_mps.value, 1e-12);
    estimator.update(sample_at(1080, {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}));
    CHECK_NEAR(estimator.update(sample_at(1090, {100.0, 0.0, 0.0})).speed_mps.value, flight.speed_mps.value, 1e-12);
    CHECK_NEAR(estimator.update(sample_at(1300, {100.0, 0.0, 0.0})).speed_mps.value, flight.speed_mps.value, 1e-12);
    estimator.reset();
    const auto reset = estimator.update(sample_at(0, {0.0, 0.0, kGravity}));
    CHECK(!reset.attitude.valid);
    CHECK_NEAR(reset.speed_mps.value, 16.0, 1e-12);
    for (TimestampNs ms = 5; ms <= 200; ms += 5)
        estimator.update(sample_at(ms, {0.0, 0.0, kGravity}));
    CHECK_NEAR(estimator.update(sample_at(205, {0.0, 0.0, kGravity})).attitude.roll_rad.value, -1.5707963267948966, 1e-12);
    return 0;
}

/** @brief 发射时刻保留确认帧的完整时间元数据，不随飞行样本或被拒输入改变。 @return 通过时为 0。 */
int verify_launch_time_metadata() {
    using namespace mosas::domain;
    for (const auto mode : {LaunchDetectionMode::acceleration, LaunchDetectionMode::two_stage}) {
        for (const bool simulation : {false, true}) {
            FlightStateEstimatorConfig config;
            config.launch_detection_mode = mode;
            FlightStateEstimator estimator(config);
            SensorTime confirmed_time;
            bool launched = false;
            for (TimestampNs ms = 0; ms <= 1080; ++ms) {
                ImuKinematicSample sample;
                sample.time = simulation ? make_simulation_time(ms * kMs)
                                         : make_device_sequence_time(ms * kMs);
                sample.time.uncertainty_ns = ms;
                sample.acceleration = ms <= 1000 ? gravity_at(0.0)
                    : ms <= 1021 ? AccelerationDartMps2{40, kGravity, 0}
                                 : AccelerationDartMps2{};
                const auto state = estimator.update(sample);
                if (state.launch.phase != LaunchPhase::launched) continue;
                if (!launched) {
                    confirmed_time = sample.time;
                    launched = true;
                }
                const auto& time = state.launch.transition_time;
                CHECK(time.monotonic_ns == confirmed_time.monotonic_ns);
                CHECK(time.source_time_ns == confirmed_time.source_time_ns);
                CHECK(time.uncertainty_ns == confirmed_time.uncertainty_ns);
                CHECK(time.source_domain == confirmed_time.source_domain);
                CHECK(time.source == confirmed_time.source);
                CHECK(time.quality == confirmed_time.quality);
            }
            CHECK(launched);
            ImuKinematicSample invalid;
            invalid.time = make_simulation_time(1090 * kMs);
            invalid.acceleration.x = std::numeric_limits<double>::quiet_NaN();
            const auto rejected = estimator.update(invalid);
            CHECK(rejected.launch.transition_time.source_time_ns == confirmed_time.source_time_ns);
            CHECK(rejected.launch.transition_time.source_domain == confirmed_time.source_domain);
            CHECK(rejected.launch.transition_time.uncertainty_ns == confirmed_time.uncertainty_ns);
            estimator.reset();
            CHECK(!estimator.update({}).launch.transition_time.is_valid());
        }
    }
    return 0;
}

/** @brief 被拒输入保留完整姿态时间，同时仍携带本次输入及其时钟元数据。 @return 通过时为 0。 */
int verify_rejected_sample_contract() {
    using namespace mosas::domain;
    FlightStateEstimator estimator;
    ImuKinematicSample sample{};
    sample.acceleration = gravity_at(0.4);
    sample.angular_velocity = {0.01, -0.02, 0.03};
    FlightStateSnapshot accepted{};
    for (TimestampNs ms = 0; ms <= 1000; ms += 5) {
        sample.time = make_simulation_time(ms * kMs);
        accepted = estimator.update(sample);
    }
    CHECK(accepted.attitude.valid);
    CHECK_NEAR(accepted.imu_sample.angular_velocity.z, 0.0, 1e-12);
    CHECK_NEAR(accepted.attitude.corrected_angular_velocity.z, 0.0, 1e-12);
    for (const TimestampNs timestamp_ns : {990 * kMs, 1000 * kMs, TimestampNs{-1}, 1005 * kMs}) {
        sample.time = make_device_sequence_time(timestamp_ns);
        sample.acceleration.x = std::numeric_limits<double>::quiet_NaN();
        sample.imu_index = 123;
        sample.servo_control_p_normalized = 0.25;
        const auto rejected = estimator.update(sample);
        CHECK(rejected.time.monotonic_ns == timestamp_ns);
        CHECK(rejected.imu_sample.time.monotonic_ns == timestamp_ns);
        CHECK(rejected.imu_sample.imu_index == 123);
        CHECK_NEAR(rejected.imu_sample.servo_control_p_normalized, 0.25, 1e-12);
        CHECK(std::isnan(rejected.imu_sample.acceleration.x));
        CHECK(rejected.attitude.time.monotonic_ns == 1000 * kMs);
        CHECK(rejected.attitude.time.source == TimestampSource::simulation);
        CHECK(rejected.attitude.time.source_time_ns == accepted.attitude.time.source_time_ns);
        CHECK(rejected.attitude.time.source_domain == accepted.attitude.time.source_domain);
        CHECK(rejected.attitude.time.uncertainty_ns == accepted.attitude.time.uncertainty_ns);
        CHECK(rejected.attitude.time.quality == accepted.attitude.time.quality);
        CHECK(rejected.attitude.valid);
        CHECK(rejected.attitude.navigation_from_dart.matrix() ==
              accepted.attitude.navigation_from_dart.matrix());
        CHECK_NEAR(rejected.attitude.pitch_rad.value, accepted.attitude.pitch_rad.value, 1e-12);
        CHECK_NEAR(rejected.speed_mps.value, accepted.speed_mps.value, 1e-12);
        CHECK_NEAR(rejected.imu_sample.angular_velocity.z, 0.0, 1e-12);
        CHECK(rejected.launch.phase == LaunchPhase::pre_launch);
        CHECK(rejected.launch.transition_time.monotonic_ns == -1);
    }
    estimator.reset();
    const auto reset = estimator.update(sample);
    CHECK(!reset.attitude.valid);
    CHECK(reset.attitude.time.monotonic_ns == -1);
    CHECK(reset.attitude.time.source_time_ns == -1);
    CHECK(reset.attitude.time.source_domain == ClockDomain::unknown);
    CHECK(reset.launch.phase == LaunchPhase::pre_launch);
    CHECK_NEAR(reset.speed_mps.value, FlightStateEstimatorConfig{}.launch_speed_mps, 1e-12);
    return 0;
}

}  // namespace

int main() {
    CHECK(verify_initial_gyro_bias() == 0);
    CHECK(verify_interrupted_gyro_bias() == 0);
    CHECK(verify_stationary_persistence() == 0);
    CHECK(verify_filtered_lock() == 0);
    CHECK(verify_interrupted_calibration() == 0);
    CHECK(verify_calibration_config() == 0);
    CHECK(verify_estimator_and_integration() == 0);
    CHECK(verify_rejected_sample_contract() == 0);
    CHECK(verify_launch_time_metadata() == 0);
    return 0;
}
