/**
 * @file    flight_state_estimator.hpp
 * @brief   声明统一的飞行状态估计器及其配置。
 * @details 实现飞行状态端口，单次更新姿态、速度和发射状态。
 */

#ifndef MOSAS_RUNTIME_FLIGHT_STATE_ESTIMATOR_HPP
#define MOSAS_RUNTIME_FLIGHT_STATE_ESTIMATOR_HPP

#include <mosas/common/math/quaternion.hpp>
#include <mosas/common/math/rotation_matrix3.hpp>
#include <mosas/common/math/vector3.hpp>
#include <mosas/ports/flight_state_estimator.hpp>
#include <mosas/runtime/clock.hpp>

#include <cstdint>

namespace mosas::runtime {

/** @brief 发射触发判据；实例构造时选择，运行中不可热切换。 */
enum class LaunchDetectionMode {
    acceleration, ///< 持续加速达到确认时长即触发，不等待低比力离架。
    two_stage,    ///< 加速确认后还须连续低比力确认离架。
};

/** @brief 姿态校准、发射判据及纵向速度积分参数；构造后不可热切换。 */
struct FlightStateEstimatorConfig {
    /** @brief 默认保留单阶段加速触发；两种模式共用标定、异常保护和积分流程。 */
    LaunchDetectionMode launch_detection_mode = LaunchDetectionMode::acceleration;
    /** @brief 重力加速度，单位 m/s²；必须为有限正数。 */
    double gravity_mps2 = 9.80665;
    /** @brief 触发确认帧使用的标定速度初值，单位 m/s；必须为有限正数。 */
    double launch_speed_mps = 100.0;

    /** @brief 静止校准允许的比力模长相对重力最大偏差，单位 m/s²。 */
    double stationary_acceleration_tolerance_mps2 = 0.3;
    /** @brief 静止判定的原始角速度模长上限，单位 rad/s，默认约 2.86°/s。 */
    double gyro_stationary_threshold_rad_s = 0.05;
    /** @brief 连续静止段内重力矢量的 EMA 系数，必须位于 (0, 1]。 */
    double accel_filter_alpha = 0.02;
    /** @brief 静止姿态确认时长，单位 ns；不得低于 200 ms，扰动后重新计时。 */
    TimestampNs stationary_confirm_ns = 200'000'000;

    /** @brief 相对静止基线的 X 轴加速度增量阈值，单位 m/s²；两种模式共用。 */
    double launch_ax_threshold_mps2 = 14.709975;
    /** @brief 架上加速的连续确认时长，单位 ns。 */
    TimestampNs launch_confirm_ns = 20'000'000;

    /** @brief two_stage 的离架比力模长上限，单位 m/s²；须低于静止校准区间。 */
    double launch_release_acceleration_max_mps2 = 3.0;
    /** @brief two_stage 的低比力连续确认时长，单位 ns。 */
    TimestampNs launch_release_confirm_ns = 10'000'000;
    /** @brief two_stage 等待离架的最长时长，单位 ns；须大于离架确认时长，超时重新校准。 */
    TimestampNs launch_release_timeout_ns = 500'000'000;

    /** @brief IMU 连续性的最大样本间隔，单位 ns；断流取消候选且不跨段积分。 */
    TimestampNs maximum_sample_gap_ns = 20'000'000;
    /** @brief 静止姿态校准时，true 按比力方向解释加速度，false 取反。 */
    bool accelerometer_specific_force = true;
};

/** @brief 同一次 IMU 更新产生姿态、纵向速度与发射状态；由单一线程调用。 */
class FlightStateEstimator final : public ports::IFlightStateEstimator {
public:
    /**
     * @brief 创建姿态、发射触发状态和纵向速度估计器；模式在构造时固定。
     * @param config 估计参数；无效配置整体回退为默认配置。
     */
    explicit FlightStateEstimator(const FlightStateEstimatorConfig& config = {});

    FlightStateEstimator(const FlightStateEstimator&) = delete;
    FlightStateEstimator& operator=(const FlightStateEstimator&) = delete;

    /**
     * @brief 校验模式及全部姿态/触发参数，包括当前模式未使用的离架参数。
     * @param config 待校验参数，时间单位 ns，加速度单位 m/s²。
     * @return 模式有效、参数有限、范围及离架阈值/确认超时关系均有效时为 true。
     */
    static bool valid_config(const FlightStateEstimatorConfig& config) noexcept;

    /**
     * @brief 根据单次 IMU 输入更新姿态、纵向速度和发射状态。
     * @param sample 镖体系 IMU 样本；加速度为比力，单位 m/s²，角速度单位 rad/s。
     * @return 领域快照；被拒样本保留上一估计及完整姿态时间，
     *         外层时间和输入元数据来自本次输入；发射时刻固定为确认帧完整时间。
     *
     * @par 校准阶段
     * 连续静止确认后用 EMA 重力矢量校准姿态；首次确认前姿态无效且禁止触发。
     * 初始陀螺零偏取连续静止 1 s 内的原始角速度均值，完成前禁止触发；
     * 完成后冻结零偏，只有完整 reset 才重新标定。
     * 扰动清除静止计时、EMA 和未完成的零偏候选，重新确认前保持上次锁定姿态。
     *
     * @par 触发阶段
     * 按所选模式累计加速或离架证据；两种模式均冻结触发前的非静止姿态。
     * 触发确认帧保持静止校准姿态和标定初速，不回补确认窗口内的积分。
     *
     * @par 积分阶段
     * 从触发确认后的下一连续有效帧起执行陀螺传播，并按
     * `V += (ax - gravity * sin(pitch)) * dt` 积分纵向速度。
     *
     * @note 新的无效样本或断流取消待发射证据并中断积分；
     *       非负的重复/回退时间戳优先忽略。
     */
    domain::FlightStateSnapshot update(
        const domain::ImuKinematicSample& sample) noexcept override;

    /** @brief 清除姿态、零偏和触发状态，速度恢复为标定初值；保留所选模式。 */
    void reset() noexcept override;

private:
    /** @brief 发射检测内部阶段；仅 two_stage 模式使用 awaiting_release。 */
    enum class LaunchStage {
        awaiting_acceleration,
        awaiting_release,
        triggered,
    };

    static bool finite_vector(const common::math::Vector3& value) noexcept;
    static double vector_norm(const common::math::Vector3& value) noexcept;

    /**
     * @brief 将机体系角速度转换为一个采样间隔内的旋转增量。
     * @param angular_velocity 零偏修正后的角速度，单位 rad/s。
     * @param dt_seconds 连续样本的时间间隔，单位 s。
     * @return 归一化增量四元数；旋转量非有限时返回单位四元数。
     */
    static common::math::Quaternion delta_from_body_rate(
        const common::math::Vector3& angular_velocity, double dt_seconds) noexcept;
    static common::math::RotationMatrix3 to_matrix(
        const common::math::Quaternion& value) noexcept;
    static double pitch_from_matrix(
        const common::math::RotationMatrix3& matrix) noexcept;
    static double roll_from_matrix(
        const common::math::RotationMatrix3& matrix) noexcept;

    /**
     * @brief 以当前计算状态构建快照，区分原始输入、姿态和发射确认的时间。
     * @param sample 本次输入；其时间不一定是已接受的估计时间。
     * @param attitude_time 最近接受姿态的完整时间；未接受过输入时无效。
     * @param valid 当前姿态是否已完成静止确认。
     * @return 飞行状态；IMU 角速度为零偏修正后的值，时间元数据不跨样本拼接。
     */
    domain::FlightStateSnapshot make_snapshot(
        const domain::ImuKinematicSample& sample,
        const domain::SensorTime& attitude_time, bool valid) const noexcept;

    /**
     * @brief 用比力模长和原始角速度判断静止，不使用零偏修正后的角速度。
     * @param acceleration 镖体系加速度，单位 m/s²。
     * @param angular_velocity 原始角速度，单位 rad/s。
     * @return 两项均满足静止阈值时为 true。
     */
    bool is_stationary(
        const common::math::Vector3& acceleration,
        const common::math::Vector3& angular_velocity) const noexcept;
    /**
     * @brief 累计初始静止段角速度，满 1 s 后锁定均值，已锁定时不再更新。
     * @param angular_velocity 当前静止样本的原始角速度，单位 rad/s。
     * @param timestamp_ns 当前样本时间，单位 ns；静止段起点必须已初始化。
     */
    void accumulate_initial_gyro_bias(
        const common::math::Vector3& angular_velocity,
        TimestampNs timestamp_ns) noexcept;

    /**
     * @brief 从已确认静止段的平滑重力矢量更新滚转和俯仰，不估计航向。
     * @param acceleration EMA 比力或重力矢量，符号由配置决定，单位 m/s²。
     * @return 矢量非退化且角度有限时为 true，并更新内部姿态。
     */
    bool update_prelaunch_attitude(
        const common::math::Vector3& acceleration) noexcept;

    /**
     * @brief 累计连续证据；按所选模式在加速确认或随后离架确认时触发。
     * @param current_ax 当前 X 轴比力，单位 m/s²。
     * @param acceleration_norm 当前比力模长，单位 m/s²。
     * @param time 当前连续有效样本的完整时间；确认时原样锁定为发射时刻。
     */
    void update_launch_state(double current_ax, double acceleration_norm,
                             const domain::SensorTime& time) noexcept;

    /** @brief 清除触发证据与静止候选并要求重校准；不改变已锁姿态和零偏。 */
    void reset_launch_detection() noexcept;

    FlightStateEstimatorConfig config_;

    common::math::Quaternion orientation_{};
    common::math::Vector3 gyro_bias_{0.0, 0.0, 0.0};
    common::math::Vector3 gyro_bias_sum_{0.0, 0.0, 0.0};
    std::uint64_t gyro_bias_sample_count_ = 0;
    common::math::Vector3 corrected_angular_velocity_{0.0, 0.0, 0.0};
    double speed_mps_ = 0.0;

    double launch_baseline_x_ = 0.0;
    TimestampNs launch_candidate_start_ns_ = -1;
    TimestampNs acceleration_confirmed_ns_ = -1;

    TimestampNs last_timestamp_ns_ = -1;
    TimestampNs stationary_start_ns_ = -1;
    common::math::Vector3 filtered_acceleration_{0.0, 0.0, 0.0};
    bool has_launch_baseline_ = false;
    bool has_gyro_bias_ = false;
    // 无效样本打断积分连续性，但 last_timestamp_ns_ 仍保留用于拒绝时间回退。
    bool has_timestamp_ = false;

    LaunchStage launch_stage_ = LaunchStage::awaiting_acceleration;
    domain::SensorTime launch_time_{};

    domain::FlightStateSnapshot last_state_{};
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_FLIGHT_STATE_ESTIMATOR_HPP
