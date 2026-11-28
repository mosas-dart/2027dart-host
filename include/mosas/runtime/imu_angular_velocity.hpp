/**
 * @file imu_angular_velocity.hpp
 * @brief 定义未经采样时间估算的 IMU 原始输入。
 */
#ifndef MOSAS_RUNTIME_IMU_ANGULAR_VELOCITY_HPP
#define MOSAS_RUNTIME_IMU_ANGULAR_VELOCITY_HPP

#include <mosas/runtime/clock.hpp>
#include <mosas/common/math/vector3.hpp>

namespace mosas::runtime {

/** @brief CRC 有效的 IMU 物理量、设备序号及真实接收时间。 */
struct ImuAngularVelocitySample {
    /** @brief 串口帧首字节接收时间，仅用于延迟诊断，不是测量时间，也不门控设备序号同步。 */
    TimestampNs received_timestamp_ns = -1;
    common::math::Vector3 acceleration{0.0, 0.0, 0.0};
    common::math::Vector3 angular_velocity{0.0, 0.0, 0.0};
    double servo_control_p_normalized = 0.0;
    double servo_control_y_normalized = 0.0;
    double outer_loop_y_rad_s = 0.0;
    double outer_loop_p_rad_s = 0.0;
    std::uint32_t imu_index = 0;
    /** @brief 每次触发加 1，65535 后回绕到 0；0 不代表复位。 */
    std::uint16_t last_trig_seq = 0;
    /** @brief 原始触发标志，仅记录，不参与同步。 */
    std::uint8_t trigger_flag = 0;
};

} // namespace mosas::runtime
#endif
