/**
 * @file    serial_protocol.hpp
 * @brief   声明串口 IMU 帧和控制帧的协议接口。
 * @details 定义帧值类型及编解码、校验所需的接口。
 */

#ifndef SERIAL_PACKAGE_SERIAL_PROTOCOL_HPP
#define SERIAL_PACKAGE_SERIAL_PROTOCOL_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace serial_package {

/** @brief 下行过载编码倍率，100 LSB/g；输出映射和编码共用此精度。 */
constexpr double kControlOverloadScale = 100.0;
constexpr std::size_t kControlFrameSize = 14;
constexpr std::size_t kImuFrameSize = 31;

struct ControlFrameValues {
    bool launched = false;
    bool target_found = false;
    double yaw_overload_g = 0.0;
    double pitch_overload_g = 0.0;
};

/** @brief 31 字节 IMU 上行帧的物理量及设备元数据；多字节整数均为小端。 */
struct ImuFrameValues {
    double acceleration_x_mps2 = 0.0;
    double acceleration_y_mps2 = 0.0;
    double acceleration_z_mps2 = 0.0;
    double angular_velocity_x_rad_s = 0.0;
    double angular_velocity_y_rad_s = 0.0;
    double angular_velocity_z_rad_s = 0.0;
    // 舵机 P/Y 控制参数，已从单字节 [0, 255] 归一化到 [-1, 1]。
    double servo_control_p_normalized = 0.0;
    double servo_control_y_normalized = 0.0;
    double outer_loop_y_rad_s = 0.0;  ///< 字节 16..17，int16 × 0.001 rad/s。
    double outer_loop_p_rad_s = 0.0;  ///< 字节 18..19，int16 × 0.001 rad/s。
    std::uint32_t imu_index = 0;       ///< 字节 20..23，每个 IMU 上行帧递增，允许回绕。
    std::uint16_t last_trig_seq = 0;    ///< 字节 25..26，每次触发加 1，65535 后回绕到 0；0 不代表复位。
    std::uint8_t trigger_flag = 0;      ///< 字节 24，原始触发标志，仅记录，不参与同步。
    std::uint16_t crc = 0;
};

/**
 * @brief 将发射状态、识别结果和过载值编码为固定 14 字节的下行控制帧。
 * @param values 发射标志、目标识别位及 yaw/pitch 过载值（单位 g）。
 * @param frame 非空输出数组；成功时写入协议帧。
 * @param error 可选错误输出；失败时写入原因，成功时清空。
 * @return 输入可编码且输出指针有效时为 true。
 * @note 帧头为 AA 55；字节 2 为发射标志，字节 3 为识别位，均独立编码为 0/1。
 *       yaw/pitch 位于字节 4/6，编码为乘以 100 的有符号 16 位小端整数。
 *       字节 8..9 保留为零，字节 10..11 为小端 CRC-16/CCITT-FALSE，
 *       覆盖字节 2..9（含两个标志）；帧尾为 0D 0A。
 */
bool encode_control_frame(
    const ControlFrameValues& values,
    std::array<std::uint8_t, kControlFrameSize>* frame,
    std::string* error = nullptr);

/**
 * @brief 计算 IMU 上行帧数据区的 CRC-16/CCITT-FALSE。
 * @param frame 完整 31 字节 IMU 上行帧。
 * @return 覆盖字节 2 至 26 的 CRC 值。
 */
std::uint16_t calculate_imu_frame_crc(
    const std::array<std::uint8_t, kImuFrameSize>& frame) noexcept;

/**
 * @brief 校验并解码一帧固定格式 IMU 上行数据。
 * @param data 输入缓冲区，至少须指向 size 个可读字节。
 * @param size 输入长度；必须恰为 kImuFrameSize。
 * @param values 非空输出指针；仅在帧头、帧尾和 CRC 全部有效时写入。
 * @param error 可选错误输出；失败时写入原因，成功时清空。
 * @return 帧结构和 CRC 均有效时为 true。
 * @note 加速度输出 m/s^2，角速度和外环 Y/P 输出 rad/s；舵机 P/Y 字节归一化到 [-1, 1]。
 *       字节 27..28 为小端 CRC，字节 29..30 为帧尾 0D 0A；不兼容旧帧。
 */
bool decode_imu_frame(const std::uint8_t* data, std::size_t size,
                      ImuFrameValues* values,
                      std::string* error = nullptr);

}  // namespace serial_package

#endif  // SERIAL_PACKAGE_SERIAL_PROTOCOL_HPP
