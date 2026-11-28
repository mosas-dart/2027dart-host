/**
 * @file    imu_frame_fixture.hpp
 * @brief   提供串口 IMU 测试帧构造工具。
 * @details 生成带指定序号和校验值的测试帧，供协议及时间相关测试复用。
 */

#ifndef MOSAS_TEST_IMU_FRAME_FIXTURE_HPP
#define MOSAS_TEST_IMU_FRAME_FIXTURE_HPP

#include <serial_package/serial_protocol.hpp>

#include <array>
#include <cstdint>

namespace mosas::test {

inline constexpr std::array<std::uint8_t, serial_package::kImuFrameSize> kValidImuFrame{
    0x55, 0xAA, 0xE8, 0x03, 0x38, 0xFF, 0x32, 0x00, 0x0A, 0x00,
    0xEC, 0xFF, 0x1E, 0x00, 0x80, 0x40, 0x2E, 0xFB, 0x29, 0x09,
    0x78, 0x56, 0x34, 0x12, 0x01, 0xEF, 0xCD, 0x5F, 0x73, 0x0D, 0x0A};

/**
 * @brief 为连续采集测试生成指定设备序号的有效上行帧。
 * @param imu_index 每帧递增的原始 uint32 设备计数器。
 * @param last_trig_seq 独立 uint16 触发计数，65535 后回绕到 0。
 * @param trigger_flag 独立原始触发标志，不影响计数。
 * @return 更新两个序号、触发标志和 CRC 后的 31 字节参考帧。
 */
inline auto make_imu_frame(std::uint32_t imu_index, std::uint16_t last_trig_seq = 1,
                           std::uint8_t trigger_flag = 1) {
    auto frame = kValidImuFrame;
    for (unsigned byte = 0; byte < 4; ++byte) {
        frame[20 + byte] = static_cast<std::uint8_t>(imu_index >> (byte * 8));
    }
    frame[24] = trigger_flag;
    frame[25] = static_cast<std::uint8_t>(last_trig_seq);
    frame[26] = static_cast<std::uint8_t>(last_trig_seq >> 8);
    const auto crc = serial_package::calculate_imu_frame_crc(frame);
    frame[27] = static_cast<std::uint8_t>(crc);
    frame[28] = static_cast<std::uint8_t>(crc >> 8);
    return frame;
}

}  // namespace mosas::test

#endif  // MOSAS_TEST_IMU_FRAME_FIXTURE_HPP
