/**
 * @file    runtime_types.hpp
 * @brief   定义运行时共享的相机帧及状态类型。
 * @details 组合图像与帧时间信息，并复用领域层的状态快照和命令类型。
 */

#ifndef MOSAS_RUNTIME_TYPES_HPP
#define MOSAS_RUNTIME_TYPES_HPP

#include <mosas/domain/algorithm_results.hpp>
#include <mosas/domain/image_frame.hpp>
#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/runtime/frame_timing.hpp>

#include <cstdint>
#include <optional>

namespace mosas::runtime {

using TimestampNs = std::int64_t;

struct CameraFrame {
    std::uint64_t source_frame_id = 0;
    TimestampNs timestamp_ns = -1;
    TimestampNs received_timestamp_ns = -1;
    CameraTimestampSource timestamp_source = CameraTimestampSource::unknown;
    domain::ImageFrame image;
    // 可选元数据保留非主机时间来源，不改变硬件默认行为。
    std::optional<domain::SensorTime> sensor_time = std::nullopt;
    /** @brief 采集同步代际，防止处理重新同步前的排队帧。 */
    std::uint64_t acquisition_epoch = 0;
    std::uint64_t acquisition_sequence = 0;
    /** @brief 硬触发帧的原始 SDK 计数、位宽、曝光开始时间、固定曝光和接收时间；对齐前 timestamp_ns 无效。 */
    std::optional<hard_sync::CameraTriggerEvent> trigger_event = std::nullopt;
};

using ImuStateSnapshot = domain::FlightStateSnapshot;
using GuidanceCommand = domain::GuidanceCommand;

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_TYPES_HPP
