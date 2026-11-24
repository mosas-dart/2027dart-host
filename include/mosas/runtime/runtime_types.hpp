/**
 * @file runtime_types.hpp
 * @brief 定义原始相机事件及对齐后的唯一帧时间。
 */
#ifndef MOSAS_RUNTIME_TYPES_HPP
#define MOSAS_RUNTIME_TYPES_HPP

#include <mosas/domain/algorithm_results.hpp>
#include <mosas/domain/image_frame.hpp>
#include <mosas/hard_sync/hard_sync_interface.hpp>

namespace mosas::runtime {

using TimestampNs = std::int64_t;

/** @brief 采集时携带原始触发事件；time 仅由同步引擎对齐后填入。 */
struct CameraFrame {
    std::uint64_t source_frame_id = 0;
    domain::ImageFrame image;
    hard_sync::CameraTriggerEvent trigger_event{};
    domain::SensorTime time{};
};

using ImuStateSnapshot = domain::FlightStateSnapshot;
using GuidanceCommand = domain::GuidanceCommand;

} // namespace mosas::runtime
#endif
