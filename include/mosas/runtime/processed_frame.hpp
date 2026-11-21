/**
 * @file    processed_frame.hpp
 * @brief   定义处理完成后交付输出端的帧快照。
 * @details 将图像、处理结果及相关发送凭据放在同一份快照中。
 */

#ifndef MOSAS_RUNTIME_PROCESSED_FRAME_HPP
#define MOSAS_RUNTIME_PROCESSED_FRAME_HPP

#include <mosas/domain/algorithm_results.hpp>
#include <mosas/domain/command_output.hpp>
#include <mosas/runtime/runtime_types.hpp>

#include <memory>

namespace mosas::runtime {

class CommandEmissionReceipt;

// 每个输出端接收独立快照；图像存储保持共享且不可变。
struct ProcessedFrame {
    CameraFrame frame;
    domain::VisionDetection vision_detection{};
    domain::FlightStateSnapshot flight_state{};
    domain::GuidanceOutput guidance{};
    /** @brief 提交前登记的同帧首次输出凭据；仅观测 worker 有界等待，送入 sink 前清除。 */
    std::shared_ptr<CommandEmissionReceipt> pending_command_emission;
    /** @brief 只附带与当前来源帧、代际及时间匹配的首次真实输出；未发送或等待到期时为空。 */
    std::optional<domain::CommandEmissionSnapshot> command_emission;
    domain::GuidanceOverlay overlay{};
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_PROCESSED_FRAME_HPP
