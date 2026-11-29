/**
 * @file    command_output_mapper.hpp
 * @brief   声明命令输出映射器及其配置。
 * @details 实现运行时命令映射端口，包含映射和调试选项。
 */

#ifndef MOSAS_GUIDANCE_COMMAND_OUTPUT_MAPPER_HPP
#define MOSAS_GUIDANCE_COMMAND_OUTPUT_MAPPER_HPP

#include <mosas/guidance/control_channel.hpp>
#include <mosas/ports/command_output_mapper.hpp>

#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>

namespace mosas::guidance {

/** @brief 调试模式触发类型。 */
enum class GuidanceDebugMode {
    disabled,         ///< 禁用调试模式（正常闭环制导）
    launch_delay,     ///< 发射确认后延迟固定时间触发
    target_detected,  ///< 首次识别到目标后触发
};

/** @brief 调试模式运行参数。 */
struct GuidanceDebugConfig {
    GuidanceDebugMode mode = GuidanceDebugMode::disabled;
    int trigger_delay_ms = 0;      ///< launch_delay 触发延迟时间，单位 ms
    double yaw_overload_g = 0.0;   ///< 镖体系 yaw 轴固定过载，单位 g
    double pitch_overload_g = 0.0; ///< 镖体系 pitch 轴固定过载，单位 g
    int duration_ms = 0;           ///< 指令持续时间，单位 ms（0 表示持续至结束）
};

/**
 * @brief 校验调试模式配置是否合法。
 * @param config 调试模式配置。
 * @return 模式合法、延迟与持续时间非负、过载值为有限数值时返回 true。
 */
inline bool valid_debug_config(const GuidanceDebugConfig& config) noexcept {
    return (config.mode == GuidanceDebugMode::disabled ||
            config.mode == GuidanceDebugMode::launch_delay ||
            config.mode == GuidanceDebugMode::target_detected) &&
           config.trigger_delay_ms >= 0 && config.duration_ms >= 0 &&
           std::isfinite(config.yaw_overload_g) &&
           std::isfinite(config.pitch_overload_g);
}

/** @brief 最终输出的通道和物理限制；重力由装配层统一注入。 */
struct CommandMappingConfig {
    double gravity = 9.80665;
    double maximum_command_overload = 10;
    double maximum_command_acceleration = 100;
    ControlChannel control_channel = ControlChannel::both;
    GuidanceDebugConfig debug{};
};

/** @brief 唯一的输出安全检查、Roll 映射、body 选轴、双阶段限幅及调试指令输出实现。 */
class CommandOutputMapper final : public ports::ICommandOutputMapper {
public:
    /** @param config 输出配置；非法值保留为不可用状态，不静默回退默认值。 */
    explicit CommandOutputMapper(const CommandMappingConfig& config = {}) : config_(config) {}

    /** @return 上限非负、重力正且有限、通道合法且调试配置有效时为 true；仅加速度上限允许 +inf。 */
    static bool valid_config(const CommandMappingConfig& config) noexcept;

    bool valid() const noexcept override { return valid_config(config_); }
    /** @brief 清除目标触发计时及缓存代际，保留全部配置限制。 */
    void reset() noexcept override;

    /**
     * @brief 映射正常制导请求，或在固定模式触发后生成镖体系调试指令。
     * @param request 弹道系 Y/Z 请求；固定模式不使用其过载值。
     * @param context 本次发送状态；所有模式的发射位均使用当前代际最新 IMU 状态，不依赖视觉请求。
     *        所有模式原样保留来源帧及完整来源时间，最新姿态和映射时间仅写入 trace；
     *        正常模式使用有效的发射后视觉请求，不以主机时间校验输入年龄；
     *        launch_delay 按最新 IMU 时间减发射确认时间计时，主机发送时钟不参与；
     *        target_detected 由发射后识别触发，计时起点和持续时间均按最新 IMU 时间计时，不按主机时间校验输入年龄。
     *        overload_step_g 为正时，在两级限幅后量化并向内修正，最终诊断与命令共用同一值。
     * @return 满足物理上限及输出精度的 body 命令；正常模式无有效视觉请求或固定模式未触发时，
     *         发送零过载和零识别位，发射位跟随 IMU。
     */
    domain::CommandMappingResult map(const domain::BallisticOverloadG& request,
        const domain::CommandOutputContext& context) const noexcept override;

private:
    /** @brief 清除共享的会话及代际状态；调用前必须持有 debug_mutex_。 */
    void reset_debug_state_locked() const noexcept;
    CommandMappingConfig config_;
    mutable std::mutex debug_mutex_;
    mutable std::optional<std::uint64_t> last_generation_;
    mutable std::optional<std::int64_t> first_target_detected_time_ns_;
};

}  // namespace mosas::guidance

#endif  // MOSAS_GUIDANCE_COMMAND_OUTPUT_MAPPER_HPP
