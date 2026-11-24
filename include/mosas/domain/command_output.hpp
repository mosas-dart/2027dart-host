/**
 * @file    command_output.hpp
 * @brief   定义命令映射与发送结果的数据类型。
 * @details 区分映射上下文、映射结果和最终发送状态快照。
 */

#ifndef MOSAS_DOMAIN_COMMAND_OUTPUT_HPP
#define MOSAS_DOMAIN_COMMAND_OUTPUT_HPP
#include <mosas/domain/contracts.hpp>
#include <optional>

namespace mosas::domain {
/** @brief 一次输出的请求来源和最新状态；首帧锚定前仅发射状态有效，不持有历史 body 控制量。 */
struct CommandOutputContext {
    std::uint64_t source_frame_id = 0, generation = 0, active_generation = 0;
    SensorTime source_time{};
    bool request_valid = false, launched = false, target_found = false;
    GuidanceInvalidReason invalid_reason = GuidanceInvalidReason::algorithm_rejected;
    std::int64_t emit_time_ns = -1, maximum_attitude_age_ns = 0;
    std::int64_t maximum_source_age_ns = 0; ///< 正常 PNG 的曝光到发送总年龄上限。
    double overload_step_g = 0.0; ///< 0 保留连续值，正有限值表示量化步长；串口为 0.01 g。
    ClockDomain clock_domain = ClockDomain::unknown;
    bool expired = false, output_enabled = false;
    std::optional<FlightStateSnapshot> latest_state;
};
/** @brief 已映射的镖体系执行命令；只有此类型允许进入设备编码器。 */
struct MappedGuidanceCommand {
    std::uint64_t source_frame_id = 0, generation = 0;
    SensorTime source_time{};
    bool valid = false, launched = false, target_found = false;
    GuidanceInvalidReason invalid_reason = GuidanceInvalidReason::algorithm_rejected;
    DartOverloadG overload_g{};
};
/** @brief 同一映射尝试各阶段的真实诊断；弹道量与 body 量不可混用。 */
struct CommandMappingTrace {
    bool valid = false, overload_limited = false, acceleration_limited = false;
    AttitudeState attitude{};
    std::int64_t emit_time_ns = -1;
    BallisticOverloadG raw_navigation_overload{}, after_overload_limit{};
    /** @brief 同次映射完成坐标转换和通道选择后、两级限幅及量化前的机体系过载；无有效映射时为空。 */
    std::optional<DartOverloadG> unlimited_body_overload;
    AccelerationBallisticMps2 ballistic_acceleration{};
    DartOverloadG body_overload{};
    AccelerationDartMps2 body_acceleration{};
    Quantity<GravityG> command_overload{};
    Quantity<Radian> command_phase{};
};
/** @brief 命令及其同一姿态、同一时刻的映射诊断。 */
struct CommandMappingResult {
    MappedGuidanceCommand command{};
    CommandMappingTrace trace{};
};
/**
 * @brief 本地输出处置，不代表下位机或仿真对端的物理执行确认。
 * @note 显式数值保留已写入遥测 CSV 的历史编码；数值 2 已停用。
 */
enum class CommandEmissionDisposition {
    not_attempted = 0,
    mapping_rejected = 1,
    serial_written = 3,
    transport_accepted = 4,
    io_rejected = 5,
};
/** @brief 带单次运行内递增编号的实际输出尝试快照。 */
struct CommandEmissionSnapshot {
    std::uint64_t attempt_id = 0;
    CommandMappingResult mapping{};
    CommandEmissionDisposition disposition = CommandEmissionDisposition::not_attempted;
};
}
#endif
