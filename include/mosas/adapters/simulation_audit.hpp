/**
 * @file    simulation_audit.hpp
 * @brief   声明仿真审计记录接口。
 * @details 定义审计选项、会话元数据和事件记录接口，并提供审计健康状态。
 */

#pragma once
#include <dart_sim_transport/protocol.hpp>
#include <mosas/domain/algorithm_results.hpp>
#include <mosas/guidance/png_calculation_trace.hpp>
#include <mosas/runtime/runtime_interfaces.hpp>
#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mosas::adapters {
/** @brief 仅通过命令行显式指定的审计输出位置和试验标识，不属于算法设置。 */
struct SimulationAuditOptions {std::filesystem::path directory;std::string trial_id;};
/** @brief 仅解析可选的仿真命令行参数，不扩展 AppConfig。
 * @param arguments 原始 simulation.conf 参数之后的选项。
 * @return 未提供选项时禁用；否则返回绝对目录及安全标识。
 * @throws std::invalid_argument 选项未知、重复或不完整时抛出。
 */
std::optional<SimulationAuditOptions> parse_simulation_audit_options(const std::vector<std::string>& arguments);
/** @brief 已解析并校验的值的副本，不构成独立配置源。 */
struct SimulationAuditMetadata {
    std::string source_config;
    std::uint32_t width=0,height=0;
    std::array<double,4> intrinsics{};
    double camera_hz=0,imu_hz=0,launch_speed_mps=0,cap_g=0;
    /** @brief 参数顺序：Ny, Nz, sigma_a, sigma_a_pitch, sigma_a_yaw, sigma_q, initial_covariance,
     * maximum_gap_seconds, camera_lever_arm_x, estimated_target_distance,
     * enable_filter (0/1), enable_lever_arm_compensation (0/1).
     */
    std::array<double,12> parameters{};
    double maximum_command_acceleration=100;
};
enum class AuditLifecycle {ready,fault,stopped};
enum class AuditRejection : std::uint32_t {wrong_generation=1,invalid_time=2};
struct SimulationAuditDiagnostics {
    bool healthy=false;
    std::uint64_t accepted=0,written=0,dropped=0,write_failures=0;
    std::string error;
};
/** @brief 会话专属的有界后台诊断输出端，不接收真值输入。
 * 每种生产者角色使用一个已有的 SPSC 环形队列；拒绝角色误用，避免队列存储发生竞争。
 * 回调仅复制固定大小的值，不执行文件 I/O。
 * 此端口无法确定原始 PNG 的代际，序列化时显式记为 null。
 */
class SimulationAudit {
public:
    /** @param options 显式启用的输出及试验标识。 @param session_id 实际 DSIM 会话。
     * @param metadata 已加载的原始 AppConfig 及握手信息副本。
     * @param capacity 各角色队列的固定容量，仅在初始化时分配。
     */
    SimulationAudit(const SimulationAuditOptions& options,std::uint64_t session_id,
                    const SimulationAuditMetadata& metadata,std::size_t capacity=2048);
    ~SimulationAudit();
    SimulationAudit(const SimulationAudit&)=delete;
    SimulationAudit& operator=(const SimulationAudit&)=delete;
    /** @brief 将主机侧生命周期观测加入队列。
     * @param state 就绪、故障或停止状态。 @param time_ns 实际仿真时间。
     * @return 无法保留诊断依据时返回 false；此处不执行磁盘 I/O。
     */
    bool record_lifecycle(AuditLifecycle state,std::int64_t time_ns)noexcept;
    /** @brief 观测未经改动的原始检测结果。
     * @param frame 实际图像序号。 @param time 原始采集时间。
     * @param generation 可选的已处理水位代际，不是追溯得到的帧真值。
     * @param found 原始有效标志。 @param reason 原始观测原因。
     * @return 是否保留了记录。
     */
    bool record_vision(std::uint64_t frame,const domain::SensorTime& time,
                       std::optional<std::uint64_t> generation,bool found,std::uint32_t reason)noexcept;
    /** @brief 复制已有 PNG 中间值，不重新计算制导。
     * @param input 原始来源标识及时间。 @param trace 原始计算快照。
     * @return 是否保留记录；原始端口没有代际，将其记为 null。
     */
    bool record_png(const domain::GuidanceInput& input,const guidance::PngCalculationTrace& trace)noexcept;
    /** @brief 记录实际被提交的弹道请求，不制造未检出帧的控制事件。
     * @param command 原始弹道请求及来源。 @return 事件进入有界审计队列时为 true。
     */
    bool record_request(const runtime::GuidanceCommand& command)noexcept;
    /** @brief 观测原始传输入队结果；此时尚未确定序号。
     * @param emission 本次真实输出映射与来源。 @param wire 实际提交的原始 DSIM 载荷。
     * @param accepted 入队返回值，不代表物理执行确认。
     * @return 是否保留记录；有效帧来源重复成功提交会导致审计失败。
     */
    bool record_submit(const domain::CommandEmissionSnapshot& emission,const dart_sim_transport::Overload& wire,bool accepted)noexcept;
    /** @brief 记录客户端拒绝的尝试，不代表已发送的线上消息。
     * @param command 尝试提交的源命令。 @param reason 客户端保护判定结果。
     * @return 是否保留记录；不得将其解释为物理执行确认。
     */
    bool record_rejection(const runtime::GuidanceCommand& command,AuditRejection reason)noexcept;
    /** @brief 无锁查询健康状态；返回 false 时必须停止被审计的运行时。 */
    bool healthy()const noexcept;
    /** @brief 阻止生产者继续提交，排空已接受记录，刷新输出并等待线程退出；可重复调用。 */
    void stop()noexcept;
    /** @return 写入计数及错误；仅健康状态不足以证明试验或记录有效。 */
    SimulationAuditDiagnostics diagnostics()const;
private:
    struct Impl;std::unique_ptr<Impl> impl_;
};
} // namespace mosas::adapters
