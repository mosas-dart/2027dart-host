/**
 * @file    simulation_command_sink.hpp
 * @brief   声明仿真命令输出适配器。
 * @details 实现运行时命令输出接口，将命令提交给仿真会话并报告提交诊断。
 */

#pragma once
#include <mosas/simulation/simulation_session.hpp>

namespace mosas::adapters {
class SimulationAudit;
/** @brief 非阻塞的双轴套接字输出，仅保留最新命令，独立于串口编码。 */
class SimulationCommandSink final:public runtime::CommandSink {
public:
    /** @param session 原始传输会话。 @param audit 可选的仿真专用诊断。 */
    explicit SimulationCommandSink(std::shared_ptr<SimulationSession> session,
        std::shared_ptr<SimulationAudit> audit={}):session_(std::move(session)),audit_(std::move(audit)){}
    bool start()override;
    /** @brief 校验弹道请求代际/来源，使用最新姿态映射后排队；不代表物理执行确认。 */
    bool try_submit(const runtime::GuidanceCommand& command)noexcept override;
    /** @brief 丢弃尚未发送的旧代际命令；套接字会话标识与代际无关。 */
    void set_active_generation(std::uint64_t generation)noexcept override;
    void cancel()noexcept override;
    void stop()noexcept override;
    Diagnostics diagnostics()const noexcept override;
private:
    std::shared_ptr<SimulationSession> session_;
    std::shared_ptr<SimulationAudit> audit_;
    mutable std::mutex mutex_;
    std::uint64_t generation_=0,submitted_=0,dropped_=0,failed_=0;
};
} // namespace mosas::adapters
