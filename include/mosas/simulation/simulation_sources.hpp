/**
 * @file    simulation_sources.hpp
 * @brief   声明仿真时钟和传感器数据源。
 * @details 将仿真会话暴露为运行时可注入的时钟、IMU 和相机接口。
 */

#pragma once
#include <mosas/simulation/simulation_session.hpp>
#include <mosas/ports/clock.hpp>
#include <atomic>

namespace mosas::adapters {
/** @brief 会话仿真时间，不使用主机接收时钟。 */
class SimulationClock final:public ports::IMonotonicClock {
public:
    explicit SimulationClock(std::shared_ptr<SimulationSession> session):session_(std::move(session)){}
    std::int64_t now_ns()const noexcept override{return session_->now_ns();}
    domain::ClockDomain clock_domain() const noexcept override { return domain::ClockDomain::simulation; }
private:std::shared_ptr<SimulationSession> session_;
};
/** @brief 支持取消的先进先出队列，保存完成坐标转换并配对的 IMU 样本。 */
class SimulationImuSource final:public runtime::ImuSource {
public:
    explicit SimulationImuSource(std::shared_ptr<SimulationSession> session):session_(std::move(session)){}
    runtime::SourceResult start()override;
    bool try_pop(runtime::ImuAngularVelocitySample* sample)noexcept override;
    bool wait_for_data()noexcept override;
    void stop()noexcept override;
    void cancel()noexcept override;
    runtime::ImuSourceDiagnostics diagnostics()const noexcept override;
private:std::shared_ptr<SimulationSession> session_;
};
/** @brief 采集持有像素所有权的最新 RGB 图像；预处理仅转换为 BGR，不改变几何关系。
 * 采集等待有效的已处理 IMU 水位，而非到达或出队计数。主机等待超时会保留待处理帧；
 * 仅仿真时间推进才消耗同步预算。
 * 沿用 CameraSource 的中性 capture_fps()：运行时测量主机接受帧的实际吞吐率，
 * 不将握手中的标称频率当作观测值。
 */
class SimulationCameraSource final:public runtime::CameraSource {
public:
    explicit SimulationCameraSource(std::shared_ptr<SimulationSession> session,std::int64_t sync_budget_ns=10'000'000);
    runtime::SourceResult configure()override;
    runtime::SourceResult capture(runtime::CameraFrame* frame)override;
    runtime::SourceResult prepare(runtime::CameraFrame* frame)override;
    void cancel()noexcept override;
    void stop()noexcept override;
    std::uint64_t sync_timeouts()const noexcept{return sync_timeouts_.load();}
private:
    std::shared_ptr<SimulationSession> session_;
    const std::int64_t budget_;
    std::optional<dart_sim_transport::Message> pending_;
    std::atomic<std::uint64_t> sync_timeouts_{0};
    std::atomic<bool> capture_cancelled_{false};
    bool configured_ = false;
};
} // namespace mosas::adapters
