/**
 * @file    imu_pipeline.hpp
 * @brief   声明运行时 IMU 处理流水线。
 * @details 管理 IMU 采集线程，并提供最新状态、历史查询及诊断。
 */

#ifndef MOSAS_RUNTIME_IMU_PIPELINE_HPP
#define MOSAS_RUNTIME_IMU_PIPELINE_HPP

#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/runtime/runtime_interfaces.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace mosas::runtime {

class LaunchGenerationCoordinator;

struct ImuPipelineCallbacks {
    std::function<bool()> stop_requested;
    std::function<bool(const domain::ImuKinematicSample&)> try_record_sample;
    std::function<void(std::string)> report_fault;
    /** @brief 提交非阻塞状态日志，不依赖相机或视觉命令。 */
    std::function<void(const std::string&)> log;
};

/// IMU 数据流水线：独占样本消费与飞行状态发布；历史匹配由同步引擎负责。
class ImuPipeline final {
public:
    /**
     * @brief 创建 IMU 接收、硬同步与位姿积分流水线。
     * @param source IMU 数据源；本对象接管其所有权。
     * @param hard_sync_engine 硬件触发与位姿/速度积分引擎。
     * @param generation_coordinator 运行代际协调器；切代时触发引擎 reset。
     * @param callbacks 停止检测、IMU 记录提交、状态日志及故障报告回调。
     */
    ImuPipeline(std::unique_ptr<ImuSource> source,
                std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine,
                LaunchGenerationCoordinator& generation_coordinator,
                ImuPipelineCallbacks callbacks);
    ~ImuPipeline();

    ImuPipeline(const ImuPipeline&) = delete;
    ImuPipeline& operator=(const ImuPipeline&) = delete;

    /** @brief 检查数据源和硬同步引擎是否可用。 @return 可运行时为 true。 */
    bool valid() const noexcept;
    /** @brief 启动底层 IMU 数据源。 @return 数据源启动状态。 */
    SourceResult start_source();
    /** @brief 清空状态并重置硬同步引擎，为新的运行代际作准备。 */
    void reset() noexcept;
    /** @brief 启动唯一的 IMU 样本消费/状态估计线程。 */
    void start_worker();
    /** @brief 请求停止 IMU 接收并唤醒样本等待。 */
    void cancel_source() noexcept;
    /** @brief 等待 IMU 状态估计线程退出。 */
    void join_worker() noexcept;
    /** @brief 在线程退出后停止并释放底层 IMU 源。 */
    void stop_source() noexcept;

    /**
     * @brief 获取最近一次 IMU 更新形成的完整飞行状态。
     * @return 收到首个有效样本后即返回快照；时间始终有效，姿态有效性须单独检查。
     */
    std::optional<ImuStateSnapshot> latest_state() const;

    /** @brief 判断同步引擎是否已切入当前代际，阻止新轮帧读取尚未复位的旧姿态。
     * @return 当前引擎代际与运行代际一致时为 true；首次启动无需等待姿态有效。
     */
    bool synchronized_generation() const noexcept;

    /** @brief 获取本次运行被同步引擎接受的样本数，供断流监测使用。
     * @return 不依赖设备时间戳的累计进度；reset() 时清零。
     */
    std::uint64_t received_sample_count() const noexcept {
        return received_sample_count_.load(std::memory_order_acquire);
    }

    /** @brief 返回底层 IMU 源的诊断快照。 @return 接收和解码诊断。 */
    ImuSourceDiagnostics diagnostics() const noexcept;
    /** @return 关联的硬件触发与同步引擎。 */
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine() const noexcept {
        return hard_sync_engine_;
    }

private:
    /**
     * @brief 消费样本推进同步引擎，使用引擎返回的统一采样时间发布和记录状态。
     * @note 仅运行在 IMU worker；无效样本和 IMU 记录失败会触发运行时故障。
     */
    void worker_loop() noexcept;
    bool stop_requested() const noexcept;
    bool try_acquire_sample(ImuAngularVelocitySample& sample) noexcept;
    bool process_sample(const ImuAngularVelocitySample& sample,
                        std::uint64_t& estimator_generation);
    /** @brief 新运行或切代时重置日志去重并报告初始化等待。
     * @param generation 当前运行代际；仅由 IMU worker 调用，不改变控制状态。
     */
    void begin_state_reporting(std::uint64_t generation);
    /** @brief 报告本代际首次姿态有效及首次发射确认，不等待相机帧。
     * @param snapshot 当前接受样本的飞行状态；初始化和发射日志各至多一条。
     */
    void report_state(const domain::FlightStateSnapshot& snapshot);
    void report_fault(std::string message) noexcept;

    // 仅由 IMU worker 访问，每轮运行及切代重置，不参与控制判定。
    bool initialization_reported_ = false;
    bool launch_reported_ = false;
    std::unique_ptr<ImuSource> source_;
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine_;
    LaunchGenerationCoordinator& generation_coordinator_;
    ImuPipelineCallbacks callbacks_;
    mutable std::mutex state_mutex_;
    std::optional<ImuStateSnapshot> latest_state_;
    std::atomic<std::uint64_t> received_sample_count_{0};
    std::atomic<std::uint64_t> synchronized_generation_{0};
    std::thread worker_;
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_IMU_PIPELINE_HPP
