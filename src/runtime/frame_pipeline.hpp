/**
 * @file    frame_pipeline.hpp
 * @brief   声明运行时相机采集与处理线程流水线。
 * @details 管理相机资源、采集队列和工作线程，单帧处理交给 FrameProcessor。
 */

#ifndef MOSAS_RUNTIME_FRAME_PIPELINE_HPP
#define MOSAS_RUNTIME_FRAME_PIPELINE_HPP

#include "frame_processor.hpp"

#include <mosas/common/containers/queue.hpp>
#include <mosas/runtime/frame_rate_meter.hpp>
#include <mosas/runtime/runtime_interfaces.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>
#include <mosas/runtime/timing_distribution.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace mosas::runtime {

/**
 * @brief 管理相机生命周期、采集队列及采集和处理两个工作线程。
 * @note 采集线程写入有界队列，处理线程串行调用 FrameProcessor；
 *       算法、跨帧状态和指令策略由 FrameProcessor 独立持有。
 */
class FramePipeline final {
public:
    /**
     * @brief 创建相机帧采集与制导处理流水线。
     * @param camera_source 相机源；本对象接管其所有权。
     * @param vision_detector 单线程调用的视觉识别器。
     * @param los_estimator 视觉观测到镖体系视线估计器。
     * @param los_rate_filter 有状态视线速率滤波器。
     * @param guidance_law 制导律实现。
     * @param config 队列容量和相机内参/外参等运行配置。
     * @param imu_pipeline 提供硬同步引擎、最新飞行状态及 IMU 来源诊断。
     * @param command_sink 非阻塞控制命令端口。
     * @param generation_coordinator 协调命令与起飞状态代际。
     * @param output_dispatcher 接收处理后的不可变帧快照。
     * @param callbacks 运行停止、故障和日志回调。
     * @note 算法所有权及处理服务依赖在构造时交给 FrameProcessor。
     */
    FramePipeline(std::unique_ptr<CameraSource> camera_source,
                  std::unique_ptr<ports::IVisionDetector> vision_detector,
                  std::unique_ptr<ports::ILosEstimator> los_estimator,
                  std::unique_ptr<ports::ILosRateFilter> los_rate_filter,
                  std::unique_ptr<ports::IGuidanceLaw> guidance_law,
                  RuntimeSupervisorConfig config, ImuPipeline& imu_pipeline,
                  CommandSink& command_sink,
                  LaunchGenerationCoordinator& generation_coordinator,
                  OutputDispatcher& output_dispatcher,
                  FrameProcessingCallbacks callbacks);
    ~FramePipeline();

    FramePipeline(const FramePipeline&) = delete;
    FramePipeline& operator=(const FramePipeline&) = delete;

    /** @brief 检查相机源和处理器依赖。 @return 依赖完整时为 true。 */
    bool valid() const noexcept;

    /** @brief 配置底层相机源。 @return 配置结果及可选错误信息。 */
    SourceResult configure_source();

    /** @brief 清空采集队列并重置处理器算法，须在工作线程停止时调用。 */
    void reset() noexcept;

    /**
     * @brief 创建相机采集与帧处理工作线程。
     * @throws std::logic_error 任一工作线程仍可 join 时抛出。
     */
    void start_workers();

    /**
     * @brief 暂停并回收相机两个 worker，隔离上一轮帧；不停止 IMU 或输出 worker。
     * @note 仅由轮次维护线程调用，最终 stop() 必须先等待该线程退出。
     */
    void pause_for_rearm() noexcept;

    /**
     * @brief 在暂停状态下重新配置相机、清空旧帧并重置视觉与制导历史。
     * @return 新采集会话配置结果；成功后由 start_workers() 恢复。
     */
    SourceResult rearm_source();

    /** @brief 请求相机源取消并唤醒阻塞捕获。 */
    void cancel_source() noexcept;

    /** @brief 等待相机采集线程退出。 */
    void join_capture_worker() noexcept;

    /** @brief 在两个工作线程退出后释放底层相机源。 */
    void stop_source() noexcept;

    /** @brief 关闭帧队列，通知处理线程不再有新帧。 */
    void close_queue() noexcept;

    /** @brief 等待串行帧处理线程退出。 */
    void join_processing_worker() noexcept;

    /** @brief 获取本次运行成功捕获的有效帧数，供断流监测使用。
     * @return 与 SDK 曝光时间无关的累计进度；reset() 时清零。
     */
    std::uint64_t received_frame_count() const noexcept {
        return received_frame_count_.load(std::memory_order_acquire);
    }

    /** @brief 返回处理器统计的帧率。 @return 当前处理 FPS。 */
    double processing_fps() const;

    /**
     * @brief 获取本流水线采集和处理帧率。
     * @return 当前运行统计快照；输出 FPS 由 supervisor 汇总。
     */
    RuntimeStatistics statistics() const;

    /**
     * @brief 汇总采集和处理阶段的时序分布及采集队列丢帧数。
     * @return 各阶段分别采样的诊断快照，耗时单位为 ms。
     */
    RuntimeTiming timing() const;

private:
    struct QueuedCameraFrame {
        CameraFrame frame;
        std::chrono::steady_clock::time_point enqueued_at{};
    };

    enum class TimingStage { capture, capture_queue_wait, capture_queue_delay };

    /**
     * @brief 从相机获取帧、验证图像并送入有界采集队列。
     * @note 运行于采集线程；捕获故障通过 callbacks_ 上报。
     */
    void capture_worker() noexcept;

    /**
     * @brief 开始一轮处理，串行取帧交给处理器，并在线程边界上报异常。
     * @note 不在此维护算法和跨帧业务状态。
     */
    void processing_worker() noexcept;

    /**
     * @brief 在线程间互斥累积采集或排队阶段的耗时分布。
     * @param stage 采集或排队阶段。
     * @param duration 本次耗时；负值忽略。
     */
    void record_timing(TimingStage stage,
                       std::chrono::steady_clock::duration duration) noexcept;

    /** @brief 通过回调上报故障。 @param message 故障说明。 */
    void report_fault(std::string message) noexcept;

    std::unique_ptr<CameraSource> camera_source_;
    FrameProcessingCallbacks callbacks_;
    common::containers::Queue<QueuedCameraFrame> capture_queue_;
    FrameProcessor processor_;
    std::atomic<std::uint64_t> received_frame_count_{0};
    std::atomic<bool> paused_{false};
    std::uint64_t next_frame_id_ = 0;
    std::thread capture_thread_;
    std::thread processing_thread_;
    FrameRateMeter capture_fps_meter_;
    mutable std::mutex timing_mutex_;
    TimingDistribution capture_timing_;
    TimingDistribution capture_queue_wait_timing_;
    TimingDistribution capture_queue_delay_timing_;
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_FRAME_PIPELINE_HPP
