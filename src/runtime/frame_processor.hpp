/**
 * @file    frame_processor.hpp
 * @brief   定义单线程相机帧处理器。
 * @details 拥有处理算法及跨帧状态，不管理相机资源、采集队列或工作线程。
 */

#ifndef MOSAS_RUNTIME_FRAME_PROCESSOR_HPP
#define MOSAS_RUNTIME_FRAME_PROCESSOR_HPP

#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/runtime/frame_rate_meter.hpp>
#include <mosas/runtime/processed_frame.hpp>
#include <mosas/runtime/runtime_interfaces.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>
#include <mosas/runtime/timing_distribution.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace mosas::runtime {

class ImuPipeline;
class LaunchGenerationCoordinator;
class OutputDispatcher;

/**
 * @brief 帧采集与处理共用的运行状态和通知回调。
 * @note 回调可能由采集线程或处理线程调用，所引用对象须覆盖工作线程生命周期。
 */
struct FrameProcessingCallbacks {
    std::function<bool()> stop_requested;
    std::function<bool()> faulted;
    std::function<void(std::string)> report_fault;
    std::function<void(const std::string&)> log;
};

/**
 * @brief 串行执行曝光对齐、视觉、LOS/滤波、制导与指令提交。
 * @note 处理入口及状态重置不可并发调用；统计查询可与处理并发。
 */
class FrameProcessor final {
public:
    /**
     * @brief 接管处理算法并绑定运行时服务，不获取相机资源或启动线程。
     * @param vision_detector 单线程调用的视觉检测器。
     * @param los_estimator 镖体系视线估计器。
     * @param los_rate_filter 有状态视线滤波器。
     * @param guidance_law 制导律。
     * @param config 时间限制和相机内外参配置。
     * @param imu_pipeline 提供硬同步引擎、最新飞行状态和来源诊断。
     * @param command_sink 非阻塞命令端口。
     * @param generation_coordinator 发射代次协调器。
     * @param output_dispatcher 处理快照输出端。
     * @param callbacks 时钟、状态和通知回调。
     */
    FrameProcessor(std::unique_ptr<ports::IVisionDetector> vision_detector,
                   std::unique_ptr<ports::ILosEstimator> los_estimator,
                   std::unique_ptr<ports::ILosRateFilter> los_rate_filter,
                   std::unique_ptr<ports::IGuidanceLaw> guidance_law,
                   RuntimeSupervisorConfig config, ImuPipeline& imu_pipeline,
                   CommandSink& command_sink,
                   LaunchGenerationCoordinator& generation_coordinator,
                   OutputDispatcher& output_dispatcher,
                   FrameProcessingCallbacks callbacks);

    FrameProcessor(const FrameProcessor&) = delete;
    FrameProcessor& operator=(const FrameProcessor&) = delete;

    /** @brief 检查算法与硬同步依赖。 @return 依赖完整时为 true。 */
    bool valid() const noexcept;

    /** @brief 新会话时重置视觉和 LOS 算法，须在工作线程停止时调用。 */
    void reset_algorithms() noexcept;

    /** @brief 每轮处理线程启动时清空跨帧状态，不重置算法或累计统计。 */
    void begin_run() noexcept;

    /**
     * @brief 处理独立单帧快照，按现有策略提交指令和输出。
     * @param frame 本次采集帧，接管其图像所有权。
     * @param camera_source 已配置的相机源，仅用于本帧 prepare，不转移所有权。
     * @return 可继续消费队列时为 true；停止、故障或输出拒绝时为 false。
     * @note 仅由处理线程串行调用，须先 begin_run()；异常交给工作线程上报。
     */
    bool process(CameraFrame frame, CameraSource& camera_source);

    /** @brief 获取线程安全的处理帧率快照。 @return 当前处理 FPS。 */
    double processing_fps() const;

    /** @brief 获取处理阶段统计。 @return 耗时单位为 ms，采集和输出字段留空。 */
    RuntimeTiming timing() const;

private:
    /// 每轮处理线程独享；begin_run() 清空日志限频及 LOS 连续段状态。
    struct ProcessingState {
        bool has_frame_timestamp = false;
        TimestampNs previous_frame_timestamp_ns = 0;
        std::optional<std::uint64_t> rate_generation;
        std::uint64_t imu_match_failure_count = 0;
        bool imu_match_failure_active = false;
        std::chrono::steady_clock::time_point next_imu_match_log{};
        std::uint64_t output_diagnostic_count = 0;
        std::chrono::steady_clock::time_point next_output_diagnostic_log{};
        std::optional<std::uint64_t> initialized_generation;
        std::chrono::steady_clock::time_point next_initialization_log{};
    };

    /// 中立指令提交成功后同样输出本帧。
    enum class FrameAction { proceed, discard, publish, publish_neutral };
    enum class TimingStage {
        prepare,
        vision,
        line_of_sight,
        guidance,
        command,
        processing_total,
    };

    /** @brief 检查时间连续性和对齐状态，更新跨帧诊断。
     * @param result 已初始化来源元数据的帧快照。
     * @param aligned 硬同步对齐结果。
     * @return 后续处理动作，不在此提交指令或输出。
     */
    FrameAction check_alignment(ProcessedFrame& result,
                                const hard_sync::SyncAlignedPose& aligned);

    /** @brief 写入曝光飞行状态和显示姿态；代次变化时中断 LOS 连续段。
     * @param result 本帧快照。
     * @param aligned 状态为 ok 的对齐结果。
     * @param generation 当前发射代次。
     */
    void update_flight_state(ProcessedFrame& result,
                             const hard_sync::SyncAlignedPose& aligned,
                             std::uint64_t generation);

    /** @brief 执行检测和视线估计，按观测质量及发射状态选择后续动作。
     * @param result 写入检测和视线显示结果。
     * @param line_of_sight 继续处理时写入有效镖体系视线。
     * @return 后续处理动作，不在此提交指令或输出。
     */
    FrameAction process_observation(ProcessedFrame& result,
                                    domain::DartLineOfSight& line_of_sight);

    /** @brief 推进 LOS 滤波，更新跨帧时间基准，首帧只建基准。
     * @param result 当前帧来源和曝光飞行状态，失败时写入无效原因。
     * @param line_of_sight 有效镖体系视线。
     * @return 可用于制导的滤波结果；建基准或失败时 valid=false。
     */
    domain::LosRateEstimate update_los_rate(
        ProcessedFrame& result, const domain::DartLineOfSight& line_of_sight);

    /** @brief 推进滤波并计算制导，补齐命令来源和无效原因，不发送命令。
     * @param result 已确认发射的本帧快照，写入制导和显示结果。
     * @param line_of_sight 有效镖体系视线。
     * @param aligned 本帧对齐结果，用于失败诊断。
     */
    void calculate_guidance(ProcessedFrame& result,
                            const domain::DartLineOfSight& line_of_sight,
                            const hard_sync::SyncAlignedPose& aligned);

    /** @brief 中断 LOS 角状态和时间基准，保留距离积分。 */
    void reset_rate_segment();

    /** @brief 累积并限频记录输出无效诊断。
     * @param reason 无效原因。 @param details 诊断详情。
     */
    void log_output_diagnostic(const std::string& reason,
                               const std::string& details);

    /** @brief 累积并限频记录硬同步/姿态匹配失败诊断。
     * @param aligned 硬同步对齐结果。
     * @param camera_timestamp_ns 对齐失败时的相机时间戳（未知时为 -1）。
     * @param frame_discarded 本帧是否未建立时间基准而被直接丢弃。
     */
    void log_imu_match_failure(const hard_sync::SyncAlignedPose& aligned,
                               TimestampNs camera_timestamp_ns,
                               bool frame_discarded);

    /** @brief 按发射代次提交中立指令，保留目标状态和无效原因。
     * @param result 登记本帧发送凭据。
     * @param generation 已对齐代次；未知时仅在曝光不早于最新发射时刻时提交。
     * @return 提交失败时上报故障并返回 false；跳过提交也返回 true。
     */
    bool submit_neutral_command(
        ProcessedFrame& result,
        std::optional<std::uint64_t> generation = std::nullopt);

    /** @brief 按当前代次提交有效制导命令并登记凭据。
     * @param result 具有有效制导结果的帧快照。
     * @return 提交失败时上报故障并返回 false；停止或代次过期时跳过并返回 true。
     */
    bool submit_guidance_command(ProcessedFrame& result);

    /** @brief 补齐距离显示及处理统计，并移动快照到输出调度器。
     * @param result 待输出快照；调用后不再使用。
     * @param processing_started 本帧预处理开始时刻。
     * @return 输出队列是否接受本帧。
     */
    bool enqueue_processed_frame(
        ProcessedFrame& result,
        std::chrono::steady_clock::time_point processing_started);

    /** @brief 互斥累积处理耗时。 @param stage 处理阶段。 @param duration 本次耗时；负值忽略。 */
    void record_timing(TimingStage stage,
                       std::chrono::steady_clock::duration duration) noexcept;
    /** @brief 通过回调上报故障。 @param message 故障说明。 */
    void report_fault(std::string message) noexcept;
    /** @brief 通过回调提交日志。 @param message 日志文本。 */
    void log(const std::string& message) const;

    std::unique_ptr<ports::IVisionDetector> vision_detector_;
    std::unique_ptr<ports::ILosEstimator> los_estimator_;
    std::unique_ptr<ports::ILosRateFilter> los_rate_filter_;
    std::unique_ptr<ports::IGuidanceLaw> guidance_law_;
    RuntimeSupervisorConfig config_;
    ImuPipeline& imu_pipeline_;
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine_;
    CommandSink& command_sink_;
    LaunchGenerationCoordinator& generation_coordinator_;
    OutputDispatcher& output_dispatcher_;
    FrameProcessingCallbacks callbacks_;
    ProcessingState state_;
    FrameRateMeter processing_fps_meter_;
    mutable std::mutex timing_mutex_;
    TimingDistribution prepare_timing_;
    TimingDistribution vision_timing_;
    TimingDistribution line_of_sight_timing_;
    TimingDistribution guidance_timing_;
    TimingDistribution command_timing_;
    TimingDistribution processing_total_timing_;
};

}  // namespace mosas::runtime

#endif  // MOSAS_RUNTIME_FRAME_PROCESSOR_HPP
