#include <mosas/hard_sync/hard_sync_math.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>

#include <mosas/runtime/clock.hpp>
#include <mosas/runtime/frame_rate_meter.hpp>
#include <mosas/runtime/log_event.hpp>
#include <mosas/runtime/timing_distribution.hpp>

#include "frame_pipeline.hpp"
#include "imu_pipeline.hpp"
#include "launch_generation_coordinator.hpp"
#include "output_dispatcher.hpp"
#include "runtime_value_helpers.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>

namespace mosas::runtime {
namespace {

class FlightStateEstimatorHardSyncAdapter final : public hard_sync::IHardSyncEngine {
public:
    explicit FlightStateEstimatorHardSyncAdapter(
        std::unique_ptr<ports::IFlightStateEstimator> estimator,
        const hard_sync::HardSyncConfig& config)
        : estimator_(std::move(estimator)), config_(config) {
        r_body_from_cam_ = hard_sync::math::to_matrix(
            hard_sync::math::from_euler(config_.cam_to_body_roll_rad,
                                        config_.cam_to_body_pitch_rad,
                                        config_.cam_to_body_yaw_rad));
    }

    void on_imu_packet(const hard_sync::ImuSyncPacket& packet) noexcept override {
        if (!estimator_) return;
        std::lock_guard<std::mutex> lock(mutex_);
        if (packet.raw_sample != nullptr) {
            last_snapshot_ = estimator_->update(*packet.raw_sample);
            if (last_snapshot_.has_value()) {
                last_snapshot_->time = packet.raw_sample->time;
                last_snapshot_->imu_sample = *packet.raw_sample;
            }
        } else {
            domain::ImuKinematicSample sample{};
            sample.time.monotonic_ns = static_cast<TimestampNs>(std::llround(packet.host_rx_ms * 1e6));
            sample.acceleration = {packet.acc_mps2[0], packet.acc_mps2[1], packet.acc_mps2[2]};
            sample.angular_velocity = {packet.gyro_rad_s[0], packet.gyro_rad_s[1], packet.gyro_rad_s[2]};
            sample.imu_index = packet.imu_seq;
            sample.trigger_flag = packet.last_trig_seq;
            last_snapshot_ = estimator_->update(sample);
            if (last_snapshot_.has_value()) {
                last_snapshot_->time = sample.time;
                last_snapshot_->imu_sample = sample;
            }
        }
        if (last_snapshot_.has_value()) {
            history_.push_back(*last_snapshot_);
            if (history_.size() > 512) {
                history_.erase(history_.begin(), history_.begin() + 128);
            }
        }
    }

    hard_sync::SyncAlignedPose align_camera_frame(
        const hard_sync::CameraTriggerEvent& event) noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (history_.empty()) {
            hard_sync::SyncAlignedPose pose{};
            if (last_snapshot_.has_value() && last_snapshot_->attitude.valid) {
                pose = snapshot_to_pose(*last_snapshot_);
            } else {
                pose.status = hard_sync::AlignStatus::attitude_not_initialized;
            }
            return pose;
        }
        if (!last_snapshot_.has_value() || !last_snapshot_->attitude.valid) {
            hard_sync::SyncAlignedPose pose = snapshot_to_pose(history_.back());
            pose.status = hard_sync::AlignStatus::attitude_not_initialized;
            return pose;
        }
        const auto target_ns = static_cast<TimestampNs>(std::llround(event.host_rx_ms * 1e6));
        if (target_ns < history_.front().time.monotonic_ns ||
            target_ns > history_.back().time.monotonic_ns) {
            hard_sync::SyncAlignedPose pose{};
            pose.status = hard_sync::AlignStatus::imu_ring_out_of_range_or_timeout;
            return pose;
        }
        auto it = std::lower_bound(
            history_.begin(), history_.end(), target_ns,
            [](const auto& s, TimestampNs t) { return s.time.monotonic_ns < t; });
        if (it->time.monotonic_ns == target_ns) {
            auto pose = snapshot_to_pose(*it);
            if (!it->attitude.valid) {
                pose.status = hard_sync::AlignStatus::attitude_not_initialized;
            }
            const bool is_launched =
                (it->launch.phase == domain::LaunchPhase::launched) &&
                (it->launch.transition_time.monotonic_ns >= 0) &&
                (target_ns >= it->launch.transition_time.monotonic_ns);
            pose.mode = is_launched ? hard_sync::AttitudeMode::dynamic_integration
                                    : hard_sync::AttitudeMode::static_calib;
            return pose;
        }
        const auto& prev = *(it - 1);
        const auto& curr = *it;
        if (!prev.attitude.valid || !curr.attitude.valid ||
            prev.launch.phase != curr.launch.phase) {
            hard_sync::SyncAlignedPose pose = snapshot_to_pose(curr);
            pose.status = hard_sync::AlignStatus::attitude_not_initialized;
            return pose;
        }
        const double dt = static_cast<double>(curr.time.monotonic_ns - prev.time.monotonic_ns);
        const double alpha = dt > 0.0 ? std::clamp(static_cast<double>(target_ns - prev.time.monotonic_ns) / dt, 0.0, 1.0) : 0.0;
        auto pose = snapshot_to_pose(curr);
        const bool is_launched =
            (curr.launch.phase == domain::LaunchPhase::launched) &&
            (curr.launch.transition_time.monotonic_ns >= 0) &&
            (target_ns >= curr.launch.transition_time.monotonic_ns);
        pose.mode = is_launched ? hard_sync::AttitudeMode::dynamic_integration
                                : hard_sync::AttitudeMode::static_calib;
        pose.speed_mps = prev.speed_mps.value + alpha * (curr.speed_mps.value - prev.speed_mps.value);
        pose.gyro_unbiased_rad_s = {
            prev.attitude.corrected_angular_velocity.x + alpha * (curr.attitude.corrected_angular_velocity.x - prev.attitude.corrected_angular_velocity.x),
            prev.attitude.corrected_angular_velocity.y + alpha * (curr.attitude.corrected_angular_velocity.y - prev.attitude.corrected_angular_velocity.y),
            prev.attitude.corrected_angular_velocity.z + alpha * (curr.attitude.corrected_angular_velocity.z - prev.attitude.corrected_angular_velocity.z)};
        if (alpha < 0.5) {
            pose.r_w_from_b = prev.attitude.navigation_from_dart.matrix();
        }
        return pose;
    }

    void reset_to_static_calib() noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (estimator_) {
            estimator_->reset();
        }
        last_snapshot_.reset();
        history_.clear();
    }

    std::optional<hard_sync::SyncAlignedPose> latest_imu_pose() const noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!last_snapshot_) {
            return std::nullopt;
        }
        return snapshot_to_pose(*last_snapshot_);
    }

    hard_sync::Mat3d r_body_from_cam() const noexcept override {
        return r_body_from_cam_;
    }

    hard_sync::HardSyncDiagnostics diagnostics() const noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        hard_sync::HardSyncDiagnostics diag;
        diag.attitude_initialized = last_snapshot_ && last_snapshot_->attitude.valid;
        diag.mode = (last_snapshot_ && last_snapshot_->launch.phase == domain::LaunchPhase::launched)
                        ? hard_sync::AttitudeMode::dynamic_integration
                        : hard_sync::AttitudeMode::static_calib;
        return diag;
    }

private:
    static hard_sync::SyncAlignedPose snapshot_to_pose(const domain::FlightStateSnapshot& snapshot) noexcept {
        hard_sync::SyncAlignedPose pose;
        pose.r_w_from_b = snapshot.attitude.navigation_from_dart.matrix();
        pose.gyro_unbiased_rad_s = {
            snapshot.attitude.corrected_angular_velocity.x,
            snapshot.attitude.corrected_angular_velocity.y,
            snapshot.attitude.corrected_angular_velocity.z};
        pose.speed_mps = snapshot.speed_mps.value;
        pose.mode = (snapshot.launch.phase == domain::LaunchPhase::launched)
                        ? hard_sync::AttitudeMode::dynamic_integration
                        : hard_sync::AttitudeMode::static_calib;
        pose.launch_transition_time_ns =
            snapshot.launch.transition_time.monotonic_ns;
        pose.status = snapshot.attitude.valid
                          ? hard_sync::AlignStatus::ok
                          : hard_sync::AlignStatus::attitude_not_initialized;
        pose.target_imu_seq_ms =
            static_cast<double>(snapshot.time.monotonic_ns) / 1e6;
        return pose;
    }

    std::unique_ptr<ports::IFlightStateEstimator> estimator_;
    hard_sync::HardSyncConfig config_;
    hard_sync::Mat3d r_body_from_cam_{};
    mutable std::mutex mutex_;
    std::optional<domain::FlightStateSnapshot> last_snapshot_;
    std::vector<domain::FlightStateSnapshot> history_;
};

}  // namespace

struct RuntimeSupervisor::Impl {
    enum class LifecycleState {
        idle,
        starting,
        start_cancelled,
        running,
        stopping,
        stopped,
    };

    Impl(std::unique_ptr<ImuSource> imu_source,
         std::unique_ptr<CameraSource> camera_source,
         std::unique_ptr<CommandSink> command_sink,
         const RuntimeSupervisorConfig& config,
         RuntimeSupervisorDependencies dependencies,
         RuntimeOutputPorts output_ports);

    bool start();
    void cancel() noexcept;
    void stop() noexcept;
    bool running() const noexcept;
    bool faulted() const noexcept;
    std::string last_error() const;
    std::optional<ImuStateSnapshot> latest_state() const;
    RuntimeStatistics statistics() const;
    RuntimeTiming timing() const;
    RuntimeOutputDiagnostics output_diagnostics() const;
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine() const noexcept {
        return hard_sync_engine_;
    }

private:
    bool validate_dependencies() const;
    bool startup_cancelled() const noexcept;
    void stop_locked() noexcept;
    void request_cancellation(bool cancel_command_sink) noexcept;
    void cancel_components() noexcept;
    void cancel_sources() noexcept;
    enum class TimingStage {
        output_queue_wait,
        output_queue_delay,
        output,
    };

    struct TimingAccumulator {
        TimingDistribution distribution;
    };

    void record_timing(TimingStage stage,
                       std::chrono::steady_clock::duration duration) noexcept;
    void log(const std::string& message);
    void set_error(const std::string& message);
    void set_fault(const std::string& message);

    std::unique_ptr<CommandSink> command_sink_;
    std::unique_ptr<ports::IMonotonicClock> monotonic_clock_;
    std::unique_ptr<LaunchGenerationCoordinator> generation_coordinator_;
    std::shared_ptr<domain::AcquisitionSync> acquisition_sync_;
    std::unique_ptr<OutputDispatcher> output_dispatcher_;
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine_;
    std::unique_ptr<ImuPipeline> imu_pipeline_;
    std::unique_ptr<FramePipeline> frame_pipeline_;
    RuntimeSupervisorConfig config_;
    bool output_bound_ = false;
    std::unique_ptr<IAsyncLogger> logger_;
    std::atomic<bool> logger_running_{false};

    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> faulted_{false};
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> command_cancel_requested_{false};
    std::atomic<LifecycleState> lifecycle_state_{LifecycleState::idle};
    std::atomic<std::uint32_t> active_cancel_calls_{0};
    mutable std::mutex lifecycle_mutex_;

    FrameRateMeter output_fps_meter_;
    mutable std::mutex timing_mutex_;
    TimingAccumulator output_queue_wait_timing_;
    TimingAccumulator output_queue_delay_timing_;
    TimingAccumulator output_timing_;
    mutable std::mutex error_mutex_;
    std::string last_error_;
};

/**
 * @brief 组装运行时组件，绑定共享采集同步、起飞代际和跨流水线回调。
 * @param imu_source 由 IMU 流水线接管的样本源。
 * @param camera_source 由帧流水线接管的相机源。
 * @param command_sink 由监督器接管的命令输出端口。
 * @param config 队列容量、时间有效性和相机配置。
 * @param dependencies 移交给各组件的算法及单调时钟实现。
 * @param output_ports 由输出分发器和监督器接管的可选输出端口。
 * @note 命令映射在此绑定；数据源和工作线程由 start() 启动。
 */
RuntimeSupervisor::Impl::Impl(std::unique_ptr<ImuSource> imu_source,
                              std::unique_ptr<CameraSource> camera_source,
                              std::unique_ptr<CommandSink> command_sink,
                              const RuntimeSupervisorConfig& config,
                              RuntimeSupervisorDependencies dependencies,
                              RuntimeOutputPorts output_ports)
    : command_sink_(std::move(command_sink)),
      monotonic_clock_(std::move(dependencies.monotonic_clock)),
      config_(config),
      logger_(std::move(output_ports.logger)) {
    generation_coordinator_ = std::make_unique<LaunchGenerationCoordinator>();
    const unsigned acquisition_mask = (camera_source && camera_source->uses_sequence_time() ? 1u : 0u) |
                                      (imu_source && imu_source->uses_sequence_time() ? 2u : 0u);
    acquisition_sync_ = std::make_shared<domain::AcquisitionSync>(acquisition_mask);
    if (camera_source) camera_source->bind_acquisition_sync(acquisition_sync_);
    if (imu_source) imu_source->bind_acquisition_sync(acquisition_sync_);
    OutputDispatcherCallbacks callbacks;
    callbacks.stop_requested = [this] { return stop_requested_.load(); };
    callbacks.active_generation = [this] {
        return generation_coordinator_->current();
    };
    callbacks.processing_fps = [this] {
        return frame_pipeline_->processing_fps();
    };
    callbacks.record_timing =
        [this](OutputDispatchTimingStage stage,
               std::chrono::steady_clock::duration duration) {
            switch (stage) {
                case OutputDispatchTimingStage::queue_wait:
                    record_timing(TimingStage::output_queue_wait, duration);
                    break;
                case OutputDispatchTimingStage::queue_delay:
                    record_timing(TimingStage::output_queue_delay, duration);
                    break;
                case OutputDispatchTimingStage::publish:
                    record_timing(TimingStage::output, duration);
                    break;
            }
        };
    callbacks.record_published_frame = [this] { output_fps_meter_.record(); };
    callbacks.request_rearm = [this] {
        generation_coordinator_->advance(*command_sink_);
    };
    callbacks.report_fault = [this](std::string message) {
        set_fault(message);
    };
    output_dispatcher_ = std::make_unique<OutputDispatcher>(
        std::move(output_ports.video), std::move(output_ports.telemetry),
        std::move(output_ports.visualization),
        std::move(output_ports.imu_recorder), config_.output_queue_capacity,
        std::move(callbacks));

    ImuPipelineCallbacks imu_callbacks;
    imu_callbacks.acquisition_sync = acquisition_sync_;
    imu_callbacks.acquisition_reset = [this] { generation_coordinator_->advance(*command_sink_); };
    imu_callbacks.stop_requested = [this] { return stop_requested_.load(); };
    imu_callbacks.try_record_sample =
        [this](const domain::ImuKinematicSample& sample) {
            return output_dispatcher_->try_record_imu_sample(sample);
        };
    imu_callbacks.report_fault = [this](std::string message) {
        set_fault(message);
    };
    if (dependencies.hard_sync_engine != nullptr) {
        hard_sync_engine_ = std::move(dependencies.hard_sync_engine);
    } else if (dependencies.flight_state_estimator != nullptr) {
        hard_sync_engine_ = std::make_shared<FlightStateEstimatorHardSyncAdapter>(
            std::move(dependencies.flight_state_estimator), config_.hard_sync);
    } else {
        hard_sync_engine_ = hard_sync::create_hard_sync_engine(
            config_.hard_sync, [this](const std::string& message) { log(message); });
    }
    imu_pipeline_ = std::make_unique<ImuPipeline>(
        std::move(imu_source), hard_sync_engine_,
        config_.history_capacity, *generation_coordinator_,
        std::move(imu_callbacks));

    if (command_sink_ && monotonic_clock_ && dependencies.command_mapper) {
        CommandOutputBinding binding;
        binding.mapper = std::move(dependencies.command_mapper);
        binding.latest_state = [this] { return imu_pipeline_->latest_state(); };
        binding.now_ns = [this] { return monotonic_clock_->now_ns(); };
        binding.output_enabled = [this] { return !stop_requested_.load() && !faulted_.load(); };
        binding.clock_domain = monotonic_clock_->clock_domain();
        binding.maximum_attitude_age_ns = config_.max_imu_age_ns;
        binding.maximum_source_age_ns = config_.max_camera_age_ns;
        output_bound_ = command_sink_->bind_output(std::move(binding));
    }

    FramePipelineCallbacks frame_callbacks;
    frame_callbacks.stop_requested = [this] { return stop_requested_.load(); };
    frame_callbacks.faulted = [this] { return faulted_.load(); };
    frame_callbacks.report_fault = [this](std::string message) {
        set_fault(message);
    };
    frame_callbacks.log = [this](const std::string& message) { log(message); };
    frame_pipeline_ = std::make_unique<FramePipeline>(
        std::move(camera_source), std::move(dependencies.vision_detector),
        std::move(dependencies.los_estimator),
        std::move(dependencies.los_rate_filter),
        std::move(dependencies.guidance_law), config_, *imu_pipeline_,
        *command_sink_, *generation_coordinator_, *output_dispatcher_,
        std::move(frame_callbacks));
}

bool RuntimeSupervisor::Impl::validate_dependencies() const {
    return imu_pipeline_ != nullptr && imu_pipeline_->valid() &&
           frame_pipeline_ != nullptr && frame_pipeline_->valid() &&
           command_sink_ != nullptr && monotonic_clock_ != nullptr && output_bound_;
}

/**
 * @brief 在生命周期锁内按依赖顺序启动组件，部分启动失败或取消时统一回滚。
 * @return 成功进入运行态时为 true；重复启动、依赖缺失、启动失败或取消时为 false。
 * @note 启动阶段通过检查点响应无锁取消，最终以原子状态转换提交运行态，
 *       避免并发取消被启动完成覆盖；不得从工作线程调用。
 */
bool RuntimeSupervisor::Impl::start() {
    std::unique_lock<std::mutex> lifecycle_lock(lifecycle_mutex_);
    const LifecycleState current = lifecycle_state_.load();
    if (current == LifecycleState::starting ||
        current == LifecycleState::start_cancelled ||
        current == LifecycleState::running ||
        current == LifecycleState::stopping) {
        set_error("runtime supervisor is already active");
        return false;
    }
    if (!validate_dependencies()) {
        set_error("runtime dependencies are incomplete");
        return false;
    }

    cancel_requested_.store(false);
    command_cancel_requested_.store(false);
    stop_requested_.store(false);
    running_.store(false);
    faulted_.store(false);
    {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_.clear();
    }
    lifecycle_state_.store(LifecycleState::starting);

    if (logger_ != nullptr && !logger_->start()) {
        set_error("failed to start asynchronous runtime logger");
        stop_locked();
        return false;
    }
    logger_running_.store(logger_ != nullptr, std::memory_order_release);
    if (startup_cancelled()) {
        stop_locked();
        return false;
    }

    // 相机配置可能在返回前启动 SDK 回调并发布就绪状态。
    acquisition_sync_->restart();
    const SourceResult configure_result = frame_pipeline_->configure_source();
    if (configure_result.status != SourceStatus::ok) {
        set_fault(detail::format_source_error("camera source", "configure",
                                              configure_result));
        stop_locked();
        return false;
    }
    if (startup_cancelled()) {
        stop_locked();
        return false;
    }

    const SourceResult imu_start_result = imu_pipeline_->start_source();
    if (imu_start_result.status != SourceStatus::ok) {
        set_fault(detail::format_source_error("imu source", "start",
                                              imu_start_result));
        stop_locked();
        return false;
    }
    if (startup_cancelled()) {
        stop_locked();
        return false;
    }

    generation_coordinator_->reset(*command_sink_);
    if (!command_sink_->start()) {
        set_fault("command sink start failed");
        stop_locked();
        return false;
    }
    if (startup_cancelled()) {
        stop_locked();
        return false;
    }

    output_dispatcher_->reset();
    frame_pipeline_->reset();
    imu_pipeline_->reset();
    if (startup_cancelled()) {
        stop_locked();
        return false;
    }

    running_.store(true);
    try {
        output_dispatcher_->start();
        imu_pipeline_->start_worker();
        frame_pipeline_->start_workers();
    } catch (const std::exception& exception) {
        set_fault(exception.what());
        stop_locked();
        return false;
    } catch (...) {
        set_fault("failed to start runtime supervisor workers");
        stop_locked();
        return false;
    }

    LifecycleState expected = LifecycleState::starting;
    if (!lifecycle_state_.compare_exchange_strong(expected,
                                                  LifecycleState::running)) {
        stop_locked();
        return false;
    }
    return true;
}

/**
 * @brief 请求取消而不等待线程退出，运行阶段同时取消命令发送。
 * @note 启动阶段仅标记取消，由 start() 执行回滚；资源回收仍需调用 stop()。
 */
void RuntimeSupervisor::Impl::cancel() noexcept { request_cancellation(true); }

/**
 * @brief 请求退出，并串行完成线程回收及输出端口刷新。
 * @note 先请求取消再等待生命周期锁，使并发 start() 能在检查点退出；
 *       本函数会等待工作线程，不得由工作线程自身调用。
 */
void RuntimeSupervisor::Impl::stop() noexcept {
    request_cancellation(false);
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    stop_locked();
}

bool RuntimeSupervisor::Impl::startup_cancelled() const noexcept {
    return lifecycle_state_.load() != LifecycleState::starting;
}

/**
 * @brief 按生产者到消费者的顺序停止组件，同时用于部分启动的回滚。
 * @pre 调用方持有 lifecycle_mutex_。
 * @note 已停止时不重复清理；先等待在途取消调用结束，再回收工作线程，
 *       确保源和输出资源停止时已无对应线程访问，日志最后刷新。
 */
void RuntimeSupervisor::Impl::stop_locked() noexcept {
    if (lifecycle_state_.load() == LifecycleState::stopped) {
        return;
    }
    lifecycle_state_.store(LifecycleState::stopping);
    cancel_requested_.store(true);
    stop_requested_.store(true);
    cancel_components();
    while (active_cancel_calls_.load() != 0) {
        std::this_thread::yield();
    }

    frame_pipeline_->join_capture_worker();
    frame_pipeline_->close_queue();
    frame_pipeline_->join_processing_worker();
    // capture/prepare 均可能访问相机源，必须等 FramePipeline 两个工作线程退出。
    frame_pipeline_->stop_source();
    imu_pipeline_->join_worker();
    imu_pipeline_->stop_source();
    output_dispatcher_->cancel_imu_recorder();
    output_dispatcher_->close_queue();
    output_dispatcher_->join();
    const std::string output_error = output_dispatcher_->stop_sink();
    if (!output_error.empty() && !faulted_.load()) {
        set_fault("frame output failed during stop: " + output_error);
    }
    if (command_sink_ != nullptr) {
        command_sink_->stop();
    }
    if (logger_ != nullptr) {
        logger_->stop_and_flush();
    }
    logger_running_.store(false, std::memory_order_release);
    running_.store(false);
    lifecycle_state_.store(LifecycleState::stopped);
}

/**
 * @brief 不获取生命周期锁地标记取消，并唤醒运行阶段的阻塞组件。
 * @param cancel_command_sink 是否额外取消运行中的命令发送；否则留给 stop() 收尾。
 * @note 启动阶段仅标记取消，避免与组件初始化并发；运行阶段对组件取消去重，
 *       命令取消独立去重。在途调用计数供 stop_locked() 等待，避免取消与停止重叠。
 */
void RuntimeSupervisor::Impl::request_cancellation(
    bool cancel_command_sink) noexcept {
    active_cancel_calls_.fetch_add(1);
    bool active_session = false;
    bool components_are_running = false;
    while (true) {
        LifecycleState current = lifecycle_state_.load();
        if (current == LifecycleState::starting) {
            if (lifecycle_state_.compare_exchange_weak(
                    current, LifecycleState::start_cancelled)) {
                active_session = true;
                break;
            }
            continue;
        }
        if (current == LifecycleState::start_cancelled) {
            active_session = true;
        } else if (current == LifecycleState::running) {
            active_session = true;
            components_are_running = true;
        }
        break;
    }

    if (active_session) {
        const bool first_request = !cancel_requested_.exchange(true);
        stop_requested_.store(true);
        if (first_request && components_are_running) {
            cancel_components();
        }
        if (cancel_command_sink && components_are_running &&
            command_sink_ != nullptr &&
            !command_cancel_requested_.exchange(true)) {
            command_sink_->cancel();
        }
    }
    active_cancel_calls_.fetch_sub(1);
}

void RuntimeSupervisor::Impl::cancel_components() noexcept {
    output_dispatcher_->cancel();
    cancel_sources();
}

bool RuntimeSupervisor::Impl::running() const noexcept {
    return running_.load();
}

bool RuntimeSupervisor::Impl::faulted() const noexcept {
    return faulted_.load();
}

std::string RuntimeSupervisor::Impl::last_error() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return last_error_;
}

std::optional<ImuStateSnapshot> RuntimeSupervisor::Impl::latest_state() const {
    return imu_pipeline_->latest_state();
}

RuntimeStatistics RuntimeSupervisor::Impl::statistics() const {
    RuntimeStatistics result = frame_pipeline_->statistics();
    result.output_fps = output_fps_meter_.snapshot();
    return result;
}

RuntimeOutputDiagnostics RuntimeSupervisor::Impl::output_diagnostics() const {
    RuntimeOutputDiagnostics diagnostics = output_dispatcher_->diagnostics();
    if (logger_ != nullptr) {
        diagnostics.logging = logger_->diagnostics();
    }
    return diagnostics;
}

/**
 * @brief 合并帧流水线时序与受锁保护的输出阶段耗时分布。
 * @return 以毫秒表示的耗时统计及采集、输出队列丢帧计数。
 * @note 各组件分别采样，不保证所有统计对应同一时刻。
 */
RuntimeTiming RuntimeSupervisor::Impl::timing() const {
    RuntimeTiming result = frame_pipeline_->timing();
    std::lock_guard<std::mutex> lock(timing_mutex_);
    const auto to_stage = [](const TimingAccumulator& accumulator) {
        const auto summary = accumulator.distribution.summary();
        constexpr double kNanosecondsPerMillisecond = 1e6;
        return RuntimeTimingStage{
            summary.samples,
            summary.minimum_ns / kNanosecondsPerMillisecond,
            summary.average_ns / kNanosecondsPerMillisecond,
            summary.p50_ns / kNanosecondsPerMillisecond,
            summary.p95_ns / kNanosecondsPerMillisecond,
            summary.p99_ns / kNanosecondsPerMillisecond,
            summary.maximum_ns / kNanosecondsPerMillisecond};
    };
    result.output_queue_wait = to_stage(output_queue_wait_timing_);
    result.output_queue_delay = to_stage(output_queue_delay_timing_);
    result.output = to_stage(output_timing_);
    result.output_queue_dropped = output_dispatcher_->dropped_count();
    return result;
}

/**
 * @brief 串行累积输出工作线程上报的阶段耗时，供 timing() 汇总。
 * @param stage 输出排队等待、队列驻留或发布阶段。
 * @param duration 单次耗时；负值不计入分布，非负值转换为纳秒记录。
 */
void RuntimeSupervisor::Impl::record_timing(
    TimingStage stage, std::chrono::steady_clock::duration duration) noexcept {
    const auto duration_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
    if (duration_ns < 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(timing_mutex_);
    TimingAccumulator* accumulator = nullptr;
    switch (stage) {
        case TimingStage::output_queue_wait:
            accumulator = &output_queue_wait_timing_;
            break;
        case TimingStage::output_queue_delay:
            accumulator = &output_queue_delay_timing_;
            break;
        case TimingStage::output:
            accumulator = &output_timing_;
            break;
    }
    accumulator->distribution.record_ns(
        static_cast<std::uint64_t>(duration_ns));
}

/**
 * @brief 将带运行时前缀和时间戳的文本提交给异步日志端口。
 * @param message 日志正文；超出事件固定文本容量的部分会被截断。
 * @note 日志未配置或未运行时直接返回，不回退到同步 I/O；
 *       启动错误仍可由应用层通过 last_error() 获取。
 */
void RuntimeSupervisor::Impl::log(const std::string& message) {
    if (logger_ == nullptr ||
        !logger_running_.load(std::memory_order_acquire)) {
        return;
    }
    const std::string formatted = "[运行时] " + message;
    RuntimeLogEvent event{};
    event.kind = RuntimeLogEventKind::text;
    event.timestamp_ns = monotonic_clock_ != nullptr
                             ? monotonic_clock_->now_ns()
                             : monotonic_timestamp_ns();
    const std::size_t copy_size =
        std::min(formatted.size(), event.text.size() - std::size_t{1});
    if (copy_size != 0) {
        std::memcpy(event.text.data(), formatted.data(), copy_size);
    }
    event.text[copy_size] = '\0';
    logger_->try_submit(event);
}

void RuntimeSupervisor::Impl::set_error(const std::string& message) {
    {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_ = message;
    }
    log("错误: " + message);
}

/**
 * @brief 首次故障时记录原因并尽力提交零指令，每次调用均请求取消并关闭帧队列。
 * @param message 故障原因；后续故障不覆盖首次记录。
 * @note 仅在已起飞且快照代际仍有效时提交零指令，代际锁避免与重新布防交错。
 *       可由工作线程调用，此处不等待线程退出，最终清理由 stop() 完成。
 */
void RuntimeSupervisor::Impl::set_fault(const std::string& message) {
    if (!faulted_.exchange(true)) {
        set_error(message);
        const auto state = latest_state();
        if (command_sink_ != nullptr && state.has_value() &&
            state->launch.phase == domain::LaunchPhase::launched) {
            generation_coordinator_->with_generation(
                [&](std::uint64_t active_generation) {
                    if (active_generation == state->launch.generation) {
                        // 运行时故障时尽力清零，避免下位机继续保持上一条非零指令。
                        const TimestampNs now_ns = monotonic_clock_->now_ns();
                        command_sink_->try_submit(detail::make_neutral_command(
                            now_ns, state->launch.generation, true, false));
                    }
                });
        }
    }
    request_cancellation(false);
    frame_pipeline_->close_queue();
    output_dispatcher_->close_queue();
}

void RuntimeSupervisor::Impl::cancel_sources() noexcept {
    if (imu_pipeline_ != nullptr) {
        imu_pipeline_->cancel_source();
    }
    if (frame_pipeline_ != nullptr) {
        frame_pipeline_->cancel_source();
    }
}

RuntimeSupervisor::RuntimeSupervisor(
    std::unique_ptr<ImuSource> imu_source,
    std::unique_ptr<CameraSource> camera_source,
    std::unique_ptr<CommandSink> command_sink,
    const RuntimeSupervisorConfig& config,
    RuntimeSupervisorDependencies dependencies,
    RuntimeOutputPorts output_ports)
    : impl_(std::make_unique<Impl>(
          std::move(imu_source), std::move(camera_source),
          std::move(command_sink), config, std::move(dependencies),
          std::move(output_ports))) {}

RuntimeSupervisor::~RuntimeSupervisor() { stop(); }

bool RuntimeSupervisor::start() { return impl_->start(); }
void RuntimeSupervisor::cancel() noexcept { impl_->cancel(); }
void RuntimeSupervisor::stop() noexcept { impl_->stop(); }
bool RuntimeSupervisor::running() const noexcept { return impl_->running(); }
bool RuntimeSupervisor::faulted() const noexcept { return impl_->faulted(); }
std::string RuntimeSupervisor::last_error() const {
    return impl_->last_error();
}
std::optional<ImuStateSnapshot> RuntimeSupervisor::latest_state() const {
    return impl_->latest_state();
}
RuntimeStatistics RuntimeSupervisor::statistics() const {
    return impl_->statistics();
}
RuntimeTiming RuntimeSupervisor::timing() const { return impl_->timing(); }
RuntimeOutputDiagnostics RuntimeSupervisor::output_diagnostics() const {
    return impl_->output_diagnostics();
}
std::shared_ptr<hard_sync::IHardSyncEngine> RuntimeSupervisor::hard_sync_engine() const noexcept {
    return impl_->hard_sync_engine();
}

}  // namespace mosas::runtime
