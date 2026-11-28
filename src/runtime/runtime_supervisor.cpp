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
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace mosas::runtime {

// RuntimeSupervisor 的私有状态和组件所有权。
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
    hard_sync::HardSyncDiagnostics hard_sync_diagnostics() const noexcept {
        return hard_sync_engine_->diagnostics();
    }

private:
    bool validate_dependencies() const;
    bool startup_cancelled() const noexcept;
    void stop_locked() noexcept;
    void request_cancellation(bool cancel_command_sink) noexcept;
    void cancel_components() noexcept;
    void cancel_sources() noexcept;
    void record_timing(OutputDispatchTimingStage stage,
                       std::chrono::steady_clock::duration duration) noexcept;
    void watchdog_loop() noexcept;
    void recording_round_loop() noexcept;
    void report_stream_error(const std::string& message);
    void log(const std::string& message);
    void set_error(const std::string& message);
    void set_fault(const std::string& message);

    std::unique_ptr<CommandSink> command_sink_;
    std::unique_ptr<ports::IMonotonicClock> monotonic_clock_;
    std::unique_ptr<LaunchGenerationCoordinator> generation_coordinator_;
    std::unique_ptr<OutputDispatcher> output_dispatcher_;
    std::shared_ptr<hard_sync::IHardSyncEngine> hard_sync_engine_;
    std::unique_ptr<ImuPipeline> imu_pipeline_;
    std::unique_ptr<FramePipeline> frame_pipeline_;
    RuntimeSupervisorConfig config_;
    bool output_bound_ = false;
    std::unique_ptr<IAsyncLogger> logger_;
    std::function<std::optional<std::uint64_t>()> take_completed_recording_;
    std::int64_t recording_window_duration_ns_ = 0;
    std::atomic<bool> logger_running_{false};
    std::atomic<bool> round_resetting_{false};

    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> fault_initiated_{false};
    std::atomic<bool> faulted_{false};
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> command_cancel_requested_{false};
    std::atomic<LifecycleState> lifecycle_state_{LifecycleState::idle};
    std::atomic<std::uint32_t> active_cancel_calls_{0};
    mutable std::mutex lifecycle_mutex_;
    std::thread watchdog_thread_;
    std::thread recording_round_thread_;
    std::mutex watchdog_mutex_;
    std::condition_variable watchdog_condition_;

    FrameRateMeter output_fps_meter_;
    mutable std::mutex timing_mutex_;
    TimingDistribution output_queue_wait_timing_;
    TimingDistribution output_queue_delay_timing_;
    TimingDistribution output_timing_;
    mutable std::mutex error_mutex_;
    std::string last_error_;
};

// 组件组装

/**
 * @brief 组装运行时组件，绑定起飞代际和跨流水线回调。
 * @param imu_source 由 IMU 流水线接管的样本源。
 * @param camera_source 由帧流水线接管的相机源。
 * @param command_sink 由监督器接管的命令输出端口。
 * @param config 队列容量、断流报警阈值和相机配置。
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
      logger_(std::move(output_ports.logger)),
      take_completed_recording_(std::move(output_ports.take_completed_recording)),
      recording_window_duration_ns_(output_ports.recording_window_duration_ns) {
    generation_coordinator_ = std::make_unique<LaunchGenerationCoordinator>();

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
            record_timing(stage, duration);
        };
    callbacks.record_published_frame = [this] { output_fps_meter_.record(); };
    callbacks.report_fault = [this](std::string message) {
        set_fault(message);
    };
    output_dispatcher_ = std::make_unique<OutputDispatcher>(
        std::move(output_ports.video), std::move(output_ports.telemetry),
        std::move(output_ports.visualization),
        std::move(output_ports.imu_recorder), config_.output_queue_capacity,
        std::move(callbacks));

    ImuPipelineCallbacks imu_callbacks;
    imu_callbacks.stop_requested = [this] { return stop_requested_.load(); };
    imu_callbacks.try_record_sample =
        [this](const domain::ImuKinematicSample& sample) {
            return output_dispatcher_->try_record_imu_sample(sample);
        };
    imu_callbacks.report_fault = [this](std::string message) {
        set_fault(message);
    };
    imu_callbacks.log = [this](const std::string& message) { log(message); };

    hard_sync_engine_ = std::move(dependencies.hard_sync_engine);
    imu_pipeline_ = std::make_unique<ImuPipeline>(
        std::move(imu_source), hard_sync_engine_,
        *generation_coordinator_,
        std::move(imu_callbacks));

    if (command_sink_ && monotonic_clock_ && dependencies.command_mapper) {
        CommandOutputBinding binding;
        binding.mapper = std::move(dependencies.command_mapper);
        binding.latest_state = [this]() -> std::optional<domain::FlightStateSnapshot> {
            // 窗口到时即归零，保存及重新布防期间任何旧请求都只能映射为全零输出。
            if (round_resetting_.load(std::memory_order_acquire)) return std::nullopt;
            return imu_pipeline_->latest_state();
        };
        binding.now_ns = [this] { return monotonic_clock_->now_ns(); };
        binding.output_enabled = [this] { return !stop_requested_.load() && !faulted_.load(); };
        output_bound_ = command_sink_->bind_output(std::move(binding));
    }

    FrameProcessingCallbacks frame_callbacks;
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

// 启动、取消与停止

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
    if (config_.imu_stream_timeout_ms <= 0 || config_.camera_stream_timeout_ms <= 0) {
        set_error("stream watchdog timeouts must be positive");
        return false;
    }
    if (take_completed_recording_ && recording_window_duration_ns_ <= 0) {
        set_error("recording window duration must be positive");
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
    fault_initiated_.store(false);
    faulted_.store(false);
    round_resetting_.store(false, std::memory_order_release);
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
        watchdog_thread_ = std::thread(&RuntimeSupervisor::Impl::watchdog_loop, this);
        if (take_completed_recording_) {
            recording_round_thread_ = std::thread(&RuntimeSupervisor::Impl::recording_round_loop, this);
        }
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

    // 轮次维护也会回收/重启相机 worker，先等待它退出，避免并发 join。
    if (recording_round_thread_.joinable()) {
        recording_round_thread_.join();
    }
    if (watchdog_thread_.joinable()) {
        watchdog_thread_.join();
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
    {
        std::lock_guard<std::mutex> lock(watchdog_mutex_);
        watchdog_condition_.notify_all();
    }
    output_dispatcher_->cancel();
    cancel_sources();
}

void RuntimeSupervisor::Impl::cancel_sources() noexcept {
    if (imu_pipeline_ != nullptr) {
        imu_pipeline_->cancel_source();
    }
    if (frame_pipeline_ != nullptr) {
        frame_pipeline_->cancel_source();
    }
}

/**
 * @brief 独立监测有效输入的累计进度，源阻塞时仍能报告断流。
 * @note 使用主机 steady_clock，仅作诊断，不检查传感器时间或改变控制状态。
 *       设备相机在当前代际发射位成功写出后布防；仿真无此硬触发握手。
 *       输出等待及每段断流只报警一次，供数恢复后允许再次报警。
 *       轮询间隔不超过 50 ms 或较小阈值的四分之一（至少 1 ms），不是硬实时保证。
 */
void RuntimeSupervisor::Impl::watchdog_loop() noexcept {
    try {
        using Clock = std::chrono::steady_clock;
        using Milliseconds = std::chrono::milliseconds;
        struct StreamProgress {
            std::uint64_t count;
            Clock::time_point last_progress;
            bool reported = false;
        };
        const auto interval = Milliseconds(std::clamp(
            std::min(config_.imu_stream_timeout_ms, config_.camera_stream_timeout_ms) / 4,
            1, 50));
        StreamProgress imu{imu_pipeline_->received_sample_count(), Clock::now()};
        StreamProgress camera{frame_pipeline_->received_frame_count(), Clock::now()};
        std::optional<std::uint64_t> launch_generation;
        std::optional<std::uint64_t> camera_generation;
        auto launch_observed_at = Clock::now();
        bool send_timeout_reported = false;
        const auto check = [this](StreamProgress& stream, std::uint64_t count,
                                  Clock::time_point now, int timeout_ms, const char* name,
                                  const std::string& details) {
            if (count != stream.count) {
                stream.count = count;
                stream.last_progress = now;
                if (stream.reported) {
                    stream.reported = false;
                    log(std::string(name) + " 数据流已恢复");
                }
            } else if (!stream.reported && now - stream.last_progress >= Milliseconds(timeout_ms)) {
                stream.reported = true;
                const auto elapsed = std::chrono::duration_cast<Milliseconds>(now - stream.last_progress).count();
                report_stream_error(std::string(name) + " 数据断流: 已连续 " +
                    std::to_string(elapsed) + " ms 未收到有效数据" + details + "（仅报错，继续运行）");
            }
        };
        while (!stop_requested_.load()) {
            const auto now = Clock::now();
            check(imu, imu_pipeline_->received_sample_count(), now,
                  config_.imu_stream_timeout_ms, "IMU", {});
            const auto state = imu_pipeline_->latest_state();
            const auto generation = generation_coordinator_->current();
            if (!round_resetting_.load(std::memory_order_acquire) &&
                state && state->launch.generation == generation &&
                state->launch.phase == domain::LaunchPhase::launched) {
                if (launch_generation != generation) {
                    launch_generation = generation;
                    launch_observed_at = now;
                    send_timeout_reported = false;
                    camera_generation.reset();
                }
                if (!camera_generation) {
                    const auto emitted = command_sink_->latest_emission();
                    // 写入成功只证明本地串口交付，不冒充下位机接收确认；无效视觉命令也可携带发射位。
                    const bool launch_written = emitted &&
                        emitted->disposition == domain::CommandEmissionDisposition::serial_written &&
                        emitted->mapping.command.generation == generation &&
                        emitted->mapping.command.launched;
                    if (launch_written || state->time.source_domain == domain::ClockDomain::simulation) {
                        camera_generation = generation;
                        camera = {frame_pipeline_->received_frame_count(), now};
                        if (send_timeout_reported) {
                            log("发射位输出已恢复；开始等待相机帧（本地写入成功不代表下位机已接收）");
                        }
                    } else if (!send_timeout_reported &&
                               now - launch_observed_at >= Milliseconds(config_.camera_stream_timeout_ms)) {
                        send_timeout_reported = true;
                        report_stream_error("发射位输出超时: 尚未观察到当前代际 launch=1 成功写入串口；"
                                            "相机仍等待下位机触发（仅报错，继续运行）");
                    }
                }
                if (camera_generation) {
                    const auto trigger = state->imu_sample.last_trig_seq;
                    const auto details = state->time.source_domain == domain::ClockDomain::simulation
                        ? std::string{} : "; last_trig_seq=" + std::to_string(trigger) +
                            (trigger == 0 ? "，计数为 0（初始值或回绕），不能单独判断是否已触发"
                                          : "，下位机已报告触发但相机无有效帧");
                    check(camera, frame_pipeline_->received_frame_count(), now,
                          config_.camera_stream_timeout_ms, "相机", details);
                }
            } else {
                launch_generation.reset();
                camera_generation.reset();
            }
            std::unique_lock<std::mutex> lock(watchdog_mutex_);
            watchdog_condition_.wait_for(lock, interval, [this] {
                return stop_requested_.load();
            });
        }
    } catch (const std::exception& exception) {
        report_stream_error(std::string("stream watchdog failed: ") + exception.what());
    } catch (...) {
        report_stream_error("unknown exception in stream watchdog");
    }
}

/**
 * @brief 按 IMU 时间在窗口到时归零，待双 sink 保存及归零写入成功后重建相机并切代。
 * @note 计时不依赖相机或编码进度；保存和相机重配不阻塞 IMU 或断流看门狗。
 */
void RuntimeSupervisor::Impl::recording_round_loop() noexcept {
    using namespace std::chrono_literals;
    const auto wait = [this] {
        std::unique_lock<std::mutex> lock(watchdog_mutex_);
        watchdog_condition_.wait_for(lock, 10ms, [this] { return stop_requested_.load(); });
    };
    try {
        while (!stop_requested_.load()) {
            const auto state = imu_pipeline_->latest_state();
            if (!state || state->launch.generation != generation_coordinator_->current() ||
                state->launch.phase != domain::LaunchPhase::launched ||
                state->time.monotonic_ns - state->launch.transition_time.monotonic_ns <
                    recording_window_duration_ns_) {
                wait();
                continue;
            }
            const auto generation = state->launch.generation;
            const auto previous = command_sink_->latest_emission();
            const auto previous_attempt = previous ? previous->attempt_id : 0;
            round_resetting_.store(true, std::memory_order_release);
            if (!command_sink_->try_submit(detail::make_neutral_command(
                    state->time, generation, false, false))) {
                set_fault("内录计时结束后提交归零命令失败");
                return;
            }
            log("内录计时结束，已请求归零，正在保存视频与 CSV: generation=" + std::to_string(generation));
            const auto started = std::chrono::steady_clock::now();
            frame_pipeline_->pause_for_rearm();
            if (stop_requested_.load()) return;
            output_dispatcher_->finish_recording_window(generation);

            bool reported = false;
            bool saved = false;
            bool zero_written = false;
            while (!stop_requested_.load()) {
                const auto completed = take_completed_recording_();
                saved = saved || (completed && *completed == generation);
                const auto emitted = command_sink_->latest_emission();
                zero_written = zero_written ||
                    (emitted && emitted->attempt_id > previous_attempt &&
                     emitted->mapping.command.generation == generation &&
                     !emitted->mapping.command.launched && !emitted->mapping.command.target_found &&
                     emitted->mapping.command.overload_g.y == 0 && emitted->mapping.command.overload_g.z == 0 &&
                     (emitted->disposition == domain::CommandEmissionDisposition::serial_written ||
                      (state->time.source_domain == domain::ClockDomain::simulation &&
                       emitted->disposition == domain::CommandEmissionDisposition::transport_accepted)));
                if (saved && zero_written) break;
                if (!zero_written && !reported && std::chrono::steady_clock::now() - started >=
                        std::chrono::milliseconds(config_.camera_stream_timeout_ms)) {
                    reported = true;
                    report_stream_error("内录计时结束后发射位归零输出超时；保持零输出，等待保存及成功写出后再重新布防");
                }
                wait();
            }
            if (stop_requested_.load()) return;
            const auto configured = frame_pipeline_->rearm_source();
            if (stop_requested_.load()) {
                frame_pipeline_->cancel_source();
                return;
            }
            if (configured.status != SourceStatus::ok) {
                set_fault(detail::format_source_error("camera source", "rearm", configured));
                return;
            }
            if (!generation_coordinator_->advance(*command_sink_, generation)) {
                throw std::logic_error("recording generation changed during rearm");
            }
            output_dispatcher_->resume_frame_workers();
            frame_pipeline_->start_workers();
            round_resetting_.store(false, std::memory_order_release);
            log("内录完成，已切入下一轮，等待静止校准与发射: generation=" +
                std::to_string(generation_coordinator_->current()));
        }
    } catch (const std::exception& exception) {
        set_fault(std::string("recording round reset failed: ") + exception.what());
    } catch (...) {
        set_fault("unknown exception while resetting recording round");
    }
}

/**
 * @brief 保存非致命断流错误并提交异步日志，不触发取消、归零或 faulted。
 * @param message 错误正文；恢复后仍保留最近错误，新一轮 start() 清空。
 * @note 与真正故障串行更新错误记录，不能覆盖已锁存的致命故障原因。
 */
void RuntimeSupervisor::Impl::report_stream_error(const std::string& message) {
    {
        std::lock_guard<std::mutex> lock(error_mutex_);
        if (stop_requested_.load() || fault_initiated_.load() ||
            faulted_.load(std::memory_order_acquire)) {
            return;
        }
        last_error_ = message;
    }
    log("错误: " + message);
}

// 状态与诊断

bool RuntimeSupervisor::Impl::running() const noexcept {
    return running_.load();
}

bool RuntimeSupervisor::Impl::faulted() const noexcept {
    return faulted_.load(std::memory_order_acquire);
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
    const auto to_stage = [](const TimingDistribution& distribution) {
        const auto summary = distribution.summary();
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
    OutputDispatchTimingStage stage,
    std::chrono::steady_clock::duration duration) noexcept {
    const auto duration_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
    if (duration_ns < 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(timing_mutex_);
    const auto sample_ns = static_cast<std::uint64_t>(duration_ns);
    switch (stage) {
        case OutputDispatchTimingStage::queue_wait:
            output_queue_wait_timing_.record_ns(sample_ns);
            break;
        case OutputDispatchTimingStage::queue_delay:
            output_queue_delay_timing_.record_ns(sample_ns);
            break;
        case OutputDispatchTimingStage::publish:
            output_timing_.record_ns(sample_ns);
            break;
    }
}

// 日志与故障报告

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
 * @note 仅在已起飞且快照代际仍有效时提交零指令，提交期间持有代际锁。
 *       可由工作线程调用，此处不等待线程退出，最终清理由 stop() 完成。
 */
void RuntimeSupervisor::Impl::set_fault(const std::string& message) {
    if (!fault_initiated_.exchange(true)) {
        set_error(message);
        const auto state = latest_state();
        if (command_sink_ != nullptr && state.has_value() &&
            state->launch.phase == domain::LaunchPhase::launched) {
            generation_coordinator_->with_generation(
                [&](std::uint64_t active_generation) {
                    if (active_generation == state->launch.generation) {
                        // 运行时故障时尽力清零，避免下位机继续保持上一条非零指令。
                        command_sink_->try_submit(detail::make_neutral_command(
                            state->time, state->launch.generation, true, false));
                    }
                });
        }
        faulted_.store(true, std::memory_order_release);
    }
    request_cancellation(false);
    frame_pipeline_->close_queue();
    output_dispatcher_->close_queue();
}

// 公开接口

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
hard_sync::HardSyncDiagnostics RuntimeSupervisor::hard_sync_diagnostics() const noexcept {
    return impl_->hard_sync_diagnostics();
}

}  // namespace mosas::runtime
