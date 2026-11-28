#include "output_dispatcher.hpp"

#include <mosas/runtime/command_output.hpp>

#include <algorithm>
#include <atomic>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace mosas::runtime {
namespace {

struct QueuedProcessedFrame {
    ProcessedFrame frame;
    std::chrono::steady_clock::time_point enqueued_at{};
};

enum class FrameOutputKind {
    video,
    telemetry,
    visualization,
};

struct FrameOutputHandlers {
    std::function<bool()> start;
    std::function<void()> reset;
    std::function<bool(const ProcessedFrame&)> process;
    std::function<bool(std::uint64_t)> finish_window;
    std::function<void()> cancel;
    std::function<void()> stop;
    std::function<std::string()> last_error;
};

}  // namespace

class OutputFrameWorker final {
public:
    OutputFrameWorker(FrameOutputKind kind, std::size_t queue_capacity,
                      bool primary, FrameOutputHandlers handlers,
                      OutputDispatcherCallbacks callbacks)
        : kind_(kind), queue_(queue_capacity), primary_(primary),
          handlers_(std::move(handlers)), callbacks_(std::move(callbacks)) {}

    OutputFrameWorker(const OutputFrameWorker&) = delete;
    OutputFrameWorker& operator=(const OutputFrameWorker&) = delete;

    void reset() noexcept {
        queue_.reset();
        finishing_generation_.reset();
        cancelled_.store(false, std::memory_order_release);
        accepted_count_.store(0, std::memory_order_relaxed);
        failure_count_.store(0, std::memory_order_relaxed);
        previous_dropped_count_.store(0, std::memory_order_relaxed);
        healthy_.store(true, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(error_mutex_);
            last_error_.clear();
        }
        sink_stopped_ = false;
        try {
            if (handlers_.reset) {
                handlers_.reset();
            }
        } catch (...) {
            set_failure("failed to reset frame output sink", false);
        }
    }

    bool start() {
        if (worker_.joinable()) {
            throw std::logic_error("frame output worker is already running");
        }
        if (handlers_.start && !handlers_.start()) {
            set_failure(read_sink_error(), false);
            return false;
        }
        worker_ = std::thread(&OutputFrameWorker::worker_loop, this);
        return true;
    }

    void finish_window(std::uint64_t generation) {
        // close/pop 的互斥锁同步保证 worker 在排空后看到该代际；生产者已暂停。
        finishing_generation_ = generation;
        queue_.close();
    }

    void resume() {
        join();
        previous_dropped_count_.fetch_add(queue_.dropped_count(), std::memory_order_relaxed);
        queue_.reset();
        finishing_generation_.reset();
        worker_ = std::thread(&OutputFrameWorker::worker_loop, this);
    }

    bool enqueue(ProcessedFrame frame) {
        QueuedProcessedFrame queued;
        queued.frame = std::move(frame);
        queued.enqueued_at = std::chrono::steady_clock::now();
        if (!queue_.push(std::move(queued))) {
            return false;
        }
        accepted_count_.fetch_add(1, std::memory_order_relaxed);
        return true;
    }

    void cancel() noexcept {
        cancelled_.store(true, std::memory_order_release);
        try {
            if (handlers_.cancel) {
                handlers_.cancel();
            }
        } catch (...) {
        }
    }

    void close_queue() noexcept { queue_.close(); }

    void join() noexcept {
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    std::string stop_sink() noexcept {
        if (sink_stopped_) {
            return diagnostics().last_error;
        }
        sink_stopped_ = true;
        try {
            if (handlers_.stop) {
                handlers_.stop();
            }
        } catch (const std::exception& exception) {
            set_failure(exception.what(), false);
        } catch (...) {
            set_failure("unknown exception while stopping frame output", false);
        }
        const std::string sink_error = read_sink_error();
        if (!sink_error.empty()) {
            set_failure(sink_error, false);
        }
        return diagnostics().last_error;
    }

    SinkDiagnostics diagnostics() const {
        SinkDiagnostics result;
        result.enabled = true;
        result.healthy = healthy_.load(std::memory_order_acquire);
        result.accepted_count =
            accepted_count_.load(std::memory_order_relaxed);
        result.dropped_count = previous_dropped_count_.load(std::memory_order_relaxed) +
                               queue_.dropped_count();
        result.failure_count =
            failure_count_.load(std::memory_order_relaxed);
        result.queue_depth = queue_.size();
        result.queue_capacity = queue_.capacity();
        {
            std::lock_guard<std::mutex> lock(error_mutex_);
            result.last_error = last_error_;
        }
        return result;
    }

    FrameOutputKind kind() const noexcept { return kind_; }

private:
    void set_failure(const std::string& error, bool report) noexcept {
        if (healthy_.exchange(false, std::memory_order_acq_rel)) {
            failure_count_.fetch_add(1, std::memory_order_relaxed);
        }
        try {
            std::lock_guard<std::mutex> lock(error_mutex_);
            if (last_error_.empty()) {
                last_error_ = error.empty() ? "frame output failed" : error;
            }
        } catch (...) {
        }
        if (report && callbacks_.report_fault) {
            try {
                callbacks_.report_fault("frame output failed");
            } catch (...) {
            }
        }
    }

    std::string read_sink_error() const {
        if (!handlers_.last_error) {
            return {};
        }
        try {
            return handlers_.last_error();
        } catch (...) {
            return "failed to read frame output error";
        }
    }

    void record_timing(OutputDispatchTimingStage stage,
                       std::chrono::steady_clock::duration duration) const {
        if (callbacks_.record_timing) {
            callbacks_.record_timing(stage, duration);
        }
    }

    bool stopping() const {
        return cancelled_.load(std::memory_order_acquire) ||
               (callbacks_.stop_requested && callbacks_.stop_requested());
    }

    bool current_generation(const ProcessedFrame& frame) const {
        return !callbacks_.active_generation ||
               frame.flight_state.launch.generation == callbacks_.active_generation();
    }

    /** @brief 只在观测线程等待同帧首次发送，截止或取消时保留缺失，不借用其他帧的结果。 */
    void resolve_emission(ProcessedFrame& frame) {
        const auto receipt = std::move(frame.pending_command_emission);
        if (!receipt) return;
        const auto result = receipt->result();
        while (result.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
            if (stopping()) {
                frame.output_missing_reason = domain::GuidanceInvalidReason::output_cancelled;
                return;
            }
            if (!current_generation(frame)) {
                frame.output_missing_reason = domain::GuidanceInvalidReason::generation_mismatch;
                return;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now >= receipt->deadline()) {
                frame.output_missing_reason = domain::GuidanceInvalidReason::output_wait_timeout;
                return;
            }
            result.wait_until(std::min(receipt->deadline(), now + std::chrono::milliseconds(1)));
        }
        const auto& emitted = result.get();
        if (!emitted) {
            frame.output_missing_reason = receipt->missing_reason();
            return;
        }
        if (emitted->mapping.command.source_frame_id != frame.frame.source_frame_id ||
            emitted->mapping.command.generation != frame.flight_state.launch.generation ||
            emitted->mapping.command.source_time.monotonic_ns != frame.frame.time.monotonic_ns) {
            frame.output_missing_reason = domain::GuidanceInvalidReason::output_receipt_mismatch;
            return;
        }
        frame.command_emission = emitted;
        frame.overlay.body_overload_valid = emitted->mapping.command.valid;
        frame.overlay.body_overload = emitted->mapping.command.overload_g;
        frame.overlay.output_attitude_valid = emitted->mapping.trace.attitude.valid;
        frame.overlay.output_attitude_pitch = emitted->mapping.trace.attitude.pitch_rad;
        frame.overlay.output_attitude_roll = emitted->mapping.trace.attitude.roll_rad;
    }

    /**
     * @brief 消费本 sink 的帧队列并执行阻塞式发布/记录操作。
     * @note 队列和 worker 按 sink 独立；代际不匹配的帧被忽略，处理失败会上报运行时故障。
     */
    void worker_loop() noexcept {
        try {
            QueuedProcessedFrame queued{};
            while (true) {
                const auto queue_wait_started =
                    std::chrono::steady_clock::now();
                if (!queue_.pop(&queued)) {
                    break;
                }
                const auto dequeued_at = std::chrono::steady_clock::now();
                record_timing(OutputDispatchTimingStage::queue_wait,
                              dequeued_at - queue_wait_started);
                record_timing(OutputDispatchTimingStage::queue_delay,
                              dequeued_at - queued.enqueued_at);
                if (stopping()) break;
                if (!current_generation(queued.frame)) {
                    queued = QueuedProcessedFrame{};
                    continue;
                }
                resolve_emission(queued.frame);
                if (stopping()) break;
                if (!current_generation(queued.frame)) {
                    queued = QueuedProcessedFrame{};
                    continue;
                }

                if (callbacks_.processing_fps) {
                    queued.frame.overlay.processing_fps =
                        callbacks_.processing_fps();
                }
                const auto output_started = std::chrono::steady_clock::now();
                if (handlers_.process && !handlers_.process(queued.frame)) {
                    set_failure(read_sink_error(), true);
                    return;
                }
                record_timing(OutputDispatchTimingStage::publish,
                              std::chrono::steady_clock::now() - output_started);
                if (primary_ && callbacks_.record_published_frame) {
                    callbacks_.record_published_frame();
                }
                queued = QueuedProcessedFrame{};
            }
            if (!stopping() && finishing_generation_ && handlers_.finish_window &&
                !handlers_.finish_window(*finishing_generation_)) {
                set_failure(read_sink_error(), true);
            }
        } catch (const std::exception& exception) {
            set_failure(exception.what(), true);
        } catch (...) {
            set_failure("unknown exception in frame output worker", true);
        }
    }

    const FrameOutputKind kind_;
    common::containers::Queue<QueuedProcessedFrame> queue_;
    const bool primary_;
    FrameOutputHandlers handlers_;
    OutputDispatcherCallbacks callbacks_;
    std::thread worker_;
    std::optional<std::uint64_t> finishing_generation_;
    std::atomic<bool> cancelled_{false};
    std::atomic<std::uint64_t> accepted_count_{0};
    std::atomic<std::uint64_t> failure_count_{0};
    std::atomic<std::uint64_t> previous_dropped_count_{0};
    std::atomic<bool> healthy_{true};
    mutable std::mutex error_mutex_;
    std::string last_error_;
    bool sink_stopped_ = false;
};

namespace {

template <typename Sink>
std::shared_ptr<Sink> take_shared(std::unique_ptr<Sink> sink) {
    return std::shared_ptr<Sink>(std::move(sink));
}

}  // namespace

OutputDispatcher::OutputDispatcher(
    std::unique_ptr<IVideoRecorder> video_recorder,
    std::unique_ptr<ITelemetryRecorder> telemetry_recorder,
    std::unique_ptr<IVisualizationSink> visualization_sink,
    std::unique_ptr<IImuRecorder> imu_recorder, std::size_t queue_capacity,
    OutputDispatcherCallbacks callbacks)
    : imu_recorder_(std::move(imu_recorder)), callbacks_(std::move(callbacks)) {
    bool primary_assigned = false;
    if (video_recorder != nullptr) {
        auto owned = take_shared(std::move(video_recorder));
        IVideoRecorder* const sink = owned.get();
        frame_output_owners_.push_back(owned);
        FrameOutputHandlers handlers;
        handlers.start = [sink] { return sink->start(); };
        handlers.reset = [sink] { sink->reset(); };
        handlers.process = [sink](const ProcessedFrame& frame) {
            return sink->record(frame);
        };
        handlers.cancel = [sink] { sink->cancel(); };
        handlers.stop = [sink] { sink->stop(); };
        handlers.last_error = [sink] { return sink->last_error(); };
        handlers.finish_window = [sink](std::uint64_t generation) {
            return sink->finish_window(generation);
        };
        frame_workers_.push_back(std::make_unique<OutputFrameWorker>(
            FrameOutputKind::video, queue_capacity, !primary_assigned,
            std::move(handlers), callbacks_));
        primary_assigned = true;
    }
    if (telemetry_recorder != nullptr) {
        auto owned = take_shared(std::move(telemetry_recorder));
        ITelemetryRecorder* const sink = owned.get();
        frame_output_owners_.push_back(owned);
        FrameOutputHandlers handlers;
        handlers.start = [sink] { return sink->start(); };
        handlers.reset = [sink] { sink->reset(); };
        handlers.process = [sink](const ProcessedFrame& frame) {
            return sink->record(frame);
        };
        handlers.cancel = [sink] { sink->cancel(); };
        handlers.stop = [sink] { sink->stop(); };
        handlers.last_error = [sink] { return sink->last_error(); };
        handlers.finish_window = [sink](std::uint64_t generation) {
            return sink->finish_window(generation);
        };
        frame_workers_.push_back(std::make_unique<OutputFrameWorker>(
            FrameOutputKind::telemetry, queue_capacity, !primary_assigned,
            std::move(handlers), callbacks_));
        primary_assigned = true;
    }
    if (visualization_sink != nullptr) {
        auto owned = take_shared(std::move(visualization_sink));
        IVisualizationSink* const sink = owned.get();
        frame_output_owners_.push_back(owned);
        FrameOutputHandlers handlers;
        handlers.start = [sink] { return sink->start(); };
        handlers.reset = [sink] { sink->reset(); };
        handlers.process = [sink](const ProcessedFrame& frame) {
            return sink->publish(frame);
        };
        handlers.cancel = [sink] { sink->cancel(); };
        handlers.stop = [sink] { sink->stop(); };
        handlers.last_error = [sink] { return sink->last_error(); };
        frame_workers_.push_back(std::make_unique<OutputFrameWorker>(
            FrameOutputKind::visualization, queue_capacity, !primary_assigned,
            std::move(handlers), callbacks_));
    }
}

OutputDispatcher::~OutputDispatcher() {
    if (!sink_stopped_) {
        cancel();
    }
    close_queue();
    join();
    try {
        stop_sink();
    } catch (...) {
    }
}

void OutputDispatcher::reset() noexcept {
    sink_stopped_ = false;
    for (const auto& worker : frame_workers_) {
        worker->reset();
    }
}

void OutputDispatcher::start() {
    if (imu_recorder_ != nullptr) {
        // 保留记录器启动失败时由首个样本触发故障的既有行为；
        // ImuPipeline 会观测到非阻塞提交失败。
        imu_recorder_->start();
    }
    for (const auto& worker : frame_workers_) {
        if (!worker->start()) {
            report_fault("frame output failed");
            throw std::runtime_error("frame output failed");
        }
    }
}

bool OutputDispatcher::enqueue(ProcessedFrame snapshot) {
    bool accepted = true;
    for (std::size_t index = 0; index < frame_workers_.size(); ++index) {
        ProcessedFrame frame = index + 1 == frame_workers_.size()
                                   ? std::move(snapshot)
                                   : snapshot;
        accepted = frame_workers_[index]->enqueue(std::move(frame)) && accepted;
    }
    return accepted;
}

void OutputDispatcher::finish_recording_window(std::uint64_t generation) {
    for (const auto& worker : frame_workers_) {
        worker->finish_window(generation);
    }
}

void OutputDispatcher::resume_frame_workers() {
    for (const auto& worker : frame_workers_) {
        worker->resume();
    }
}

bool OutputDispatcher::try_record_imu_sample(
    const domain::ImuKinematicSample& sample) noexcept {
    return imu_recorder_ == nullptr || imu_recorder_->try_record(sample);
}

void OutputDispatcher::cancel() noexcept {
    for (const auto& worker : frame_workers_) {
        worker->cancel();
    }
}

void OutputDispatcher::cancel_imu_recorder() noexcept {
    if (imu_recorder_ != nullptr) {
        imu_recorder_->cancel();
    }
}

void OutputDispatcher::close_queue() noexcept {
    for (const auto& worker : frame_workers_) {
        worker->close_queue();
    }
}

void OutputDispatcher::join() noexcept {
    for (const auto& worker : frame_workers_) {
        worker->join();
    }
}

std::string OutputDispatcher::stop_sink() {
    if (sink_stopped_) {
        return {};
    }
    sink_stopped_ = true;

    std::string first_error;
    for (const auto& worker : frame_workers_) {
        const std::string error = worker->stop_sink();
        if (first_error.empty() && !error.empty()) {
            first_error = error;
        }
    }
    if (imu_recorder_ != nullptr) {
        imu_recorder_->stop();
        const std::string error = imu_recorder_->diagnostics().last_error;
        if (first_error.empty() && !error.empty()) {
            first_error = error;
        }
    }
    return first_error;
}

std::uint64_t OutputDispatcher::dropped_count() const {
    std::uint64_t total = 0;
    for (const auto& worker : frame_workers_) {
        total += worker->diagnostics().dropped_count;
    }
    return total;
}

RuntimeOutputDiagnostics OutputDispatcher::diagnostics() const {
    RuntimeOutputDiagnostics result;
    for (const auto& worker : frame_workers_) {
        const SinkDiagnostics sink_diagnostics = worker->diagnostics();
        switch (worker->kind()) {
            case FrameOutputKind::video:
                result.video = sink_diagnostics;
                break;
            case FrameOutputKind::telemetry:
                result.telemetry = sink_diagnostics;
                break;
            case FrameOutputKind::visualization:
                result.visualization = sink_diagnostics;
                break;
        }
    }
    if (imu_recorder_ != nullptr) {
        result.imu_recording = imu_recorder_->diagnostics();
    }
    return result;
}

void OutputDispatcher::report_fault(std::string message) noexcept {
    if (!callbacks_.report_fault) {
        return;
    }
    try {
        callbacks_.report_fault(std::move(message));
    } catch (...) {
    }
}

}  // namespace mosas::runtime
