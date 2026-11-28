#include "frame_pipeline.hpp"

#include "runtime_value_helpers.hpp"

#include <cmath>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <thread>
#include <utility>

namespace mosas::runtime {

FramePipeline::FramePipeline(
    std::unique_ptr<CameraSource> camera_source,
    std::unique_ptr<ports::IVisionDetector> vision_detector,
    std::unique_ptr<ports::ILosEstimator> los_estimator,
    std::unique_ptr<ports::ILosRateFilter> los_rate_filter,
    std::unique_ptr<ports::IGuidanceLaw> guidance_law,
    RuntimeSupervisorConfig config, ImuPipeline& imu_pipeline,
    CommandSink& command_sink,
    LaunchGenerationCoordinator& generation_coordinator,
    OutputDispatcher& output_dispatcher, FrameProcessingCallbacks callbacks)
    : camera_source_(std::move(camera_source)),
      callbacks_(std::move(callbacks)),
      capture_queue_(config.capture_queue_capacity),
      processor_(std::move(vision_detector), std::move(los_estimator),
                 std::move(los_rate_filter), std::move(guidance_law),
                 std::move(config), imu_pipeline, command_sink,
                 generation_coordinator, output_dispatcher, callbacks_) {}

FramePipeline::~FramePipeline() = default;

bool FramePipeline::valid() const noexcept {
    return camera_source_ != nullptr && processor_.valid();
}

SourceResult FramePipeline::configure_source() {
    if (camera_source_ == nullptr) {
        return {SourceStatus::fatal, "camera source is null"};
    }
    return camera_source_->configure();
}

void FramePipeline::reset() noexcept {
    received_frame_count_.store(0, std::memory_order_release);
    next_frame_id_ = 0;
    paused_.store(false, std::memory_order_release);
    capture_queue_.reset();
    processor_.reset_algorithms();
}

void FramePipeline::start_workers() {
    if (capture_thread_.joinable() || processing_thread_.joinable()) {
        throw std::logic_error("frame pipeline workers are already running");
    }
    paused_.store(false, std::memory_order_release);
    capture_thread_ = std::thread(&FramePipeline::capture_worker, this);
    processing_thread_ = std::thread(&FramePipeline::processing_worker, this);
}

void FramePipeline::pause_for_rearm() noexcept {
    paused_.store(true, std::memory_order_release);
    cancel_source();
    close_queue();
    join_capture_worker();
    join_processing_worker();
}

SourceResult FramePipeline::rearm_source() {
    const auto result = configure_source();
    if (result.status == SourceStatus::ok) {
        // 生产者与消费者均已退出，旧帧及上一轮设备时间基准不能跨轮。
        capture_queue_.reset();
        processor_.reset_algorithms();
    }
    return result;
}

void FramePipeline::cancel_source() noexcept {
    if (camera_source_ != nullptr) {
        camera_source_->cancel();
    }
}

void FramePipeline::join_capture_worker() noexcept {
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
}

void FramePipeline::stop_source() noexcept {
    if (camera_source_ != nullptr) {
        camera_source_->stop();
    }
}

void FramePipeline::close_queue() noexcept {
    capture_queue_.close();
}

void FramePipeline::join_processing_worker() noexcept {
    if (processing_thread_.joinable()) {
        processing_thread_.join();
    }
}

double FramePipeline::processing_fps() const {
    return processor_.processing_fps();
}

RuntimeStatistics FramePipeline::statistics() const {
    double capture_fps = capture_fps_meter_.snapshot();
    if (camera_source_ != nullptr) {
        const double source_capture_fps = camera_source_->capture_fps();
        if (std::isfinite(source_capture_fps) && source_capture_fps > 0.0) {
            capture_fps = source_capture_fps;
        }
    }
    return {capture_fps, processor_.processing_fps(), 0.0};
}

RuntimeTiming FramePipeline::timing() const {
    RuntimeTiming timing = processor_.timing();
    std::lock_guard<std::mutex> lock(timing_mutex_);
    const auto to_stage_ms = [](const TimingDistribution& distribution) {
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
    timing.capture = to_stage_ms(capture_timing_);
    timing.capture_queue_wait = to_stage_ms(capture_queue_wait_timing_);
    timing.capture_queue_delay = to_stage_ms(capture_queue_delay_timing_);
    timing.capture_queue_dropped = capture_queue_.dropped_count();
    return timing;
}

void FramePipeline::record_timing(
    TimingStage stage, std::chrono::steady_clock::duration duration) noexcept {
    const auto duration_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
    if (duration_ns < 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(timing_mutex_);
    TimingDistribution* distribution = nullptr;
    switch (stage) {
        case TimingStage::capture:
            distribution = &capture_timing_;
            break;
        case TimingStage::capture_queue_wait:
            distribution = &capture_queue_wait_timing_;
            break;
        case TimingStage::capture_queue_delay:
            distribution = &capture_queue_delay_timing_;
            break;
    }
    distribution->record_ns(static_cast<std::uint64_t>(duration_ns));
}

void FramePipeline::report_fault(std::string message) noexcept {
    if (!callbacks_.report_fault) {
        return;
    }
    try {
        callbacks_.report_fault(std::move(message));
    } catch (...) {
    }
}

void FramePipeline::capture_worker() noexcept {
    try {
        while (!callbacks_.stop_requested() && !paused_.load(std::memory_order_acquire)) {
            CameraFrame frame{};
            const auto capture_started = std::chrono::steady_clock::now();
            const SourceResult source_result = camera_source_->capture(&frame);
            if (callbacks_.stop_requested() || paused_.load(std::memory_order_acquire)) return;
            switch (source_result.status) {
                case SourceStatus::ok:
                    break;
                case SourceStatus::timeout:
                    if (!callbacks_.stop_requested()) {
                        std::this_thread::yield();
                    }
                    continue;
                case SourceStatus::cancelled:
                    if (callbacks_.stop_requested()) {
                        return;
                    }
                    /** @note 非停机触发的取消也视为采集故障。 */
                    [[fallthrough]];
                case SourceStatus::fatal:
                    report_fault(detail::format_source_error(
                        "camera source", "capture", source_result));
                    return;
                default:
                    report_fault(
                        "camera source capture returned unknown status");
                    return;
            }
            if (callbacks_.stop_requested()) {
                return;
            }
            if (!frame.image.is_valid()) {
                report_fault(
                    "camera source capture returned ok with invalid frame");
                return;
            }
            received_frame_count_.fetch_add(1, std::memory_order_release);
            frame.source_frame_id = next_frame_id_++;

            capture_fps_meter_.record();
            record_timing(TimingStage::capture,
                          std::chrono::steady_clock::now() - capture_started);

            QueuedCameraFrame queued_frame;
            queued_frame.frame = std::move(frame);
            queued_frame.enqueued_at = std::chrono::steady_clock::now();
            if (!capture_queue_.push(std::move(queued_frame))) {
                return;
            }
        }
    } catch (const std::exception& exception) {
        report_fault(exception.what());
    } catch (...) {
        report_fault("unknown exception in capture worker");
    }
}

void FramePipeline::processing_worker() noexcept {
    try {
        processor_.begin_run();
        QueuedCameraFrame queued_frame{};
        while (true) {
            const auto queue_wait_started = std::chrono::steady_clock::now();
            if (!capture_queue_.pop(&queued_frame)) {
                break;
            }
            const auto dequeued_at = std::chrono::steady_clock::now();
            /** @note wait 是处理线程等帧的耗时，delay 是帧在队列中的驻留时间。 */
            record_timing(TimingStage::capture_queue_wait,
                          dequeued_at - queue_wait_started);
            record_timing(TimingStage::capture_queue_delay,
                          dequeued_at - queued_frame.enqueued_at);

            if (callbacks_.stop_requested() || paused_.load(std::memory_order_acquire)) {
                break;
            }
            if (!processor_.process(std::move(queued_frame.frame),
                                    *camera_source_)) {
                break;
            }
            queued_frame = QueuedCameraFrame{};
        }
    } catch (const std::exception& exception) {
        report_fault(exception.what());
    } catch (...) {
        report_fault("unknown exception in processing worker");
    }
}

}  // namespace mosas::runtime
