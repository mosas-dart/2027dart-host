#include "frame_pipeline.hpp"

#include "imu_pipeline.hpp"
#include "output_dispatcher.hpp"
#include "launch_generation_coordinator.hpp"
#include "runtime_value_helpers.hpp"

#include <mosas/runtime/clock.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace mosas::runtime {
namespace {

const char* camera_timestamp_source_name(CameraTimestampSource source) {
    switch (source) {
        case CameraTimestampSource::sdk_monotonic:
            return "sdk_monotonic";
        case CameraTimestampSource::sdk_realtime_converted:
            return "sdk_realtime_converted";
        case CameraTimestampSource::simulation:
            return "simulation";
        case CameraTimestampSource::hardware_sync:
            return "hardware_sync";
        case CameraTimestampSource::unknown:
        default:
            return "unknown";
    }
}

std::string
format_imu_source_diagnostics(const ImuSourceDiagnostics& diagnostics) {
    if (!diagnostics.available) {
        return "imu_source_diagnostics=unavailable";
    }

    std::ostringstream message;
    message << "imu_source={pending_bytes=";
    if (diagnostics.pending_bytes_valid) {
        message << diagnostics.pending_bytes
                << ", pending_frames=" << diagnostics.pending_frame_count;
    } else {
        message << "N/A, pending_frames=N/A";
    }
    message << ", buffered_bytes=" << diagnostics.buffered_bytes
            << ", latest_sample_timestamp_ns="
            << diagnostics.latest_sample_timestamp_ns
            << ", delivered_frames=" << diagnostics.delivered_sample_count
            << ", parse_error_count=" << diagnostics.parse_error_count
            << ", backlog_event_count=" << diagnostics.backlog_event_count
            << ", received_chunks=" << diagnostics.received_chunk_count
            << ", dropped_chunks=" << diagnostics.dropped_chunk_count
            << ", sequence_gaps=" << diagnostics.sequence_gap_count
            << ", crc_errors=" << diagnostics.crc_error_count
            << ", dropped_samples=" << diagnostics.dropped_sample_count
            << ", queued_chunks=" << diagnostics.queued_chunk_count << '/'
            << diagnostics.chunk_queue_capacity << ", realtime_priority="
            << (diagnostics.receive_realtime_priority_applied ? "applied"
                                                              : "not_applied")
            << ", priority_error="
            << (diagnostics.receive_priority_error ? "true" : "false") << "}";
    return message.str();
}

/**
 * @brief 将导航系 LOS 方向投影成 CSV 与画面共用的仰角、方位角。
 * @param direction 曝光时刻的导航系观测或滤波方向，不能传入镖体系方向。
 * @param overlay 写入角度和有效位；无效方向或仰角极点不伪造方位角。
 */
void set_inertial_los_overlay(const domain::DirectionNavigationUnit& direction,
                              domain::GuidanceOverlay& overlay) noexcept {
    overlay.line_of_sight_valid = false;
    overlay.line_of_sight_q_y = {};
    overlay.line_of_sight_q_z = {};
    if (!std::isfinite(direction.x) || !std::isfinite(direction.y) ||
        !std::isfinite(direction.z)) {
        return;
    }
    const double horizontal = std::hypot(direction.x, direction.z);
    const double norm = std::hypot(horizontal, direction.y);
    if (!std::isfinite(norm) || norm < 1e-12 || horizontal < 1e-6 * norm) {
        return;
    }
    overlay.line_of_sight_valid = true;
    overlay.line_of_sight_q_y.value = std::atan2(direction.y, horizontal);
    overlay.line_of_sight_q_z.value = std::atan2(direction.z, direction.x);
}

} // namespace

FramePipeline::FramePipeline(
    std::unique_ptr<CameraSource> camera_source,
    std::unique_ptr<ports::IVisionDetector> vision_detector,
    std::unique_ptr<ports::ILosEstimator> los_estimator,
    std::unique_ptr<ports::ILosRateFilter> los_rate_filter,
    std::unique_ptr<ports::IGuidanceLaw> guidance_law,
    RuntimeSupervisorConfig config, ImuPipeline& imu_pipeline,
    CommandSink& command_sink,
    LaunchGenerationCoordinator& generation_coordinator,
    OutputDispatcher& output_dispatcher, FramePipelineCallbacks callbacks)
    : camera_source_(std::move(camera_source)),
      vision_detector_(std::move(vision_detector)),
      los_estimator_(std::move(los_estimator)),
      los_rate_filter_(std::move(los_rate_filter)),
      guidance_law_(std::move(guidance_law)), config_(std::move(config)),
      imu_pipeline_(imu_pipeline),
      hard_sync_engine_(imu_pipeline_.hard_sync_engine()),
      command_sink_(command_sink),
      generation_coordinator_(generation_coordinator),
      output_dispatcher_(output_dispatcher), callbacks_(std::move(callbacks)),
      capture_queue_(config_.capture_queue_capacity) {}

FramePipeline::~FramePipeline() = default;

bool FramePipeline::valid() const noexcept {
    return camera_source_ != nullptr && vision_detector_ != nullptr &&
           los_estimator_ != nullptr && los_rate_filter_ != nullptr &&
           guidance_law_ != nullptr && hard_sync_engine_ != nullptr;
}

SourceResult FramePipeline::configure_source() {
    if (camera_source_ == nullptr) {
        return {SourceStatus::fatal, "camera source is null"};
    }
    return camera_source_->configure(config_.camera_capture);
}

void FramePipeline::reset() noexcept {
    capture_queue_.reset();
    if (vision_detector_ != nullptr) {
        vision_detector_->reset();
    }
    if (los_rate_filter_ != nullptr) {
        los_rate_filter_->reset();
    }
}

void FramePipeline::start_workers() {
    if (capture_thread_.joinable() || processing_thread_.joinable()) {
        throw std::logic_error("frame pipeline workers are already running");
    }
    capture_thread_ = std::thread(&FramePipeline::capture_worker, this);
    processing_thread_ = std::thread(&FramePipeline::processing_worker, this);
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

void FramePipeline::close_queue() noexcept { capture_queue_.close(); }

void FramePipeline::join_processing_worker() noexcept {
    if (processing_thread_.joinable()) {
        processing_thread_.join();
    }
}

double FramePipeline::processing_fps() const {
    return processing_fps_meter_.snapshot();
}

RuntimeStatistics FramePipeline::statistics() const {
    double capture_fps = capture_fps_meter_.snapshot();
    if (camera_source_ != nullptr) {
        const double source_capture_fps = camera_source_->capture_fps();
        if (std::isfinite(source_capture_fps) && source_capture_fps > 0.0) {
            capture_fps = source_capture_fps;
        }
    }
    return {capture_fps, processing_fps_meter_.snapshot(), 0.0};
}

RuntimeTiming FramePipeline::timing() const {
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
    RuntimeTiming result{};
    result.capture = to_stage(capture_timing_);
    result.capture_queue_wait = to_stage(capture_queue_wait_timing_);
    result.capture_queue_delay = to_stage(capture_queue_delay_timing_);
    result.prepare = to_stage(prepare_timing_);
    result.vision = to_stage(vision_timing_);
    result.line_of_sight = to_stage(line_of_sight_timing_);
    result.guidance = to_stage(guidance_timing_);
    result.command = to_stage(command_timing_);
    result.processing_total = to_stage(processing_total_timing_);
    result.capture_queue_dropped = capture_queue_.dropped_count();
    return result;
}

void FramePipeline::record_timing(
    TimingStage stage, std::chrono::steady_clock::duration duration) noexcept {
    const auto duration_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
    if (duration_ns < 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(timing_mutex_);
    TimingAccumulator* accumulator = nullptr;
    switch (stage) {
        case TimingStage::capture:
            accumulator = &capture_timing_;
            break;
        case TimingStage::capture_queue_wait:
            accumulator = &capture_queue_wait_timing_;
            break;
        case TimingStage::capture_queue_delay:
            accumulator = &capture_queue_delay_timing_;
            break;
        case TimingStage::prepare:
            accumulator = &prepare_timing_;
            break;
        case TimingStage::vision:
            accumulator = &vision_timing_;
            break;
        case TimingStage::line_of_sight:
            accumulator = &line_of_sight_timing_;
            break;
        case TimingStage::guidance:
            accumulator = &guidance_timing_;
            break;
        case TimingStage::command:
            accumulator = &command_timing_;
            break;
        case TimingStage::processing_total:
            accumulator = &processing_total_timing_;
            break;
    }
    accumulator->distribution.record_ns(
        static_cast<std::uint64_t>(duration_ns));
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

void FramePipeline::log(const std::string& message) const {
    if (callbacks_.log) {
        callbacks_.log(message);
    }
}

void FramePipeline::capture_worker() noexcept {
    try {
        std::uint64_t next_frame_id = 0;
        while (!callbacks_.stop_requested()) {
            CameraFrame frame{};
            const auto capture_started = std::chrono::steady_clock::now();
            const SourceResult source_result = camera_source_->capture(&frame);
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
                    report_fault(detail::format_source_error(
                        "camera source", "capture", source_result));
                    return;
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
            const bool hardware_trigger =
                config_.camera_capture.mode == CameraCaptureMode::hardware_trigger;
            if ((!hardware_trigger && frame.timestamp_ns < 0) || !frame.image.is_valid() ||
                (hardware_trigger && !frame.trigger_event)) {
                report_fault(
                    "camera source capture returned ok with invalid frame");
                return;
            }
            const auto capture_time = hardware_trigger ? domain::SensorTime{} :
                detail::resolve_sensor_time(frame.timestamp_ns, frame.sensor_time);
            if (!hardware_trigger &&
                ((frame.timestamp_source == CameraTimestampSource::simulation) !=
                 (capture_time.source == domain::TimestampSource::simulation))) {
                report_fault("camera simulation label and sensor metadata disagree");
                return;
            }
            frame.source_frame_id = next_frame_id++;
            if (!hardware_trigger && frame.received_timestamp_ns >= 0 &&
                frame.timestamp_source != CameraTimestampSource::unknown &&
                !validate_camera_timestamp(
                    frame.timestamp_ns, frame.received_timestamp_ns, -1,
                    config_.max_camera_future_ns, config_.max_camera_age_ns)) {
                const bool timestamp_is_future =
                    frame.timestamp_ns > frame.received_timestamp_ns;
                const TimestampNs timestamp_delta_ns =
                    timestamp_is_future
                        ? frame.timestamp_ns - frame.received_timestamp_ns
                        : frame.received_timestamp_ns - frame.timestamp_ns;
                std::ostringstream message;
                message << "camera source returned an invalid capture timestamp"
                        << " (source="
                        << camera_timestamp_source_name(frame.timestamp_source)
                        << ", capture_timestamp_ns=" << frame.timestamp_ns
                        << ", received_timestamp_ns="
                        << frame.received_timestamp_ns << ", "
                        << (timestamp_is_future ? "future_ns=" : "age_ns=")
                        << timestamp_delta_ns
                        << ", max_future_ns=" << config_.max_camera_future_ns
                        << ", max_age_ns=" << config_.max_camera_age_ns << ')';
                report_fault(message.str());
                return;
            }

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
        bool has_frame_timestamp = false;
        TimestampNs previous_frame_timestamp_ns = 0;
        std::optional<std::uint64_t> rate_generation;
        const auto reset_rate_segment = [this, &has_frame_timestamp] {
            // 无有效观测时只中断 LOS 角状态；完整 reset 留给新会话，避免距离回跳。
            los_rate_filter_->update({});
            has_frame_timestamp = false;
        };
        std::uint64_t imu_match_failure_count = 0;
        bool imu_match_failure_active = false;
        std::chrono::steady_clock::time_point next_imu_match_log{};
        std::uint64_t output_diagnostic_count = 0;
        std::chrono::steady_clock::time_point next_output_diagnostic_log{};
        std::optional<std::uint64_t> initialized_generation;
        std::chrono::steady_clock::time_point next_initialization_log{};

        const auto log_output_diagnostic =
            [this, &output_diagnostic_count, &next_output_diagnostic_log](
                const std::string& reason, const std::string& details) {
                ++output_diagnostic_count;
                const auto now = std::chrono::steady_clock::now();
                if (now >= next_output_diagnostic_log) {
                    std::ostringstream message;
                    message << "警告: 视觉/引导输出存在 N/A(累计 "
                            << output_diagnostic_count
                            << " 次): 原因=" << reason << ", " << details;
                    log(message.str());
                    next_output_diagnostic_log = now + std::chrono::seconds(1);
                }
            };

        const auto enqueue_result = [this](ProcessedFrame result) {
            return output_dispatcher_.enqueue(std::move(result));
        };

        ProcessedFrame result{};
        const auto submit_neutral_command =
            [this, &result](TimestampNs timestamp_ns,
                   std::optional<std::uint64_t> launch_generation =
                       std::nullopt) {
                if (!launch_generation.has_value()) {
                    const auto state = imu_pipeline_.latest_state();
                    if (!state.has_value() ||
                        state->launch.phase != domain::LaunchPhase::launched ||
                        timestamp_ns < state->launch.transition_time.monotonic_ns) {
                        // 历史图像可能早于最新 IMU 的触发确认，不能借用未来状态下发。
                        return true;
                    }
                    launch_generation = state->launch.generation;
                }

                bool generation_is_current = false;
                bool sent = true;
                generation_coordinator_.with_generation(
                    [&](std::uint64_t active_generation) {
                        generation_is_current =
                            active_generation == *launch_generation;
                        if (generation_is_current &&
                            !callbacks_.stop_requested() &&
                            !callbacks_.faulted()) {
                            // 此路径仅在所选判据已触发后提交；零过载不清除状态标志。
                            auto neutral = detail::make_neutral_command(
                                detail::resolve_sensor_time(timestamp_ns, result.frame.sensor_time),
                                *launch_generation, true, result.vision_detection.observation.valid);
                            neutral.source_frame_id = result.frame.source_frame_id;
                            neutral.invalid_reason = result.guidance.invalid_reason;
                            result.pending_command_emission = command_sink_.track_emission(neutral);
                            sent = command_sink_.try_submit(neutral);
                        }
                    });
                if (generation_is_current && !sent) {
                    report_fault("guidance command submit failed");
                    return false;
                }
                return true;
            };

        QueuedCameraFrame queued_frame{};
        while (true) {
            const auto queue_wait_started = std::chrono::steady_clock::now();
            if (!capture_queue_.pop(&queued_frame)) {
                break;
            }
            const auto dequeued_at = std::chrono::steady_clock::now();
            record_timing(TimingStage::capture_queue_wait,
                          dequeued_at - queue_wait_started);
            record_timing(TimingStage::capture_queue_delay,
                          dequeued_at - queued_frame.enqueued_at);
            result.frame = std::move(queued_frame.frame);
            queued_frame = QueuedCameraFrame{};
            if (callbacks_.stop_requested()) {
                break;
            }
            const auto acquisition = imu_pipeline_.acquisition_state();
            if (!acquisition.ready || (camera_source_->uses_sequence_time() &&
                result.frame.acquisition_epoch != acquisition.epoch)) {
                reset_rate_segment();
                result = ProcessedFrame{};
                continue;
            }
            hard_sync::CameraTriggerEvent trigger_event;
            const bool hardware_trigger =
                config_.camera_capture.mode == CameraCaptureMode::hardware_trigger;
            if (hardware_trigger) {
                trigger_event = *result.frame.trigger_event;
            } else {
                trigger_event.capture_time = detail::resolve_sensor_time(
                    result.frame.timestamp_ns, result.frame.sensor_time);
            }
            const auto aligned = hard_sync_engine_->align_camera_frame(trigger_event);
            if (hardware_trigger) {
                if (!aligned.time.is_valid()) {
                    const auto now = std::chrono::steady_clock::now();
                    if (now >= next_imu_match_log) {
                        log("硬同步时间不可用，丢弃图像：状态=" +
                            std::to_string(static_cast<int>(aligned.status)));
                        next_imu_match_log = now + std::chrono::seconds(1);
                    }
                    reset_rate_segment();
                    result = ProcessedFrame{};
                    continue;
                }
                result.frame.timestamp_ns = aligned.time.monotonic_ns;
                result.frame.sensor_time = aligned.time;
                result.frame.timestamp_source = CameraTimestampSource::hardware_sync;
                if (!validate_camera_timestamp(result.frame.timestamp_ns,
                        result.frame.received_timestamp_ns, -1,
                        config_.max_camera_future_ns, config_.max_camera_age_ns)) {
                    report_fault("hard sync returned an invalid exposure timestamp");
                    return;
                }
            }
            const auto processing_started = std::chrono::steady_clock::now();
            const auto prepare_started = std::chrono::steady_clock::now();
            const SourceResult prepare_result =
                camera_source_->prepare(&result.frame);
            if (prepare_result.status == SourceStatus::ok) {
                record_timing(TimingStage::prepare,
                              std::chrono::steady_clock::now() -
                                  prepare_started);
            }
            if (prepare_result.status != SourceStatus::ok) {
                if (prepare_result.status == SourceStatus::timeout) {
                    reset_rate_segment();
                    if (!submit_neutral_command(result.frame.timestamp_ns)) {
                        return;
                    }
                    result = ProcessedFrame{};
                    continue;
                }
                if (prepare_result.status == SourceStatus::cancelled &&
                    callbacks_.stop_requested()) {
                    return;
                }
                report_fault(detail::format_source_error(
                    "camera source", "prepare", prepare_result));
                return;
            }
            const auto enqueue_processed_frame =
                [this, &result, &enqueue_result, processing_started] {
                    // 距离独立于角速率有效位：角度建基准帧也显示当前补偿距离，无效观测不残留旧值。
                    const auto rate_sample = los_rate_filter_->sample();
                    result.overlay.lever_arm_distance_valid = rate_sample.lever_arm_distance_valid;
                    result.overlay.lever_arm_distance_m = rate_sample.lever_arm_distance_m;
                    processing_fps_meter_.record();
                    record_timing(TimingStage::processing_total,
                                  std::chrono::steady_clock::now() -
                                      processing_started);
                    return enqueue_result(std::move(result));
                };
            const TimestampNs timestamp_ns = result.frame.timestamp_ns;
            const domain::SensorTime frame_time =
                detail::resolve_sensor_time(timestamp_ns, result.frame.sensor_time);
            result.vision_detection = {};
            result.vision_detection.observation.source_frame_id =
                result.frame.source_frame_id;
            result.vision_detection.observation.time = frame_time;
            result.vision_detection.observation.reason =
                domain::ObservationReason::not_found;
            result.flight_state = {};
            result.flight_state.time = frame_time;
            result.flight_state.imu_sample.time = frame_time;
            result.guidance = {};
            result.guidance.command.source_frame_id =
                result.frame.source_frame_id;
            result.guidance.command.source_time = frame_time;
            const auto mark_guidance_invalid =
                [&result](domain::GuidanceInvalidReason reason) {
                    result.guidance.valid = false;
                    result.guidance.invalid_reason = reason;
                    result.guidance.command.valid = false;
                    result.guidance.command.invalid_reason = reason;
                };
            mark_guidance_invalid(domain::GuidanceInvalidReason::stale_input);
            result.overlay = {};

            if ((has_frame_timestamp &&
                 timestamp_ns <= previous_frame_timestamp_ns)) {
                std::ostringstream details;
                details << "camera_timestamp_ns=" << timestamp_ns
                        << ", previous_camera_timestamp_ns="
                        << previous_frame_timestamp_ns;
                log_output_diagnostic("相机帧时间戳不递增", details.str());
                reset_rate_segment();
                if (!submit_neutral_command(timestamp_ns)) {
                    return;
                }
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }

            if (aligned.status == hard_sync::AlignStatus::discarded_pre_trigger_dirty_frame) {
                reset_rate_segment();
                result = ProcessedFrame{};
                continue;
            }

            if (aligned.status == hard_sync::AlignStatus::attitude_not_initialized) {
                if (initialized_generation.has_value()) {
                    log_output_diagnostic("姿态历史无法匹配相机曝光时刻",
                                          "camera_timestamp_ns=" + std::to_string(timestamp_ns));
                } else {
                    const auto now = std::chrono::steady_clock::now();
                    if (now >= next_initialization_log) {
                        log("等待 IMU 静止初始化，请保持设备静止；视觉/引导输出暂为 N/A");
                        next_initialization_log = now + std::chrono::seconds(1);
                    }
                }
                reset_rate_segment();
                mark_guidance_invalid(
                    domain::GuidanceInvalidReason::invalid_attitude);
                if (!submit_neutral_command(timestamp_ns)) {
                    return;
                }
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }

            if (aligned.status != hard_sync::AlignStatus::ok) {
                const auto latest = imu_pipeline_.latest_state();
                if (latest.has_value() && latest->time.monotonic_ns > timestamp_ns) {
                    log_output_diagnostic("姿态历史无法匹配相机曝光时刻",
                                          "camera_timestamp_ns=" + std::to_string(timestamp_ns));
                } else {
                    ++imu_match_failure_count;
                    const auto now = std::chrono::steady_clock::now();
                    if (now >= next_imu_match_log) {
                        std::ostringstream message;
                        message << "警告: 相机帧无法匹配可用 IMU 状态(累计 "
                                << imu_match_failure_count
                                << " 次): 状态=" << static_cast<int>(aligned.status)
                                << ", camera_timestamp_ns=" << timestamp_ns
                                << ", matched_trig_seq=" << aligned.matched_trig_seq
                                << ", "
                                << format_imu_source_diagnostics(
                                       imu_pipeline_.diagnostics())
                                << "；视觉/引导 overlay 将保持 N/A";
                        log(message.str());
                        next_imu_match_log = now + std::chrono::seconds(1);
                    }
                    imu_match_failure_active = true;
                }
                reset_rate_segment();
                mark_guidance_invalid(
                    domain::GuidanceInvalidReason::stale_input);
                if (!submit_neutral_command(timestamp_ns)) {
                    return;
                }
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }

            if (imu_match_failure_active) {
                const auto now = std::chrono::steady_clock::now();
                if (now >= next_imu_match_log) {
                    std::ostringstream message;
                    message << "IMU 角速度插值匹配已恢复: camera_timestamp_ns="
                            << timestamp_ns
                            << ", matched_trig_seq=" << aligned.matched_trig_seq
                            << ", trig_imu_seq=" << aligned.trig_imu_seq;
                    log(message.str());
                    next_imu_match_log = now + std::chrono::seconds(1);
                }
                imu_match_failure_active = false;
            }

            const auto current_generation = generation_coordinator_.current();
            if (!initialized_generation.has_value() ||
                *initialized_generation != current_generation) {
                log("IMU 静止初始化完成: camera_timestamp_ns=" +
                    std::to_string(timestamp_ns));
                initialized_generation = current_generation;
            }

            if (rate_generation.has_value() &&
                *rate_generation != current_generation) {
                reset_rate_segment();
            }
            rate_generation = current_generation;

            const bool is_launched =
                (aligned.mode == hard_sync::AttitudeMode::dynamic_integration);

            const auto& m = aligned.r_w_from_b;
            const double horizontal = std::hypot(m[0], m[6]);
            const double pitch_rad = std::atan2(m[3], horizontal);
            const double roll_rad =
                (horizontal < 1e-12) ? std::atan2(m[7], m[8]) : std::atan2(-m[5], m[4]);

            result.flight_state.time = frame_time;
            result.flight_state.imu_sample.time = frame_time;
            result.flight_state.imu_sample.angular_velocity = {
                aligned.gyro_unbiased_rad_s.x,
                aligned.gyro_unbiased_rad_s.y,
                aligned.gyro_unbiased_rad_s.z};
            result.flight_state.attitude.time = frame_time;
            result.flight_state.attitude.navigation_from_dart =
                domain::Rotation3<domain::NavigationFrameTag, domain::DartFrameTag>(
                    aligned.r_w_from_b);
            result.flight_state.attitude.pitch_rad.value = pitch_rad;
            result.flight_state.attitude.roll_rad.value = roll_rad;
            result.flight_state.attitude.corrected_angular_velocity =
                result.flight_state.imu_sample.angular_velocity;
            result.flight_state.attitude.valid = true;
            result.flight_state.speed_mps.value = aligned.speed_mps;
            result.flight_state.launch.phase =
                is_launched ? domain::LaunchPhase::launched
                            : domain::LaunchPhase::pre_launch;
            result.flight_state.launch.transition_time =
                aligned.launch_transition_time_ns >= 0
                    ? (frame_time.source == domain::TimestampSource::simulation
                           ? domain::make_simulation_time(
                                 aligned.launch_transition_time_ns)
                           : detail::make_monotonic_time(
                                 aligned.launch_transition_time_ns))
                    : domain::SensorTime{};
            result.flight_state.launch.generation = current_generation;
            result.flight_state.launch.reason =
                is_launched ? domain::LaunchReason::threshold_confirmed
                            : domain::LaunchReason::not_started;
            result.overlay.attitude_valid = true;
            result.overlay.attitude_pitch.value = pitch_rad;
            result.overlay.attitude_roll.value = roll_rad;
            result.overlay.launch_phase = result.flight_state.launch.phase;

            const auto vision_started = std::chrono::steady_clock::now();
            result.vision_detection = vision_detector_->detect(
                result.frame.image.view(), result.frame.source_frame_id,
                frame_time);
            result.vision_detection.observation.source_frame_id =
                result.frame.source_frame_id;
            result.vision_detection.observation.time = frame_time;
            record_timing(TimingStage::vision,
                          std::chrono::steady_clock::now() - vision_started);
            if (!result.vision_detection.observation.valid) {
                const bool missing = result.vision_detection.observation.reason == domain::ObservationReason::not_found;
                mark_guidance_invalid(missing ? domain::GuidanceInvalidReason::no_target
                                              : domain::GuidanceInvalidReason::stale_input);
                reset_rate_segment();
                // 健康未检出不刷新邮箱；图像/观测异常仍必须覆盖旧控制量。
                if (!missing && is_launched &&
                    !submit_neutral_command(timestamp_ns, current_generation)) return;
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }

            const auto line_of_sight_started = std::chrono::steady_clock::now();
            const domain::DartLineOfSight line_of_sight = los_estimator_->estimate(
                result.vision_detection, config_.camera_intrinsics,
                config_.dart_from_camera);
            record_timing(TimingStage::line_of_sight,
                          std::chrono::steady_clock::now() -
                              line_of_sight_started);
            if (!line_of_sight.valid) {
                mark_guidance_invalid(
                    domain::GuidanceInvalidReason::invalid_los);
                const std::string details =
                    "camera_timestamp_ns=" + std::to_string(timestamp_ns);
                log_output_diagnostic("视线向量计算无效", details);
                reset_rate_segment();
                if (is_launched &&
                    !submit_neutral_command(
                        timestamp_ns, current_generation)) {
                    return;
                }
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }
            // 触发前及建基准帧直接旋转观测向量，仅在显示端提取导航系角度。
            set_inertial_los_overlay(
                result.flight_state.attitude.navigation_from_dart.apply(line_of_sight.direction),
                result.overlay);

            if (!is_launched) {
                // 触发前图像仍可识别目标，但不建立飞行滤波状态或计算制导。
                mark_guidance_invalid(
                    domain::GuidanceInvalidReason::launch_not_confirmed);
                reset_rate_segment();
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }

            if (!has_frame_timestamp) {
                // 只重建角度基准；距离使用实际曝光时间，跨越丢帧继续积分，不使用占位 dt。
                const auto initial_rate = los_rate_filter_->update(
                    {line_of_sight, result.flight_state.attitude, 1.0,
                     current_generation, result.flight_state.speed_mps});
                mark_guidance_invalid(
                    domain::GuidanceInvalidReason::invalid_rate);
                if (!initial_rate.valid) {
                    std::ostringstream details;
                    details << "camera_timestamp_ns=" << timestamp_ns
                            << ", dt_seconds=1.0";
                    log_output_diagnostic("首帧视线角速度暂不可用",
                                          details.str());
                }
                previous_frame_timestamp_ns = timestamp_ns;
                has_frame_timestamp = true;
                if (!submit_neutral_command(
                        timestamp_ns, current_generation)) {
                    return;
                }
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }

            const TimestampNs previous_timestamp_ns =
                previous_frame_timestamp_ns;
            const double dt_seconds =
                static_cast<double>(timestamp_ns - previous_timestamp_ns) *
                1e-9;
            if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0) {
                mark_guidance_invalid(
                    domain::GuidanceInvalidReason::invalid_rate);
                std::ostringstream details;
                details << "camera_timestamp_ns=" << timestamp_ns
                        << ", previous_camera_timestamp_ns="
                        << previous_timestamp_ns
                        << ", dt_seconds=" << dt_seconds;
                log_output_diagnostic("视线角速度时间步长无效", details.str());
                reset_rate_segment();
                if (!submit_neutral_command(
                        timestamp_ns, current_generation)) {
                    return;
                }
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }
            previous_frame_timestamp_ns = timestamp_ns;

            const auto rate = los_rate_filter_->update(
                {line_of_sight, result.flight_state.attitude, dt_seconds,
                 current_generation, result.flight_state.speed_mps});
            if (!rate.valid) {
                mark_guidance_invalid(
                    domain::GuidanceInvalidReason::invalid_rate);
                std::ostringstream details;
                details << "camera_timestamp_ns=" << timestamp_ns
                        << ", dt_seconds=" << dt_seconds;
                log_output_diagnostic("视线角速度暂不可用", details.str());
                if (!submit_neutral_command(
                        timestamp_ns, current_generation)) {
                    return;
                }
                if (!enqueue_processed_frame()) {
                    return;
                }
                result = ProcessedFrame{};
                continue;
            }
            // 有效滤波帧的角度与角速率来自同一状态，保留杆臂修正，不显示原始机体角。
            set_inertial_los_overlay(
                rate.vector.valid ? rate.vector.direction : domain::DirectionNavigationUnit{},
                result.overlay);
            result.overlay.line_of_sight_rate_valid = rate.angular_velocity.valid;
            result.overlay.line_of_sight_rate_q_y = rate.angular_velocity.q_y;
            result.overlay.line_of_sight_rate_q_z = rate.angular_velocity.q_z;

            domain::GuidanceInput guidance_input{};
            guidance_input.source_frame_id = result.frame.source_frame_id;
            guidance_input.time = frame_time;
            guidance_input.vector_los = rate.vector;
            guidance_input.speed_mps = result.flight_state.speed_mps;
            const auto guidance_started = std::chrono::steady_clock::now();
            result.guidance = guidance_law_->calculate(guidance_input);
            result.guidance.command.generation = current_generation;
            result.guidance.command.source_frame_id =
                result.frame.source_frame_id;
            result.guidance.command.source_time = frame_time;
            result.guidance.command.launched = is_launched;
            result.guidance.command.target_found =
                result.vision_detection.observation.valid;
            if (result.guidance.valid) {
                result.guidance.invalid_reason =
                    domain::GuidanceInvalidReason::none;
            } else if (result.guidance.invalid_reason ==
                       domain::GuidanceInvalidReason::none) {
                result.guidance.invalid_reason =
                    domain::GuidanceInvalidReason::algorithm_rejected;
            }
            result.guidance.command.valid = result.guidance.valid;
            result.guidance.command.invalid_reason =
                result.guidance.invalid_reason;
            record_timing(TimingStage::guidance,
                          std::chrono::steady_clock::now() - guidance_started);
            if (!result.guidance.valid) {
                std::ostringstream details;
                details << "camera_timestamp_ns=" << timestamp_ns
                        << ", matched_trig_seq=" << aligned.matched_trig_seq
                        << ", trig_imu_seq=" << aligned.trig_imu_seq;
                log_output_diagnostic("制导算法输出无效", details.str());
            }
            if (!result.guidance.valid &&
                !submit_neutral_command(timestamp_ns, current_generation)) {
                return;
            }
            if (result.guidance.valid &&
                !callbacks_.faulted() && !callbacks_.stop_requested()) {
                const auto command_started = std::chrono::steady_clock::now();
                bool generation_is_current = false;
                bool sent = true;
                generation_coordinator_.with_generation(
                    [&](std::uint64_t active_generation) {
                        generation_is_current =
                            active_generation == current_generation;
                        if (generation_is_current &&
                            !callbacks_.stop_requested()) {
                            result.pending_command_emission = command_sink_.track_emission(result.guidance.command);
                            sent = command_sink_.try_submit(
                                result.guidance.command);
                        }
                    });
                record_timing(TimingStage::command,
                              std::chrono::steady_clock::now() -
                                  command_started);
                if (generation_is_current && !sent) {
                    report_fault("guidance command submit failed");
                    return;
                }
            }
            if (!enqueue_processed_frame()) {
                return;
            }
            result = ProcessedFrame{};
        }
    } catch (const std::exception& exception) {
        report_fault(exception.what());
    } catch (...) {
        report_fault("unknown exception in processing worker");
    }
}

} // namespace mosas::runtime
