#include <mosas/output/telemetry_csv_recorder.hpp>
#include <mosas/output/output_mapping.hpp>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <system_error>
#include <utility>

namespace mosas::output {
namespace {

constexpr char kFlightDataHeader[] =
    "frame_index,frame_timestamp_ns,frame_received_timestamp_ns,"
    "vision_found,target_x,target_y,target_width,"
    "target_height,target_area,target_center_x,target_center_y,"
    "imu_roll_rad,imu_pitch_rad,imu_yaw_rad,"
    "imu_attitude_status_code,imu_launched,los_inertial_status_code,"
    "los_inertial_q_y_rad,los_inertial_q_z_rad,los_inertial_rate_status_code,"
    "los_inertial_rate_q_y_rad_s,los_inertial_rate_q_z_rad_s,guidance_status_code,"
    "body_overload_x_g,body_overload_y_g,body_overload_z_g,"
    "command_overload_g,command_phase_rad,source_frame_id,"
    "output_present,output_status_code,output_attempt_id,output_disposition,output_attitude_timestamp_ns,output_mapping_timestamp_ns,"
    "png_compensated_pitch_rate_rad_s,body_overload_y_unlimited_g,body_overload_z_unlimited_g,generation\n";

}  // namespace

TelemetryCsvRecorder::TelemetryCsvRecorder(
    std::shared_ptr<LocalRecordingSession> session)
    : session_(std::move(session)) {
    if (session_ == nullptr) {
        set_error("local recording session is null");
    } else if (!session_->valid()) {
        set_error(session_->configuration_error());
    }
}

TelemetryCsvRecorder::~TelemetryCsvRecorder() { stop(); }

bool TelemetryCsvRecorder::start() {
    if (session_ == nullptr || !session_->valid()) {
        if (session_ != nullptr) {
            set_error(session_->configuration_error());
        }
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_.clear();
    }
    failed_ = false;
    stopped_ = false;
    cancelled_.store(false, std::memory_order_release);
    started_ = true;
    return true;
}

void TelemetryCsvRecorder::reset() noexcept {
    stop();
    if (session_ != nullptr) {
        session_->reset();
    }
    release_recording();
    buffered_rows_.clear();
    recording_frame_index_ = 0;
    recording_generation_ = 0;
    launch_window_active_ = false;
    started_ = false;
    stopped_ = false;
    cancelled_.store(false, std::memory_order_release);
    failed_ = false;
    {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_.clear();
    }
}

bool TelemetryCsvRecorder::record(const runtime::ProcessedFrame& frame) {
    if (cancelled_.load(std::memory_order_acquire)) {
        return true;
    }
    if (!started_ || stopped_ || failed_) {
        if (!started_ && !stopped_) {
            set_error("telemetry CSV recorder is not started");
        }
        return stopped_;
    }
    if (session_->config().mode == LocalRecordingMode::continuous) {
        return record_continuous(frame);
    }
    return record_launch_window(frame);
}

bool TelemetryCsvRecorder::finish_window(std::uint64_t generation) {
    if (cancelled_.load(std::memory_order_acquire)) return true;
    if (failed_) return false;
    if (session_->config().mode == LocalRecordingMode::continuous) return true;
    if (!launch_window_active_) {
        session_->mark_completed(LocalRecordingSinkKind::telemetry, generation);
        return true;
    }
    return persist_buffered_window(true);
}

bool TelemetryCsvRecorder::record_continuous(
    const runtime::ProcessedFrame& frame) {
    if (!writer_.is_open() && !open_recording(0)) {
        return false;
    }
    const std::string row = make_csv_row(recording_frame_index_, frame);
    if (!write_csv_row(row)) {
        return false;
    }
    ++recording_frame_index_;
    return true;
}

bool TelemetryCsvRecorder::record_launch_window(
    const runtime::ProcessedFrame& frame) {
    const LocalWindowDecision decision =
        session_->classify(frame, LocalRecordingSinkKind::telemetry);
    if (decision.action == LocalWindowAction::invalid) {
        set_error(decision.error);
        return false;
    }
    if (decision.action == LocalWindowAction::ignore) {
        return true;
    }

    if (!launch_window_active_) {
        launch_window_active_ = true;
        recording_generation_ = decision.generation;
        recording_frame_index_ = 0;
        buffered_rows_.clear();
    }
    if (decision.action == LocalWindowAction::complete) {
        return persist_buffered_window(true);
    }
    if (buffered_rows_.size() >= session_->max_window_frame_count()) {
        return true;
    }
    buffered_rows_.push_back(make_csv_row(recording_frame_index_, frame));
    ++recording_frame_index_;
    return true;
}

std::string TelemetryCsvRecorder::make_csv_row(
    std::uint64_t frame_index, const runtime::ProcessedFrame& frame) const {
    const auto& vision_detection = frame.vision_detection;
    const auto& flight_state = frame.flight_state;
    const auto& guidance = frame.guidance;
    const auto& overlay = frame.overlay;
    const auto& box = vision_detection.diagnostics.bounding_box;
    const auto attitude = detail::make_attitude_angles(flight_state.attitude);
    const auto& launch = flight_state.launch;
    const auto* emitted = frame.command_emission ? &*frame.command_emission : nullptr;
    std::ostringstream row;
    row << frame_index << ',' << frame.frame.time.monotonic_ns << ',';
    if (frame.frame.trigger_event.host_rx_ms >= 0)
        row << static_cast<std::int64_t>(frame.frame.trigger_event.host_rx_ms * 1e6);
    row << ',' << (vision_detection.observation.valid ? 1 : 0) << ',' << box.x << ','
        << box.y << ',' << box.width << ',' << box.height << ','
        << vision_detection.diagnostics.area_pixels << ','
        << vision_detection.observation.center.u << ','
        << vision_detection.observation.center.v << ',';
    if (attitude.valid) {
        row << attitude.roll_rad << ',' << attitude.pitch_rad << ',' << attitude.yaw_rad << ',';
    } else {
        row << ",,,";
    }
    using Reason = domain::GuidanceInvalidReason;
    row << static_cast<int>(attitude.valid ? Reason::none : frame.attitude_invalid_reason) << ','
        << (launch.phase == domain::LaunchPhase::launched ? 1 : 0) << ','
        << static_cast<int>(overlay.line_of_sight_valid ? Reason::none : frame.los_invalid_reason) << ','
        << overlay.line_of_sight_q_y.value << ','
        << overlay.line_of_sight_q_z.value << ','
        << static_cast<int>(overlay.line_of_sight_rate_valid ? Reason::none : frame.los_rate_invalid_reason) << ','
        << overlay.line_of_sight_rate_q_y.value << ','
        << overlay.line_of_sight_rate_q_z.value << ','
        << static_cast<int>(guidance.valid ? Reason::none : guidance.invalid_reason) << ',';
    if (emitted) {
        const auto& trace = emitted->mapping.trace;
        row << trace.body_overload.x << ',' << trace.body_overload.y << ',' << trace.body_overload.z << ','
            << trace.command_overload.value << ',' << trace.command_phase.value << ',';
    } else row << ",,,,,"; // 尚未输出不是零控制，必须保留为空。
    row << frame.frame.source_frame_id << ',' << (emitted ? 1 : 0) << ',';
    if (emitted) {
        const auto status = emitted->disposition == domain::CommandEmissionDisposition::io_rejected
            ? Reason::io_rejected : emitted->mapping.command.valid
                ? Reason::none : emitted->mapping.command.invalid_reason;
        row << static_cast<int>(status) << ',' << emitted->attempt_id << ','
            << static_cast<int>(emitted->disposition) << ',' << emitted->mapping.trace.attitude.time.monotonic_ns << ','
            << emitted->mapping.trace.emit_time_ns;
    } else row << static_cast<int>(frame.output_missing_reason) << ",,,,";
    row << ',';
    if (guidance.valid && guidance.diagnostics.compensated_pitch_rate) {
        row << guidance.diagnostics.compensated_pitch_rate->value;
    }
    row << ',';
    if (emitted && emitted->mapping.trace.unlimited_body_overload) {
        const auto& unlimited = *emitted->mapping.trace.unlimited_body_overload;
        row << std::setprecision(std::numeric_limits<double>::max_digits10)
            << unlimited.y << ',' << unlimited.z;
    } else {
        row << ',';
    }
    row << ',' << launch.generation << '\n';
    return row.str();
}

bool TelemetryCsvRecorder::open_recording(std::uint64_t generation) {
    const LocalRecordingPaths paths =
        session_->paths_for_generation(generation);
    if (!paths.telemetry_csv.parent_path().empty()) {
        std::error_code directory_error;
        std::filesystem::create_directories(
            paths.telemetry_csv.parent_path(), directory_error);
        if (directory_error) {
            set_error("create telemetry directory failed: " +
                      paths.telemetry_csv.parent_path().string() + " (" +
                      directory_error.message() + ")");
            return false;
        }
    }
    writer_.open(paths.telemetry_csv, std::ios::out | std::ios::trunc);
    if (!writer_.is_open()) {
        set_error("open flight data CSV failed: " +
                  paths.telemetry_csv.string());
        return false;
    }
    writer_.imbue(std::locale::classic());
    writer_ << kFlightDataHeader;
    writer_.flush();
    if (!writer_) {
        release_recording();
        set_error("write flight data CSV header failed: " +
                  paths.telemetry_csv.string());
        return false;
    }
    recording_generation_ = generation;
    recording_frame_index_ = 0;
    return true;
}

bool TelemetryCsvRecorder::write_csv_row(const std::string& row) {
    if (!writer_.is_open()) {
        set_error("telemetry CSV output is not open");
        return false;
    }
    writer_ << row;
    writer_.flush();
    if (!writer_) {
        const LocalRecordingPaths paths =
            session_->paths_for_generation(recording_generation_);
        set_error("write flight data CSV row failed: " +
                  paths.telemetry_csv.string());
        return false;
    }
    return true;
}

bool TelemetryCsvRecorder::finalize_recording(
    std::uint64_t expected_row_count) {
    const LocalRecordingPaths paths =
        session_->paths_for_generation(recording_generation_);
    if (writer_.is_open()) {
        writer_.flush();
        if (!writer_) {
            set_error("flush flight data CSV failed: " +
                      paths.telemetry_csv.string());
        }
        writer_.close();
        if (writer_.fail() && last_error().empty()) {
            set_error("close flight data CSV failed: " +
                      paths.telemetry_csv.string());
        }
    }
    if (!last_error().empty()) {
        return false;
    }

    std::ifstream csv(paths.telemetry_csv);
    std::string header;
    if (!csv.is_open() || !std::getline(csv, header) ||
        header != std::string(kFlightDataHeader,
                              sizeof(kFlightDataHeader) - 2)) {
        set_error("finalized flight data CSV header is invalid: " +
                  paths.telemetry_csv.string());
        return false;
    }
    std::uint64_t row_count = 0;
    std::string row;
    while (std::getline(csv, row)) {
        ++row_count;
    }
    if (csv.bad() || row_count != expected_row_count) {
        set_error("finalized flight data CSV row count mismatch: " +
                  paths.telemetry_csv.string());
        return false;
    }
    return true;
}

bool TelemetryCsvRecorder::persist_buffered_window(bool complete) {
    const std::uint64_t generation = recording_generation_;
    if (buffered_rows_.empty()) {
        launch_window_active_ = false;
        if (complete) {
            session_->mark_completed(LocalRecordingSinkKind::telemetry,
                                     generation);
        }
        return true;
    }
    if (!open_recording(generation)) {
        release_recording();
        buffered_rows_.clear();
        launch_window_active_ = false;
        return false;
    }
    for (const std::string& row : buffered_rows_) {
        if (!write_csv_row(row)) {
            release_recording();
            buffered_rows_.clear();
            launch_window_active_ = false;
            return false;
        }
    }
    const auto expected_row_count = buffered_rows_.size();
    if (!finalize_recording(expected_row_count)) {
        release_recording();
        buffered_rows_.clear();
        launch_window_active_ = false;
        return false;
    }
    buffered_rows_.clear();
    launch_window_active_ = false;
    if (complete) {
        session_->mark_completed(LocalRecordingSinkKind::telemetry, generation);
    }
    return true;
}

void TelemetryCsvRecorder::release_recording() noexcept {
    if (writer_.is_open()) {
        writer_.flush();
        writer_.close();
    }
}

void TelemetryCsvRecorder::cancel() noexcept {
    cancelled_.store(true, std::memory_order_release);
}

void TelemetryCsvRecorder::stop() noexcept {
    if (stopped_) {
        return;
    }
    stopped_ = true;
    if (session_ != nullptr &&
        session_->config().mode == LocalRecordingMode::launch_window &&
        launch_window_active_) {
        try {
            if (!persist_buffered_window(false)) {
                failed_ = true;
            }
        } catch (const std::exception& exception) {
            set_error(exception.what());
            release_recording();
            buffered_rows_.clear();
            launch_window_active_ = false;
        } catch (...) {
            set_error("save partial flight data CSV failed");
            release_recording();
            buffered_rows_.clear();
            launch_window_active_ = false;
        }
    } else if (session_ != nullptr &&
               session_->config().mode == LocalRecordingMode::continuous &&
               writer_.is_open()) {
        try {
            if (!finalize_recording(recording_frame_index_)) {
                failed_ = true;
                release_recording();
            }
        } catch (const std::exception& exception) {
            set_error(exception.what());
            release_recording();
        } catch (...) {
            set_error("finalize continuous flight data CSV failed");
            release_recording();
        }
    }
    release_recording();
}

std::string TelemetryCsvRecorder::last_error() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return last_error_;
}

void TelemetryCsvRecorder::set_error(std::string error) noexcept {
    failed_ = true;
    try {
        std::lock_guard<std::mutex> lock(error_mutex_);
        if (last_error_.empty()) {
            last_error_ = std::move(error);
        }
    } catch (...) {
    }
}

}  // namespace mosas::output
