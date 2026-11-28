#include <mosas/runtime/runtime_supervisor.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>

#include "body_vector_test_support.hpp"
#include "fakes/fake_algorithm_ports.hpp"
#include "fakes/fake_camera_source.hpp"
#include "fakes/fake_clock.hpp"
#include "fakes/fake_command_sink.hpp"
#include "fakes/fake_imu_source.hpp"
#include "test_support.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

mosas::runtime::CameraFrame make_frame(std::int64_t timestamp_ns,
                                       std::uint8_t pixel_value) {
    auto pixels = std::make_shared<std::vector<std::uint8_t>>(12, pixel_value);
    mosas::runtime::CameraFrame frame{};
    frame.trigger_event.exposure_start_ns = timestamp_ns;
    frame.image.owner = pixels;
    frame.image.data = pixels->data();
    frame.image.data_size_bytes = pixels->size();
    frame.image.width = 2;
    frame.image.height = 2;
    frame.image.stride_bytes = 6;
    frame.image.format = mosas::domain::PixelFormat::bgr8;
    return frame;
}

class CapturingImuRecorder final : public mosas::runtime::IImuRecorder {
public:
    bool start() override {
        started_ = true;
        return true;
    }
    bool try_record(
        const mosas::domain::ImuKinematicSample&) noexcept override {
        accepted_count_.fetch_add(1);
        return started_.load();
    }
    mosas::runtime::SinkDiagnostics diagnostics() const noexcept override {
        mosas::runtime::SinkDiagnostics result;
        result.enabled = true;
        result.healthy = true;
        result.accepted_count = accepted_count_.load();
        result.queue_capacity = 4;
        return result;
    }
    void cancel() noexcept override { ++cancel_count_; }
    void stop() noexcept override { ++stop_count_; }
    std::uint64_t cancel_count() const noexcept { return cancel_count_.load(); }
    std::uint64_t stop_count() const noexcept { return stop_count_.load(); }

private:
    std::atomic<bool> started_{false};
    std::atomic<std::uint64_t> accepted_count_{0};
    std::atomic<std::uint64_t> cancel_count_{0};
    std::atomic<std::uint64_t> stop_count_{0};
};

class CapturingAsyncLogger final : public mosas::runtime::IAsyncLogger {
public:
    bool start() override {
        std::lock_guard<std::mutex> lock(mutex_);
        messages_.clear();
        started_ = true;
        return true;
    }
    bool try_submit(
        const mosas::runtime::RuntimeLogEvent& event) noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        messages_.emplace_back(event.text.data());
        accepted_count_.fetch_add(1);
        return started_.load();
    }
    mosas::runtime::SinkDiagnostics diagnostics() const noexcept override {
        mosas::runtime::SinkDiagnostics result;
        result.enabled = true;
        result.healthy = true;
        result.accepted_count = accepted_count_.load();
        result.queue_capacity = 16;
        return result;
    }
    void stop_and_flush() noexcept override { started_ = false; }

    /** @return 可与运行时并发读取的日志文本快照。 */
    std::vector<std::string> messages() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return messages_;
    }

private:
    mutable std::mutex mutex_;
    std::vector<std::string> messages_;
    std::atomic<bool> started_{false};
    std::atomic<std::uint64_t> accepted_count_{0};
};

class CapturingVideoRecorder final : public mosas::runtime::IVideoRecorder {
public:
    bool finish_window(std::uint64_t) override { return true; }
    struct PublishedFrame {
        mosas::runtime::CameraFrame frame;
        mosas::domain::VisionDetection vision;
        mosas::domain::FlightStateSnapshot state;
        mosas::domain::GuidanceOutput guidance;
        mosas::domain::GuidanceOverlay overlay;
        mosas::domain::GuidanceInvalidReason attitude_reason;
        mosas::domain::GuidanceInvalidReason los_reason;
        mosas::domain::GuidanceInvalidReason los_rate_reason;
    };

    bool start() override { return true; }
    void reset() noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.clear();
    }
    bool record(const mosas::runtime::ProcessedFrame& processed) override {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.push_back({processed.frame, processed.vision_detection,
                           processed.flight_state, processed.guidance,
                           processed.overlay, processed.attitude_invalid_reason,
                           processed.los_invalid_reason, processed.los_rate_invalid_reason});
        return true;
    }
    void cancel() noexcept override {}
    void stop() noexcept override {}
    std::string last_error() const override { return {}; }

    std::vector<PublishedFrame> frames() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return frames_;
    }

private:
    mutable std::mutex mutex_;
    std::vector<PublishedFrame> frames_;
};

/** @brief 验证初始化等待不误报匹配错误、完成提示唯一且真实失配仍可见。 @return 通过时为 0。 */
int verify_initialization_logging() {
    using namespace mosas;
    constexpr runtime::TimestampNs kStartNs = 1'000'000'000;
    constexpr runtime::TimestampNs kMs = 1'000'000;
    auto imu = std::make_unique<test::FakeImuSource>(
        std::vector<runtime::ImuAngularVelocitySample>{});
    auto* imu_control = imu.get();
    auto camera = std::make_unique<test::FakeCameraSource>(
        std::vector<runtime::CameraFrame>{});
    auto* camera_control = camera.get();
    auto commands = std::make_unique<test::FakeCommandSink>();
    auto* command_control = commands.get();
    auto video = std::make_unique<CapturingVideoRecorder>();
    auto* video_control = video.get();
    auto logger = std::make_unique<CapturingAsyncLogger>();
    auto* logger_control = logger.get();
    runtime::RuntimeOutputPorts outputs;
    outputs.video = std::move(video);
    outputs.logger = std::move(logger);
    auto dependencies = test::mapped_dependencies();
    dependencies.hard_sync_engine = std::make_shared<test::EstimatorSyncEngine>(
        std::make_unique<runtime::FlightStateEstimator>(), 32);
    dependencies.vision_detector = std::make_unique<test::FakeVisionDetector>();
    dependencies.los_estimator = std::make_unique<test::FakeLosEstimator>();
    dependencies.los_rate_filter = std::make_unique<test::FakeLosRateFilter>();
    dependencies.guidance_law = std::make_unique<test::FakeGuidanceLaw>();
    dependencies.monotonic_clock = std::make_unique<test::FakeClock>(kStartNs + 500 * kMs);
    runtime::RuntimeSupervisorConfig config;
    config.capture_queue_capacity = 4;
    config.output_queue_capacity = 4;
    runtime::RuntimeSupervisor supervisor(
        std::move(imu), std::move(camera), std::move(commands), config,
        std::move(dependencies), std::move(outputs));
    const auto wait_for_frames = [&](std::size_t count) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (std::chrono::steady_clock::now() < deadline) {
            if (video_control->frames().size() >= count) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return false;
    };
    const auto wait_for_state = [&](runtime::TimestampNs timestamp) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (std::chrono::steady_clock::now() < deadline) {
            const auto state = supervisor.latest_state();
            if (state && state->time.monotonic_ns == timestamp) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return false;
    };
    const auto message_count = [&](const std::string& text) {
        const auto messages = logger_control->messages();
        return std::count_if(messages.begin(), messages.end(), [&](const std::string& message) {
            return message.find(text) != std::string::npos;
        });
    };
    const auto wait_for_log = [&](const std::string& text) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (std::chrono::steady_clock::now() < deadline) {
            if (message_count(text) > 0) return true;
            std::this_thread::yield();
        }
        return false;
    };
    CHECK(supervisor.start());
    // 下位机尚未收到发射位，不提供图像；初始化提示必须独立于相机。
    CHECK(camera_control->wait_until_capture_waiting(std::chrono::seconds(1)));
    CHECK(wait_for_log("等待 IMU 静止初始化"));
    CHECK(video_control->frames().empty());
    camera_control->push(make_frame(kStartNs + 50 * kMs, 0));
    camera_control->release();
    CHECK(wait_for_frames(1));
    CHECK(message_count("等待 IMU 静止初始化") == 1);
    CHECK(message_count("无法匹配") == 0);
    CHECK(video_control->frames()[0].guidance.invalid_reason ==
          domain::GuidanceInvalidReason::imu_initializing);
    CHECK(video_control->frames()[0].attitude_reason == domain::GuidanceInvalidReason::imu_initializing);
    CHECK(video_control->frames()[0].los_reason == domain::GuidanceInvalidReason::not_evaluated);
    CHECK(video_control->frames()[0].los_rate_reason == domain::GuidanceInvalidReason::not_evaluated);

    // 原始 IMU 历史已经覆盖曝光时刻，但连续静止尚不足 200 ms。
    for (int ms = 0; ms <= 190; ms += 10) {
        imu_control->push({kStartNs + ms * kMs, {0.0, 9.80665, 0.0}, {}, 0.0, 0.0});
    }
    imu_control->release();
    CHECK(wait_for_state(kStartNs + 190 * kMs));
    CHECK(!supervisor.latest_state()->attitude.valid);
    camera_control->push(make_frame(kStartNs + 150 * kMs, 0));
    CHECK(wait_for_frames(2));
    CHECK(message_count("无法匹配") == 0);
    CHECK(message_count("IMU 静止初始化完成") == 0);
    CHECK(!video_control->frames()[1].overlay.attitude_valid);
    CHECK(video_control->frames()[1].attitude_reason == domain::GuidanceInvalidReason::imu_initializing);
    CHECK(command_control->commands().empty());

    imu_control->push({kStartNs + 200 * kMs, {0.0, 9.80665, 0.0}, {}, 0.0, 0.0});
    imu_control->push({kStartNs + 210 * kMs, {0.0, 9.80665, 0.0}, {}, 0.0, 0.0});
    CHECK(wait_for_state(kStartNs + 210 * kMs));
    CHECK(supervisor.latest_state()->attitude.valid);
    CHECK(wait_for_log("IMU 静止初始化完成")); // 不交付新的相机帧也必须报告完成。
    camera_control->push(make_frame(kStartNs + 205 * kMs, 0));
    camera_control->push(make_frame(kStartNs + 207 * kMs, 0));
    CHECK(wait_for_frames(4));
    CHECK(message_count("IMU 静止初始化完成") == 1);
    CHECK(video_control->frames()[2].overlay.attitude_valid);
    CHECK(video_control->frames()[3].overlay.attitude_valid);

    // 初始化后的真实缺历史不能被初始化提示掩盖。
    camera_control->push(make_frame(kStartNs + 150 * kMs, 0));
    CHECK(wait_for_frames(5));
    CHECK(message_count("姿态历史无法匹配相机曝光时刻") == 1);
    CHECK(video_control->frames()[4].attitude_reason == domain::GuidanceInvalidReason::attitude_history_unavailable);
    camera_control->push(make_frame(kStartNs + 500 * kMs, 0));
    CHECK(wait_for_frames(6));
    CHECK(message_count("相机帧无法匹配可用 IMU 状态") == 1);
    CHECK(video_control->frames()[5].attitude_reason == domain::GuidanceInvalidReason::imu_history_unavailable);
    CHECK(message_count("IMU 静止初始化完成") == 1);
    CHECK(command_control->commands().empty());
    supervisor.stop();
    CHECK(!supervisor.faulted());
    return 0;
}

}  // namespace

int main() {
    using namespace mosas;
    CHECK(verify_initialization_logging() == 0);

    constexpr runtime::TimestampNs kImuFirstNs = 1'000'000'000;
    constexpr runtime::TimestampNs kFrameFirstNs = 1'010'000'000;
    constexpr runtime::TimestampNs kFrameSecondNs = 1'015'000'000;
    constexpr runtime::TimestampNs kImuLastNs = 1'020'000'000;

    std::vector<runtime::ImuAngularVelocitySample> imu_samples{
        {kImuFirstNs, {0.0, 0.0, 9.80665}, {0.0, 0.0, 0.0}, 0.0, 0.0},
        {kImuLastNs, {1.0, 2.0, 9.80665}, {0.01, 0.02, 0.03}, 0.25, -0.5},
    };
    auto imu_source =
        std::make_unique<test::FakeImuSource>(std::move(imu_samples));
    auto* imu_source_control = imu_source.get();
    std::vector<runtime::CameraFrame> camera_frames{
        make_frame(kFrameFirstNs, 0x11), make_frame(kFrameSecondNs, 0x22)};
    auto camera_source =
        std::make_unique<test::FakeCameraSource>(std::move(camera_frames));
    auto* camera_source_control = camera_source.get();
    auto command_sink = std::make_unique<test::FakeCommandSink>();
    auto* command_sink_control = command_sink.get();
    auto video_recorder = std::make_unique<CapturingVideoRecorder>();
    auto* video_recorder_control = video_recorder.get();
    runtime::RuntimeOutputPorts output_ports;
    output_ports.video = std::move(video_recorder);
    auto imu_recorder = std::make_unique<CapturingImuRecorder>();
    auto* imu_recorder_control = imu_recorder.get();
    output_ports.imu_recorder = std::move(imu_recorder);
    output_ports.logger = std::make_unique<CapturingAsyncLogger>();

    auto vision = std::make_unique<test::FakeVisionDetector>();
    auto* vision_control = vision.get();
    auto flight_state = std::make_unique<test::FakeFlightStateEstimator>();
    auto* flight_state_control = flight_state.get();
    auto los = std::make_unique<test::FakeLosEstimator>();
    auto* los_control = los.get();
    auto rate_filter = std::make_unique<test::FakeLosRateFilter>();
    auto* rate_filter_control = rate_filter.get();
    auto guidance = std::make_unique<test::FakeGuidanceLaw>();
    auto* guidance_control = guidance.get();

    auto dependencies = test::mapped_dependencies();
    dependencies.vision_detector = std::move(vision);
    dependencies.hard_sync_engine = std::make_shared<test::EstimatorSyncEngine>(std::move(flight_state), 8);
    dependencies.los_estimator = std::move(los);
    dependencies.los_rate_filter = std::move(rate_filter);
    dependencies.guidance_law = std::move(guidance);
    dependencies.monotonic_clock = std::make_unique<test::FakeClock>(kImuLastNs);

    runtime::RuntimeSupervisorConfig config;
    config.capture_queue_capacity = 2;
    config.output_queue_capacity = 4;
    config.camera_intrinsics = {100.0, 100.0, 1.0, 1.0};

    {
        runtime::RuntimeSupervisor missing_dependencies(
            std::unique_ptr<runtime::ImuSource>{},
            std::unique_ptr<runtime::CameraSource>{},
            std::unique_ptr<runtime::CommandSink>{}, config,
            runtime::RuntimeSupervisorDependencies{},
            runtime::RuntimeOutputPorts{});
        CHECK(!missing_dependencies.start());
        CHECK(missing_dependencies.last_error() ==
              "runtime dependencies are incomplete");
    }

    {
        auto no_sync = test::mapped_dependencies();
        no_sync.vision_detector = std::make_unique<test::FakeVisionDetector>();
        no_sync.los_estimator = std::make_unique<test::FakeLosEstimator>();
        no_sync.los_rate_filter = std::make_unique<test::FakeLosRateFilter>();
        no_sync.guidance_law = std::make_unique<test::FakeGuidanceLaw>();
        no_sync.monotonic_clock = std::make_unique<test::FakeClock>(kImuLastNs);
        runtime::RuntimeSupervisor missing_sync(
            std::make_unique<test::FakeImuSource>(std::vector<runtime::ImuAngularVelocitySample>{}),
            std::make_unique<test::FakeCameraSource>(std::vector<runtime::CameraFrame>{}),
            std::make_unique<test::FakeCommandSink>(), config, std::move(no_sync), {});
        CHECK(!missing_sync.start());
        CHECK(missing_sync.last_error() == "runtime dependencies are incomplete");
    }

    runtime::RuntimeSupervisor runtime(
        std::move(imu_source), std::move(camera_source),
        std::move(command_sink), config, std::move(dependencies),
        std::move(output_ports));
    CHECK(runtime.start());

    domain::FlightStateSnapshot flight_result{};
    flight_result.speed_mps.value = 12.5;
    flight_result.attitude = test::vector_test_attitude(0.25, -0.5, 0.35);
    flight_result.attitude.corrected_angular_velocity = {0.0, 0.0, 0.0};
    flight_result.launch.phase = domain::LaunchPhase::launched;
    flight_result.launch.transition_time.monotonic_ns = 900'000'000;
    flight_result.launch.transition_time.source_domain =
        domain::ClockDomain::monotonic;
    flight_result.launch.reason = domain::LaunchReason::threshold_confirmed;
    flight_state_control->set_result(flight_result);

    domain::VisionDetection detection{};
    detection.observation.valid = true;
    detection.observation.reason = domain::ObservationReason::found;
    detection.observation.center = {10.0, 20.0};
    detection.diagnostics.bounding_box = {8, 18, 4, 4};
    detection.diagnostics.area_pixels = 12;
    vision_control->push(detection);
    vision_control->push(detection);

    const domain::DirectionDartUnit body_los{0.48, -0.36, 0.8};
    los_control->set_result({true, body_los});
    rate_filter_control->set_result({true, {true, {0.3}, {-0.4}},
                                    {true, {0.8, 0.36, 0.48}, {0, 0.3, -0.4}}});
    domain::GuidanceOutput guidance_result{};
    guidance_result.valid = true;
    guidance_result.invalid_reason = domain::GuidanceInvalidReason::none;
    guidance_result.command.valid = true;
    guidance_result.command.invalid_reason =
        domain::GuidanceInvalidReason::none;
    guidance_result.command.overload_g = {0.0, 0.0, 0.0};
    guidance_result.diagnostics.requested_overload = {0.0, 0.0, 0.0};
    guidance_control->set_result(guidance_result);

    imu_source_control->release();
    const auto state_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    bool imu_history_ready = false;
    while (std::chrono::steady_clock::now() < state_deadline) {
        const auto state = runtime.latest_state();
        if (state.has_value() && state->time.monotonic_ns == kImuLastNs) {
            imu_history_ready = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(imu_history_ready);
    CHECK(flight_state_control->call_count() == 2);
    CHECK(flight_state_control->last_timestamp_ns() == kImuLastNs);
    const auto& last_imu_sample = flight_state_control->last_sample();
    CHECK(last_imu_sample.time.monotonic_ns == kImuLastNs);
    CHECK_NEAR(last_imu_sample.acceleration.x, 1.0, 1e-12);
    CHECK_NEAR(last_imu_sample.acceleration.y, 2.0, 1e-12);
    CHECK_NEAR(last_imu_sample.angular_velocity.z, 0.03, 1e-12);
    camera_source_control->release();

    const auto command_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    bool valid_command_seen = false;
    bool invalid_zero_command_seen = false;
    while (std::chrono::steady_clock::now() < command_deadline) {
        const auto commands = command_sink_control->commands();
        for (const auto& command : commands) {
            if (command.valid) {
                valid_command_seen = true;
                CHECK(command.generation == 0);
                CHECK(command.source_frame_id == 1);
                CHECK(command.source_time.monotonic_ns == kFrameSecondNs);
                CHECK(command.launched);
                CHECK(command.target_found);
                CHECK_NEAR(command.overload_g.x, 0.0, 1e-12);
                CHECK_NEAR(command.overload_g.y, 0.0, 1e-12);
                CHECK_NEAR(command.overload_g.z, 0.0, 1e-12);
            } else if (command.invalid_reason ==
                       domain::GuidanceInvalidReason::los_initializing) {
                invalid_zero_command_seen = true;
                CHECK(command.generation == 0);
                CHECK(command.source_time.monotonic_ns == kFrameFirstNs);
                CHECK(command.launched);
                CHECK(command.target_found);
                CHECK_NEAR(command.overload_g.x, 0.0, 1e-12);
                CHECK_NEAR(command.overload_g.y, 0.0, 1e-12);
                CHECK_NEAR(command.overload_g.z, 0.0, 1e-12);
            }
        }
        if (valid_command_seen) {
            break;
        }
        CHECK(!runtime.faulted());
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(valid_command_seen);
    CHECK(invalid_zero_command_seen);

    while (std::chrono::steady_clock::now() < command_deadline &&
           video_recorder_control->frames().size() < 2) {
        CHECK(!runtime.faulted());
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const auto published = video_recorder_control->frames();
    CHECK(published.size() == 2);
    // 建基准帧只有旋转到导航系的观测角，不能显示镖体系角或伪造速率。
    const auto navigation_los = flight_result.attitude.navigation_from_dart.apply(body_los);
    CHECK(published[0].overlay.line_of_sight_valid);
    CHECK_NEAR(published[0].overlay.line_of_sight_q_y.value,
               std::atan2(navigation_los.y, std::hypot(navigation_los.x, navigation_los.z)), 1e-12);
    CHECK_NEAR(published[0].overlay.line_of_sight_q_z.value,
               std::atan2(navigation_los.z, navigation_los.x), 1e-12);
    CHECK(!published[0].overlay.line_of_sight_rate_valid);
    const auto valid_frame =
        std::find_if(published.begin(), published.end(),
                     [](const CapturingVideoRecorder::PublishedFrame& frame) {
                         return frame.guidance.valid;
                     });
    CHECK(valid_frame != published.end());
    CHECK(valid_frame->frame.source_frame_id == 1);
    CHECK(valid_frame->frame.time.monotonic_ns == kFrameSecondNs);
    CHECK(valid_frame->state.time.monotonic_ns == kFrameSecondNs);
    CHECK(valid_frame->vision.observation.valid);
    CHECK(valid_frame->guidance.command.valid);
    CHECK(valid_frame->guidance.command.launched);
    CHECK(valid_frame->guidance.command.target_found);
    CHECK(valid_frame->state.attitude.valid);
    CHECK(valid_frame->state.attitude.time.monotonic_ns == kFrameSecondNs);
    CHECK_NEAR(valid_frame->state.attitude.pitch_rad.value, 0.25, 1e-12);
    CHECK_NEAR(valid_frame->state.attitude.roll_rad.value, -0.5, 1e-12);
    // 有效滤波帧的角度和速率必须来自同一导航系滤波状态，而非原始镖体系观测。
    CHECK(valid_frame->overlay.line_of_sight_valid);
    CHECK_NEAR(valid_frame->overlay.line_of_sight_q_y.value, std::asin(0.36), 1e-12);
    CHECK_NEAR(valid_frame->overlay.line_of_sight_q_z.value, std::atan2(0.48, 0.8), 1e-12);
    CHECK(valid_frame->overlay.line_of_sight_rate_valid);
    CHECK_NEAR(valid_frame->overlay.line_of_sight_rate_q_y.value, 0.3, 1e-12);
    CHECK_NEAR(valid_frame->overlay.line_of_sight_rate_q_z.value, -0.4, 1e-12);
    CHECK(valid_frame->state.launch.phase == domain::LaunchPhase::launched);
    CHECK(valid_frame->frame.image.is_valid());
    CHECK(guidance_control->call_count() == 1);
    CHECK_NEAR(valid_frame->state.speed_mps.value, 12.5, 1e-12);
    CHECK_NEAR(guidance_control->last_input().speed_mps.value, 12.5, 1e-12);
    CHECK_NEAR(rate_filter_control->last_input().line_of_sight.direction.x, body_los.x, 1e-12);
    CHECK_NEAR(rate_filter_control->last_input().line_of_sight.direction.y, body_los.y, 1e-12);
    CHECK_NEAR(rate_filter_control->last_input().line_of_sight.direction.z, body_los.z, 1e-12);
    CHECK_NEAR(valid_frame->guidance.command.overload_g.x, 0.0, 1e-12);
    CHECK_NEAR(valid_frame->guidance.command.overload_g.y, 0.0, 1e-12);
    CHECK_NEAR(valid_frame->guidance.command.overload_g.z, 0.0, 1e-12);
    CHECK(rate_filter_control->call_count() == 2);
    CHECK_NEAR(rate_filter_control->last_dt_seconds(), 0.005, 1e-12);
    CHECK(rate_filter_control->last_input().attitude.valid);
    CHECK(rate_filter_control->last_input().attitude.time.monotonic_ns ==
          kFrameSecondNs);
    CHECK(rate_filter_control->last_input().generation == 0);
    CHECK_NEAR(rate_filter_control->last_body_angular_velocity().x, 0.0, 1e-12);
    CHECK(vision_control->call_count() == 2);
    CHECK(los_control->call_count() == 2);
    CHECK(los_control->last_detection().observation.source_frame_id == 1);
    CHECK(los_control->last_detection().observation.time.monotonic_ns ==
          kFrameSecondNs);
    CHECK_NEAR(los_control->last_detection().observation.center.u, 10.0, 1e-12);
    CHECK_NEAR(los_control->last_intrinsics().fx, 100.0, 1e-12);
    CHECK_NEAR(los_control->last_camera_to_dart().matrix()[0], 1.0, 1e-12);
    CHECK(guidance_control->last_input().source_frame_id == 1);
    CHECK(guidance_control->last_input().time.monotonic_ns == kFrameSecondNs);
    CHECK_NEAR(guidance_control->last_input().vector_los.inertial_direction_rate.y, 0.3,
               1e-12);
    CHECK(guidance_control->last_input().vector_los.valid);
    CHECK(vision_control->last_image_width() == 2);
    CHECK(vision_control->last_image_height() == 2);
    CHECK(vision_control->last_first_pixel() == 0x22);
    const std::thread::id frame_algorithm_thread =
        vision_control->last_thread_id();
    CHECK(frame_algorithm_thread != std::thread::id{});
    CHECK(los_control->last_thread_id() == frame_algorithm_thread);
    CHECK(rate_filter_control->last_thread_id() == frame_algorithm_thread);
    CHECK(guidance_control->last_thread_id() == frame_algorithm_thread);
    CHECK(flight_state_control->last_thread_id() != std::thread::id{});
    CHECK(flight_state_control->last_thread_id() != frame_algorithm_thread);

    const auto statistics = runtime.statistics();
    CHECK(statistics.capture_fps >= 0.0);
    CHECK(statistics.processing_fps >= 0.0);
    CHECK(statistics.output_fps >= 0.0);
    const auto timing = runtime.timing();
    CHECK(timing.capture.samples == 2);
    CHECK(timing.capture_queue_wait.samples == 2);
    CHECK(timing.capture_queue_delay.samples == 2);
    CHECK(timing.prepare.samples == 2);
    CHECK(timing.vision.samples == 2);
    CHECK(timing.line_of_sight.samples == 2);
    CHECK(timing.guidance.samples == 1);
    CHECK(timing.command.samples == 1);
    CHECK(timing.processing_total.samples == 2);
    CHECK(timing.capture_queue_dropped == 0);
    CHECK(timing.output_queue_dropped == 0);

    runtime.stop();
    const auto output_diagnostics = runtime.output_diagnostics();
    CHECK(output_diagnostics.video.enabled);
    CHECK(output_diagnostics.video.healthy);
    CHECK(output_diagnostics.imu_recording.enabled);
    CHECK(output_diagnostics.imu_recording.accepted_count == 2);
    CHECK(output_diagnostics.logging.enabled);
    CHECK(output_diagnostics.logging.healthy);
    CHECK(imu_recorder_control->cancel_count() == 1);
    CHECK(imu_recorder_control->stop_count() == 1);
    CHECK(!runtime.faulted());
    CHECK(!runtime.running());
    runtime.stop();
    CHECK(command_sink_control->stop_count() == 1);

    CHECK(runtime.start());
    CHECK(!runtime.latest_state().has_value());
    flight_state_control->set_result(flight_result);
    vision_control->push(detection);
    vision_control->push(detection);
    los_control->set_result({true, body_los});
    rate_filter_control->set_result({true, {true, {0.3}, {-0.4}}, {true,{1,0,0},{0,0.3,-0.4}}});
    guidance_control->set_result(guidance_result);
    imu_source_control->release();

    const auto restart_state_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    bool restarted_state_ready = false;
    while (std::chrono::steady_clock::now() < restart_state_deadline) {
        const auto state = runtime.latest_state();
        if (state.has_value() && state->time.monotonic_ns == kImuLastNs) {
            restarted_state_ready = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(restarted_state_ready);
    camera_source_control->release();

    const auto restart_command_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    bool restarted_command_seen = false;
    while (std::chrono::steady_clock::now() < restart_command_deadline) {
        for (const auto& command : command_sink_control->commands()) {
            if (command.valid) {
                CHECK(command.generation == 0);
                CHECK(command.source_frame_id == 1);
                CHECK(command.source_time.monotonic_ns == kFrameSecondNs);
                restarted_command_seen = true;
            }
        }
        if (restarted_command_seen) {
            break;
        }
        CHECK(!runtime.faulted());
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(restarted_command_seen);

    const auto restart_output_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    bool restarted_frame_seen = false;
    while (std::chrono::steady_clock::now() < restart_output_deadline) {
        for (const auto& frame : video_recorder_control->frames()) {
            if (frame.guidance.valid) {
                CHECK(frame.frame.source_frame_id == 1);
                CHECK(frame.frame.time.monotonic_ns == kFrameSecondNs);
                restarted_frame_seen = true;
            }
        }
        if (restarted_frame_seen) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(restarted_frame_seen);

    CHECK(camera_source_control->wait_until_capture_waiting(
        std::chrono::seconds(1)));
    camera_source_control->defer_capture_return_after_cancel();
    auto cancellation =
        std::async(std::launch::async, [&runtime] { runtime.cancel(); });
    const bool cancellation_returned_without_join =
        cancellation.wait_for(std::chrono::seconds(1)) ==
        std::future_status::ready;
    camera_source_control->release_cancelled_capture();
    cancellation.get();
    CHECK(cancellation_returned_without_join);
    CHECK(runtime.running());
    CHECK(command_sink_control->cancel_count() == 1);
    runtime.stop();
    CHECK(!runtime.running());
    CHECK(!runtime.faulted());
    CHECK(command_sink_control->stop_count() == 2);
    return 0;
}
