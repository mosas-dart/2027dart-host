#include <mosas/guidance/ballistic_png_guidance.hpp>
#include <mosas/guidance/inertial_angle_los_filter.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>
#include "fakes/fake_algorithm_ports.hpp"
#include "fakes/fake_camera_source.hpp"
#include "fakes/fake_clock.hpp"
#include "fakes/fake_command_sink.hpp"
#include "fakes/fake_imu_source.hpp"
#include "test_support.hpp"
#include <chrono>
#include <mutex>
#include <thread>

/** @brief 保留逐帧快照，验证失败分支不会遗漏输出或沿用上一帧结果。 */
class SnapshotRecorder final : public mosas::runtime::ITelemetryRecorder {
public:
    bool finish_window(std::uint64_t) override { return true; }
    bool start() override { return true; }
    void reset() noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.clear();
    }
    bool record(const mosas::runtime::ProcessedFrame& frame) override {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.push_back(frame);
        return true;
    }
    void cancel() noexcept override {}
    void stop() noexcept override {}
    std::string last_error() const override { return {}; }
    /** @return 已输出快照的线程安全副本。 */
    std::vector<mosas::runtime::ProcessedFrame> frames() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return frames_;
    }
private:
    mutable std::mutex mutex_;
    std::vector<mosas::runtime::ProcessedFrame> frames_;
};

/** @brief 脚本化视觉 LOS，数学滤波和导引仍使用生产实现。 */
class ScriptedLos final : public mosas::ports::ILosEstimator {
public:
    mosas::domain::DartLineOfSight estimate(const mosas::domain::VisionDetection&,
        const mosas::domain::CameraIntrinsics&,
        const mosas::domain::Rotation3<mosas::domain::DartFrameTag,mosas::domain::CameraFrameTag>&) override {
        const auto index=next_++;
        if(index>=8)return {};
        return {true, index >= 6 ? mosas::domain::DirectionDartUnit{0, 1, 0}
                                  : mosas::domain::DirectionDartUnit{1, 0, 0}};
    }
private:
    int next_=0;
};
/** @brief 真实滤波/导引流水线验证未检出、重捕获、超时、极点和非法 LOS 的提交边界。 */
int main() {
    using namespace mosas;
    std::vector<runtime::ImuAngularVelocitySample> samples;
    for (int i = 0; i <= 22; ++i) samples.push_back({i * 10'000'000LL, {0,9.80665,0}, {},0,0});
    auto imu = std::make_unique<test::FakeImuSource>(samples);
    auto* imu_control = imu.get();
    std::vector<runtime::CameraFrame> frames;
    for (int ms : {10,20,30,40,50,150,160,170,180,190,200,210}) {
        auto pixels = std::make_shared<std::vector<std::uint8_t>>(3,0);
        runtime::CameraFrame frame;
        frame.trigger_event.exposure_start_ns = ms * 1'000'000LL;
        frame.image.owner = pixels; frame.image.data = pixels->data();
        frame.image.data_size_bytes = 3; frame.image.width = frame.image.height = 1;
        frame.image.stride_bytes = 3; frame.image.format = domain::PixelFormat::bgr8;
        frames.push_back(frame);
    }
    auto camera = std::make_unique<test::FakeCameraSource>(frames);
    auto* camera_control = camera.get();
    auto sink = std::make_unique<test::FakeCommandSink>();
    auto* sink_control = sink.get();
    auto flight = std::make_unique<test::FakeFlightStateEstimator>();
    auto* flight_control = flight.get();
    auto vision = std::make_unique<test::FakeVisionDetector>();
    auto* vision_control = vision.get();
    auto los = std::make_unique<ScriptedLos>();
    auto deps = test::mapped_dependencies();
    deps.hard_sync_engine = std::make_shared<test::EstimatorSyncEngine>(std::move(flight), 256);
    deps.vision_detector = std::move(vision);
    deps.los_estimator = std::move(los);
    deps.los_rate_filter = std::make_unique<guidance::InertialAngleLosFilter>();
    deps.guidance_law = std::make_unique<guidance::BallisticPngGuidance>();
    deps.monotonic_clock = std::make_unique<test::FakeClock>(230'000'000);
    runtime::RuntimeSupervisorConfig config;
    config.capture_queue_capacity = 16;
    config.output_queue_capacity = 16;
    auto recorder = std::make_unique<SnapshotRecorder>();
    auto* recorder_control = recorder.get();
    runtime::RuntimeOutputPorts outputs;
    outputs.telemetry = std::move(recorder);
    runtime::RuntimeSupervisor supervisor(std::move(imu), std::move(camera), std::move(sink), config, std::move(deps), std::move(outputs));
    CHECK(supervisor.start());
    domain::FlightStateSnapshot state;
    state.attitude.valid = true; state.speed_mps.value = 50;
    state.launch.phase = domain::LaunchPhase::launched;
    state.launch.transition_time.monotonic_ns = 0;
    flight_control->set_result(state);
    for (int i = 0; i < 12; ++i) {
        domain::VisionDetection detected;
        detected.observation.valid = i != 2 && i != 7 && i != 11;
        detected.observation.reason = detected.observation.valid ? domain::ObservationReason::found : domain::ObservationReason::not_found;
        if (i == 11) detected.observation.reason = domain::ObservationReason::invalid_frame;
        vision_control->push(detected);
    }
    imu_control->release();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           (!supervisor.latest_state() || supervisor.latest_state()->time.monotonic_ns != 220'000'000))
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    CHECK(supervisor.latest_state() && supervisor.latest_state()->time.monotonic_ns == 220'000'000);
    camera_control->release();
    const auto output_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < output_deadline &&
           recorder_control->frames().size() < 12) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    supervisor.stop();
    CHECK(!supervisor.faulted());
    const auto snapshots = recorder_control->frames();
    CHECK(snapshots.size() == 12);
    const std::array<int, 12> frame_times{10,20,30,40,50,150,160,170,180,190,200,210};
    const std::array<domain::GuidanceInvalidReason, 12> reasons{
        domain::GuidanceInvalidReason::los_initializing,
        domain::GuidanceInvalidReason::none,
        domain::GuidanceInvalidReason::no_target,
        domain::GuidanceInvalidReason::los_initializing,
        domain::GuidanceInvalidReason::none,
        domain::GuidanceInvalidReason::los_gap,
        domain::GuidanceInvalidReason::none,
        domain::GuidanceInvalidReason::no_target,
        domain::GuidanceInvalidReason::los_pole,
        domain::GuidanceInvalidReason::los_pole,
        domain::GuidanceInvalidReason::invalid_los,
        domain::GuidanceInvalidReason::invalid_frame};
    for (std::size_t i = 0; i < snapshots.size(); ++i) {
        const auto& snapshot = snapshots[i];
        const auto timestamp = frame_times[i] * 1'000'000LL;
        CHECK(snapshot.frame.source_frame_id == i);
        CHECK(snapshot.frame.time.monotonic_ns == timestamp);
        CHECK(snapshot.vision_detection.observation.source_frame_id == i);
        CHECK(snapshot.vision_detection.observation.time.monotonic_ns == timestamp);
        CHECK(snapshot.guidance.command.source_frame_id == i);
        CHECK(snapshot.guidance.command.source_time.monotonic_ns == timestamp);
        CHECK(snapshot.guidance.invalid_reason == reasons[i]);
        CHECK(snapshot.guidance.command.invalid_reason == reasons[i]);
        CHECK(snapshot.guidance.valid == (reasons[i] == domain::GuidanceInvalidReason::none));
        CHECK(snapshot.overlay.line_of_sight_rate_valid == snapshot.guidance.valid);
        if (reasons[i] == domain::GuidanceInvalidReason::no_target ||
            reasons[i] == domain::GuidanceInvalidReason::invalid_los ||
            reasons[i] == domain::GuidanceInvalidReason::invalid_frame) {
            CHECK(!snapshot.overlay.line_of_sight_valid);
            CHECK(!snapshot.guidance.diagnostics.compensated_pitch_rate.has_value());
        }
    }
    const auto requests = sink_control->commands();
    CHECK(requests.size() == 10); // 第 30/170ms 正常未检出必须没有提交；210ms 异常观测仍须提交中立指令。
    const std::array<int,10> times{10,20,40,50,150,160,180,190,200,210};
    for (std::size_t i = 0; i < requests.size(); ++i) {
        CHECK(requests[i].source_time.monotonic_ns == times[i] * 1'000'000LL);
        CHECK(requests[i].target_found == (i != 9));
        const bool valid = i == 1 || i == 3 || i == 5;
        CHECK(requests[i].valid == valid);
        if (!valid) CHECK(requests[i].overload_g.y == 0 && requests[i].overload_g.z == 0);
        else CHECK(requests[i].overload_g.y > 0);
    }
    CHECK(requests[0].invalid_reason == domain::GuidanceInvalidReason::los_initializing);
    CHECK(requests[2].invalid_reason == domain::GuidanceInvalidReason::los_initializing);
    CHECK(requests[4].invalid_reason == domain::GuidanceInvalidReason::los_gap);
    CHECK(requests[6].invalid_reason == domain::GuidanceInvalidReason::los_pole);
    CHECK(requests[7].invalid_reason == domain::GuidanceInvalidReason::los_pole);
    CHECK(requests[8].invalid_reason == domain::GuidanceInvalidReason::invalid_los);
    CHECK(requests[9].invalid_reason == domain::GuidanceInvalidReason::invalid_frame);
    return 0;
}
