#include <mosas/runtime/runtime_supervisor.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>
#include <mosas/hard_sync/hard_sync_engine.hpp>

#include "fakes/fake_algorithm_ports.hpp"
#include "fakes/fake_clock.hpp"
#include "fakes/fake_imu_source.hpp"
#include "test_support.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace {
using namespace mosas;
using namespace std::chrono_literals;

/** @brief 明确模拟串口周期发送和写入成败，不依赖真实串口。 */
class PeriodicSink final : public runtime::CommandSink {
public:
    ~PeriodicSink() override { stop(); }
    bool start() override {
        command_output_.reset();
        stopped_ = false;
        worker_ = std::thread([this] {
            while (!stopped_) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    auto attempt = command_output_.prepare(request_, generation_);
                    command_output_.complete(std::move(attempt), writes_succeed
                        ? domain::CommandEmissionDisposition::serial_written
                        : domain::CommandEmissionDisposition::io_rejected);
                }
                std::this_thread::sleep_for(1ms);
            }
        });
        return true;
    }
    bool try_submit(const runtime::GuidanceCommand& command) noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (command.generation != generation_) return false;
        request_ = command;
        return true;
    }
    void set_active_generation(std::uint64_t generation) noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        generation_ = generation;
        request_ = {};
        request_.generation = generation;
        command_output_.invalidate();
    }
    void stop() noexcept override {
        stopped_ = true;
        if (worker_.joinable()) worker_.join();
    }
    std::atomic<bool> writes_succeed{true};
private:
    std::mutex mutex_;
    std::thread worker_;
    std::atomic<bool> stopped_{false};
    std::uint64_t generation_ = 0;
    runtime::GuidanceCommand request_;
};

/** @brief 重配时清除上一轮缓存，保持与 Nori 全新采集会话一致的契约。 */
class RoundCamera final : public runtime::CameraSource {
public:
    runtime::SourceResult configure() override {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.clear();
        cancelled_ = false;
        ++configurations;
        return {runtime::SourceStatus::ok, {}};
    }
    runtime::SourceResult capture(runtime::CameraFrame* frame) override {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [&] { return cancelled_ || !frames_.empty(); });
        if (cancelled_) return {runtime::SourceStatus::cancelled, {}};
        *frame = std::move(frames_.front());
        frames_.pop_front();
        return {runtime::SourceStatus::ok, {}};
    }
    void cancel() noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        cancelled_ = true;
        condition_.notify_all();
    }
    void push(std::uint32_t hw, std::uint32_t first) {
        auto pixels = std::make_shared<std::vector<std::uint8_t>>(12, 100);
        runtime::CameraFrame frame;
        frame.image = {pixels, pixels->data(), pixels->size(), 2, 2, 6, domain::PixelFormat::bgr8};
        frame.trigger_event = {hw, false, 0, 10000.0, -1, first};
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.push_back(std::move(frame));
        condition_.notify_one();
    }
    std::atomic<unsigned> configurations{0};
private:
    std::mutex mutex_;
    std::condition_variable condition_;
    bool cancelled_ = false;
    std::deque<runtime::CameraFrame> frames_;
};

class FrameRecorder final : public runtime::IVideoRecorder {
public:
    explicit FrameRecorder(std::atomic<std::uint64_t>& completed) : completed_(completed) {}
    bool start() override { return true; }
    void reset() noexcept override { count = 0; cancelled = false; }
    bool finish_window(std::uint64_t generation) override {
        finishing = generation;
        while (!save_allowed && !cancelled) std::this_thread::sleep_for(1ms);
        if (!cancelled) completed_ = generation;
        return true;
    }
    bool record(const runtime::ProcessedFrame& frame) override {
        generation = frame.flight_state.launch.generation;
        timestamp = frame.frame.time.monotonic_ns;
        ++count;
        return true;
    }
    void cancel() noexcept override { cancelled = true; }
    void stop() noexcept override {}
    std::string last_error() const override { return {}; }
    std::atomic<bool> save_allowed{true};
    std::atomic<bool> cancelled{false};
    std::atomic<std::uint64_t> finishing{UINT64_MAX};
    std::atomic<std::uint64_t>& completed_;
    std::atomic<unsigned> count{0};
    std::atomic<std::uint64_t> generation{0};
    std::atomic<std::int64_t> timestamp{-1};
};

template <class Predicate>
bool wait_for(Predicate predicate) {
    const auto end = std::chrono::steady_clock::now() + 2s;
    while (!predicate()) {
        if (std::chrono::steady_clock::now() >= end) return false;
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

/** @return 两轮均可校准、发射和配对，失败的归零写入不能开启下一轮时为 0。 */
int two_rounds() {
    auto imu = std::make_unique<test::FakeImuSource>(
        std::vector<runtime::ImuAngularVelocitySample>{});
    auto* input = imu.get();
    auto camera = std::make_unique<RoundCamera>();
    auto* capture = camera.get();
    auto sink = std::make_unique<PeriodicSink>();
    auto* serial = sink.get();
    std::atomic<std::uint64_t> completed{UINT64_MAX};
    auto video = std::make_unique<FrameRecorder>(completed);
    auto* recorded = video.get();
    runtime::RuntimeOutputPorts outputs;
    outputs.video = std::move(video);
    outputs.recording_window_duration_ns = 50'000'000;
    outputs.take_completed_recording = [&]() -> std::optional<std::uint64_t> {
        const auto generation = completed.exchange(UINT64_MAX);
        if (generation == UINT64_MAX) return std::nullopt;
        return generation;
    };
    auto dependencies = test::mapped_dependencies();
    dependencies.hard_sync_engine = hard_sync::create_hard_sync_engine(
        {}, std::make_unique<runtime::FlightStateEstimator>());
    dependencies.vision_detector = std::make_unique<test::FakeVisionDetector>();
    dependencies.los_estimator = std::make_unique<test::FakeLosEstimator>();
    dependencies.los_rate_filter = std::make_unique<test::FakeLosRateFilter>();
    dependencies.guidance_law = std::make_unique<test::FakeGuidanceLaw>();
    dependencies.monotonic_clock = std::make_unique<test::FakeClock>(1'000'000'000);
    runtime::RuntimeSupervisorConfig config;
    config.imu_stream_timeout_ms = config.camera_stream_timeout_ms = 5000;
    runtime::RuntimeSupervisor supervisor(std::move(imu), std::move(camera), std::move(sink),
                                           config, std::move(dependencies), std::move(outputs));
    CHECK(supervisor.start());
    input->release();
    const auto sample = [&](std::uint32_t seq, std::uint16_t trigger, bool accelerating = false) {
        runtime::ImuAngularVelocitySample value;
        value.imu_index = seq;
        value.last_trig_seq = trigger;
        value.acceleration = accelerating ? common::math::Vector3{40, 0, 0}
                                         : common::math::Vector3{0, 9.80665, 0};
        input->push(value);
    };
    const auto accepted = [&](std::uint32_t seq) {
        return wait_for([&] {
            const auto state = supervisor.latest_state();
            return state && state->imu_sample.imu_index == seq;
        });
    };
    const auto is_zero = [&] {
        const auto emission = serial->latest_emission();
        return emission && !emission->mapping.command.launched &&
            !emission->mapping.command.target_found &&
            emission->mapping.command.overload_g.y == 0 && emission->mapping.command.overload_g.z == 0;
    };
    for (std::uint32_t seq = 0; seq <= 1022; ++seq) sample(seq, 0, seq > 1000);
    CHECK(accepted(1022));
    CHECK(supervisor.latest_state()->launch.phase == domain::LaunchPhase::launched);
    CHECK(wait_for([&] { const auto e = serial->latest_emission(); return e && e->mapping.command.launched; }));
    sample(1030, 1);
    CHECK(accepted(1030));
    capture->push(100, 100);
    CHECK(wait_for([&] { return recorded->count == 1; }));
    const auto first_timestamp = recorded->timestamp.load();

    recorded->save_allowed = false;
    serial->writes_succeed = false;
    std::this_thread::sleep_for(80ms);
    CHECK(!is_zero()); // 主机等待不能推进设备计时。
    sample(1080, 1);
    CHECK(accepted(1080));
    CHECK(wait_for(is_zero)); // 无新相机帧、保存仍阻塞时也必须到时归零。
    CHECK(wait_for([&] { return recorded->finishing == 0; }));
    CHECK(completed == UINT64_MAX);
    recorded->save_allowed = true;
    std::this_thread::sleep_for(80ms);
    CHECK(capture->configurations == 1); // 失败的 0 写入不能重开相机。
    sample(1081, 1);
    CHECK(accepted(1081)); // 相机暂停、归零等待均不阻塞 IMU 接收与状态更新。
    CHECK(is_zero());
    CHECK(supervisor.latest_state()->launch.generation == 0);
    capture->push(101, 100); // 停止触发前的残留帧不能跨到新轮。
    serial->writes_succeed = true;
    CHECK(wait_for([&] {
        const auto e = serial->latest_emission();
        return capture->configurations == 2 && e && e->mapping.command.generation == 1;
    }));
    CHECK(!supervisor.latest_state()); // 新轮首个 IMU 前不能泄露上一轮已发射姿态。
    CHECK(recorded->count == 1);
    sample(1100, 1);
    CHECK(accepted(1100));
    CHECK(supervisor.latest_state()->launch.generation == 1);
    CHECK(!supervisor.latest_state()->attitude.valid);
    CHECK(supervisor.latest_state()->launch.phase == domain::LaunchPhase::pre_launch);
    CHECK(wait_for(is_zero));

    // 过期完成通知不能再次切代或重开采集；触发计数无需归零。
    completed = 0;
    std::this_thread::sleep_for(80ms);
    CHECK(capture->configurations == 2);
    for (std::uint32_t seq = 1101; seq <= 1200; ++seq) sample(seq, 1);
    CHECK(accepted(1200));
    CHECK(!supervisor.latest_state()->attitude.valid);
    CHECK(supervisor.latest_state()->launch.phase == domain::LaunchPhase::pre_launch);
    for (std::uint32_t seq = 1201; seq <= 2122; ++seq) sample(seq, 1, seq > 2100);
    CHECK(accepted(2122));
    CHECK(supervisor.latest_state()->attitude.valid);
    CHECK(supervisor.latest_state()->launch.phase == domain::LaunchPhase::launched);
    CHECK(wait_for([&] { const auto e = serial->latest_emission(); return e && e->mapping.command.launched; }));
    sample(2130, 2);
    CHECK(accepted(2130));
    capture->push(900, 900); // 相机帧号也无需从 0 开始。
    CHECK(wait_for([&] { return recorded->count == 2; }));
    CHECK(recorded->generation == 1);
    CHECK(recorded->timestamp <= first_timestamp); // 新设备相对轴不能被误判为上一轮时间倒退。
    recorded->save_allowed = false;
    sample(2180, 2);
    CHECK(accepted(2180));
    CHECK(wait_for(is_zero));
    CHECK(wait_for([&] { return recorded->finishing == 1; }));
    std::this_thread::sleep_for(80ms);
    CHECK(capture->configurations == 2); // 归零成功但保存尚未完成，不能重新布防。
    recorded->save_allowed = true;
    CHECK(wait_for([&] { return capture->configurations == 3; }));
    CHECK(wait_for(is_zero));
    CHECK(supervisor.running() && !supervisor.faulted());
    // 第三轮归零失败等待期间也必须可取消，不等待下一张相机图像或下一条 IMU。
    CHECK(wait_for([&] {
        const auto e = serial->latest_emission();
        return e && e->mapping.command.generation == 2;
    }));
    for (std::uint32_t seq = 2200; seq <= 3222; ++seq) sample(seq, 2, seq > 3200);
    CHECK(accepted(3222));
    CHECK(supervisor.latest_state()->launch.phase == domain::LaunchPhase::launched);
    serial->writes_succeed = false;
    sample(3280, 2);
    CHECK(accepted(3280));
    CHECK(wait_for(is_zero));
    std::this_thread::sleep_for(30ms);
    const auto stopping = std::chrono::steady_clock::now();
    supervisor.stop();
    CHECK(std::chrono::steady_clock::now() - stopping < 1s);
    return 0;
}
} // namespace

int main() {
    CHECK(two_rounds() == 0);
    return 0;
}
