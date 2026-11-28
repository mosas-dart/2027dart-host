#include <mosas/runtime/log_event.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>

#include "command_output_test_support.hpp"
#include "fakes/fake_algorithm_ports.hpp"
#include "fakes/fake_camera_source.hpp"
#include "fakes/fake_clock.hpp"
#include "fakes/fake_command_sink.hpp"
#include "fakes/fake_imu_source.hpp"
#include "test_support.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace mosas;
using namespace mosas::test;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

/** @brief 保存看门狗日志，并以条件变量等待指定事件，不依赖日志文件。 */
class LogProbe final : public runtime::IAsyncLogger {
public:
    bool start() override { return true; }
    void stop_and_flush() noexcept override {}
    runtime::SinkDiagnostics diagnostics() const noexcept override { return {}; }
    bool try_submit(const runtime::RuntimeLogEvent& event) noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        messages_.emplace_back(event.text.data());
        changed_.notify_all();
        return true;
    }
    bool wait_for(const std::string& text, std::size_t count) {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, 2s, [&] { return count_locked(text) >= count; });
    }
    std::size_t count(const std::string& text) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return count_locked(text);
    }
private:
    std::size_t count_locked(const std::string& text) const {
        return std::count_if(messages_.begin(), messages_.end(), [&](const auto& message) {
            return message.find(text) != std::string::npos;
        });
    }
    mutable std::mutex mutex_;
    std::condition_variable changed_;
    std::vector<std::string> messages_;
};

/** @brief 允许跨线程切换发射状态；固定传感器时间，以验证看门狗不依赖它。 */
class LaunchEstimator final : public ports::IFlightStateEstimator {
public:
    std::atomic<bool> launched{false};
    domain::FlightStateSnapshot update(const domain::ImuKinematicSample& sample) override {
        auto state = command_test_state(sample.time.monotonic_ns);
        state.launch.transition_time = command_test_time(0);
        if (!launched.load()) state.launch.phase = domain::LaunchPhase::pre_launch;
        return state;
    }
    void reset() noexcept override { launched = false; }
};

/** @brief 记录命令，并显式发布输出结果以模拟首帧前的发送失败和恢复。 */
class ObservedCommandSink final : public runtime::CommandSink {
public:
    FakeCommandSink submitted;
    bool start() override { command_output_.reset(); return submitted.start(); }
    void cancel() noexcept override { submitted.cancel(); }
    void stop() noexcept override { submitted.stop(); }
    bool try_submit(const domain::GuidanceCommand& request) noexcept override {
        return submitted.try_submit(request);
    }
    void set_active_generation(std::uint64_t generation) noexcept override {
        submitted.set_active_generation(generation);
        command_output_.invalidate();
    }
    /** @brief 以最新 IMU 状态映射空视觉邮箱，并发布指定的本地输出处置。 */
    void emit(domain::CommandEmissionDisposition disposition) {
        command_output_.complete(command_output_.prepare({}, 0), disposition);
    }
};

struct Fixture {
    explicit Fixture(int imu_timeout_ms = 80, int camera_timeout_ms = 120) {
        auto source = std::make_unique<FakeImuSource>(std::vector<runtime::ImuAngularVelocitySample>{});
        imu = source.get();
        auto camera_source = std::make_unique<FakeCameraSource>(std::vector<runtime::CameraFrame>{});
        camera = camera_source.get();
        auto output = std::make_unique<ObservedCommandSink>();
        command = &output->submitted;
        emission = output.get();
        auto logger = std::make_unique<LogProbe>();
        logs = logger.get();
        auto state_estimator = std::make_unique<LaunchEstimator>();
        launch = state_estimator.get();
        auto dependencies = mapped_dependencies();
        dependencies.hard_sync_engine = std::make_shared<EstimatorSyncEngine>(std::move(state_estimator), 64);
        dependencies.vision_detector = std::make_unique<FakeVisionDetector>();
        dependencies.los_estimator = std::make_unique<FakeLosEstimator>();
        dependencies.los_rate_filter = std::make_unique<FakeLosRateFilter>();
        dependencies.guidance_law = std::make_unique<FakeGuidanceLaw>();
        dependencies.monotonic_clock = std::make_unique<FakeClock>(0);
        runtime::RuntimeSupervisorConfig config;
        config.imu_stream_timeout_ms = imu_timeout_ms;
        config.camera_stream_timeout_ms = camera_timeout_ms;
        runtime::RuntimeOutputPorts outputs;
        outputs.logger = std::move(logger);
        supervisor = std::make_unique<runtime::RuntimeSupervisor>(std::move(source),
            std::move(camera_source), std::move(output), config, std::move(dependencies), std::move(outputs));
    }
    FakeImuSource* imu;
    FakeCameraSource* camera;
    FakeCommandSink* command;
    ObservedCommandSink* emission;
    LaunchEstimator* launch;
    LogProbe* logs;
    std::unique_ptr<runtime::RuntimeSupervisor> supervisor;
};

/** @brief 持续交付有效样本；设备时间与注入时钟均不推进。 */
class ImuFeed {
public:
    explicit ImuFeed(FakeImuSource& source) : source_(source), worker_([this] {
        source_.release();
        while (!stop_.load()) {
            runtime::ImuAngularVelocitySample sample{1'000'000'000, {0, 9.80665, 0}, {}};
            sample.last_trig_seq = trigger_sequence_.load();
            source_.push(sample);
            std::this_thread::sleep_for(10ms);
        }
    }) {}
    ~ImuFeed() { stop_ = true; worker_.join(); }
    void report_trigger(std::uint16_t sequence) { trigger_sequence_ = sequence; }
private:
    FakeImuSource& source_;
    std::atomic<std::uint16_t> trigger_sequence_{0};
    std::atomic<bool> stop_{false};
    std::thread worker_;
};

runtime::CameraFrame make_frame() {
    auto bytes = std::make_shared<std::vector<std::uint8_t>>(3, 0);
    runtime::CameraFrame frame;
    frame.trigger_event.exposure_start_ns = 1'000'000'000;
    frame.image.owner = bytes;
    frame.image.data = bytes->data();
    frame.image.data_size_bytes = bytes->size();
    frame.image.width = frame.image.height = 1;
    frame.image.stride_bytes = 3;
    frame.image.format = domain::PixelFormat::bgr8;
    return frame;
}

/** @return 阻塞采集时仍报错、断流去重、恢复再布防且重启无旧状态时返回 0。 */
int imu_outage_and_restart() {
    Fixture f;
    CHECK(f.supervisor->start());
    CHECK(f.camera->wait_until_capture_waiting(1s));
    CHECK(f.logs->wait_for("错误: IMU 数据断流", 1));
    CHECK(f.supervisor->running() && !f.supervisor->faulted());
    CHECK(f.supervisor->last_error().find("IMU 数据断流") != std::string::npos);
    std::this_thread::sleep_for(180ms);
    CHECK(f.logs->count("错误: IMU 数据断流") == 1);
    CHECK(f.logs->count("相机 数据断流") == 0); // 待机无图像属于正常情况。
    CHECK(f.command->cancel_count() == 0 && f.command->stop_count() == 0);
    CHECK(f.command->commands().empty()); // 看门狗不得提交归零命令。

    f.imu->push({1'000'000'000, {0, 9.80665, 0}, {}});
    f.imu->release();
    CHECK(f.logs->wait_for("IMU 数据流已恢复", 1));
    CHECK(f.logs->wait_for("错误: IMU 数据断流", 2));
    CHECK(!f.supervisor->faulted() && f.supervisor->running());
    f.supervisor->stop();
    const auto count = f.logs->count("错误: IMU 数据断流");
    std::this_thread::sleep_for(100ms);
    CHECK(f.logs->count("错误: IMU 数据断流") == count);

    const auto started = Clock::now();
    CHECK(f.supervisor->start());
    CHECK(f.supervisor->last_error().empty());
    CHECK(f.logs->wait_for("错误: IMU 数据断流", count + 1));
    CHECK(Clock::now() - started >= 80ms);
    CHECK(f.logs->count("相机 数据断流") == 0);
    const auto stopping = Clock::now();
    f.supervisor->stop();
    CHECK(Clock::now() - stopping < 200ms);
    return 0;
}

/** @return 正常供数不误报，相机只在发射后检测首帧与后续断流，恢复后可再次报警时返回 0。 */
int camera_arming_and_recovery() {
    Fixture f(200, 100);
    CHECK(f.supervisor->start());
    ImuFeed feed(*f.imu);
    f.camera->release();
    std::this_thread::sleep_for(250ms);
    CHECK(f.logs->count("数据断流") == 0);

    const auto launched = Clock::now();
    f.launch->launched = true;
    const auto launch_deadline = Clock::now() + 1s;
    while (!f.supervisor->latest_state() ||
           f.supervisor->latest_state()->launch.phase != domain::LaunchPhase::launched) {
        CHECK(Clock::now() < launch_deadline);
        std::this_thread::sleep_for(1ms);
    }
    domain::GuidanceCommand request;
    request.valid = request.launched = request.target_found = true;
    request.overload_g = {0, 0.3, 0.2};
    CHECK(f.command->try_submit(request));
    f.emission->emit(domain::CommandEmissionDisposition::io_rejected);
    CHECK(f.logs->wait_for("错误: 发射位输出超时", 1));
    CHECK(f.logs->count("相机 数据断流") == 0); // 内部已发射不等于发射位已成功写出。
    std::this_thread::sleep_for(150ms);
    CHECK(f.logs->count("发射位输出超时") == 1);
    const auto written = Clock::now();
    f.emission->emit(domain::CommandEmissionDisposition::serial_written);
    CHECK(f.logs->wait_for("发射位输出已恢复", 1));
    CHECK(f.logs->wait_for("错误: 相机 数据断流", 1));
    CHECK(Clock::now() - written >= 100ms);
    CHECK(Clock::now() - launched >= 250ms);
    CHECK(f.logs->count("计数为 0（初始值或回绕），不能单独判断是否已触发") == 1);
    std::this_thread::sleep_for(150ms);
    CHECK(f.logs->count("错误: 相机 数据断流") == 1);
    CHECK(f.logs->count("IMU 数据断流") == 0);
    CHECK(f.supervisor->running() && !f.supervisor->faulted());
    CHECK(f.command->commands().size() == 1);
    CHECK(f.command->commands().back().overload_g.y == 0.3);
    CHECK(f.command->cancel_count() == 0 && f.command->stop_count() == 0);

    feed.report_trigger(1);
    f.camera->push(make_frame());
    CHECK(f.logs->wait_for("相机 数据流已恢复", 1));
    f.emission->emit(domain::CommandEmissionDisposition::io_rejected); // 已成功输出过，不因后续失败解除相机监测。
    for (int i = 0; i < 15; ++i) {
        f.camera->push(make_frame());
        std::this_thread::sleep_for(10ms);
    }
    CHECK(f.logs->count("错误: 相机 数据断流") == 1);
    CHECK(f.logs->wait_for("错误: 相机 数据断流", 2));
    CHECK(f.logs->count("下位机已报告触发") == 1);
    CHECK(f.logs->count("IMU 数据断流") == 0);
    CHECK(f.supervisor->running() && !f.supervisor->faulted());
    f.supervisor->stop();
    return 0;
}

/** @return 公共运行时入口拒绝非正超时，避免无效配置造成持续报警时返回 0。 */
int invalid_thresholds() {
    for (const auto& thresholds : {std::pair<int, int>{0, 100}, {100, -1}}) {
        Fixture f(thresholds.first, thresholds.second);
        CHECK(!f.supervisor->start());
        CHECK(f.supervisor->last_error().find("watchdog") != std::string::npos);
        CHECK(!f.supervisor->faulted());
    }
    return 0;
}
} // namespace

int main() {
    CHECK(imu_outage_and_restart() == 0);
    CHECK(camera_arming_and_recovery() == 0);
    CHECK(invalid_thresholds() == 0);
    return 0;
}
