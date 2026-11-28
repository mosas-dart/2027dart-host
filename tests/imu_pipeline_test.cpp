#include "fakes/fake_algorithm_ports.hpp"
#include "fakes/fake_imu_source.hpp"
#include "test_support.hpp"

#include <mosas/hard_sync/hard_sync_engine.hpp>
#include <mosas/guidance/command_output_mapper.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>

#include "imu_pipeline.hpp"
#include "launch_generation_coordinator.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

class GenerationCommandSink final : public mosas::runtime::CommandSink {
public:
    bool start() override { return true; }

    bool try_submit(
        const mosas::runtime::GuidanceCommand& command) noexcept override {
        if (command.generation != active_generation_) {
            return false;
        }
        pending_commands_.push_back(command);
        return true;
    }

    void set_active_generation(std::uint64_t generation) noexcept override {
        active_generation_ = generation;
    }

    std::uint64_t active_generation() const noexcept {
        return active_generation_;
    }

    std::vector<mosas::runtime::GuidanceCommand> drain_pending() {
        std::vector<mosas::runtime::GuidanceCommand> sent;
        for (const auto& command : pending_commands_) {
            if (command.generation == active_generation_) {
                sent.push_back(command);
            }
        }
        pending_commands_.clear();
        return sent;
    }

private:
    std::uint64_t active_generation_ = 0;
    std::vector<mosas::runtime::GuidanceCommand> pending_commands_;
};

}  // namespace

int main() {
    using namespace mosas;
    using namespace std::chrono_literals;

    runtime::LaunchGenerationCoordinator generation_coordinator;
    GenerationCommandSink command_sink;
    generation_coordinator.reset(command_sink);
    CHECK(generation_coordinator.current() == 0);
    const bool initial_command_accepted =
        generation_coordinator.with_generation([&](std::uint64_t generation) {
            runtime::GuidanceCommand command{};
            command.generation = generation;
            return command_sink.try_submit(command);
        });
    CHECK(initial_command_accepted);
    generation_coordinator.reset(command_sink, 1);
    CHECK(generation_coordinator.current() == 1);
    CHECK(command_sink.active_generation() == 1);
    CHECK(command_sink.drain_pending().empty());
    const bool stale_command_accepted =
        generation_coordinator.with_generation([&](std::uint64_t) {
            runtime::GuidanceCommand command{};
            command.generation = 0;
            return command_sink.try_submit(command);
        });
    CHECK(!stale_command_accepted);
    const bool current_command_accepted =
        generation_coordinator.with_generation([&](std::uint64_t generation) {
            runtime::GuidanceCommand command{};
            command.generation = generation;
            return command_sink.try_submit(command);
        });
    CHECK(current_command_accepted);
    const auto transmitted_commands = command_sink.drain_pending();
    CHECK(transmitted_commands.size() == 1);
    CHECK(transmitted_commands[0].generation == 1);

    std::atomic<bool> stop_requested{false};
    std::mutex fault_mutex;
    std::condition_variable fault_condition;
    std::string fault_message;
    {
        runtime::ImuAngularVelocitySample first{1, {0.0, 9.80665, 0.0}, {}, 0.0, 0.0};
        first.imu_index = 9; first.last_trig_seq = 1; first.trigger_flag = 1;
        auto duplicate = first; duplicate.acceleration.x = 123;
        auto backward = first; backward.imu_index = 8;
        auto next = first; next.imu_index = 10; next.trigger_flag = 0;
        auto source = std::make_unique<test::FakeImuSource>(
            std::vector<runtime::ImuAngularVelocitySample>{first, duplicate, backward, next});
        auto* input = source.get();
        hard_sync::HardSyncConfig config; config.trig_div = 8;
        std::shared_ptr<hard_sync::IHardSyncEngine> engine = hard_sync::create_hard_sync_engine(
            config, std::make_unique<runtime::FlightStateEstimator>());
        std::vector<std::pair<std::uint32_t, std::uint8_t>> recorded;
        runtime::ImuPipelineCallbacks recording;
        recording.stop_requested = [&] { return stop_requested.load(); };
        recording.try_record_sample = [&](const domain::ImuKinematicSample& sample) {
            std::lock_guard<std::mutex> lock(fault_mutex);
            recorded.emplace_back(sample.imu_index, sample.trigger_flag);
            fault_condition.notify_all(); return true;
        };
        runtime::ImuPipeline sequence_pipeline(std::move(source), engine, generation_coordinator, recording);
        CHECK(sequence_pipeline.start_source().status == runtime::SourceStatus::ok);
        sequence_pipeline.reset();
        hard_sync::ImuSyncPacket packet; packet.acc_mps2[1] = 9.80665;
        for (std::uint32_t i = 0; i <= 200; ++i) {
            packet.imu_seq = 0U - 200U + i;
            CHECK(engine->on_imu_packet(packet));
        }
        packet.imu_seq = 8; packet.last_trig_seq = 1;
        CHECK(engine->on_imu_packet(packet));
        sequence_pipeline.start_worker(); input->release();
        {
            std::unique_lock<std::mutex> lock(fault_mutex);
            CHECK(fault_condition.wait_for(lock, 1s, [&] { return recorded.size() >= 2; }));
            CHECK((recorded == std::vector<std::pair<std::uint32_t, std::uint8_t>>{{9, 1}, {10, 0}}));
        }
        CHECK(sequence_pipeline.latest_state()->time.monotonic_ns == 210'000'000);
        stop_requested = true;
        sequence_pipeline.cancel_source(); sequence_pipeline.join_worker(); sequence_pipeline.stop_source();
        stop_requested = false;
    }
    {
        std::vector<runtime::ImuAngularVelocitySample> samples;
        for (std::uint32_t seq = 0; seq <= 1022; ++seq) {
            runtime::ImuAngularVelocitySample sample{
                static_cast<std::int64_t>(seq) * 1'000'000,
                {seq <= 1000 ? 0.0 : 40.0, seq <= 1000 ? 9.80665 : 0.0, 0},
                {}, 0, 0};
            sample.imu_index = seq;
            sample.angular_velocity.z = 0.01; // 原始 CSV 保留零偏，发布姿态使用去偏角速度。
            samples.push_back(sample);
        }
        auto source = std::make_unique<test::FakeImuSource>(samples);
        auto* input = source.get();
        auto engine = hard_sync::create_hard_sync_engine(
            {}, std::make_unique<runtime::FlightStateEstimator>());
        runtime::ImuPipelineCallbacks launch_callbacks;
        launch_callbacks.stop_requested = [&] { return stop_requested.load(); };
        std::vector<domain::ImuKinematicSample> recorded;
        std::vector<std::string> state_logs;
        launch_callbacks.log = [&](const std::string& message) {
            std::lock_guard<std::mutex> lock(fault_mutex);
            state_logs.push_back(message);
        };
        const auto log_count = [&](const std::string& text) {
            std::lock_guard<std::mutex> lock(fault_mutex);
            return std::count_if(state_logs.begin(), state_logs.end(), [&](const auto& message) {
                return message.find(text) != std::string::npos;
            });
        };
        launch_callbacks.try_record_sample = [&](const domain::ImuKinematicSample& sample) {
            std::lock_guard<std::mutex> lock(fault_mutex);
            recorded.push_back(sample);
            fault_condition.notify_all();
            return true;
        };
        runtime::ImuPipeline launch_pipeline(std::move(source), std::move(engine),
                                              generation_coordinator, launch_callbacks);
        CHECK(launch_pipeline.start_source().status == runtime::SourceStatus::ok);
        launch_pipeline.reset();
        launch_pipeline.start_worker();
        input->release();
        {
            std::unique_lock<std::mutex> lock(fault_mutex);
            CHECK(fault_condition.wait_for(lock, 1s, [&] { return recorded.size() == samples.size(); }));
            // 没有相机，静止初始化和发射前后的每个有效样本仍完整交给 IMU 记录端。
            for (std::size_t i = 0; i < recorded.size(); ++i) {
                CHECK(recorded[i].time.monotonic_ns == static_cast<std::int64_t>(i) * 1'000'000);
                CHECK(recorded[i].time.source_domain == domain::ClockDomain::device_sequence);
                CHECK(recorded[i].generation == generation_coordinator.current());
                CHECK_NEAR(recorded[i].angular_velocity.z, 0.01, 1e-12);
            }
        }
        CHECK(launch_pipeline.latest_state()->launch.phase == domain::LaunchPhase::launched);
        CHECK(launch_pipeline.latest_state()->time.monotonic_ns == 1022'000'000);
        domain::CommandOutputContext context;
        context.generation = context.active_generation = generation_coordinator.current();
        context.latest_state = launch_pipeline.latest_state();
        context.output_enabled = true;
        CHECK(context.latest_state->time.is_valid());
        CHECK(context.latest_state->attitude.valid);
        const auto command = guidance::CommandOutputMapper().map({}, context).command;
        CHECK(command.launched && !command.target_found && !command.valid);
        CHECK(command.overload_g.y == 0 && command.overload_g.z == 0);
        guidance::CommandMappingConfig delayed;
        delayed.debug.mode = guidance::GuidanceDebugMode::launch_delay;
        delayed.debug.trigger_delay_ms = 1;
        delayed.debug.yaw_overload_g = 0.2;
        context.emit_time_ns = 0; // 与设备时间不同原点；不应参与发射延时计算。
        CHECK(guidance::CommandOutputMapper(delayed).map({}, context).command.valid);
        CHECK(log_count("等待 IMU 静止初始化") == 1);
        CHECK(log_count("IMU 静止初始化完成") == 1);
        CHECK(log_count("发射确认:") == 1);

        // 显式切代必须清除去重状态，且不等待相机重新初始化。
        const auto next_generation = generation_coordinator.current() + 1;
        generation_coordinator.reset(command_sink, next_generation);
        for (auto sample : samples) {
            sample.imu_index += static_cast<std::uint32_t>(samples.size());
            input->push(sample);
        }
        {
            std::unique_lock<std::mutex> lock(fault_mutex);
            CHECK(fault_condition.wait_for(lock, 1s, [&] { return recorded.size() == 2 * samples.size(); }));
            for (std::size_t i = samples.size(); i < recorded.size(); ++i) {
                CHECK(recorded[i].generation == next_generation);
                CHECK(recorded[i].time.monotonic_ns ==
                      static_cast<std::int64_t>(i - samples.size()) * 1'000'000);
            }
        }
        CHECK(launch_pipeline.latest_state()->launch.generation == next_generation);
        CHECK(launch_pipeline.latest_state()->launch.phase == domain::LaunchPhase::launched);
        CHECK(log_count("等待 IMU 静止初始化") == 2);
        CHECK(log_count("IMU 静止初始化完成") == 2);
        CHECK(log_count("发射确认:") == 2);
        stop_requested = true;
        launch_pipeline.cancel_source();
        launch_pipeline.join_worker();
        launch_pipeline.stop_source();
        launch_pipeline.reset();
        CHECK(!launch_pipeline.latest_state());
        stop_requested = false;
    }
    auto bad_source = std::make_unique<test::FakeImuSource>(
        std::vector<runtime::ImuAngularVelocitySample>{
            {0, {std::numeric_limits<double>::quiet_NaN(), 0.0, 9.80665}, {}, 0.0, 0.0}});
    auto* bad_source_control = bad_source.get();
    runtime::ImuPipelineCallbacks callbacks;
    callbacks.stop_requested = [&] { return stop_requested.load(); };
    callbacks.try_record_sample = [](const domain::ImuKinematicSample&) {
        return true;
    };
    callbacks.report_fault = [&](std::string message) {
        {
            std::lock_guard<std::mutex> lock(fault_mutex);
            fault_message = std::move(message);
        }
        fault_condition.notify_all();
    };
    runtime::ImuPipeline pipeline(
        std::move(bad_source),
        hard_sync::create_hard_sync_engine({}, std::make_unique<runtime::FlightStateEstimator>()),
        generation_coordinator, callbacks);
    CHECK(pipeline.start_source().status == runtime::SourceStatus::ok);
    pipeline.reset();
    pipeline.start_worker();
    bad_source_control->release();
    {
        std::unique_lock<std::mutex> lock(fault_mutex);
        CHECK(fault_condition.wait_for(lock, 1s,
                                       [&] { return !fault_message.empty(); }));
        CHECK(fault_message ==
              "imu source returned an invalid kinematic sample");
    }
    CHECK(!pipeline.latest_state().has_value());
    pipeline.cancel_source();
    pipeline.join_worker();
    pipeline.stop_source();

    {
        std::lock_guard<std::mutex> lock(fault_mutex);
        fault_message.clear();
    }
    stop_requested.store(false);
    runtime::ImuAngularVelocitySample recording_sample{
        1, {0.0, 0.0, 9.80665}, {0.0, 0.0, 0.0}, 0.0, 0.0};
    recording_sample.outer_loop_y_rad_s = -1.234;
    recording_sample.outer_loop_p_rad_s = 2.345;
    recording_sample.imu_index = UINT32_MAX;
    recording_sample.last_trig_seq = 321;
    recording_sample.trigger_flag = 1;
    auto recording_failure_source = std::make_unique<test::FakeImuSource>(
        std::vector<runtime::ImuAngularVelocitySample>{recording_sample});
    auto* recording_failure_source_control = recording_failure_source.get();
    runtime::ImuPipelineCallbacks recording_failure_callbacks;
    recording_failure_callbacks.stop_requested =
        [&] { return stop_requested.load(); };
    bool recording_metadata_preserved = false;
    recording_failure_callbacks.try_record_sample =
        [&](const domain::ImuKinematicSample& sample) {
            recording_metadata_preserved = sample.imu_index == UINT32_MAX &&
                sample.last_trig_seq == 321 && sample.trigger_flag == 1 &&
                sample.outer_loop_y_rad_s == -1.234 &&
                sample.outer_loop_p_rad_s == 2.345 &&
                sample.time.monotonic_ns == 0;
            return false;
        };
    recording_failure_callbacks.report_fault = [&](std::string message) {
        {
            std::lock_guard<std::mutex> lock(fault_mutex);
            fault_message = std::move(message);
        }
        fault_condition.notify_all();
    };
    std::shared_ptr<hard_sync::IHardSyncEngine> recording_engine =
        hard_sync::create_hard_sync_engine({}, std::make_unique<runtime::FlightStateEstimator>());
    runtime::ImuPipeline recording_failure_pipeline(
        std::move(recording_failure_source),
        recording_engine,
        generation_coordinator, std::move(recording_failure_callbacks));
    CHECK(recording_failure_pipeline.start_source().status ==
          runtime::SourceStatus::ok);
    recording_failure_pipeline.reset();
    recording_failure_pipeline.start_worker();
    recording_failure_source_control->release();
    {
        std::unique_lock<std::mutex> lock(fault_mutex);
        CHECK(fault_condition.wait_for(
            lock, 1s, [&] { return !fault_message.empty(); }));
        CHECK(fault_message == "failed to record IMU sample");
    }
    recording_failure_pipeline.cancel_source();
    recording_failure_pipeline.join_worker();
    recording_failure_pipeline.stop_source();
    CHECK(recording_metadata_preserved);
    const auto recorded_state = recording_failure_pipeline.latest_state();
    CHECK(recorded_state.has_value());
    CHECK(recorded_state->time.monotonic_ns == 0);
    CHECK(recorded_state->imu_sample.time.monotonic_ns == 0);
    CHECK(!recorded_state->attitude.valid);
    CHECK(recorded_state->imu_sample.imu_index == UINT32_MAX);
    CHECK(recorded_state->imu_sample.last_trig_seq == 321);
    CHECK(recorded_state->imu_sample.trigger_flag == 1);
    CHECK_NEAR(recorded_state->imu_sample.outer_loop_y_rad_s, -1.234, 1e-12);
    CHECK_NEAR(recorded_state->imu_sample.outer_loop_p_rad_s, 2.345, 1e-12);

    stop_requested.store(false);
    auto blocked_source = std::make_unique<test::FakeImuSource>(
        std::vector<runtime::ImuAngularVelocitySample>{
            {1, {0.0, 0.0, 9.80665}, {0.0, 0.0, 0.0}, 0.0, 0.0}});
    auto* blocked_source_control = blocked_source.get();
    std::string cancel_fault;
    runtime::ImuPipelineCallbacks blocked_callbacks;
    blocked_callbacks.stop_requested = [&] { return stop_requested.load(); };
    blocked_callbacks.try_record_sample =
        [](const domain::ImuKinematicSample&) { return true; };
    blocked_callbacks.report_fault = [&](std::string message) {
        std::lock_guard<std::mutex> lock(fault_mutex);
        cancel_fault = std::move(message);
        fault_condition.notify_all();
    };
    runtime::ImuPipeline blocked_pipeline(
        std::move(blocked_source),
        hard_sync::create_hard_sync_engine({}, std::make_unique<runtime::FlightStateEstimator>()),
        generation_coordinator, std::move(blocked_callbacks));
    CHECK(blocked_pipeline.start_source().status == runtime::SourceStatus::ok);
    blocked_pipeline.reset();
    blocked_pipeline.start_worker();
    const auto wait_deadline = std::chrono::steady_clock::now() + 1s;
    while (blocked_source_control->wait_count() == 0 &&
           std::chrono::steady_clock::now() < wait_deadline) {
        std::this_thread::yield();
    }
    CHECK(blocked_source_control->wait_count() > 0);
    stop_requested.store(true);
    blocked_pipeline.cancel_source();
    blocked_pipeline.join_worker();
    blocked_pipeline.stop_source();
    CHECK(cancel_fault.empty());
    return 0;
}
