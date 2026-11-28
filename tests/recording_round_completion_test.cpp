#include <mosas/output/local_recording_session.hpp>

#include "test_support.hpp"

namespace {
using namespace mosas;

runtime::ProcessedFrame launched_frame(std::uint64_t generation) {
    runtime::ProcessedFrame frame;
    frame.flight_state.launch.generation = generation;
    frame.flight_state.launch.phase = domain::LaunchPhase::launched;
    frame.flight_state.launch.transition_time.monotonic_ns = 10;
    frame.frame.time.monotonic_ns = 20;
    return frame;
}

/** @return 两个 sink 成功完成同轮后才通知，通知仅消费一次且下一轮可独立完成时为 0。 */
int completion_barrier() {
    output::LocalRecordingConfig config;
    config.recording_path = "round.avi";
    config.mode = output::LocalRecordingMode::launch_window;
    config.window_duration_ns = 100;
    output::LocalRecordingSession session(config);
    for (std::uint64_t generation = 0; generation < 2; ++generation) {
        auto frame = launched_frame(generation);
        for (const auto sink : {output::LocalRecordingSinkKind::video,
                                output::LocalRecordingSinkKind::telemetry}) {
            CHECK(session.classify(frame, sink).action == output::LocalWindowAction::record);
        }
        CHECK(!session.take_completed_generation());
        session.mark_completed(output::LocalRecordingSinkKind::video, generation);
        CHECK(!session.take_completed_generation()); // CSV 尚未成功保存，不能复位。
        session.mark_completed(output::LocalRecordingSinkKind::video, generation);
        CHECK(!session.take_completed_generation());
        session.mark_completed(output::LocalRecordingSinkKind::telemetry, generation);
        CHECK(session.take_completed_generation() == generation);
        CHECK(!session.take_completed_generation());
        session.mark_completed(output::LocalRecordingSinkKind::telemetry, generation);
        CHECK(!session.take_completed_generation());
        CHECK(session.classify(frame, output::LocalRecordingSinkKind::video).action ==
              output::LocalWindowAction::ignore);
    }
    session.reset();
    CHECK(!session.take_completed_generation());
    CHECK(session.classify(launched_frame(0), output::LocalRecordingSinkKind::video).action ==
          output::LocalWindowAction::record);
    return 0;
}

/** @return 没有相机帧的空窗口也可独立收尾，重复通知不重复完成时为 0。 */
int empty_window_completion() {
    output::LocalRecordingConfig config;
    config.recording_path = "empty.avi";
    config.mode = output::LocalRecordingMode::launch_window;
    output::LocalRecordingSession session(config);
    session.mark_completed(output::LocalRecordingSinkKind::video, 0);
    CHECK(!session.take_completed_generation());
    session.mark_completed(output::LocalRecordingSinkKind::telemetry, 0);
    CHECK(session.take_completed_generation() == 0);
    session.mark_completed(output::LocalRecordingSinkKind::video, 0);
    session.mark_completed(output::LocalRecordingSinkKind::telemetry, 0);
    CHECK(!session.take_completed_generation());
    return 0;
}

/** @return 连续内录不产生整轮复位通知时为 0。 */
int continuous_does_not_rearm() {
    output::LocalRecordingConfig config;
    config.recording_path = "continuous.avi";
    output::LocalRecordingSession session(config);
    for (const auto sink : {output::LocalRecordingSinkKind::video,
                            output::LocalRecordingSinkKind::telemetry}) {
        CHECK(session.classify(launched_frame(0), sink).action == output::LocalWindowAction::record);
        session.mark_completed(sink, 0);
    }
    CHECK(!session.take_completed_generation());
    return 0;
}
} // namespace

int main() {
    CHECK(completion_barrier() == 0);
    CHECK(empty_window_completion() == 0);
    CHECK(continuous_does_not_rearm() == 0);
    return 0;
}
