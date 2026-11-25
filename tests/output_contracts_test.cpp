#include <mosas/runtime/output_ports.hpp>

#include "test_support.hpp"

#include <type_traits>

int main() {
    using namespace mosas::runtime;

    static_assert(std::is_abstract_v<IVideoRecorder>);
    static_assert(std::is_abstract_v<ITelemetryRecorder>);
    static_assert(std::is_abstract_v<IVisualizationSink>);
    static_assert(std::is_abstract_v<IImuRecorder>);
    static_assert(std::is_abstract_v<IAsyncLogger>);
    // Producers can construct log payloads without the concrete logger header.
    static_assert(std::is_trivially_copyable_v<RuntimeLogEvent>);
    const RuntimeLogEvent event{};
    CHECK(event.kind == RuntimeLogEventKind::diagnostic);
    CHECK(event.text.back() == '\0');

    const RuntimeOutputDiagnostics empty{};
    CHECK(!empty.video.enabled);
    CHECK(empty.video.healthy);
    CHECK(empty.video.accepted_count == 0);
    CHECK(empty.video.dropped_count == 0);
    CHECK(empty.video.failure_count == 0);
    CHECK(empty.video.queue_depth == 0);
    CHECK(empty.video.queue_capacity == 0);
    CHECK(empty.video.last_error.empty());
    CHECK(!empty.telemetry.enabled);
    CHECK(!empty.visualization.enabled);
    CHECK(!empty.imu_recording.enabled);
    CHECK(!empty.logging.enabled);

    return 0;
}
