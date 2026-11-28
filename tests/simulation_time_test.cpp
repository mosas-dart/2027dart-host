#include <mosas/simulation/simulation_sources.hpp>
#include <mosas/simulation/simulation_sync_engine.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>
#include "fakes/fake_algorithm_ports.hpp"
#include "fakes/fake_command_sink.hpp"
#include "test_support.hpp"
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <unistd.h>

namespace {
using namespace mosas;
using namespace std::chrono_literals;
class FrameRecorder final : public runtime::IVideoRecorder {
public:
    bool finish_window(std::uint64_t) override { return true; }
    bool start() override { return true; }
    void reset() noexcept override {}
    bool record(const runtime::ProcessedFrame& frame) override {
        std::lock_guard<std::mutex> lock(mutex);frames.push_back(frame);cv.notify_all();return true;
    }
    void cancel() noexcept override {}
    void stop() noexcept override {}
    std::string last_error() const override { return {}; }
    std::mutex mutex;std::condition_variable cv;std::vector<runtime::ProcessedFrame> frames;
};
/** @brief 真实会话上的非 1 ms 样本通过仿真适配贯穿状态、识别、命令和记录。 */
int verify_frame_metadata() {
    char directory[]="/tmp/mosas-sim-time-XXXXXX";
    CHECK(::mkdtemp(directory));
    {
        using namespace dart_sim_transport;
        CameraInfo info;info.width=info.height=2;info.stride=6;info.imu_hz=50;
        const std::string socket=std::string(directory)+"/model";
        Endpoint server(socket,{91,0,Session{0,Phase::ready,3},info});
        auto session=std::make_shared<adapters::SimulationSession>(socket);
        CHECK(session->wait_ready(1s));
        auto estimator=std::make_unique<test::FakeFlightStateEstimator>();auto* estimator_control=estimator.get();
        auto engine=std::make_shared<adapters::SimulationSyncEngine>(session,std::move(estimator),hard_sync::Mat3d{1,0,0,0,1,0,0,0,1});
        auto recorder=std::make_unique<FrameRecorder>();auto* recording=recorder.get();
        runtime::RuntimeOutputPorts outputs;outputs.video=std::move(recorder);
        auto sink=std::make_unique<test::FakeCommandSink>();auto* sink_control=sink.get();
        auto vision=std::make_unique<test::FakeVisionDetector>();auto* vision_control=vision.get();
        auto los=std::make_unique<test::FakeLosEstimator>();los->set_result({true,{1,0,0}});
        auto rate=std::make_unique<test::FakeLosRateFilter>();auto* rate_control=rate.get();
        auto guidance=std::make_unique<test::FakeGuidanceLaw>();domain::GuidanceOutput g;g.valid=true;g.command.overload_g={0,2,3};guidance->set_result(g);
        auto dependencies=test::mapped_dependencies();dependencies.hard_sync_engine=engine;
        dependencies.vision_detector=std::move(vision);dependencies.los_estimator=std::move(los);
        dependencies.los_rate_filter=std::move(rate);dependencies.guidance_law=std::move(guidance);
        dependencies.monotonic_clock=std::make_unique<adapters::SimulationClock>(session);
        runtime::RuntimeSupervisor supervisor(std::make_unique<adapters::SimulationImuSource>(session),
            std::make_unique<adapters::SimulationCameraSource>(session,20'000'000),std::move(sink),{},std::move(dependencies),std::move(outputs));
        session->bind_watermark([&]{return supervisor.latest_state();});
        CHECK(supervisor.start());
        domain::FlightStateSnapshot state;state.attitude.valid=true;state.launch.phase=domain::LaunchPhase::launched;
        state.launch.transition_time=domain::make_simulation_time(0);estimator_control->set_result(state);
        domain::VisionDetection detection;detection.observation.valid=true;vision_control->push(detection);vision_control->push(detection);
        domain::LosRateEstimate r;r.valid=true;r.angular_velocity.valid=true;rate_control->set_result(r);
        CHECK(server.submit(Imu{3,{0,0,9.80665},{}},0));
        CHECK(server.submit(Imu{3,{0,0,9.80665},{}},20'000'000));
        const auto deadline=std::chrono::steady_clock::now()+1s;
        while(std::chrono::steady_clock::now()<deadline){auto s=supervisor.latest_state();if(s&&s->time.monotonic_ns==20'000'000)break;std::this_thread::yield();}
        CHECK(supervisor.latest_state()&&supervisor.latest_state()->time.monotonic_ns==20'000'000);
        for (auto t:{5'000'000LL,15'000'000LL}) {
            CHECK(server.submit(Image{2,2,6,PixelFormat::rgb8,Bytes(12,0)},t));
            std::unique_lock<std::mutex> lock(recording->mutex);
            const auto count=t==5'000'000?1U:2U;
            CHECK(recording->cv.wait_for(lock,1s,[&]{return recording->frames.size()==count;}));
        }
        supervisor.stop();session->clear_watermark();session->stop();
        CHECK(!supervisor.faulted());
        for(const auto& frame:recording->frames){
            CHECK(frame.frame.trigger_event.exposure_start_ns==-1);
            CHECK(frame.frame.time.source==domain::TimestampSource::simulation);
            CHECK(frame.vision_detection.observation.time.source==domain::TimestampSource::simulation);
            CHECK(frame.flight_state.time.source==domain::TimestampSource::simulation);
            CHECK(frame.flight_state.attitude.time.source==domain::TimestampSource::simulation);
            CHECK(frame.flight_state.launch.transition_time.source==domain::TimestampSource::simulation);
            CHECK(frame.guidance.command.source_time.source==domain::TimestampSource::simulation);
        }
        const auto requests=sink_control->commands();CHECK(requests.size()==2);
        CHECK(!requests[0].valid&&requests[0].source_time.monotonic_ns==5'000'000);
        CHECK(requests[1].valid&&requests[1].source_time.monotonic_ns==15'000'000);
        CHECK(requests[0].source_time.source==domain::TimestampSource::simulation);
        CHECK(requests[1].source_time.source_time_ns==15'000'000);
    }
    std::filesystem::remove_all(directory);
    return 0;
}
}
int main(){
    using namespace mosas;
    for(const auto mode:{runtime::LaunchDetectionMode::acceleration,runtime::LaunchDetectionMode::two_stage}){
        runtime::FlightStateEstimatorConfig config;config.launch_detection_mode=mode;
        runtime::FlightStateEstimator estimator(config);
        domain::FlightStateSnapshot flight;
        const int trigger=mode==runtime::LaunchDetectionMode::two_stage?72:54;
        for(int i=0;i<80;++i){
            domain::ImuKinematicSample input;input.time=domain::make_simulation_time(i*5'000'000);
            input.acceleration={i>=50&&i<70?250.0:0.0,i>=70?0.0:9.80665,0.0};
            flight=estimator.update(input);
            CHECK((flight.launch.phase==domain::LaunchPhase::launched)==(i>=trigger));
        }
        CHECK(flight.launch.transition_time.monotonic_ns==trigger*5'000'000);
        CHECK(flight.launch.transition_time.source==domain::TimestampSource::simulation);
        CHECK(flight.launch.transition_time.source_time_ns==flight.launch.transition_time.monotonic_ns);
    }
    CHECK(verify_frame_metadata()==0);
    return 0;
}
