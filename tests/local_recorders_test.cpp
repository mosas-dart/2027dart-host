#include <mosas/output/imu_csv_recorder.hpp>
#include <mosas/output/local_recording_session.hpp>
#include <mosas/hard_sync/hard_sync_engine.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>
#include "fakes/fake_command_sink.hpp"
#include "fakes/fake_imu_source.hpp"
#include "imu_pipeline.hpp"
#include "launch_generation_coordinator.hpp"
#include <mosas/output/local_video_recorder.hpp>
#include <mosas/output/telemetry_csv_recorder.hpp>

#include <mosas/output/output_mapping.hpp>

#include "body_vector_test_support.hpp"
#include "output_dispatcher.hpp"
#include "test_support.hpp"

#include <mosas/runtime/command_output.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/videoio.hpp>

namespace {

class TemporaryDirectory final {
public:
    TemporaryDirectory() {
        const auto suffix = std::chrono::steady_clock::now()
                                .time_since_epoch()
                                .count();
        path_ = std::filesystem::temp_directory_path() /
                ("mosas_local_recorders_" + std::to_string(suffix));
        std::filesystem::create_directories(path_);
    }

    ~TemporaryDirectory() {
        std::error_code ignored;
        std::filesystem::remove_all(path_, ignored);
    }

    const std::filesystem::path& path() const noexcept { return path_; }

private:
    std::filesystem::path path_;
};

mosas::runtime::ProcessedFrame make_frame(std::uint64_t frame_id,
                                          std::int64_t timestamp_ns,
                                          std::int64_t transition_ns = -1,
                                          std::uint64_t generation = 0) {
    constexpr int kWidth = 16;
    constexpr int kHeight = 16;
    auto pixels = std::make_shared<std::vector<std::uint8_t>>(
        kWidth * kHeight * 3, static_cast<std::uint8_t>(frame_id));
    mosas::runtime::ProcessedFrame frame{};
    frame.frame.source_frame_id = frame_id;
    frame.frame.time.monotonic_ns = timestamp_ns;
    frame.frame.trigger_event.host_rx_ms = (timestamp_ns + 1) / 1e6;
    frame.frame.image.owner = pixels;
    frame.frame.image.data = pixels->data();
    frame.frame.image.data_size_bytes = pixels->size();
    frame.frame.image.width = kWidth;
    frame.frame.image.height = kHeight;
    frame.frame.image.stride_bytes = kWidth * 3;
    frame.frame.image.format = mosas::domain::PixelFormat::bgr8;
    frame.flight_state.time.monotonic_ns = timestamp_ns;
    frame.flight_state.launch.generation = generation;
    frame.flight_state.launch.transition_time.monotonic_ns = transition_ns;
    if (transition_ns >= 0) {
        frame.flight_state.launch.phase = mosas::domain::LaunchPhase::launched;
    }
    return frame;
}

mosas::output::LocalRecordingConfig make_config(
    const std::filesystem::path& path,
    mosas::output::LocalRecordingMode mode) {
    mosas::output::LocalRecordingConfig config;
    config.recording_path = path.string();
    config.fps = 10.0;
    config.width = 16;
    config.height = 16;
    config.mode = mode;
    config.window_duration_ns = 30;
    return config;
}

std::vector<std::filesystem::path> find_extension(
    const std::filesystem::path& directory, const std::string& extension) {
    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        if (entry.path().extension() == extension) {
            files.push_back(entry.path());
        }
    }
    return files;
}

std::vector<std::string> read_lines(const std::filesystem::path& path) {
    std::ifstream input(path);
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(input, line)) {
        lines.push_back(line);
    }
    return lines;
}

/** @return CSV 行按逗号拆分出的字段数组。 */
std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> tokens;
    std::string::size_type start = 0;
    while (true) {
        const auto end = line.find(',', start);
        if (end == std::string::npos) {
            tokens.push_back(line.substr(start));
            break;
        }
        tokens.push_back(line.substr(start, end - start));
        start = end + 1;
    }
    return tokens;
}

std::size_t count_video_frames(const std::filesystem::path& path) {
    cv::VideoCapture video(path.string());
    if (!video.isOpened()) {
        return 0;
    }
    std::size_t count = 0;
    cv::Mat frame;
    while (video.read(frame)) {
        ++count;
    }
    return count;
}

/** @return 没有任何相机输入时，静止初始化、发射前后所有有效 IMU 样本均以设备时间写入真实 CSV。 */
int device_time_imu_csv_without_camera() {
    using namespace mosas;
    TemporaryDirectory directory;
    output::ImuCsvRecorder recorder((directory.path() / "imu_only.avi").string());
    CHECK(recorder.start());
    std::vector<runtime::ImuAngularVelocitySample> samples;
    for (std::uint32_t i = 0; i <= 1022; ++i) {
        runtime::ImuAngularVelocitySample sample{-1,
            {i <= 1000 ? 0.0 : 40.0, i <= 1000 ? 9.80665 : 0.0, 0}, {0, 0, 0.01}};
        sample.imu_index = 5000 + i;
        sample.received_timestamp_ns = 9'000'000'000 + i * 1'000'100LL;
        sample.last_trig_seq = static_cast<std::uint16_t>(i / 10);
        samples.push_back(sample);
    }
    auto source = std::make_unique<test::FakeImuSource>(samples);
    auto* input = source.get();
    test::FakeCommandSink commands;
    runtime::LaunchGenerationCoordinator generations;
    generations.reset(commands);
    std::atomic<bool> stop{false}, fault{false};
    std::atomic<std::size_t> recorded{0};
    runtime::ImuPipelineCallbacks callbacks;
    callbacks.stop_requested = [&] { return stop.load(); };
    callbacks.report_fault = [&](std::string) { fault = true; };
    callbacks.try_record_sample = [&](const domain::ImuKinematicSample& sample) {
        const bool accepted = recorder.try_record(sample);
        if (accepted) ++recorded;
        return accepted;
    };
    runtime::ImuPipeline pipeline(std::move(source),
        hard_sync::create_hard_sync_engine({}, std::make_unique<runtime::FlightStateEstimator>()),
        generations, std::move(callbacks));
    CHECK(pipeline.start_source().status == runtime::SourceStatus::ok);
    pipeline.reset();
    pipeline.start_worker();
    input->release();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (recorded < samples.size() && !fault && std::chrono::steady_clock::now() < deadline)
        std::this_thread::yield();
    stop = true;
    pipeline.cancel_source();
    pipeline.join_worker();
    pipeline.stop_source();
    recorder.stop();
    CHECK(!fault && recorded == samples.size());
    CHECK(recorder.diagnostics().healthy);
    CHECK(pipeline.latest_state()->launch.phase == domain::LaunchPhase::launched);
    const auto files = find_extension(directory.path(), ".csv");
    CHECK(files.size() == 1);
    const auto lines = read_lines(files.front());
    CHECK(lines.size() == samples.size() + 1);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto columns = split_csv(lines[i + 1]);
        CHECK(columns.size() == 17);
        CHECK(columns[16] == "0");
        CHECK(std::stoll(columns[1]) == static_cast<std::int64_t>(i) * 1'000'000);
        CHECK(std::stoul(columns[12]) == 5000 + i);
        CHECK(std::stoul(columns[14]) == i / 10);
        CHECK(std::stoll(columns[15]) == samples[i].received_timestamp_ns);
        CHECK_NEAR(std::stod(columns[7]), 0.01, 1e-12); // 原始角速度含零偏，不被去偏姿态替换。
    }
    return 0;
}

/** @return 跨轮 IMU 行保留独立设备时间、接收时间及代际，缺失接收时间不补零时为 0。 */
int imu_csv_round_metadata() {
    using namespace mosas;
    TemporaryDirectory directory;
    output::ImuCsvRecorder recorder((directory.path() / "rounds.avi").string());
    CHECK(recorder.start());
    for (std::uint64_t i = 0; i < 6; ++i) {
        domain::ImuKinematicSample sample;
        sample.time = domain::make_device_sequence_time((i % 3) * 1'000'000);
        sample.generation = i / 3;
        sample.imu_index = static_cast<std::uint32_t>(i + 100);
        sample.trigger_flag = 255; // uint8 元数据不是布尔有效位。
        if (i != 5) sample.received_timestamp_ns = 9'000'000'000'000 + i * 1'000'001;
        CHECK(recorder.try_record(sample));
    }
    recorder.stop();
    CHECK(recorder.diagnostics().healthy);
    const auto files = find_extension(directory.path(), ".csv");
    CHECK(files.size() == 1);
    const auto rows = read_lines(files.front());
    CHECK(rows.size() == 7);
    CHECK(split_csv(rows[0]).back() == "generation");
    for (std::uint64_t i = 0; i < 6; ++i) {
        const auto columns = split_csv(rows[i + 1]);
        CHECK(columns.size() == 17);
        CHECK(std::stoull(columns[0]) == i);
        CHECK(std::stoull(columns[1]) == (i % 3) * 1'000'000);
        CHECK(columns[13] == "255");
        CHECK(std::stoull(columns[16]) == i / 3);
        if (i == 5) CHECK(columns[15].empty());
        else CHECK(std::stoull(columns[15]) == 9'000'000'000'000 + i * 1'000'001);
    }
    return 0;
}

/** @return QVGA/VGA/SVGA 窗口缓存按 BGR 字节计量，录像保持原生尺寸和帧率时为 0。 */
int native_resolution_recording() {
    using namespace mosas;
    for (const auto& size : {cv::Size(320, 240), cv::Size(640, 480), cv::Size(800, 600)}) {
        TemporaryDirectory temporary_directory;
        auto config = make_config(temporary_directory.path() / "native.avi",
                                  output::LocalRecordingMode::launch_window);
        config.width = size.width;
        config.height = size.height;
        config.fps = 120;
        config.max_buffer_bytes = 800 * 600 * 3;
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        CHECK(session->max_window_frame_count() == (size.width == 320 ? 6 : 1));
        output::LocalVideoRecorderOptions options;
        options.draw_visualization = true;
        output::LocalVideoRecorder video(session, options);
        CHECK(video.start());
        auto frame = make_frame(1, 100, 100, 1);
        const std::size_t frame_bytes = size.area() * 3;
        auto pixels = std::make_shared<std::vector<std::uint8_t>>(frame_bytes, 30);
        frame.frame.image = {pixels, pixels->data(), pixels->size(), size.width,
                             size.height, static_cast<std::size_t>(size.width * 3),
                             domain::PixelFormat::bgr8};
        CHECK(video.record(frame));
        CHECK(video.buffered_frame_count() == 1);
        CHECK(video.buffered_pixel_bytes() == frame_bytes);
        CHECK((*pixels)[0] == 30 && (*pixels)[frame_bytes - 1] == 30);
        video.stop();
        CHECK(video.last_error().empty());
        CHECK(video.buffered_pixel_bytes() == 0);
        const auto videos = find_extension(temporary_directory.path(), ".avi");
        CHECK(videos.size() == 1);
        cv::VideoCapture capture(videos.front().string());
        CHECK_NEAR(capture.get(cv::CAP_PROP_FPS), 120.0, 1e-6);
        cv::Mat decoded;
        CHECK(capture.read(decoded));
        CHECK(decoded.size() == size);
        CHECK(!capture.read(decoded));
    }
    return 0;
}
/** @return 视频保存失败，即使 CSV 成功完成也不能产生复位通知时为 0。 */
int failed_window_does_not_notify() {
    using namespace mosas;
    TemporaryDirectory directory;
    auto session = std::make_shared<output::LocalRecordingSession>(
        make_config(directory.path() / "failed-window.avi", output::LocalRecordingMode::launch_window));
    output::LocalVideoRecorder video(session);
    output::TelemetryCsvRecorder telemetry(session);
    CHECK(video.start() && telemetry.start());
    const auto first = make_frame(1, 100, 100, 0);
    CHECK(video.record(first) && telemetry.record(first));
    const auto paths = session->paths_for_generation(0);
    std::filesystem::create_directories(paths.video); // 同名目录使 AVI 写入明确失败。
    CHECK(!video.finish_window(0));
    CHECK(!video.last_error().empty());
    CHECK(telemetry.finish_window(0));
    CHECK(!session->take_completed_generation());
    video.stop();
    telemetry.stop();
    CHECK(read_lines(paths.telemetry_csv).size() == 2);
    CHECK(!session->take_completed_generation());
    return 0;
}

/** @return 同一组 writer 连续完成两轮并产生独立配对文件，且仅共同保存成功才通知时为 0。 */
int two_complete_windows() {
    using namespace mosas;
    TemporaryDirectory directory;
    auto session = std::make_shared<output::LocalRecordingSession>(
        make_config(directory.path() / "two-rounds.avi", output::LocalRecordingMode::launch_window));
    std::uint64_t active_generation = 0;
    runtime::OutputDispatcherCallbacks callbacks;
    callbacks.active_generation = [&] { return active_generation; };
    runtime::OutputDispatcher dispatcher(
        std::make_unique<output::LocalVideoRecorder>(session),
        std::make_unique<output::TelemetryCsvRecorder>(session),
        nullptr, nullptr, 4, std::move(callbacks));
    dispatcher.reset();
    dispatcher.start();
    for (std::uint64_t generation = 0; generation < 2; ++generation) {
        active_generation = generation;
        if (generation != 0) dispatcher.resume_frame_workers();
        CHECK(dispatcher.enqueue(make_frame(10 + generation, 100, 100, generation)));
        CHECK(dispatcher.enqueue(make_frame(20 + generation, 110, 100, generation)));
        // 不提供窗口结束帧：关闭队列后须先排空两帧，再分别保存完整窗口。
        dispatcher.finish_recording_window(generation);
        dispatcher.join();
        CHECK(session->take_completed_generation() == generation);
        CHECK(!session->take_completed_generation());
    }
    CHECK(dispatcher.stop_sink().empty());
    const auto videos = find_extension(directory.path(), ".avi");
    const auto csvs = find_extension(directory.path(), ".csv");
    CHECK(videos.size() == 2 && csvs.size() == 2);
    for (const auto& path : videos) {
        CHECK(count_video_frames(path) == 2);
        auto csv = path;
        csv.replace_extension(".csv");
        const auto rows = read_lines(csv);
        CHECK(rows.size() == 3);
        CHECK(split_csv(rows[0]).back() == "generation");
        const auto first = split_csv(rows[1]);
        const auto second = split_csv(rows[2]);
        CHECK(first.size() == 39 && second.size() == 39);
        CHECK(first.back() == second.back());
        CHECK(first.back() == "0" || first.back() == "1");
    }
    CHECK(split_csv(read_lines(csvs[0])[1]).back() !=
          split_csv(read_lines(csvs[1])[1]).back());
    return 0;
}
}  // namespace

int main() {
    using namespace mosas;
    CHECK(device_time_imu_csv_without_camera() == 0);
    CHECK(imu_csv_round_metadata() == 0);
    CHECK(native_resolution_recording() == 0);
    CHECK(two_complete_windows() == 0);
    CHECK(failed_window_does_not_notify() == 0);

    {
        TemporaryDirectory temporary_directory;
        const auto config = make_config(temporary_directory.path() / "flight.avi",
                                        output::LocalRecordingMode::continuous);
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        output::LocalVideoRecorder video(session);
        output::TelemetryCsvRecorder telemetry(session);
        CHECK(video.start());
        CHECK(telemetry.start());
        CHECK(video.record(make_frame(101, 1'000)));
        CHECK(telemetry.record(make_frame(101, 1'000)));
        CHECK(video.record(make_frame(102, 2'000)));
        CHECK(telemetry.record(make_frame(102, 2'000)));
        video.stop();
        telemetry.stop();
        CHECK(video.last_error().empty());
        CHECK(telemetry.last_error().empty());

        const auto videos = find_extension(temporary_directory.path(), ".avi");
        const auto csv_files = find_extension(temporary_directory.path(), ".csv");
        CHECK(videos.size() == 1);
        CHECK(csv_files.size() == 1);
        CHECK(videos[0].stem() == csv_files[0].stem());
        CHECK(count_video_frames(videos[0]) == 2);
        const auto lines = read_lines(csv_files[0]);
        CHECK(lines.size() == 3);
        CHECK(lines[0].find("frame_index,frame_timestamp_ns,") == 0);
        CHECK(lines[0].find("command_phase_rad,source_frame_id,output_present") !=
              std::string::npos);
        CHECK(lines[0].substr(lines[0].rfind(',') + 1) == "generation");
        const auto cols1 = split_csv(lines[1]);
        const auto cols2 = split_csv(lines[2]);
        CHECK(cols1.size() == 39);
        CHECK(cols2.size() == 39);
        CHECK(cols1[38] == "0" && cols2[38] == "0");
        CHECK(cols1[35].empty() && cols2[35].empty());
        CHECK(cols1[36].empty() && cols1[37].empty());
        CHECK(cols2[36].empty() && cols2[37].empty());
        CHECK(cols1[28] == "101");
        CHECK(cols2[28] == "102");
        CHECK(cols1[29] == "0");
        CHECK(cols2[29] == "0");
        // 无姿态或尚未输出时对应列留空，不能伪装成有效零值。
        CHECK(cols1[11].empty() && cols1[12].empty() && cols1[13].empty());
        CHECK(cols1[14] == "8" && cols1[16] == "8" && cols1[19] == "8");
        CHECK(cols1[30] == "17");
        for (const auto index : {23, 24, 25, 26, 27, 31, 32, 33, 34}) {
            CHECK(cols1[index].empty());
        }
    }

    {
        TemporaryDirectory temporary_directory;
        const auto config = make_config(temporary_directory.path() / "match.avi",
                                        output::LocalRecordingMode::launch_window);
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        output::LocalVideoRecorder video(session);
        output::TelemetryCsvRecorder telemetry(session);
        CHECK(video.start());
        CHECK(telemetry.start());

        const auto before_launch = make_frame(200, 90, 100, 7);
        const auto first = make_frame(201, 100, 100, 7);
        const auto second = make_frame(202, 110, 100, 7);
        const auto end = make_frame(203, 130, 100, 7);
        CHECK(video.record(before_launch));
        CHECK(telemetry.record(before_launch));
        CHECK(video.record(first));
        CHECK(telemetry.record(first));
        CHECK(video.record(second));
        CHECK(telemetry.record(second));
        CHECK(video.record(end));
        CHECK(telemetry.record(end));
        // 保存完成后，同一轮后续帧不再打开窗口或生成新文件。
        const auto later = make_frame(204, 200, 100, 7);
        CHECK(video.record(later));
        CHECK(telemetry.record(later));
        CHECK(video.buffered_frame_count() == 0);
        CHECK(video.buffered_pixel_bytes() == 0);
        video.stop();
        telemetry.stop();
        CHECK(video.last_error().empty());
        CHECK(telemetry.last_error().empty());

        const auto videos = find_extension(temporary_directory.path(), ".avi");
        const auto csv_files = find_extension(temporary_directory.path(), ".csv");
        CHECK(videos.size() == 1);
        CHECK(csv_files.size() == 1);
        CHECK(videos[0].stem() == csv_files[0].stem());
        CHECK(count_video_frames(videos[0]) == 2);
        const auto lines = read_lines(csv_files[0]);
        CHECK(lines.size() == 3);
        const auto cols1 = split_csv(lines[1]);
        const auto cols2 = split_csv(lines[2]);
        CHECK(cols1.size() == 39);
        CHECK(cols2.size() == 39);
        CHECK(cols1[38] == "7" && cols2[38] == "7");
        CHECK(cols1[28] == "201");
        CHECK(cols2[28] == "202");
    }

    {
        TemporaryDirectory temporary_directory;
        const auto config = make_config(temporary_directory.path() / "partial.avi",
                                        output::LocalRecordingMode::launch_window);
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        output::LocalVideoRecorder video(session);
        output::TelemetryCsvRecorder telemetry(session);
        CHECK(video.start());
        CHECK(telemetry.start());
        const auto first = make_frame(301, 100, 100, 8);
        const auto second = make_frame(302, 110, 100, 8);
        CHECK(video.record(first));
        CHECK(telemetry.record(first));
        CHECK(video.record(second));
        CHECK(telemetry.record(second));
        video.stop();
        telemetry.stop();
        CHECK(video.last_error().empty());
        CHECK(telemetry.last_error().empty());
        const auto videos = find_extension(temporary_directory.path(), ".avi");
        const auto csv_files = find_extension(temporary_directory.path(), ".csv");
        CHECK(videos.size() == 1);
        CHECK(csv_files.size() == 1);
        CHECK(count_video_frames(videos[0]) == 2);
        CHECK(read_lines(csv_files[0]).size() == 3);
        CHECK(!session->take_completed_generation()); // 停止时保存部分窗口不触发整轮复位。
    }

    // 内录旋转私有副本，检测框跟随旋转；主链路图像及检测坐标不能被修改。
    for (bool visualization : {false, true}) {
        TemporaryDirectory temporary_directory;
        auto config = make_config(temporary_directory.path() / "rotated.avi",
                                  output::LocalRecordingMode::continuous);
        config.width = 800;
        config.height = 600;
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        output::LocalVideoRecorderOptions options;
        options.draw_visualization = visualization;
        output::LocalVideoRecorder video(session, options);
        auto frame = make_frame(1, 100);
        auto pixels = std::make_shared<std::vector<std::uint8_t>>(800*600*3, 0);
        std::fill(pixels->begin(), pixels->begin() + 800*300*3, 240);
        frame.frame.image = {pixels, pixels->data(), pixels->size(), 800, 600,
                             800*3, domain::PixelFormat::bgr8};
        frame.vision_detection.observation.valid = true;
        frame.vision_detection.observation.center = {40, 40};
        frame.vision_detection.diagnostics.bounding_box = {30, 30, 20, 20};
        frame.vision_detection.diagnostics.next_search_region = {20, 20, 40, 40};
        const auto original = *pixels;
        CHECK(video.start());
        CHECK(video.record(frame));
        video.stop();
        CHECK(video.last_error().empty());
        CHECK(*pixels == original);
        CHECK(frame.vision_detection.observation.center.u == 40);
        CHECK(frame.vision_detection.diagnostics.bounding_box.x == 30);
        const auto videos = find_extension(temporary_directory.path(), ".avi");
        CHECK(videos.size() == 1);
        cv::VideoCapture capture(videos.front().string());
        cv::Mat decoded;
        CHECK(capture.read(decoded));
        CHECK(decoded.cols == 800 && decoded.rows == 600);
        CHECK(decoded.at<cv::Vec3b>(220, 760)[0] < 20);
        CHECK(decoded.at<cv::Vec3b>(500, 760)[0] > 220);
        if (visualization) {
            // 原框 [30,50) 翻转为 [750,770)，应位于右下角，蓝色占优。
            const auto box = decoded.at<cv::Vec3b>(559, 750);
            CHECK(box[0] > box[1] + 30 && box[0] > box[2] + 30);
            const auto roi = decoded.at<cv::Vec3b>(559, 740);
            CHECK(roi[2] > roi[0] + 30 && roi[2] > roi[1] + 30);
        }
    }

    // Odd native sensor sizes must retain the last row/column in both modes.
    for (const auto mode : {output::LocalRecordingMode::continuous,
                            output::LocalRecordingMode::launch_window}) {
        TemporaryDirectory temporary_directory;
        auto config = make_config(temporary_directory.path() / "odd.avi", mode);
        config.width = 17;
        config.height = 15;
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        output::LocalVideoRecorderOptions options;
        options.draw_visualization = false;
        output::LocalVideoRecorder video(session, options);
        CHECK(video.start());
        auto frame = make_frame(400, 100, 100, 9);
        auto pixels = std::make_shared<std::vector<std::uint8_t>>(17 * 15 * 3, 220);
        frame.frame.image = {pixels, pixels->data(), pixels->size(), 17, 15,
                             17 * 3, domain::PixelFormat::bgr8};
        CHECK(video.record(frame));
        video.stop();
        CHECK(video.last_error().empty());
        const auto videos = find_extension(temporary_directory.path(), ".avi");
        CHECK(videos.size() == 1);
        cv::VideoCapture capture(videos.front().string());
        cv::Mat decoded;
        CHECK(capture.read(decoded));
        CHECK(decoded.cols == 18 && decoded.rows == 16);
        CHECK(decoded.at<cv::Vec3b>(14, 16)[0] > 200);
        CHECK(decoded.at<cv::Vec3b>(15, 17)[0] > 200);
        CHECK(!capture.read(decoded));
        CHECK(frame.frame.image.width == 17 && frame.frame.image.height == 15);
        CHECK((*pixels)[0] == 220);
    }

    {
        TemporaryDirectory temporary_directory;
        const auto config = make_config(temporary_directory.path() / "failure.avi",
                                        output::LocalRecordingMode::continuous);
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        output::LocalVideoRecorder video(session);
        output::TelemetryCsvRecorder telemetry(session);
        CHECK(video.start());
        CHECK(telemetry.start());
        auto invalid = make_frame(350, 1'000);
        invalid.frame.image = {};
        CHECK(!video.record(invalid));
        CHECK(!video.last_error().empty());
        CHECK(telemetry.record(make_frame(351, 2'000)));
        telemetry.stop();
        video.stop();
        CHECK(telemetry.last_error().empty());
        CHECK(find_extension(temporary_directory.path(), ".csv").size() == 1);
    }

    {
        TemporaryDirectory temporary_directory;
        const auto config = make_config(temporary_directory.path() / "emission.avi",
                                        output::LocalRecordingMode::continuous);
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        output::TelemetryCsvRecorder telemetry(session);
        CHECK(telemetry.start());

        auto frame = make_frame(501, 5'000'000);
        frame.flight_state.attitude = test::vector_test_attitude(0.25, -0.5, 0.35);
        frame.flight_state.attitude.time.monotonic_ns = frame.frame.time.monotonic_ns;
        frame.flight_state.imu_sample.angular_velocity = {4.0, 5.0, 6.0};
        frame.overlay.line_of_sight_valid = true;
        frame.overlay.line_of_sight_q_y = {0.1};
        frame.overlay.line_of_sight_q_z = {-0.2};
        frame.overlay.line_of_sight_rate_valid = true;
        frame.overlay.line_of_sight_rate_q_y = {0.3};
        frame.overlay.line_of_sight_rate_q_z = {-0.4};
        domain::CommandEmissionSnapshot emission;
        emission.attempt_id = 7;
        emission.disposition = domain::CommandEmissionDisposition::serial_written;
        emission.mapping.command.valid = true;
        emission.mapping.command.source_frame_id = 501;
        emission.mapping.trace.valid = true;
        emission.mapping.trace.body_overload = {0.0, 0.25, -0.35};
        emission.mapping.trace.unlimited_body_overload = domain::DartOverloadG{0, 1.2500000000000002, -1.75};
        emission.mapping.trace.command_overload.value = 0.43;
        emission.mapping.trace.command_phase.value = -0.95;
        emission.mapping.trace.attitude.time.monotonic_ns = 5'000'000;
        emission.mapping.trace.emit_time_ns = 5'000'200;
        frame.command_emission = emission;

        CHECK(telemetry.record(frame));
        auto zero_frame = frame;
        zero_frame.command_emission->mapping.trace.unlimited_body_overload = domain::DartOverloadG{};
        zero_frame.command_emission->mapping.trace.body_overload = {};
        zero_frame.command_emission->mapping.trace.command_overload = {};
        zero_frame.command_emission->mapping.trace.command_phase = {};
        CHECK(telemetry.record(zero_frame));
        telemetry.stop();
        CHECK(telemetry.last_error().empty());

        const auto csv_files = find_extension(temporary_directory.path(), ".csv");
        CHECK(csv_files.size() == 1);
        const auto lines = read_lines(csv_files[0]);
        CHECK(lines.size() == 3);
        const auto header = split_csv(lines[0]);
        const auto cols = split_csv(lines[1]);
        CHECK(cols.size() == 39);
        CHECK(header[38] == "generation" && cols[38] == "0");
        CHECK(header[35] == "png_compensated_pitch_rate_rad_s");
        CHECK(header[36] == "body_overload_y_unlimited_g");
        CHECK(header[37] == "body_overload_z_unlimited_g");
        CHECK(header.size() == cols.size());
        for (const auto* removed : {"imu_timestamp_ns", "imu_acceleration_",
                                    "imu_angular_velocity_", "servo_control_"}) {
            CHECK(lines[0].find(removed) == std::string::npos);
        }
        CHECK(header[11] == "imu_roll_rad");
        CHECK(header[12] == "imu_pitch_rad");
        CHECK(header[13] == "imu_yaw_rad");
        CHECK(header[14] == "imu_attitude_status_code");
        CHECK(header[16] == "los_inertial_status_code");
        CHECK(header[19] == "los_inertial_rate_status_code");
        CHECK(header[22] == "guidance_status_code");
        CHECK(header[30] == "output_status_code");
        CHECK(lines[0].find("_valid") == std::string::npos);
        CHECK(header[17] == "los_inertial_q_y_rad");
        CHECK(header[18] == "los_inertial_q_z_rad");
        CHECK(header[20] == "los_inertial_rate_q_y_rad_s");
        CHECK(header[21] == "los_inertial_rate_q_z_rad_s");
        CHECK(cols[1] == "5000000");
        CHECK(cols[14] == "0" && cols[16] == "0" && cols[19] == "0");
        const auto displayed = output::detail::make_legacy_overlay(frame.overlay, frame.flight_state);
        CHECK_NEAR(std::stod(cols[11]), displayed.attitude_roll_rad, 1e-6);
        CHECK_NEAR(std::stod(cols[12]), displayed.attitude_pitch_rad, 1e-6);
        CHECK_NEAR(std::stod(cols[13]), displayed.attitude_yaw_rad, 1e-6);
        CHECK_NEAR(std::stod(cols[17]), displayed.line_of_sight_q_y_rad, 1e-6);
        CHECK_NEAR(std::stod(cols[18]), displayed.line_of_sight_q_z_rad, 1e-6);
        CHECK_NEAR(std::stod(cols[20]), displayed.line_of_sight_rate_q_y_rad_s, 1e-6);
        CHECK_NEAR(std::stod(cols[21]), displayed.line_of_sight_rate_q_z_rad_s, 1e-6);
        CHECK(cols[23] == "0");
        CHECK(cols[24] == "0.25");
        CHECK(cols[25] == "-0.35");
        CHECK(cols[28] == "501");
        CHECK(cols[29] == "1");
        CHECK(cols[30] == "0");
        CHECK(cols[31] == "7");
        CHECK(cols[32] == std::to_string(static_cast<int>(domain::CommandEmissionDisposition::serial_written)));
        CHECK(cols[33] == "5000000");
        CHECK(cols[34] == "5000200");
        CHECK(std::stod(cols[36]) == emission.mapping.trace.unlimited_body_overload->y);
        CHECK(cols[37] == "-1.75");
        const auto zero_columns = split_csv(lines[2]);
        CHECK(zero_columns[36] == "0" && zero_columns[37] == "0");
    }

    // 计算诊断不依赖是否下发；未计算、无效与有效零速率必须区分。
    {
        TemporaryDirectory temporary_directory;
        auto session = std::make_shared<output::LocalRecordingSession>(
            make_config(temporary_directory.path() / "pitch_rate.avi",
                        output::LocalRecordingMode::continuous));
        output::TelemetryCsvRecorder telemetry(session);
        CHECK(telemetry.start());
        auto frame = make_frame(601, 6'000'000);
        frame.guidance.valid = true;
        frame.guidance.diagnostics.compensated_pitch_rate =
            domain::Quantity<domain::RadiansPerSecond>{-0.125};
        CHECK(telemetry.record(frame));
        frame.guidance.valid = false;
        CHECK(telemetry.record(frame));
        frame.guidance.valid = true;
        frame.guidance.diagnostics.compensated_pitch_rate->value = 0.0;
        CHECK(telemetry.record(frame));
        telemetry.stop();
        CHECK(telemetry.last_error().empty());
        const auto files = find_extension(temporary_directory.path(), ".csv");
        CHECK(files.size() == 1);
        const auto lines = read_lines(files.front());
        CHECK(lines.size() == 4);
        const auto valid = split_csv(lines[1]);
        const auto invalid = split_csv(lines[2]);
        const auto zero = split_csv(lines[3]);
        CHECK(valid.size() == 39 && invalid.size() == 39 && zero.size() == 39);
        CHECK(valid[29] == "0");
        CHECK(valid[35] == "-0.125");
        CHECK(invalid[35].empty());
        CHECK(zero[35] == "0");
    }

    // 覆盖真实 CSV 链路：先入队后异步完成发送，重发不得覆盖首次输出。
    {
        TemporaryDirectory temporary_directory;
        const auto config = make_config(temporary_directory.path() / "delayed.avi",
                                        output::LocalRecordingMode::continuous);
        auto session = std::make_shared<output::LocalRecordingSession>(config);
        runtime::CommandOutputProcessor processor;
        std::promise<void> dequeued;
        auto first_dequeued = dequeued.get_future();
        std::size_t dequeued_count = 0;
        std::atomic<std::size_t> published_count{0};
        runtime::OutputDispatcherCallbacks callbacks;
        callbacks.active_generation = [] { return 0; };
        callbacks.record_timing = [&](runtime::OutputDispatchTimingStage stage,
                                      std::chrono::steady_clock::duration) {
            if (stage == runtime::OutputDispatchTimingStage::queue_delay &&
                ++dequeued_count == 1) {
                dequeued.set_value();
            }
        };
        callbacks.record_published_frame = [&] { ++published_count; };
        runtime::OutputDispatcher dispatcher(
            nullptr, std::make_unique<output::TelemetryCsvRecorder>(session),
            nullptr, nullptr, 8, std::move(callbacks));
        dispatcher.reset();
        dispatcher.start();

        auto frame = make_frame(601, 6'000'000);
        frame.guidance.valid = true;
        domain::GuidanceCommand request;
        request.source_frame_id = frame.frame.source_frame_id;
        request.source_time.monotonic_ns = frame.frame.time.monotonic_ns;
        frame.pending_command_emission = processor.track_emission(
            request, std::chrono::seconds(1));
        CHECK(dispatcher.enqueue(frame));
        CHECK(first_dequeued.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready);
        CHECK(published_count == 0);

        domain::CommandEmissionSnapshot emission;
        emission.attempt_id = 17;
        emission.mapping.command.source_frame_id = request.source_frame_id;
        emission.mapping.command.source_time = request.source_time;
        emission.mapping.command.valid = true;
        emission.mapping.trace.valid = true;
        emission.mapping.trace.body_overload = {0, 0.25, -0.5};
        emission.mapping.trace.unlimited_body_overload = domain::DartOverloadG{0, 3, -4};
        emission.mapping.trace.command_overload.value = 0.56;
        emission.mapping.trace.command_phase.value = -1.1;
        emission.mapping.trace.attitude.time.monotonic_ns = 6'000'100;
        emission.mapping.trace.emit_time_ns = 6'000'200;
        processor.complete(emission, domain::CommandEmissionDisposition::serial_written);
        emission.attempt_id = 18;
        emission.mapping.trace.body_overload.y = 9;
        emission.mapping.trace.unlimited_body_overload->y = 9;
        processor.complete(emission, domain::CommandEmissionDisposition::serial_written);

        // 无发送不能借用上一帧结果；实际发送的无效零指令则应记录为零。
        CHECK(dispatcher.enqueue(make_frame(602, 6'100'000)));
        auto neutral = make_frame(603, 6'200'000);
        request.source_frame_id = neutral.frame.source_frame_id;
        request.source_time.monotonic_ns = neutral.frame.time.monotonic_ns;
        neutral.pending_command_emission = processor.track_emission(
            request, std::chrono::seconds(1));
        CHECK(dispatcher.enqueue(neutral));
        emission = {};
        emission.attempt_id = 19;
        emission.mapping.command.invalid_reason = domain::GuidanceInvalidReason::los_initializing;
        emission.mapping.command.source_frame_id = request.source_frame_id;
        emission.mapping.command.source_time = request.source_time;
        emission.mapping.trace.attitude.time.monotonic_ns = 6'200'100;
        emission.mapping.trace.emit_time_ns = 6'200'200;
        processor.complete(emission, domain::CommandEmissionDisposition::serial_written);

        auto replaced = make_frame(604, 6'300'000);
        request.source_frame_id = replaced.frame.source_frame_id;
        request.source_time.monotonic_ns = replaced.frame.time.monotonic_ns;
        replaced.pending_command_emission = processor.track_emission(request, std::chrono::seconds(1));
        emission.mapping.command.source_frame_id = 605;
        emission.mapping.command.source_time.monotonic_ns = 6'400'000;
        processor.complete(emission, domain::CommandEmissionDisposition::serial_written);
        CHECK(dispatcher.enqueue(replaced));

        runtime::CommandOutputProcessor timeout_processor;
        auto timed_out = make_frame(606, 6'500'000);
        request.source_frame_id = timed_out.frame.source_frame_id;
        request.source_time.monotonic_ns = timed_out.frame.time.monotonic_ns;
        timed_out.pending_command_emission = timeout_processor.track_emission(request, std::chrono::seconds(0));
        CHECK(dispatcher.enqueue(timed_out));

        auto invalidated = make_frame(607, 6'600'000);
        request.source_frame_id = invalidated.frame.source_frame_id;
        request.source_time.monotonic_ns = invalidated.frame.time.monotonic_ns;
        invalidated.pending_command_emission = processor.track_emission(request, std::chrono::seconds(1));
        processor.invalidate();
        CHECK(dispatcher.enqueue(invalidated));

        auto mismatched = make_frame(608, 6'700'000);
        request.source_frame_id = 609;
        request.source_time.monotonic_ns = 6'800'000;
        mismatched.pending_command_emission = processor.track_emission(request, std::chrono::seconds(1));
        emission.mapping.command.source_frame_id = request.source_frame_id;
        emission.mapping.command.source_time = request.source_time;
        processor.complete(emission, domain::CommandEmissionDisposition::serial_written);
        CHECK(dispatcher.enqueue(mismatched));

        auto io_rejected = make_frame(610, 6'900'000);
        request.source_frame_id = io_rejected.frame.source_frame_id;
        request.source_time.monotonic_ns = io_rejected.frame.time.monotonic_ns;
        io_rejected.pending_command_emission = processor.track_emission(request, std::chrono::seconds(1));
        emission.mapping.command.source_frame_id = request.source_frame_id;
        emission.mapping.command.source_time = request.source_time;
        emission.mapping.command.valid = true;
        processor.complete(emission, domain::CommandEmissionDisposition::io_rejected);
        CHECK(dispatcher.enqueue(io_rejected));

        dispatcher.close_queue();
        dispatcher.join();
        CHECK(dispatcher.stop_sink().empty());
        CHECK(published_count == 8);

        const auto csv_files = find_extension(temporary_directory.path(), ".csv");
        CHECK(csv_files.size() == 1);
        const auto lines = read_lines(csv_files[0]);
        CHECK(lines.size() == 9);
        const auto sent = split_csv(lines[1]);
        const auto missing = split_csv(lines[2]);
        const auto zero = split_csv(lines[3]);
        CHECK(sent.size() == 39 && missing.size() == 39 && zero.size() == 39);
        CHECK(sent[22] == "0");
        CHECK(sent[23] == "0" && sent[24] == "0.25" && sent[25] == "-0.5");
        CHECK(sent[26] == "0.56" && sent[27] == "-1.1");
        CHECK(sent[28] == "601" && sent[29] == "1" && sent[30] == "0");
        CHECK(sent[31] == "17");
        CHECK(sent[32] == std::to_string(static_cast<int>(domain::CommandEmissionDisposition::serial_written)));
        CHECK(sent[33] == "6000100" && sent[34] == "6000200");
        CHECK(sent[36] == "3" && sent[37] == "-4");
        CHECK(missing[28] == "602" && missing[29] == "0" && missing[30] == "17");
        for (const auto index : {23, 24, 25, 26, 27, 31, 32, 33, 34, 36, 37}) {
            CHECK(missing[index].empty());
        }
        CHECK(zero[28] == "603" && zero[29] == "1" && zero[30] == "14");
        for (std::size_t index = 23; index <= 27; ++index) {
            CHECK(zero[index] == "0");
        }
        CHECK(zero[31] == "19");
        CHECK(zero[33] == "6200100" && zero[34] == "6200200");
        CHECK(zero[36].empty() && zero[37].empty());
        const std::vector<std::string> missing_codes{"18", "19", "20", "23"};
        for (std::size_t i = 0; i < missing_codes.size(); ++i) {
            const auto columns = split_csv(lines[i + 4]);
            CHECK(columns.size() == 39);
            CHECK(columns[29] == "0" && columns[30] == missing_codes[i]);
            for (const auto index : {23, 24, 25, 26, 27, 31, 32, 33, 34, 36, 37}) {
                CHECK(columns[index].empty());
            }
        }
        const auto rejected = split_csv(lines[8]);
        CHECK(rejected.size() == 39);
        CHECK(rejected[29] == "1" && rejected[30] == "24");
        CHECK(rejected[32] == "5");
    }

    return 0;
}
