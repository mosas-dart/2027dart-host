#include <mosas/app/device_application.hpp>

#include <mosas/adapters/host_adapters.hpp>
#include <mosas/adapters/nori_camera_source.hpp>
#include <mosas/adapters/serial_imu_source.hpp>
#include <mosas/app/app_config.hpp>
#include <mosas/app/default_guidance_algorithms.hpp>
#include <mosas/app/output_factory.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>
#include <serial_package/serial_port.hpp>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

namespace mosas::app {
namespace {

/**
 * @brief 持有设备源和运行时，异常或提前返回时也停止生产者。
 * @note 共享串口最后析构；数据源转交运行时后，观察指针在运行时析构前有效。
 */
struct DeviceApplicationComponents {
    ~DeviceApplicationComponents() noexcept {
        if (runtime) {
            runtime->stop();
        }
        if (imu_source) {
            imu_source->stop();
        }
        if (camera_source) {
            camera_source->stop();
        }
    }

    std::shared_ptr<serial_package::SerialPort> serial_port;
    SerialImuSource* serial_imu_source = nullptr;
    NoriSdkCameraSource* camera_source_status = nullptr;
    std::unique_ptr<runtime::ImuSource> imu_source;
    std::unique_ptr<runtime::CameraSource> camera_source;
    std::unique_ptr<runtime::RuntimeSupervisor> runtime;
};

constexpr double kNanosecondsPerMillisecond = 1e6;
volatile std::sig_atomic_t g_stop_requested = 0;

void handle_signal(int) {
    g_stop_requested = 1;
}

void print_timing_stage(const char* name, const runtime::RuntimeTimingStage& stage) {
    std::ostringstream output;
    output << std::fixed << std::setprecision(3)
           << "[TIMING] " << name << " n=" << stage.samples
           << " min_ms=" << stage.minimum_ms
           << " avg_ms=" << stage.average_ms
           << " p50_ms=" << stage.p50_ms
           << " p95_ms=" << stage.p95_ms
           << " p99_ms=" << stage.p99_ms
           << " max_ms=" << stage.maximum_ms;
    std::cout << output.str() << '\n';
}

void print_timing_stage_ns(const char* name,
                           const runtime::TimingDistributionSummary& stage) {
    const runtime::RuntimeTimingStage stage_ms{
        stage.samples,
        stage.minimum_ns / kNanosecondsPerMillisecond,
        stage.average_ns / kNanosecondsPerMillisecond,
        stage.p50_ns / kNanosecondsPerMillisecond,
        stage.p95_ns / kNanosecondsPerMillisecond,
        stage.p99_ns / kNanosecondsPerMillisecond,
        stage.maximum_ns / kNanosecondsPerMillisecond,
    };
    print_timing_stage(name, stage_ms);
}

/** @brief 输出运行时的耗时指标。 @param timing 停止生产者后取得的统计快照。 */
void print_timing(const runtime::RuntimeTiming& timing) {
    std::cout << "[TIMING] P50/P95/P99 为对数直方图估值，分位桶最大相对误差约 0.8%\n";
    print_timing_stage("capture", timing.capture);
    print_timing_stage("capture_queue_wait", timing.capture_queue_wait);
    print_timing_stage("capture_queue_delay", timing.capture_queue_delay);
    print_timing_stage("prepare", timing.prepare);
    print_timing_stage("vision", timing.vision);
    print_timing_stage("line_of_sight", timing.line_of_sight);
    print_timing_stage("guidance", timing.guidance);
    print_timing_stage("command", timing.command);
    print_timing_stage("processing_total", timing.processing_total);
    print_timing_stage("output_queue_wait", timing.output_queue_wait);
    print_timing_stage("output_queue_delay", timing.output_queue_delay);
    print_timing_stage("output", timing.output);
    std::cout << "[QUEUE] runtime_capture_dropped=" << timing.capture_queue_dropped
              << " runtime_output_dropped=" << timing.output_queue_dropped << '\n';
}

void print_sink_diagnostics(const char* name, const runtime::SinkDiagnostics& diagnostics) {
    std::cout << ' ' << name << "{enabled="
              << (diagnostics.enabled ? "yes" : "no")
              << " healthy=" << (diagnostics.healthy ? "yes" : "no")
              << " accepted=" << diagnostics.accepted_count
              << " dropped=" << diagnostics.dropped_count
              << " failures=" << diagnostics.failure_count
              << " queue=" << diagnostics.queue_depth << '/' << diagnostics.queue_capacity;
    if (!diagnostics.last_error.empty()) {
        std::cout << " error=\"" << diagnostics.last_error << '\"';
    }
    std::cout << '}';
}

void print_output_diagnostics(const runtime::RuntimeOutputDiagnostics& diagnostics) {
    std::cout << "[OUTPUT]";
    print_sink_diagnostics("video", diagnostics.video);
    print_sink_diagnostics("telemetry", diagnostics.telemetry);
    print_sink_diagnostics("visualization", diagnostics.visualization);
    print_sink_diagnostics("imu", diagnostics.imu_recording);
    print_sink_diagnostics("logging", diagnostics.logging);
    std::cout << '\n';
}

void print_camera_timing(const NoriCameraTiming& timing) {
    print_timing_stage_ns("camera_callback_wait", timing.callback_wait);
    print_timing_stage_ns("camera_callback_queue_delay", timing.callback_queue_delay);
    print_timing_stage_ns("camera_decode_convert", timing.decode_convert);
    std::cout << "[QUEUE] sdk_callback_dropped=" << timing.callback_queue_dropped
              << " sdk_timestamp_unavailable=" << timing.timestamp_unavailable
              << " sdk_buffers_drained=" << timing.sdk_buffers_drained << '\n';
}

void print_serial_imu_interval_statistics(const SerialImuIntervalStatistics& statistics) {
    std::ostringstream output;
    output << "[串口统计] IMU 首字节接收间隔: count=" << statistics.interval_count;
    if (statistics.interval_count == 0) {
        std::cout << output.str() << '\n';
        return;
    }
    const double average_interval_ns =
        static_cast<double>(statistics.total_interval_ns) /
        static_cast<double>(statistics.interval_count);
    output << std::fixed << std::setprecision(3)
           << " avg_ms=" << average_interval_ns / kNanosecondsPerMillisecond
           << " min_ms=" << statistics.minimum_interval_ns / kNanosecondsPerMillisecond
           << " max_ms=" << statistics.maximum_interval_ns / kNanosecondsPerMillisecond;
    std::cout << output.str() << '\n';
}

/**
 * @brief 在打开设备前加载并校验配置。
 * @param path 配置路径。 @param config 接收有效配置。
 * @return 成功为 0，配置错误为 2，并向标准错误流报告原因。
 */
int load_device_configuration(const std::string& path, AppConfig& config) {
    std::error_code path_error;
    const auto absolute_path = std::filesystem::absolute(path, path_error).lexically_normal();
    if (path_error) {
        std::cerr << "配置路径无效: " << path << ": " << path_error.message() << '\n';
        return 2;
    }
    std::cout << "[CONFIG] " << absolute_path.string() << '\n';
    std::string error;
    if (!AppConfigLoader::load(absolute_path, &config, &error)) {
        std::cerr << "加载配置失败: " << error << '\n';
        return 2;
    }
#if !defined(MOSAS_OUTPUT_HAS_WIRELESS)
    if (config.output.mode == output::OutputMode::rtsp) {
        std::cerr << "当前构建未启用无线图传，output.mode 不能设为 rtsp\n";
        return 2;
    }
#endif
    return 0;
}

/**
 * @brief 按源码或安装布局定位默认配置；安装配置缺失时不回退到当前目录。
 * @param filename 不含目录分量的固定配置文件名。 @param config 接收有效配置。
 * @return 成功为 0，定位或配置错误为 2；不打开设备。
 */
int load_default_device_configuration(const std::string& filename,
                                      AppConfig& config) {
    namespace fs = std::filesystem;
    const fs::path config_filename(filename);
    if (config_filename.empty() || config_filename.has_parent_path() ||
        config_filename == "." || config_filename == "..") {
        std::cerr << "默认配置必须使用不含目录的文件名\n";
        return 2;
    }

    std::error_code error;
    const auto executable = fs::read_symlink("/proc/self/exe", error);
    if (!error) {
        const auto executable_directory = executable.parent_path();
        const auto installed_config_directory =
            (executable_directory / MOSAS_DEVICE_INSTALL_CONFIG_DIRECTORY)
                .lexically_normal();
        /** @note 安装脚本与二进制同目录；安装配置目录缺失时也不能误用当前目录的配置。 */
        const bool is_installed_layout =
            fs::is_directory(installed_config_directory, error) ||
            fs::is_regular_file(executable_directory / "run_guidance.sh", error);
        if (is_installed_layout) {
            return load_device_configuration(
                (installed_config_directory / config_filename).string(), config);
        }
    }
    return load_device_configuration(
        (fs::path("config") / config_filename).string(), config);
}

/**
 * @brief 打开共享串口并创建 IMU 与相机数据源。
 * @param config 已校验配置。 @param components 接收设备所有权，调用前应为空。
 * @return 成功为 0，串口失败为 1。调用前须安装停止信号处理器。
 */
int initialize_device_sources(const AppConfig& config,
                              DeviceApplicationComponents& components) {
    components.serial_port = std::make_shared<serial_package::SerialPort>();
    if (!components.serial_port->open(config.serial)) {
        std::cerr << "打开共享下位机串口失败: "
                  << components.serial_port->last_error() << '\n';
        return 1;
    }

    auto imu_source = std::make_unique<SerialImuSource>(
        components.serial_port, config.enable_serial_interval_statistics,
        config.imu.receive_thread);
    components.serial_imu_source = imu_source.get();
    components.imu_source = std::move(imu_source);

    auto camera_source = std::make_unique<NoriSdkCameraSource>(config.camera);
    components.camera_source_status = camera_source.get();
    components.camera_source = std::move(camera_source);
    return 0;
}

/**
 * @brief 创建生产命令输出端，组装算法和输出，并转移数据源所有权启动运行时。
 * @param config 已校验配置。 @param components 持有唯一数据源，组装后由 runtime 接管。
 * @return 成功为 0，启动失败为 1；异常交给应用入口处理。
 */
int start_device_runtime(const AppConfig& config,
                         DeviceApplicationComponents& components) {
    auto command_sink = std::make_unique<SerialCommandSink>(
        components.serial_port, config.command, std::cerr);
    auto algorithms = make_default_guidance_algorithms(config.algorithms);
    const double hard_trigger_fps =
        config.hard_sync.trig_div > 0
            ? 1000.0 / static_cast<double>(config.hard_sync.trig_div)
            : 0.0;
    auto outputs = make_runtime_output_ports(config, std::cerr, nullptr,
                                             hard_trigger_fps);
    components.camera_source_status->set_logger(*outputs.logger);

    /** @note 回调借用的日志端和时钟随后随 outputs、algorithms 转交给运行时持有。 */
    const auto log_sync_message =
        [logger = outputs.logger.get(),
         clock = algorithms.monotonic_clock.get()](const std::string& message) {
            runtime::RuntimeLogEvent event{};
            event.kind = runtime::RuntimeLogEventKind::text;
            event.timestamp_ns = clock->now_ns();
            const auto formatted_message = "[运行时] " + message;
            const auto text_length =
                std::min(formatted_message.size(), event.text.size() - 1);
            std::copy_n(formatted_message.data(), text_length, event.text.data());
            logger->try_submit(event);
        };
    algorithms.hard_sync_engine = hard_sync::create_hard_sync_engine(
        config.hard_sync,
        std::make_unique<runtime::FlightStateEstimator>(config.algorithms.attitude),
        log_sync_message);

    components.runtime = std::make_unique<runtime::RuntimeSupervisor>(
        std::move(components.imu_source), std::move(components.camera_source),
        std::move(command_sink), config.guidance, std::move(algorithms),
        std::move(outputs));
    if (!components.runtime->start()) {
        std::cerr << "启动制导程序失败: " << components.runtime->last_error() << '\n';
        return 1;
    }
    return 0;
}

/** @brief 报告启动状态和 SDK 读回参数。 @param components 已成功启动的组件。 */
void print_device_startup(const DeviceApplicationComponents& components) {
    std::cout << "统一制导程序已启动\n";
    const auto camera = components.camera_source_status->sdk_configuration();
    std::ostringstream output;
    output << "[CAMERA] SDK所选视频模式: "
           << static_cast<char>(camera.media_type & 0xff)
           << static_cast<char>((camera.media_type >> 8) & 0xff)
           << static_cast<char>((camera.media_type >> 16) & 0xff)
           << static_cast<char>((camera.media_type >> 24) & 0xff)
           << ' ' << camera.width << "x" << camera.height
           << " @ " << std::fixed << std::setprecision(2) << camera.fps
           << " FPS（标称）, 硬触发, 曝光读回=" << camera.exposure_us
           << " us, 增益读回=" << camera.gain << "倍";
    std::cout << output.str() << '\n';
    std::cout << "[CAMERA] 初始化清理完成: SDK归还旧缓冲="
              << components.camera_source_status->camera_timing().sdk_buffers_drained
              << ", 应用队列及首帧基准已重置；正式触发帧不做盲丢弃\n";
}

/**
 * @brief 停止生产者并报告故障、输出健康状态和可选统计。
 * @param components 数据源在统计期间须保持存活。 @param config 控制可选统计输出。
 * @return 运行时故障为 1，否则为 0。
 */
int stop_and_report_device_runtime(DeviceApplicationComponents& components,
                                   const AppConfig& config) {
    auto& runtime = *components.runtime;
    runtime.stop();

    const bool faulted = runtime.faulted();
    if (faulted) {
        std::cerr << "制导程序发生故障: " << runtime.last_error() << '\n';
    }
    print_output_diagnostics(runtime.output_diagnostics());
    if (components.serial_imu_source != nullptr &&
        config.enable_serial_interval_statistics) {
        print_serial_imu_interval_statistics(
            components.serial_imu_source->interval_statistics());
    }
    if (config.enable_timing_statistics) {
        print_timing(runtime.timing());
        print_camera_timing(components.camera_source_status->camera_timing());
    }
    return faulted ? 1 : 0;
}

}  // namespace

int run_device_application(int argc, const char* const argv[]) {
    const auto print_usage = [] {
        std::cout << "用法: mosas_guidance_app [--config PATH]\n"
                     "  --config PATH  选择配置文件，不覆盖默认文件；相对调用目录解析\n"
                     "  --help         显示帮助\n";
    };
    if (argc == 2 && std::string(argv[1]) == "--help") {
        print_usage();
        return 0;
    }
    const bool explicit_config = argc == 3 && std::string(argv[1]) == "--config" &&
                                 argv[2][0] != '\0';
    if (argc != 1 && !explicit_config) {
        std::cerr << "启动参数无效，使用 --config PATH 或 --help\n";
        return 2;
    }
    AppConfig config;
    const int configuration_result = explicit_config
        ? load_device_configuration(argv[2], config)
        : load_default_device_configuration("mosas_guidance.conf", config);
    if (configuration_result != 0) {
        return configuration_result;
    }

    DeviceApplicationComponents components;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    try {
        const int source_result = initialize_device_sources(config, components);
        if (source_result != 0) {
            return source_result;
        }

        const int start_result = start_device_runtime(config, components);
        if (start_result != 0) {
            components.runtime->stop();
            return start_result;
        }

        print_device_startup(components);
        while (g_stop_requested == 0 && !components.runtime->faulted()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        return stop_and_report_device_runtime(components, config);
    } catch (const std::exception& error) {
        std::cerr << "程序启动/运行失败: " << error.what() << '\n';
        if (components.runtime) {
            components.runtime->stop();
        }
        return 1;
    }
}

}  // namespace mosas::app
