/**
 * @file    app_config.hpp
 * @brief   定义应用配置及加载接口。
 * @details 汇集相机、IMU、算法、命令输出及记录设置，供应用组装使用。
 */

#ifndef MOSAS_APP_CONFIG_HPP
#define MOSAS_APP_CONFIG_HPP

#include <mosas/guidance/ballistic_png_guidance.hpp>
#include <mosas/guidance/command_output_mapper.hpp>
#include <mosas/vision/vision_types.hpp>
#include <mosas/guidance/inertial_angle_los_filter.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>
#include <mosas/runtime/runtime_supervisor.hpp>
#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/output/output_config.hpp>
#include <mosas/wireless/rtsp_streamer.hpp>
#include <serial_package/serial_port.hpp>

#include <filesystem>
#include <cstddef>
#include <cstdint>
#include <string>

namespace mosas::app {

struct CameraMatrix3 {
    double m00 = 1.0;
    double m01 = 0.0;
    double m02 = 0.0;
    double m10 = 0.0;
    double m11 = 1.0;
    double m12 = 0.0;
    double m20 = 0.0;
    double m21 = 0.0;
    double m22 = 1.0;
};

struct CameraAppConfig {
    std::string device = "/dev/video0";
    // Nori SDK 设备索引；示例程序默认使用 0。
    uint32_t device_id = 0;
    int width = 640;
    int height = 480;
    int fps = 30;
    // 摄像头像素格式；支持 MJPEG（SDK 映射为 MJPG）、YUYV 和 auto。
    std::string pixel_format = "MJPEG";
    bool auto_exposure = false;
    double exposure_us = 10000.0;
    double gain = 0.0;
    // SDK 回调与处理线程之间的帧缓存容量；队列满时丢弃最旧帧。
    std::size_t callback_queue_capacity = 2;
    CameraMatrix3 camera_matrix{};
    bool camera_matrix_configured = false;
};

struct ImuAppConfig {
    // 串口原始接收线程的调度策略；实时优先级申请失败时是否拒绝启动。
    serial_package::ReceiveThreadConfig receive_thread{256, 20, false};
};

/** @brief 串口周期发送参数。 */
struct CommandAppConfig {
    /** @brief 串口发送频率，单位 Hz，允许 1～1000；不改变图像处理频率。 */
    int send_rate_hz = 100;
    /** @brief 新命令提交后可重复发送的最长时间，单位 ms；必须大于 0。 */
    int command_timeout_ms = 100;
};

/** @brief 惯性视线角滤波、弹道 PNG 及发送端输出配置。 */
struct GuidanceAlgorithmConfig {
    VisionConfig vision_config{
        {0, 0, 320, 240}, {35, 85, 80, 255, 100, 255}, 40, 40, 8, 0.5,
        0.35};
    guidance::InertialAngleLosFilterConfig los_filter{};
    guidance::BallisticPngConfig ballistic_png{};
    guidance::CommandMappingConfig command_mapping{};
    runtime::FlightStateEstimatorConfig attitude{};
};

struct AppConfig {
    /** @brief 退出时输出流水线及相机耗时统计。 */
    bool enable_timing_statistics = false;
    CameraAppConfig camera{};
    ImuAppConfig imu{};
    CommandAppConfig command{};
    serial_package::SerialPortConfig serial{};
    // 是否在程序退出时输出 IMU 数据帧间隔统计摘要。
    bool enable_serial_interval_statistics = false;
    runtime::RuntimeSupervisorConfig guidance{};
    GuidanceAlgorithmConfig algorithms{};
    hard_sync::HardSyncConfig hard_sync{};
    output::OutputConfig output{};
    wireless::RtspStreamConfig wireless{};
};

class AppConfigLoader {
public:
    /**
     * @brief 读取、解析并校验应用配置文件。
     * @param path 配置文件路径；相对录像路径按配置文件所在目录解析。
     * @param config 非空输出指针；成功时写入完整配置。
     * @param error 可选错误输出；失败时包含文件/行或全局校验信息。
     * @return 文件解析和全部配置校验成功时为 true。
     * @note 输出 config 仅在成功时替换；函数不启动硬件或输出组件。
     */
    static bool load(const std::filesystem::path& path, AppConfig* config,
                     std::string* error);
};

}  // namespace mosas::app

#endif  // MOSAS_APP_CONFIG_HPP
