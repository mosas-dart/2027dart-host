/**
 * @file    nori_camera_source.hpp
 * @brief   声明基于 Nori SDK 的相机数据源。
 * @details 提供相机配置、图像采集及采集时间诊断。
 * @note    依赖 Nori 相机 SDK 和 OpenCV。
 */

#ifndef MOSAS_ADAPTERS_NORI_CAMERA_SOURCE_HPP
#define MOSAS_ADAPTERS_NORI_CAMERA_SOURCE_HPP

#include <mosas/app/app_config.hpp>
#include <mosas/adapters/nori_camera_sdk.hpp>
#include <mosas/runtime/clock.hpp>
#include <mosas/runtime/frame_rate_meter.hpp>
#include <mosas/runtime/output_ports.hpp>
#include <mosas/runtime/timing_distribution.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core/mat.hpp>

#include <sys/time.h>

#include <thread>

namespace mosas::app {

/**
 * @brief 解析 JPEG 字节流到首个 SOS（0xFF 0xDA）段结束偏移（熵编码数据起点）。
 * @param data JPEG 字节缓冲指针。
 * @param size 缓冲长度，单位字节。
 * @return 有效 JPEG 头结束偏移；未找到完整 SOI..SOS 头时返回 0。
 */
std::size_t find_mjpeg_sos_end(const std::uint8_t* data,
                               std::size_t size) noexcept;

/**
 * @brief 修复硬件触发 MJPG 中被覆盖的前置 JPEG 头（0..sos_end）。
 * @param raw 原始 V4L2 帧数据。
 * @param size 原始帧长度，单位字节。
 * @param reference_header 由同分辨率非触发帧提取的 0..sos_end 标准 JPEG 头。
 * @param repaired 输出待解码帧字节；即使结构无效也保留原始字节以便解码器报出明确错误。
 * @return 原始头有效或成功以参考头+EOI 修复时返回 true，否则返回 false。
 */
bool repair_mjpeg_frame(const std::uint8_t* raw, std::size_t size,
                        const std::vector<std::uint8_t>& reference_header,
                        std::vector<std::uint8_t>& repaired);

struct NoriCameraTiming {
    runtime::TimingDistributionSummary callback_wait;
    runtime::TimingDistributionSummary callback_queue_delay;
    runtime::TimingDistributionSummary decode_convert;
    std::uint64_t callback_queue_dropped = 0;
    /** @brief SDK 单调曝光时间不可用的帧数，仅作诊断，不丢弃这些帧。 */
    std::uint64_t timestamp_unavailable = 0;
    /** @brief 本次初始化起通过 SDK 排空并归还的旧缓冲数，不等价于传感器内部清空证明。 */
    std::uint64_t sdk_buffers_drained = 0;
};

/** @brief SDK 枚举选中的视频档位及曝光/增益读回值，不表示实测出帧率。 */
struct CameraSdkConfiguration {
    /** @brief 视频媒体类型 FourCC，例如 MJPG、YUYV。 */
    uint32_t media_type = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    float fps = 0.0F;
    uint32_t exposure_us = 0;
    uint32_t gain = 0;
};

class NoriSdkCameraSource final : public runtime::CameraSource {
public:
    /**
     * @brief 使用生产环境 Nori SDK 创建相机源。
     * @param config 设备索引、视频模式、固定曝光和队列配置。
     */
    explicit NoriSdkCameraSource(CameraAppConfig config);

    /**
     * @brief 使用指定 SDK API 创建相机源。
     * @param config 相机应用配置。
     * @param sdk SDK API 实例；可注入 fake 实现以隔离硬件测试。
     */
    NoriSdkCameraSource(CameraAppConfig config, std::shared_ptr<NoriSdkApi> sdk);

    /** @brief 取消采集、释放 SDK 资源并解除回调 owner 关联。 */
    ~NoriSdkCameraSource() override;

    NoriSdkCameraSource(const NoriSdkCameraSource&) = delete;
    NoriSdkCameraSource& operator=(const NoriSdkCameraSource&) = delete;

    /**
     * @brief 绑定可选 SDK 首帧时间诊断使用的非阻塞日志端口。
     * @param logger 借用的异步日志器，须在相机回调期间保持有效且已启动。
     * @note 仅在相机已停止、configure() 尚未调用时绑定，不转移所有权。
     */
    void set_logger(runtime::IAsyncLogger& logger) noexcept;

    /**
     * @brief 初始化 Nori SDK 会话、匹配视频模式并启动相机采集。
     * @return 配置状态和错误文本；SDK/设备配置失败时返回 fatal。
     * @note 生产 MJPEG 模式下在非触发态采集参考 JPEG 头后切换硬触发并校验读回，
     *       再释放 Nori 视频会话并通过 V4L2 MMAP 采集及修复帧头；须在非实时生命周期线程调用。
     *       初始化期间下位机必须停止触发，SDK 队列排空在正式采集准入前完成；
     *       不盲丢首批触发帧，SDK 缓冲归还失败或排空超限时拒绝启动。
     */
    runtime::SourceResult configure() override;

    /**
     * @brief 从回调队列取帧、解码为拥有型 BGR8 图像并返回时间戳。
     * @param frame 非空输出指针；成功时图像所有权由返回帧持有。
     * @return 捕获状态；队列等待期间可能阻塞，取消通过 SourceStatus::cancelled 返回。
     * @note callback 在入队前保存首帧编号，首帧图像被淘汰也不丢失触发配对基准；
     *       SDK 曝光时间仅作可选诊断，缺失或无效不丢帧，不作为设备时间原点。
     *       单一采集线程复用 MJPEG 解码器，关闭平滑色度上采样；每帧像素独立持有，彩色边缘可能有轻微差异。
     */
    runtime::SourceResult capture(runtime::CameraFrame* frame) override;

    /**
     * @brief 返回由 SDK 回调帧计数计算的有效采集帧率。
     * @return 实测 FPS；采样不足或统计异常时为 0。
     */
    double capture_fps() const noexcept override;

    /**
     * @brief 对捕获帧执行尺寸调整及相机安装方向修正。
     * @param frame 输入/输出相机帧；图像必须是有效 BGR8。
     * @return 预处理状态；失败时携带适配器错误信息。
     */
    runtime::SourceResult prepare(runtime::CameraFrame* frame) override;

    /** @brief 非阻塞请求取消捕获并关闭待取帧队列。 */
    void cancel() noexcept override;
    /** @brief 等待捕获/回调退出并释放 SDK 视频会话。 */
    void stop() noexcept override;

    /**
     * @brief 获取 SDK 选中的 FourCC、分辨率、标称帧率及曝光/增益读回值。
     * @return 最近一次成功配置所记录的相机参数。
     */
    CameraSdkConfiguration sdk_configuration() const noexcept;

    /**
     * @brief 获取回调等待、队列延迟、解码和丢帧统计。
     * @return 相机阶段时序及丢帧计数快照。
     */
    NoriCameraTiming camera_timing() const;

private:
    NoriSdkCameraSource(CameraAppConfig config, std::shared_ptr<NoriSdkApi> sdk,
                        bool enable_v4l2_mjpeg_bypass);

    struct JpegDecoder;
    struct FrameBufferPool;

    struct V4l2Buffer {
        void* data = nullptr;
        std::size_t length = 0;
    };

    struct CallbackContext {
        mutable std::mutex mutex;
        std::condition_variable condition;
        NoriSdkCameraSource* owner = nullptr;
        bool callbacks_enabled = false;
        uint32_t callbacks_in_flight = 0;
        std::atomic<bool> cancel_requested{true};
    };

    struct PendingFrame {
        std::vector<uint8_t> bytes;
        uint32_t media_type = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        hard_sync::CameraTriggerEvent trigger_event{};
        std::chrono::steady_clock::time_point enqueued_at{};
    };

    class CaptureGuard {
    public:
        explicit CaptureGuard(NoriSdkCameraSource* owner) noexcept
            : owner_(owner) {}
        ~CaptureGuard() noexcept;

        CaptureGuard(const CaptureGuard&) = delete;
        CaptureGuard& operator=(const CaptureGuard&) = delete;

    private:
        NoriSdkCameraSource* owner_;
    };

    /**
     * @brief Nori SDK 回调入口，将回调交给仍有效的 source 实例处理。
     * @param sdk_context SDK 回调上下文；当前实现不读取该参数。
     * @param frame SDK 提供的帧描述；数据只在回调期有效。
     * @param user 注册回调时提供的 CallbackContext。
     * @return SDK 回调状态码；无效或已取消回调按 NORI_OK 忽略。
     * @note 此处只保留帧数据、记录时间并入队，不执行图像解码或制导处理。
     */
    static uint32_t frame_callback(PVOID sdk_context,
                                  FRAME_BUFFER_DATA* frame, PVOID user);
    static CallbackContext* create_callback_context();
    static bool enter_callback(CallbackContext* context,
                               NoriSdkCameraSource** owner);
    /**
     * @brief 复制 SDK 临时帧缓冲并附上采集/接收时间后放入有界队列。
     * @param frame SDK 回调提供的帧描述。
     * @return SDK 回调状态码；队列满时丢弃最旧帧并累计诊断。
     */
    uint32_t enqueue_frame(FRAME_BUFFER_DATA* frame);
    /** @brief 提交拥有型压缩帧，供 SDK 和 V4L2 后端共用。
     * @pre 调用方持有 timestamp_mutex_，序号基准更新与入队必须串行。
     * @return SDK 风格状态码；已取消或队列关闭时忽略输入。
     */
    uint32_t enqueue_encoded_frame(std::vector<uint8_t> bytes,
                                   uint32_t media_type, uint32_t width,
                                   uint32_t height, uint32_t sequence,
                                   uint32_t flags, const timeval& timestamp);
    /** @brief 在未开放正式回调或停流后排空 SDK 队列；不消费正式触发帧。
     * @return 成功归还全部可取得缓冲时为 true；归还失败或持续供帧超限时报错。
     */
    bool drain_sdk_buffers();
    /** @brief 非触发态获取参考 JPEG 头，随后停流并清理预热帧，不建立正式首帧基准。 */
    bool capture_mjpeg_reference_header();
    bool start_v4l2_capture(const std::string& device_path);
    /** @brief 停流、join、解除 MMAP 并释放驱动缓冲；失败记录错误，不静默重启。
     * @return 全部资源成功关闭时为 true。
     */
    bool stop_v4l2_capture() noexcept;
    void signal_v4l2_cancel() noexcept;
    void v4l2_capture_loop() noexcept;
    void leave_callback() noexcept;
    void wait_for_callbacks() noexcept;
    void detach_callback_owner() noexcept;
    bool configure_exposure();
    bool enter_capture() noexcept;
    void leave_capture() noexcept;
    void wait_for_captures() noexcept;
    std::string error_message() const;
    runtime::SourceResult fatal_result() const;
    void set_error(const std::string& error);
    void record_camera_timing(
        runtime::TimingDistribution* distribution,
        std::chrono::steady_clock::duration duration) noexcept;
    void close_queue();
    void cancel_locked() noexcept;
    /** @brief 关闭准入、等待取帧/回调退出并清理驱动及 SDK 资源。
     * @return 完成清理为 true；失败保留错误，禁止 configure() 静默开启新会话。
     * @pre 调用方持有 lifecycle_mutex_。
     */
    bool stop_locked() noexcept;

    CameraAppConfig config_;
    runtime::IAsyncLogger* logger_ = nullptr;
    // 保持并发 SDK 回调的事件与图像入队顺序一致。
    std::mutex timestamp_mutex_;
    std::optional<std::uint32_t> first_hw_frame_cnt_;
    std::shared_ptr<NoriSdkApi> sdk_;
    NoriSdkSession session_;
    bool v4l2_mjpeg_bypass_ = false;
    std::shared_ptr<FrameBufferPool> frame_pool_;
    std::unique_ptr<JpegDecoder> jpeg_decoder_;
    uint32_t device_id_ = 0;
    VIDEO_INFO selected_video_{};
    CameraSdkConfiguration sdk_configuration_{};
    bool session_acquired_ = false;
    bool device_video_initialized_ = false;
    bool video_started_ = false;
    bool configured_ = false;

    std::vector<uint8_t> mjpeg_ref_header_;

    int v4l2_fd_ = -1;
    std::mutex v4l2_cancel_mutex_;
    int v4l2_cancel_fd_ = -1;
    std::vector<V4l2Buffer> v4l2_buffers_;
    bool v4l2_streaming_ = false;
    std::thread v4l2_thread_;
    std::atomic<bool> v4l2_fatal_{false};
    runtime::FrameRateMeter callback_capture_fps_meter_;
    std::atomic<std::uint64_t> unavailable_timestamp_count_{0};
    std::atomic<std::uint64_t> sdk_buffers_drained_{0};
    std::atomic<std::uint64_t> dropped_callback_queue_count_{0};
    mutable std::mutex camera_timing_mutex_;
    runtime::TimingDistribution callback_wait_timing_;
    runtime::TimingDistribution callback_queue_delay_timing_;
    runtime::TimingDistribution decode_convert_timing_;

    mutable std::mutex lifecycle_mutex_;
    mutable std::mutex capture_mutex_;
    std::condition_variable capture_condition_;
    std::size_t captures_in_flight_ = 0;
    bool capture_stopping_ = true;
    CallbackContext* callback_context_ = nullptr;
    mutable std::mutex queue_mutex_;
    std::condition_variable queue_condition_;
    std::deque<PendingFrame> pending_frames_;
    bool queue_closed_ = true;

    mutable std::mutex error_mutex_;
    std::string last_error_;
};

}  // mosas::app 命名空间结束

#endif  // MOSAS_ADAPTERS_NORI_CAMERA_SOURCE_HPP 头文件保护结束
