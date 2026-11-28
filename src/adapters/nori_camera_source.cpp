#include <mosas/adapters/nori_camera_source.hpp>
#include <mosas/vision/opencv_image_frame.hpp>

#include <algorithm>
#include <cmath>
#include <csetjmp>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <fcntl.h>
#include <jpeglib.h>
#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>
#include <opencv2/imgproc.hpp>
#include <sys/ioctl.h>
#include <unistd.h>

namespace mosas::app {
namespace {

constexpr uint32_t kMaxCallbackFrameBytes = 64U * 1024U * 1024U;

std::string sdk_error(const char* api, const std::string& device,
                      uint32_t device_id, uint32_t result) {
    std::ostringstream message;
    message << api << " 失败，设备 " << device << " (索引 " << device_id
            << ")，返回码 0x" << std::uppercase << std::hex << result;
    return message.str();
}

bool match_v4l2_capture_device(const std::string& path,
                               const char* expected_bus_info) {
    const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    v4l2_capability cap{};
    const int query_rc = ::ioctl(fd, VIDIOC_QUERYCAP, &cap);
    ::close(fd);
    if (query_rc != 0) {
        return false;
    }
    const uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) != 0
                              ? cap.device_caps
                              : cap.capabilities;
    if ((caps & V4L2_CAP_VIDEO_CAPTURE) == 0 ||
        (caps & V4L2_CAP_STREAMING) == 0) {
        return false;
    }
    if (expected_bus_info == nullptr || expected_bus_info[0] == '\0') {
        return true;
    }
    return std::strncmp(reinterpret_cast<const char*>(cap.bus_info),
                        expected_bus_info, sizeof(cap.bus_info)) == 0;
}

std::string resolve_v4l2_device_path(const DEVICE_INFO& info,
                                     const std::string& fallback_device) {
    if (info.device[0] != '\0' && ::access(info.device, F_OK) == 0) {
        return info.device;
    }
    if (info.location[0] != '\0') {
        if (!fallback_device.empty() &&
            match_v4l2_capture_device(fallback_device, info.location)) {
            return fallback_device;
        }
        std::vector<std::string> candidates;
        std::error_code ec;
        for (const auto& entry :
             std::filesystem::directory_iterator("/sys/class/video4linux", ec)) {
            const std::string name = entry.path().filename().string();
            if (name.rfind("video", 0) == 0) {
                candidates.push_back("/dev/" + name);
            }
        }
        std::sort(candidates.begin(), candidates.end());
        for (const auto& candidate : candidates) {
            if (match_v4l2_capture_device(candidate, info.location)) {
                return candidate;
            }
        }
    }
    return fallback_device;
}

bool is_supported_format(uint32_t format) {
    return format == VIDEO_MEDIA_TYPE_MJPG || format == VIDEO_MEDIA_TYPE_YUYV;
}

uint32_t requested_format(const std::string& format) {
    // 配置使用标准名称 MJPEG，SDK 枚举名称为 MJPG。
    if (format == "MJPEG" || format == "MJPG") {
        return VIDEO_MEDIA_TYPE_MJPG;
    }
    if (format == "YUYV") {
        return VIDEO_MEDIA_TYPE_YUYV;
    }
    return 0;
}

bool same_video(const VIDEO_INFO& video, const CameraAppConfig& config,
                uint32_t format) {
    return video.u_Format == format && video.u_Width ==
               static_cast<uint32_t>(config.width) &&
           video.u_Height == static_cast<uint32_t>(config.height) &&
           video.f_Fps == static_cast<float>(config.fps);
}

}  // 匿名命名空间结束

std::size_t find_mjpeg_sos_end(const std::uint8_t* data,
                               std::size_t size) noexcept {
    if (data == nullptr || size < 4 || data[0] != 0xFF || data[1] != 0xD8) {
        return 0;
    }
    std::size_t offset = 2;
    while (offset + 1 < size) {
        if (data[offset] != 0xFF) {
            return 0;
        }
        while (offset < size && data[offset] == 0xFF) {
            ++offset;
        }
        if (offset >= size) {
            return 0;
        }
        const std::uint8_t marker = data[offset++];
        if (marker == 0x00 || marker == 0xD9) {
            return 0;
        }
        if ((marker >= 0xD0 && marker <= 0xD7) || marker == 0x01) {
            continue;
        }
        if (offset + 1 >= size) {
            return 0;
        }
        const std::uint16_t segment_length = static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(data[offset]) << 8) |
            data[offset + 1]);
        if (segment_length < 2 || segment_length > size - offset) {
            return 0;
        }
        if (marker == 0xDA) {
            return offset + segment_length;
        }
        offset += segment_length;
    }
    return 0;
}

bool repair_mjpeg_frame(const std::uint8_t* raw, std::size_t size,
                        const std::vector<std::uint8_t>& reference_header,
                        std::vector<std::uint8_t>& repaired) {
    if (raw == nullptr || size == 0) {
        repaired.clear();
        return false;
    }
    repaired.resize(size);
    if (find_mjpeg_sos_end(raw, size) > 0) {
        std::memcpy(repaired.data(), raw, size);
        return true;
    }
    // DECXIN 相机硬触发 MJPG 仅破坏 SOS 前帧头，尾部 FF D9 与扫描熵数据仍完整。
    const std::size_t header_size = reference_header.size();
    if (header_size > 0 && size > header_size && size >= 2 &&
        raw[size - 2] == 0xFF && raw[size - 1] == 0xD9) {
        std::memcpy(repaired.data(), reference_header.data(), header_size);
        std::memcpy(repaired.data() + header_size, raw + header_size,
                    size - header_size);
        return true;
    }
    std::memcpy(repaired.data(), raw, size);
    return false;
}

/** @brief 复用已分配并完成页故障的 BGR8 帧缓冲，避免每帧 1.44 MB mmap/munmap 开销。 */
struct NoriSdkCameraSource::FrameBufferPool
    : std::enable_shared_from_this<FrameBufferPool> {
    static constexpr std::size_t kMaxPooledFrames = 16;
    std::mutex mutex;
    int width = 0;
    int height = 0;
    std::vector<cv::Mat> buffers;

    std::pair<cv::Mat, std::shared_ptr<void>> acquire(int w, int h) {
        cv::Mat buffer;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (width != w || height != h) {
                buffers.clear();
                width = w;
                height = h;
            } else if (!buffers.empty()) {
                buffer = std::move(buffers.back());
                buffers.pop_back();
            }
        }
        if (buffer.empty()) {
            buffer.create(h, w, CV_8UC3);
        }
        auto self = shared_from_this();
        auto holder = std::shared_ptr<cv::Mat>(
            new cv::Mat(buffer),
            [self = std::move(self), w, h](cv::Mat* ptr) noexcept {
                if (ptr == nullptr) {
                    return;
                }
                cv::Mat recycled = std::move(*ptr);
                delete ptr;
                if (recycled.u != nullptr && recycled.u->refcount == 1 &&
                    recycled.cols == w && recycled.rows == h &&
                    recycled.type() == CV_8UC3) {
                    std::lock_guard<std::mutex> lock(self->mutex);
                    if (self->width == w && self->height == h &&
                        self->buffers.size() < kMaxPooledFrames) {
                        self->buffers.push_back(std::move(recycled));
                    }
                }
            });
        return {std::move(buffer), std::move(holder)};
    }
};

/** @brief 由采集线程复用的 libjpeg-turbo 状态；不持有已交付帧的像素。 */
struct NoriSdkCameraSource::JpegDecoder {
    struct Error {
        jpeg_error_mgr manager;
        std::jmp_buf jump;
        char message[JMSG_LENGTH_MAX];
    } error{};
    jpeg_decompress_struct context{};
    std::vector<JSAMPROW> scanlines;

    JpegDecoder() {
        context.err = jpeg_std_error(&error.manager);
        error.manager.error_exit = [](j_common_ptr info) {
            auto* failure = reinterpret_cast<Error*>(info->err);
            info->err->format_message(info, failure->message);
            std::longjmp(failure->jump, 1);
        };
        if (setjmp(error.jump)) {
            jpeg_destroy_decompress(&context);
            throw std::runtime_error(error.message);
        }
        jpeg_create_decompress(&context);
    }

    ~JpegDecoder() { jpeg_destroy_decompress(&context); }

    /**
     * @brief 按原尺寸直接解码为 BGR8，关闭色度平滑并使用快速整数 IDCT。
     * @param pending SDK 帧及其拥有型压缩数据，尺寸已由 capture 校验。
     * @param output 调用方持有的独立像素存储，不能与待消费帧共用。
     * @param failure 失败时写入 JPEG 错误或尺寸不匹配原因。
     * @return 解码成功为 true；失败时中止当前图像并保留可复用解码器。
     */
    bool decode(const PendingFrame& pending, cv::Mat& output,
                std::string& failure) {
        // 拥有型 C++ 对象留在调用方或成员中，避免 longjmp 跳过其析构。
        if (setjmp(error.jump)) {
            jpeg_abort_decompress(&context);
            failure = error.message;
            return false;
        }
        jpeg_mem_src(&context, pending.bytes.data(),
                     static_cast<unsigned long>(pending.bytes.size()));
        jpeg_read_header(&context, TRUE);
        if (context.image_width != pending.width ||
            context.image_height != pending.height) {
            jpeg_abort_decompress(&context);
            failure = "JPEG 尺寸与 SDK 帧描述不匹配";
            return false;
        }
        context.out_color_space = JCS_EXT_BGR;
        context.do_fancy_upsampling = FALSE;
        context.dct_method = JDCT_IFAST;
        output.create(static_cast<int>(pending.height),
                      static_cast<int>(pending.width), CV_8UC3);
        scanlines.resize(pending.height);
        for (std::size_t row = 0; row < scanlines.size(); ++row) {
            scanlines[row] = output.ptr<JSAMPLE>(static_cast<int>(row));
        }
        jpeg_start_decompress(&context);
        // 提供全部剩余行，让解码器批量输出，避免逐行调用触发额外行缓存拷贝。
        while (context.output_scanline < context.output_height) {
            jpeg_read_scanlines(&context,
                                scanlines.data() + context.output_scanline,
                                context.output_height - context.output_scanline);
        }
        jpeg_finish_decompress(&context);
        return true;
    }
};

NoriSdkCameraSource::NoriSdkCameraSource(CameraAppConfig config)
    : NoriSdkCameraSource(std::move(config), make_nori_sdk_api(), true) {}

NoriSdkCameraSource::NoriSdkCameraSource(CameraAppConfig config,
                                         std::shared_ptr<NoriSdkApi> sdk)
    : NoriSdkCameraSource(std::move(config), std::move(sdk), false) {}

NoriSdkCameraSource::NoriSdkCameraSource(CameraAppConfig config,
                                         std::shared_ptr<NoriSdkApi> sdk,
                                         bool enable_v4l2_mjpeg_bypass)
    : config_(std::move(config)),
      sdk_(std::move(sdk)),
      session_(sdk_),
      v4l2_mjpeg_bypass_(enable_v4l2_mjpeg_bypass),
      frame_pool_(std::make_shared<FrameBufferPool>()),
      jpeg_decoder_(std::make_unique<JpegDecoder>()),
      callback_context_(create_callback_context()) {
    std::lock_guard<std::mutex> lock(callback_context_->mutex);
    callback_context_->owner = this;
}

NoriSdkCameraSource::~NoriSdkCameraSource() {
    cancel();
    stop();
    detach_callback_owner();
}

void NoriSdkCameraSource::set_logger(runtime::IAsyncLogger& logger) noexcept {
    logger_ = &logger;
}

NoriSdkCameraSource::CallbackContext*
NoriSdkCameraSource::create_callback_context() {
    // SDK 没有文档化的回调注销接口，因此 context 由进程级容器永久保留。
    static std::mutex contexts_mutex;
    static std::vector<std::unique_ptr<CallbackContext>> contexts;
    std::lock_guard<std::mutex> lock(contexts_mutex);
    contexts.push_back(std::make_unique<CallbackContext>());
    return contexts.back().get();
}

runtime::SourceResult NoriSdkCameraSource::configure() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    sdk_buffers_drained_.store(0, std::memory_order_relaxed);
    if (!stop_locked()) {
        return fatal_result();
    }
    if (session_acquired_ || device_video_initialized_ || video_started_) {
        if (error_message().empty()) {
            set_error("上一次相机停止未完成，设备 " + config_.device);
        }
        return fatal_result();
    }
    set_error("");
    sdk_configuration_ = {};
    v4l2_fatal_.store(false, std::memory_order_release);
    callback_context_->cancel_requested.store(false, std::memory_order_release);
    mjpeg_ref_header_.clear();
    {
        std::lock_guard<std::mutex> timestamp_lock(timestamp_mutex_);
        first_hw_frame_cnt_.reset();
    }
    callback_capture_fps_meter_.reset();
    unavailable_timestamp_count_.store(0, std::memory_order_relaxed);
    dropped_callback_queue_count_.store(0, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> timing_lock(camera_timing_mutex_);
        callback_wait_timing_.reset();
        callback_queue_delay_timing_.reset();
        decode_convert_timing_.reset();
    }

    if (config_.device.empty() || config_.width <= 0 || config_.height <= 0 ||
        config_.fps <= 0 || config_.callback_queue_capacity == 0 ||
        (config_.pixel_format != "auto" &&
         requested_format(config_.pixel_format) == 0)) {
        set_error("视频配置无效，设备 " + config_.device);
        return fatal_result();
    }

    if (config_.auto_exposure) {
        set_error("硬触发曝光中点对齐要求固定曝光；SDK 帧未提供逐帧曝光时长");
        return fatal_result();
    }

    uint32_t device_count = 0;
    std::string session_error;
    if (!session_.acquire(&device_count, &session_error)) {
        set_error(session_error + "，设备 " + config_.device);
        stop_locked();
        return fatal_result();
    }
    session_acquired_ = true;

    if (device_count == 0 || config_.device_id >= device_count) {
        std::ostringstream message;
        message << "Nori_Xvision_GetDeviceInfo 设备索引无效，设备 "
                << config_.device << "，请求索引 " << config_.device_id
                << "，SDK 枚举数量 " << device_count << "，返回码 0x0";
        set_error(message.str());
        stop_locked();
        return fatal_result();
    }
    // 与 SDK 示例保持一致：使用配置指定的设备索引，不根据设备路径重新匹配。
    device_id_ = config_.device_id;
    DEVICE_INFO device_info{};
    uint32_t result = sdk_->get_device_info(device_id_, &device_info);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetDeviceInfo", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }

    uint32_t video_info_size = 0;
    result = sdk_->get_device_video_info_size(device_id_, &video_info_size);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetDeviceVideoInfoSize", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }

    const bool auto_format = config_.pixel_format == "auto";
    const uint32_t desired_format = requested_format(config_.pixel_format);
    bool video_found = false;
    for (uint32_t index = 0; index < video_info_size; ++index) {
        VIDEO_INFO video{};
        result = sdk_->get_device_video_info(device_id_, index, &video);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_GetDeviceVideoInfo", config_.device,
                                device_id_, result));
            stop_locked();
            return fatal_result();
        }
        if ((auto_format && is_supported_format(video.u_Format)) ||
            (!auto_format && same_video(video, config_, desired_format))) {
            selected_video_ = video;
            video_found = true;
            break;
        }
    }
    if (!video_found) {
        std::ostringstream message;
        message << "Nori_Xvision_GetDeviceVideoInfo 未找到匹配视频配置，设备 "
                << config_.device << "，请求格式 " << config_.pixel_format
                << "、分辨率 " << config_.width << "x" << config_.height
                << "、帧率 " << config_.fps << "，返回码 0x0";
        set_error(message.str());
        stop_locked();
        return fatal_result();
    }

    result = sdk_->device_video_init(device_id_, selected_video_);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_DeviceVideoInit", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }
    device_video_initialized_ = true;

    const bool use_v4l2_mjpeg_trigger =
        v4l2_mjpeg_bypass_ && selected_video_.u_Format == VIDEO_MEDIA_TYPE_MJPG;
    if (use_v4l2_mjpeg_trigger) {
        // 先切回非触发模式，避免上轮遗留硬触发阻塞曝光写入或参考帧获取。
        result = sdk_->set_trigger_mode(device_id_, NON_TRIIGER_MODE);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_SetTriggerMode", config_.device,
                                device_id_, result));
            stop_locked();
            return fatal_result();
        }
    }

    // 沿用台架工具的开流前配置顺序；曝光和可选增益均在开流前完成。
    if (!configure_exposure()) {
        stop_locked();
        return fatal_result();
    }

    if (use_v4l2_mjpeg_trigger) {
        if (!capture_mjpeg_reference_header()) {
            const bool cancelled = callback_context_->cancel_requested.load(
                std::memory_order_acquire);
            stop_locked();
            if (cancelled) {
                return {runtime::SourceStatus::cancelled,
                        "camera configure cancelled"};
            }
            return fatal_result();
        }
    }

    // 每轮都明确写入硬触发；已有读回值不能替代本次视频初始化后的模式设置。
    result = sdk_->set_trigger_mode(device_id_, HARDWARE_TRIGGER_MODE);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_SetTriggerMode", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }
    E_TRIGGER_MODE trigger_mode = NON_TRIIGER_MODE;
    result = sdk_->get_trigger_mode(device_id_, &trigger_mode);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetTriggerMode", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }
    if (trigger_mode != HARDWARE_TRIGGER_MODE) {
        set_error("Nori_Xvision_SetTriggerMode 硬触发模式读回不一致，设备 " + config_.device);
        stop_locked();
        return fatal_result();
    }

    if (!drain_sdk_buffers()) {
        stop_locked();
        return fatal_result();
    }
    if (callback_context_->cancel_requested.load(std::memory_order_acquire)) {
        stop_locked();
        return {runtime::SourceStatus::cancelled, "camera configure cancelled"};
    }

    if (use_v4l2_mjpeg_trigger) {
        const std::string v4l2_device =
            resolve_v4l2_device_path(device_info, config_.device);
        // 必须在进入 V4L2 MMAP 采集前释放 Nori 视频及会话，交还内核视频节点。
        result = sdk_->device_video_uninit(device_id_);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_DeviceVideoUnInit",
                                config_.device, device_id_, result));
            stop_locked();
            return fatal_result();
        }
        device_video_initialized_ = false;
        std::string release_error;
        if (!session_.release(&release_error)) {
            set_error(release_error + "，设备 " + config_.device);
            stop_locked();
            return fatal_result();
        }
        session_acquired_ = false;

        {
            std::lock_guard<std::mutex> queue_lock(queue_mutex_);
            pending_frames_.clear();
            queue_closed_ = false;
        }
        {
            std::lock_guard<std::mutex> callback_lock(callback_context_->mutex);
            callback_context_->callbacks_enabled = false;
        }
        if (!start_v4l2_capture(v4l2_device) ||
            callback_context_->cancel_requested.load(std::memory_order_acquire)) {
            const bool cancelled = callback_context_->cancel_requested.load(std::memory_order_acquire);
            stop_locked();
            if (cancelled) {
                return {runtime::SourceStatus::cancelled, "camera configure cancelled"};
            }
            return fatal_result();
        }
        configured_ = true;
        {
            std::lock_guard<std::mutex> capture_lock(capture_mutex_);
            capture_stopping_ = false;
        }
        return {runtime::SourceStatus::ok, {}};
    }

    result = sdk_->video_callback(device_id_, &NoriSdkCameraSource::frame_callback,
                                   callback_context_);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_VideoCallBack", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }
    {
        std::lock_guard<std::mutex> queue_lock(queue_mutex_);
        pending_frames_.clear();
        queue_closed_ = false;
    }
    {
        std::lock_guard<std::mutex> callback_lock(callback_context_->mutex);
        // VideoStart 可能同步调用回调，必须先开放准入，不能漏掉真正的首帧。
        callback_context_->callbacks_enabled = true;
    }
    result = sdk_->video_start(device_id_);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_VideoStart", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }
    video_started_ = true;

    if (callback_context_->cancel_requested.load(std::memory_order_acquire)) {
        stop_locked();
        return {runtime::SourceStatus::cancelled, "camera configure cancelled"};
    }
    configured_ = true;
    {
        std::lock_guard<std::mutex> capture_lock(capture_mutex_);
        capture_stopping_ = false;
    }
    return {runtime::SourceStatus::ok, {}};
}

/** @brief 在正式采集准入前或停流后归还可取得的 SDK 帧，不使用延时盲丢帧。 */
bool NoriSdkCameraSource::drain_sdk_buffers() {
    // 下位机必须保持不触发；有限上限避免错误供帧使初始化无法结束。
    constexpr std::size_t kMaximumDrainCount = 1024;
    for (std::size_t count = 0; count < kMaximumDrainCount; ++count) {
        FRAME_BUFFER_DATA* frame = sdk_->get_frame_buff(device_id_, false, 0);
        if (frame == nullptr) {
            return true; // SDK 不区分空队列和获取失败，不能据此断言物理缓存已空。
        }
        const uint32_t result = sdk_->free_frame_buff(device_id_, frame);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_FreeFrameBuff", config_.device,
                                device_id_, result));
            return false;
        }
        sdk_buffers_drained_.fetch_add(1, std::memory_order_relaxed);
    }
    set_error("SDK 缓冲排空超限，初始化期间不得持续触发，设备 " + config_.device);
    return false;
}

bool NoriSdkCameraSource::capture_mjpeg_reference_header() {
    const uint32_t started = sdk_->video_start(device_id_);
    if (started != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_VideoStart(reference)", config_.device,
                            device_id_, started));
        return false;
    }
    video_started_ = true;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           !callback_context_->cancel_requested.load(std::memory_order_acquire)) {
        FRAME_BUFFER_DATA* frame = sdk_->get_frame_buff(device_id_, true, 100);
        if (frame == nullptr) {
            continue;
        }
        const bool valid = frame->pBufAddr != nullptr && frame->buff_Length > 0 &&
            frame->buff_Length <= kMaxCallbackFrameBytes &&
            frame->buff_Offset <= frame->buffer.length &&
            frame->buff_Length <= frame->buffer.length - frame->buff_Offset &&
            frame->PixFormat.u_Format == VIDEO_MEDIA_TYPE_MJPG &&
            frame->PixFormat.u_Width == selected_video_.u_Width &&
            frame->PixFormat.u_Height == selected_video_.u_Height;
        std::size_t header_size = 0;
        try {
            if (valid) {
                const auto* bytes = static_cast<const uint8_t*>(frame->pBufAddr) + frame->buff_Offset;
                header_size = find_mjpeg_sos_end(bytes, frame->buff_Length);
                if (header_size != 0) {
                    mjpeg_ref_header_.assign(bytes, bytes + header_size);
                }
            }
        } catch (...) {
            const auto released = sdk_->free_frame_buff(device_id_, frame);
            if (released != NORI_OK) {
                set_error(sdk_error("Nori_Xvision_FreeFrameBuff(reference)",
                                    config_.device, device_id_, released));
            }
            throw;
        }
        const uint32_t released = sdk_->free_frame_buff(device_id_, frame);
        if (released != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_FreeFrameBuff(reference)",
                                config_.device, device_id_, released));
            return false;
        }
        if (header_size != 0) {
            break;
        }
    }
    const uint32_t stopped = sdk_->video_stop(device_id_);
    if (stopped != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_VideoStop(reference)", config_.device,
                            device_id_, stopped));
        return false;
    }
    video_started_ = false;
    if (!drain_sdk_buffers()) {
        return false;
    }
    if (mjpeg_ref_header_.empty()) {
        set_error("获取 MJPEG 参考帧超时或已取消，设备 " + config_.device);
        return false;
    }
    return true;
}

bool NoriSdkCameraSource::configure_exposure() {
    int32_t current_mode = 0;
    int32_t flags = 0;
    int32_t step = 0;
    int32_t minimum = 0;
    int32_t maximum = 0;
    int32_t default_value = 0;
    uint32_t result = sdk_->get_processing_unit_control(
        device_id_, V4L2_CID_EXPOSURE_AUTO, &current_mode, &flags, &step,
        &minimum, &maximum, &default_value);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetProcessingUnitControl",
                            config_.device, device_id_, result));
        return false;
    }

    const int32_t desired_mode = V4L2_EXPOSURE_MANUAL;
    if (current_mode != desired_mode) {
        result = sdk_->set_processing_unit_control(
            device_id_, V4L2_CID_EXPOSURE_AUTO, desired_mode);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_SetProcessingUnitControl",
                                config_.device, device_id_, result));
            return false;
        }
    }
    if (!std::isfinite(config_.exposure_us) ||
        config_.exposure_us <= 0.0 ||
        config_.exposure_us >
            static_cast<double>(std::numeric_limits<uint32_t>::max())) {
        set_error("Nori_Xvision_SetSensorShutter 参数无效，设备 " +
                  config_.device + "，返回码 0x0");
        return false;
    }
    uint32_t current_shutter = 0;
    result = sdk_->get_sensor_shutter(device_id_, &current_shutter);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetSensorShutter", config_.device,
                            device_id_, result));
        return false;
    }
    result = sdk_->set_sensor_shutter(
        device_id_, static_cast<uint32_t>(config_.exposure_us));
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_SetSensorShutter", config_.device,
                            device_id_, result));
        return false;
    }

    if (config_.gain > 0.0) {
        if (!std::isfinite(config_.gain) ||
            config_.gain > static_cast<double>(
                               std::numeric_limits<uint32_t>::max())) {
            set_error("Nori_Xvision_SetSensorGain 参数无效，设备 " +
                      config_.device + "，返回码 0x0");
            return false;
        }
        uint32_t current_gain = 0;
        uint32_t minimum_gain = 0;
        uint32_t maximum_gain = 0;
        uint32_t gain_step = 0;
        result = sdk_->get_sensor_gain(device_id_, &current_gain,
                                       &minimum_gain, &maximum_gain,
                                       &gain_step);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_GetSensorGain",
                                config_.device, device_id_, result));
            return false;
        }
        result = sdk_->set_sensor_gain(
            device_id_, static_cast<uint32_t>(config_.gain));
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_SetSensorGain",
                                config_.device, device_id_, result));
            return false;
        }
    }

    uint32_t actual_shutter = 0;
    result = sdk_->get_sensor_shutter(device_id_, &actual_shutter);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetSensorShutter", config_.device,
                            device_id_, result));
        return false;
    }
    uint32_t actual_gain = 0;
    uint32_t minimum_gain = 0;
    uint32_t maximum_gain = 0;
    uint32_t gain_step = 0;
    result = sdk_->get_sensor_gain(device_id_, &actual_gain, &minimum_gain,
                                   &maximum_gain, &gain_step);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetSensorGain", config_.device,
                            device_id_, result));
        return false;
    }

    sdk_configuration_ = {selected_video_.u_Format,
                          selected_video_.u_Width,
                          selected_video_.u_Height,
                          selected_video_.f_Fps,
                          actual_shutter,
                          actual_gain};
    return true;
}

CameraSdkConfiguration NoriSdkCameraSource::sdk_configuration()
    const noexcept {
    return sdk_configuration_;
}

NoriCameraTiming NoriSdkCameraSource::camera_timing() const {
    std::lock_guard<std::mutex> lock(camera_timing_mutex_);
    return {callback_wait_timing_.summary(),
            callback_queue_delay_timing_.summary(),
            decode_convert_timing_.summary(),
            dropped_callback_queue_count_.load(std::memory_order_relaxed),
            unavailable_timestamp_count_.load(std::memory_order_relaxed),
            sdk_buffers_drained_.load(std::memory_order_relaxed)};
}

void NoriSdkCameraSource::record_camera_timing(
    runtime::TimingDistribution* distribution,
    std::chrono::steady_clock::duration duration) noexcept {
    if (distribution == nullptr) {
        return;
    }
    const auto duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        duration).count();
    if (duration_ns < 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(camera_timing_mutex_);
    distribution->record_ns(static_cast<std::uint64_t>(duration_ns));
}

runtime::SourceResult NoriSdkCameraSource::capture(runtime::CameraFrame* frame) {
    if (frame == nullptr) {
        set_error("capture 参数为空，设备 " + config_.device);
        return fatal_result();
    }

    if (!enter_capture()) {
        return {runtime::SourceStatus::cancelled,
                "camera source is not configured"};
    }
    CaptureGuard capture_guard(this);

    frame->image = {};
    frame->time = {};

    PendingFrame pending;
    const auto callback_wait_started = std::chrono::steady_clock::now();
    {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_condition_.wait(lock, [this] {
            return queue_closed_ || !pending_frames_.empty();
        });
        if (queue_closed_ || pending_frames_.empty()) {
            if (v4l2_fatal_.load(std::memory_order_acquire)) {
                return fatal_result();
            }
            return {runtime::SourceStatus::cancelled,
                    "camera capture queue is closed"};
        }
        pending = std::move(pending_frames_.front());
        pending_frames_.pop_front();
    }
    const auto frame_dequeued_at = std::chrono::steady_clock::now();
    record_camera_timing(&callback_wait_timing_,
                         frame_dequeued_at - callback_wait_started);
    record_camera_timing(&callback_queue_delay_timing_,
                         frame_dequeued_at - pending.enqueued_at);

    const auto max_int = static_cast<uint32_t>(std::numeric_limits<int>::max());
    if (pending.bytes.empty()) {
        set_error("capture 收到空帧，设备 " + config_.device);
        return fatal_result();
    }
    if (pending.width == 0 || pending.height == 0 || pending.width > max_int ||
        pending.height > max_int) {
        set_error("capture 收到无效帧尺寸 " + std::to_string(pending.width) +
                  "x" + std::to_string(pending.height) + "，设备 " +
                  config_.device);
        return fatal_result();
    }

    const auto decode_convert_started = std::chrono::steady_clock::now();
    cv::Mat decoded_image;
    std::shared_ptr<void> frame_backing_owner;
    try {
        if (pending.media_type == VIDEO_MEDIA_TYPE_MJPG) {
            auto pooled = frame_pool_->acquire(
                static_cast<int>(pending.width), static_cast<int>(pending.height));
            decoded_image = std::move(pooled.first);
            frame_backing_owner = std::move(pooled.second);
            std::string decode_error;
            if (!jpeg_decoder_->decode(pending, decoded_image, decode_error)) {
                set_error("capture 解码 MJPG 帧失败：" + decode_error +
                          "，设备 " + config_.device);
                return fatal_result();
            }
        } else if (pending.media_type == VIDEO_MEDIA_TYPE_YUYV) {
            const uint64_t pixel_count = static_cast<uint64_t>(pending.width) *
                                          static_cast<uint64_t>(pending.height);
            if (pixel_count > std::numeric_limits<uint64_t>::max() / 2U) {
                set_error("capture YUYV 输入尺寸溢出，设备 " + config_.device);
                return fatal_result();
            }
            const uint64_t required_bytes = pixel_count * 2U;
            if (required_bytes > std::numeric_limits<std::size_t>::max() ||
                pending.bytes.size() < static_cast<std::size_t>(required_bytes)) {
                set_error("capture YUYV 帧长度不足，设备 " + config_.device);
                return fatal_result();
            }
            if (pixel_count >
                std::numeric_limits<std::size_t>::max() / sizeof(uint8_t) / 3U) {
                set_error("capture YUYV 输出尺寸溢出，设备 " + config_.device);
                return fatal_result();
            }
            auto pooled = frame_pool_->acquire(
                static_cast<int>(pending.width), static_cast<int>(pending.height));
            cv::Mat bgr = std::move(pooled.first);
            frame_backing_owner = std::move(pooled.second);
            sdk_->yuyv_to_bgr24(pending.bytes.data(), bgr.data,
                                static_cast<int>(pending.width),
                                static_cast<int>(pending.height));
            if (bgr.empty() || bgr.type() != CV_8UC3) {
                set_error("capture YUYV 转 BGR 失败，设备 " + config_.device);
                return fatal_result();
            }
            decoded_image = std::move(bgr);
        } else {
            set_error("capture 收到不支持的视频格式，设备 " + config_.device);
            return fatal_result();
        }
    } catch (const std::exception& error) {
        set_error("capture 图像转换异常：" + std::string(error.what()) +
                  "，设备 " + config_.device);
        return fatal_result();
    } catch (...) {
        set_error("capture 图像转换发生未知异常，设备 " + config_.device);
        return fatal_result();
    }
    if (!vision::assign_bgr8_mat(&frame->image, std::move(decoded_image),
                                 std::move(frame_backing_owner))) {
        set_error("capture 无法保留 BGR 图像帧，设备 " + config_.device);
        return fatal_result();
    }
    record_camera_timing(&decode_convert_timing_,
                         std::chrono::steady_clock::now() -
                             decode_convert_started);

    frame->trigger_event = pending.trigger_event;
    if (!frame->image.is_valid()) {
        set_error("capture 输出图像无效，设备 " + config_.device);
        return fatal_result();
    }
    return {runtime::SourceStatus::ok, {}};
}

double NoriSdkCameraSource::capture_fps() const noexcept {
    try {
        return callback_capture_fps_meter_.snapshot();
    } catch (...) {
        return 0.0;
    }
}

runtime::SourceResult NoriSdkCameraSource::prepare(runtime::CameraFrame* frame) {
    if (frame == nullptr || !frame->image.is_valid()) {
        set_error("相机帧预处理输入无效，设备 " + config_.device);
        return fatal_result();
    }
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    if (!configured_ ||
        callback_context_->cancel_requested.load(std::memory_order_acquire)) {
        return {runtime::SourceStatus::cancelled,
                "camera source is not configured"};
    }
    auto image = vision::make_bgr8_mat_view(frame->image);
    if (image.empty()) {
        set_error("相机帧预处理无法构造 OpenCV 图像视图，设备 " +
                  config_.device);
        return fatal_result();
    }
    auto backing_owner = frame->image.owner;
    try {
        if (image.cols != config_.width || image.rows != config_.height) {
            cv::resize(image, image,
                       cv::Size(config_.width, config_.height));
        }
    } catch (const std::exception& error) {
        set_error("相机帧预处理失败：" + std::string(error.what()) +
                  "，设备 " + config_.device);
        return fatal_result();
    } catch (...) {
        set_error("相机帧预处理发生未知异常，设备 " + config_.device);
        return fatal_result();
    }
    if (!vision::assign_bgr8_mat(&frame->image, std::move(image),
                                 std::move(backing_owner)) ||
        frame->image.width != config_.width ||
        frame->image.height != config_.height) {
        set_error("相机帧预处理输出无效，设备 " + config_.device);
        return fatal_result();
    }
    return {runtime::SourceStatus::ok, {}};
}

void NoriSdkCameraSource::cancel() noexcept {
    callback_context_->cancel_requested.store(true,
                                               std::memory_order_release);
    signal_v4l2_cancel();
    close_queue();
}

void NoriSdkCameraSource::cancel_locked() noexcept {
    {
        std::lock_guard<std::mutex> capture_lock(capture_mutex_);
        capture_stopping_ = true;
    }
    {
        std::lock_guard<std::mutex> callback_lock(callback_context_->mutex);
        callback_context_->callbacks_enabled = false;
        callback_context_->cancel_requested.store(true,
                                                   std::memory_order_release);
    }
    configured_ = false;
    signal_v4l2_cancel();
    close_queue();
}

bool NoriSdkCameraSource::enter_capture() noexcept {
    std::lock_guard<std::mutex> capture_lock(capture_mutex_);
    if (capture_stopping_) {
        return false;
    }
    ++captures_in_flight_;
    return true;
}

void NoriSdkCameraSource::leave_capture() noexcept {
    std::lock_guard<std::mutex> capture_lock(capture_mutex_);
    if (captures_in_flight_ != 0) {
        --captures_in_flight_;
    }
    if (captures_in_flight_ == 0) {
        capture_condition_.notify_all();
    }
}

void NoriSdkCameraSource::wait_for_captures() noexcept {
    std::unique_lock<std::mutex> capture_lock(capture_mutex_);
    capture_condition_.wait(
        capture_lock, [this] { return captures_in_flight_ == 0; });
}

void NoriSdkCameraSource::stop() noexcept {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    stop_locked();
}

bool NoriSdkCameraSource::stop_locked() noexcept {
    cancel_locked();
    wait_for_captures();
    if (!stop_v4l2_capture()) {
        return false;
    }

    if (video_started_) {
        const uint32_t result = sdk_->video_stop(device_id_);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_VideoStop", config_.device,
                                device_id_, result));
            wait_for_callbacks();
            return false;
        }
        video_started_ = false;
    }

    // SDK 当前没有文档化的注销回调接口；VideoStop 返回后 SDK 不再发起新回调，
    // 此等待屏障覆盖 VideoStop 返回前已经通过准入检查的回调。
    wait_for_callbacks();

    bool drained = true;
    if (device_video_initialized_) {
        drained = drain_sdk_buffers();
        const uint32_t result = sdk_->device_video_uninit(device_id_);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_DeviceVideoUnInit", config_.device,
                                device_id_, result));
            return false;
        }
        device_video_initialized_ = false;
    }

    if (session_acquired_) {
        std::string error;
        if (!session_.release(&error) && !error.empty()) {
            set_error(error + "，设备 " + config_.device);
            return false;
        }
        session_acquired_ = false;
    }

    callback_capture_fps_meter_.reset();
    return drained;
}

NoriSdkCameraSource::CaptureGuard::~CaptureGuard() noexcept {
    if (owner_ != nullptr) {
        owner_->leave_capture();
    }
}

void NoriSdkCameraSource::close_queue() {
    {
        std::lock_guard<std::mutex> queue_lock(queue_mutex_);
        queue_closed_ = true;
        pending_frames_.clear();
    }
    queue_condition_.notify_all();
}

uint32_t NoriSdkCameraSource::frame_callback(PVOID, FRAME_BUFFER_DATA* frame,
                                              PVOID user) {
    if (user == nullptr) {
        return NORI_OK;
    }
    auto* context = static_cast<CallbackContext*>(user);
    NoriSdkCameraSource* source = nullptr;
    if (!enter_callback(context, &source)) {
        return NORI_OK;
    }
    try {
        const uint32_t result = source->enqueue_frame(frame);
        source->leave_callback();
        return result;
    } catch (const std::exception&) {
        source->leave_callback();
        return NORI_OK;
    } catch (...) {
        source->leave_callback();
        return NORI_OK;
    }
}

uint32_t NoriSdkCameraSource::enqueue_frame(FRAME_BUFFER_DATA* frame) {
    if (frame == nullptr || frame->pBufAddr == nullptr ||
        callback_context_->cancel_requested.load(std::memory_order_acquire)) {
        return NORI_OK;
    }

    const uint32_t buffer_length = frame->buffer.length;
    if (buffer_length == 0 || buffer_length > kMaxCallbackFrameBytes ||
        frame->buff_Length == 0 ||
        frame->buff_Length > kMaxCallbackFrameBytes ||
        frame->buff_Offset > buffer_length ||
        frame->buff_Length > buffer_length - frame->buff_Offset) {
        return NORI_OK;
    }
    // 在复制前串行化 SDK 回调，避免不同帧大小造成后到帧先入队。
    std::lock_guard<std::mutex> timestamp_lock(timestamp_mutex_);
    const auto* source = static_cast<const uint8_t*>(frame->pBufAddr);
    std::vector<uint8_t> bytes(source + frame->buff_Offset,
                               source + frame->buff_Offset + frame->buff_Length);
    return enqueue_encoded_frame(std::move(bytes), frame->PixFormat.u_Format,
        frame->PixFormat.u_Width, frame->PixFormat.u_Height,
        frame->buffer.sequence, frame->buffer.flags, frame->buffer.timestamp);
}

uint32_t NoriSdkCameraSource::enqueue_encoded_frame(
    std::vector<uint8_t> bytes, uint32_t media_type, uint32_t width,
    uint32_t height, uint32_t sequence, uint32_t flags, const timeval& timestamp) {
    if (bytes.empty() || bytes.size() > kMaxCallbackFrameBytes ||
        callback_context_->cancel_requested.load(std::memory_order_acquire)) {
        return NORI_OK;
    }
    // 调用方已持有 timestamp_mutex_；两种采集后端共用首帧基准和队列契约。
    callback_capture_fps_meter_.record();
    PendingFrame pending;
    pending.bytes = std::move(bytes);
    pending.media_type = media_type;
    pending.width = width;
    pending.height = height;
    const auto received_ns = runtime::monotonic_timestamp_ns();
    // DECXIN CAMERA（USB 1bcf:2d4f）非触发模式实测 10 帧：buffer.flags 均为
    // 0x00012001（MONOTONIC + SOE），buffer.timestamp 标记为曝光开始的单调时间；
    // 与物理曝光的误差及硬触发模式尚未验证，不能据此认定硬件同步精度。
    // Frame_Time 实测接近主机实时时钟，不能替代 buffer.timestamp；回调时间也不作锚点。
    const bool exposure_start_monotonic =
        (flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
        (flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK) == V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
    const auto exposure_start_ns = runtime::timeval_to_nanoseconds(
        timestamp.tv_sec, timestamp.tv_usec);
    if (!exposure_start_monotonic || !exposure_start_ns) {
        unavailable_timestamp_count_.fetch_add(1, std::memory_order_relaxed);
        if (!first_hw_frame_cnt_ && logger_ != nullptr) {
            runtime::RuntimeLogEvent event{};
            event.kind = runtime::RuntimeLogEventKind::text;
            event.timestamp_ns = received_ns;
            std::snprintf(event.text.data(), event.text.size(),
                          "诊断: SDK首帧时间不可用，仅影响主机时间对照，设备序号同步继续 "
                          "device=%s seq=%u flags=0x%08x ts=%lld/%lld",
                          config_.device.c_str(), sequence, flags,
                          static_cast<long long>(timestamp.tv_sec),
                          static_cast<long long>(timestamp.tv_usec));
            logger_->try_submit(event);
        }
    }
    // 无论 SDK 时间是否可用，都保留真正的首帧号与图像，避免跳帧造成触发配对错位。
    pending.trigger_event = {sequence, false, sdk_configuration_.exposure_us,
                            static_cast<double>(received_ns) / 1e6,
                            exposure_start_monotonic && exposure_start_ns ? *exposure_start_ns : -1};
    if (!first_hw_frame_cnt_) {
        first_hw_frame_cnt_ = pending.trigger_event.hw_frame_cnt;
    }
    pending.trigger_event.first_hw_frame_cnt = *first_hw_frame_cnt_;
    pending.enqueued_at = std::chrono::steady_clock::now();

    {
        std::lock_guard<std::mutex> queue_lock(queue_mutex_);
        if (queue_closed_ ||
            callback_context_->cancel_requested.load(std::memory_order_acquire)) {
            return NORI_OK;
        }
        if (pending_frames_.size() >= config_.callback_queue_capacity) {
            pending_frames_.pop_front();
            dropped_callback_queue_count_.fetch_add(
                1, std::memory_order_relaxed);
        }
        pending_frames_.push_back(std::move(pending));
    }
    queue_condition_.notify_one();
    return NORI_OK;
}

bool NoriSdkCameraSource::enter_callback(CallbackContext* context,
                                          NoriSdkCameraSource** owner) {
    std::lock_guard<std::mutex> lock(context->mutex);
    if (!context->callbacks_enabled ||
        context->cancel_requested.load(std::memory_order_acquire) ||
        context->owner == nullptr) {
        return false;
    }
    *owner = context->owner;
    ++context->callbacks_in_flight;
    return true;
}

void NoriSdkCameraSource::leave_callback() noexcept {
    std::lock_guard<std::mutex> lock(callback_context_->mutex);
    if (callback_context_->callbacks_in_flight != 0) {
        --callback_context_->callbacks_in_flight;
    }
    if (callback_context_->callbacks_in_flight == 0) {
        callback_context_->condition.notify_all();
    }
}

void NoriSdkCameraSource::wait_for_callbacks() noexcept {
    std::unique_lock<std::mutex> lock(callback_context_->mutex);
    callback_context_->condition.wait(
        lock, [this] { return callback_context_->callbacks_in_flight == 0; });
}

void NoriSdkCameraSource::detach_callback_owner() noexcept {
    std::lock_guard<std::mutex> lock(callback_context_->mutex);
    if (callback_context_->owner == this) {
        callback_context_->owner = nullptr;
    }
    callback_context_->callbacks_enabled = false;
    callback_context_->cancel_requested.store(true, std::memory_order_release);
}

void NoriSdkCameraSource::set_error(const std::string& error) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = error;
}

std::string NoriSdkCameraSource::error_message() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return last_error_;
}

runtime::SourceResult NoriSdkCameraSource::fatal_result() const {
    return {runtime::SourceStatus::fatal, error_message()};
}

}  // mosas::app 命名空间结束
