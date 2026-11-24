#include <mosas/adapters/nori_camera_source.hpp>
#include <mosas/vision/opencv_image_frame.hpp>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

#include <linux/v4l2-controls.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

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

NoriSdkCameraSource::NoriSdkCameraSource(CameraAppConfig config)
    : NoriSdkCameraSource(std::move(config), make_nori_sdk_api()) {}

NoriSdkCameraSource::NoriSdkCameraSource(CameraAppConfig config,
                                         std::shared_ptr<NoriSdkApi> sdk)
    : config_(std::move(config)),
      sdk_(std::move(sdk)),
      session_(sdk_),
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
    stop_locked();
    if (session_acquired_ || device_video_initialized_ || video_started_) {
        if (error_message().empty()) {
            set_error("上一次相机停止未完成，设备 " + config_.device);
        }
        return fatal_result();
    }
    set_error("");
    sdk_configuration_ = {};
    {
        std::lock_guard<std::mutex> timestamp_lock(timestamp_mutex_);
        first_trigger_event_.reset();
    }
    callback_capture_fps_meter_.reset();
    dropped_timestamp_count_.store(0, std::memory_order_relaxed);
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

    result = sdk_->video_callback(device_id_, &NoriSdkCameraSource::frame_callback,
                                  callback_context_);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_VideoCallBack", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }

    const E_TRIGGER_MODE desired_trigger_mode = HARDWARE_TRIGGER_MODE;
    E_TRIGGER_MODE trigger_mode = NON_TRIIGER_MODE;
    result = sdk_->get_trigger_mode(device_id_, &trigger_mode);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_GetTriggerMode", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }
    if (trigger_mode != desired_trigger_mode) {
        result = sdk_->set_trigger_mode(device_id_, desired_trigger_mode);
    }
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_SetTriggerMode", config_.device,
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
        callback_context_->cancel_requested.store(false,
                                                   std::memory_order_release);
        callback_context_->callbacks_enabled = false;
    }
    result = sdk_->video_start(device_id_);
    if (result != NORI_OK) {
        set_error(sdk_error("Nori_Xvision_VideoStart", config_.device,
                            device_id_, result));
        stop_locked();
        return fatal_result();
    }
    video_started_ = true;

    if (!configure_exposure()) {
        stop_locked();
        return fatal_result();
    }

    {
        std::lock_guard<std::mutex> callback_lock(callback_context_->mutex);
        callback_context_->callbacks_enabled = true;
    }
    configured_ = true;
    {
        std::lock_guard<std::mutex> capture_lock(capture_mutex_);
        capture_stopping_ = false;
    }
    return {runtime::SourceStatus::ok, {}};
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

    sdk_configuration_ = {selected_video_.u_Width,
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
            dropped_timestamp_count_.load(std::memory_order_relaxed)};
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
    try {
        if (pending.media_type == VIDEO_MEDIA_TYPE_MJPG) {
            if (pending.bytes.size() >
                static_cast<std::size_t>(std::numeric_limits<int>::max())) {
                set_error("capture 收到过大的 MJPG 帧，设备 " + config_.device);
                return fatal_result();
            }
            const cv::Mat encoded(1, static_cast<int>(pending.bytes.size()),
                                  CV_8UC1, pending.bytes.data());
            cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
            if (decoded.empty() || decoded.type() != CV_8UC3 ||
                decoded.cols != static_cast<int>(pending.width) ||
                decoded.rows != static_cast<int>(pending.height)) {
                set_error("capture 解码 MJPG 帧失败或尺寸不匹配，设备 " +
                          config_.device);
                return fatal_result();
            }
            decoded_image = std::move(decoded);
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
            cv::Mat bgr(static_cast<int>(pending.height),
                        static_cast<int>(pending.width), CV_8UC3);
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
    if (!vision::assign_bgr8_mat(&frame->image, std::move(decoded_image))) {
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
        // 相机倒装时在图像链路统一旋转 180 度，避免再通过外参重复补偿。
        cv::flip(image, image, -1);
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

void NoriSdkCameraSource::stop_locked() noexcept {
    cancel_locked();
    wait_for_captures();

    if (video_started_) {
        const uint32_t result = sdk_->video_stop(device_id_);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_VideoStop", config_.device,
                                device_id_, result));
            wait_for_callbacks();
            return;
        }
        video_started_ = false;
    }

    // SDK 当前没有文档化的注销回调接口；VideoStop 返回后 SDK 不再发起新回调，
    // 此等待屏障覆盖 VideoStop 返回前已经通过准入检查的回调。
    wait_for_callbacks();

    if (device_video_initialized_) {
        const uint32_t result = sdk_->device_video_uninit(device_id_);
        if (result != NORI_OK) {
            set_error(sdk_error("Nori_Xvision_DeviceVideoUnInit", config_.device,
                                device_id_, result));
            return;
        }
        device_video_initialized_ = false;
    }

    if (session_acquired_) {
        std::string error;
        if (!session_.release(&error) && !error.empty()) {
            set_error(error + "，设备 " + config_.device);
            return;
        }
        session_acquired_ = false;
    }

    callback_capture_fps_meter_.reset();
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
    // 即使 SDK 并发调用回调，序号状态更新与入队也必须保持相同顺序。
    std::lock_guard<std::mutex> timestamp_lock(timestamp_mutex_);
    callback_capture_fps_meter_.record();

    const auto* source = static_cast<const uint8_t*>(frame->pBufAddr);
    PendingFrame pending;
    pending.bytes.assign(source + frame->buff_Offset,
                         source + frame->buff_Offset + frame->buff_Length);
    pending.media_type = frame->PixFormat.u_Format;
    pending.width = frame->PixFormat.u_Width;
    pending.height = frame->PixFormat.u_Height;
    const auto received_ns = runtime::monotonic_timestamp_ns();
    // DECXIN CAMERA（USB 1bcf:2d4f）非触发模式实测 10 帧：buffer.flags 均为
    // 0x00012001（MONOTONIC + SOE），buffer.timestamp 标记为曝光开始的单调时间；
    // 与物理曝光的误差及硬触发模式尚未验证，不能据此认定硬件同步精度。
    // Frame_Time 实测接近主机实时时钟，不能替代 buffer.timestamp；回调时间也不作锚点。
    const bool exposure_start_monotonic =
        (frame->buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
        (frame->buffer.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK) == V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
    const auto exposure_start_ns = runtime::timeval_to_nanoseconds(
        frame->buffer.timestamp.tv_sec, frame->buffer.timestamp.tv_usec);
    if (!exposure_start_monotonic || !exposure_start_ns) {
        dropped_timestamp_count_.fetch_add(1, std::memory_order_relaxed);
        if (!first_trigger_event_ && logger_ != nullptr) {
            runtime::RuntimeLogEvent event{};
            event.kind = runtime::RuntimeLogEventKind::text;
            event.timestamp_ns = received_ns;
            std::snprintf(event.text.data(), event.text.size(),
                          "错误: SDK首帧时间无效，后续触发配对可能错位 "
                          "device=%s seq=%u flags=0x%08x ts=%lld/%lld",
                          config_.device.c_str(), frame->buffer.sequence, frame->buffer.flags,
                          static_cast<long long>(frame->buffer.timestamp.tv_sec),
                          static_cast<long long>(frame->buffer.timestamp.tv_usec));
            logger_->try_submit(event);
        }
        return NORI_OK;
    }
    pending.trigger_event = {frame->buffer.sequence, false, sdk_configuration_.exposure_us,
                            static_cast<double>(received_ns) / 1e6, *exposure_start_ns};
    if (!first_trigger_event_) {
        first_trigger_event_ = pending.trigger_event;
    }
    pending.trigger_event.first_hw_frame_cnt = first_trigger_event_->hw_frame_cnt;
    pending.trigger_event.first_exposure_start_ns = first_trigger_event_->exposure_start_ns;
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
