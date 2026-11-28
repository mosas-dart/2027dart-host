#include <mosas/adapters/nori_camera_source.hpp>

#include <cerrno>
#include <cstring>
#include <exception>
#include <string>
#include <utility>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace mosas::app {
namespace {

/** @brief 仅重试被信号中断的 ioctl，保留实际设备错误。 */
int video_ioctl(int fd, unsigned long request, void* argument) {
    int result;
    do {
        result = ::ioctl(fd, request, argument);
    } while (result < 0 && errno == EINTR);
    return result;
}

std::string device_error(const char* operation, const std::string& device) {
    const int code = errno;
    return std::string(operation) + " 失败，设备 " + device + ": " +
           std::strerror(code) + " (errno=" + std::to_string(code) + ")";
}

}  // namespace

/**
 * @brief 在新的文件句柄上创建 MMAP 缓冲，不复用上一轮完成队列。
 * @param device_path 与 Nori 设备匹配的 V4L2 节点。
 * @return 成功启动为 true；失败资源由 stop_locked() 统一清理。
 * @note 下位机须等初始化就绪后再触发，STREAMON 后不盲目丢弃首帧。
 */
bool NoriSdkCameraSource::start_v4l2_capture(const std::string& device_path) {
    v4l2_fd_ = ::open(device_path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    const auto fail = [&](const char* operation) {
        set_error(device_error(operation, device_path));
        return false;
    };
    if (v4l2_fd_ < 0) {
        return fail("open V4L2");
    }
    v4l2_capability capability{};
    if (video_ioctl(v4l2_fd_, VIDIOC_QUERYCAP, &capability) < 0) {
        return fail("VIDIOC_QUERYCAP");
    }
    const auto capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS)
        ? capability.device_caps : capability.capabilities;
    if (!(capabilities & V4L2_CAP_VIDEO_CAPTURE) || !(capabilities & V4L2_CAP_STREAMING)) {
        set_error("V4L2 设备不支持单平面流式采集: " + device_path);
        return false;
    }
    v4l2_format format{};
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    format.fmt.pix.width = selected_video_.u_Width;
    format.fmt.pix.height = selected_video_.u_Height;
    format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    format.fmt.pix.field = V4L2_FIELD_ANY;
    if (video_ioctl(v4l2_fd_, VIDIOC_S_FMT, &format) < 0) {
        return fail("VIDIOC_S_FMT");
    }
    if (format.fmt.pix.width != selected_video_.u_Width ||
        format.fmt.pix.height != selected_video_.u_Height ||
        format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
        set_error("V4L2 拒绝所选 MJPEG 尺寸，不允许回退: " + device_path);
        return false;
    }
    v4l2_streamparm parameters{};
    parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parameters.parm.capture.timeperframe.numerator = 1;
    parameters.parm.capture.timeperframe.denominator = config_.fps;
    if (video_ioctl(v4l2_fd_, VIDIOC_S_PARM, &parameters) < 0) {
        return fail("VIDIOC_S_PARM");
    }
    const auto interval = parameters.parm.capture.timeperframe;
    if (interval.numerator == 0 || interval.denominator !=
        static_cast<std::uint64_t>(config_.fps) * interval.numerator) {
        set_error("V4L2 帧率档位读回不一致: " + device_path);
        return false;
    }
    v4l2_requestbuffers request{};
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_MMAP;
    request.count = 8;
    if (video_ioctl(v4l2_fd_, VIDIOC_REQBUFS, &request) < 0) {
        return fail("VIDIOC_REQBUFS");
    }
    if (request.count == 0) {
        set_error("V4L2 未分配采集缓冲: " + device_path);
        return false;
    }
    v4l2_buffers_.resize(request.count);
    for (std::size_t index = 0; index < v4l2_buffers_.size(); ++index) {
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        if (video_ioctl(v4l2_fd_, VIDIOC_QUERYBUF, &buffer) < 0) {
            return fail("VIDIOC_QUERYBUF");
        }
        if (buffer.length == 0 || buffer.length > 64U * 1024U * 1024U) {
            set_error("V4L2 缓冲大小无效: " + device_path);
            return false;
        }
        void* address = ::mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE,
                               MAP_SHARED, v4l2_fd_, buffer.m.offset);
        if (address == MAP_FAILED) {
            return fail("mmap V4L2");
        }
        v4l2_buffers_[index] = {address, buffer.length};
        if (video_ioctl(v4l2_fd_, VIDIOC_QBUF, &buffer) < 0) {
            return fail("VIDIOC_QBUF");
        }
    }
    {
        std::lock_guard<std::mutex> lock(v4l2_cancel_mutex_);
        v4l2_cancel_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
        if (v4l2_cancel_fd_ < 0) {
            return fail("eventfd V4L2");
        }
    }
    if (callback_context_->cancel_requested.load(std::memory_order_acquire)) {
        return false;
    }
    auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (video_ioctl(v4l2_fd_, VIDIOC_STREAMON, &type) < 0) {
        return fail("VIDIOC_STREAMON");
    }
    v4l2_streaming_ = true;
    v4l2_thread_ = std::thread(&NoriSdkCameraSource::v4l2_capture_loop, this);
    return true;
}

void NoriSdkCameraSource::signal_v4l2_cancel() noexcept {
    std::lock_guard<std::mutex> lock(v4l2_cancel_mutex_);
    if (v4l2_cancel_fd_ < 0) {
        return;
    }
    const std::uint64_t wake = 1;
    ssize_t result;
    do {
        result = ::write(v4l2_cancel_fd_, &wake, sizeof(wake));
    } while (result < 0 && errno == EINTR);
    // EAGAIN 表示计数器已满，poll 已可唤醒，不需要再次写入。
    if (result < 0 && errno != EAGAIN) {
        set_error(device_error("eventfd wake", config_.device));
    }
}

bool NoriSdkCameraSource::stop_v4l2_capture() noexcept {
    signal_v4l2_cancel();
    if (v4l2_thread_.joinable()) {
        v4l2_thread_.join();
    }
    bool clean = true;
    const auto failure = [&](const char* operation) {
        if (clean) {
            set_error(device_error(operation, config_.device));
        }
        clean = false;
    };
    if (v4l2_streaming_) {
        auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (video_ioctl(v4l2_fd_, VIDIOC_STREAMOFF, &type) < 0) {
            failure("VIDIOC_STREAMOFF");
        }
        v4l2_streaming_ = false;
    }
    const bool allocated = !v4l2_buffers_.empty();
    for (const auto& buffer : v4l2_buffers_) {
        if (buffer.data != nullptr && ::munmap(buffer.data, buffer.length) < 0) {
            failure("munmap V4L2");
        }
    }
    v4l2_buffers_.clear();
    if (v4l2_fd_ >= 0) {
        if (allocated) {
            v4l2_requestbuffers request{};
            request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            request.memory = V4L2_MEMORY_MMAP;
            request.count = 0;
            if (video_ioctl(v4l2_fd_, VIDIOC_REQBUFS, &request) < 0) {
                failure("VIDIOC_REQBUFS(0)");
            }
        }
        if (::close(v4l2_fd_) < 0) {
            failure("close V4L2");
        }
        v4l2_fd_ = -1;
    }
    {
        std::lock_guard<std::mutex> lock(v4l2_cancel_mutex_);
        if (v4l2_cancel_fd_ >= 0 && ::close(v4l2_cancel_fd_) < 0) {
            failure("close V4L2 eventfd");
        }
        v4l2_cancel_fd_ = -1;
    }
    return clean;
}

/** @brief 轮询驱动完成队列并修复 MJPEG 帧头；错误唤醒消费者，停止由生命周期线程收尾。 */
void NoriSdkCameraSource::v4l2_capture_loop() noexcept {
    const auto fault = [&](const std::string& message) {
        set_error(message);
        v4l2_fatal_.store(true, std::memory_order_release);
        close_queue();
    };
    try {
        pollfd descriptors[2]{{v4l2_fd_, POLLIN, 0}, {v4l2_cancel_fd_, POLLIN, 0}};
        while (!callback_context_->cancel_requested.load(std::memory_order_acquire)) {
            const int ready = ::poll(descriptors, 2, -1);
            if (ready < 0) {
                if (errno == EINTR) {
                    continue;
                }
                fault(device_error("poll V4L2", config_.device));
                return;
            }
            if (descriptors[1].revents != 0 ||
                callback_context_->cancel_requested.load(std::memory_order_acquire)) {
                return;
            }
            if (descriptors[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                fault("V4L2 采集设备异常或断开: " + config_.device);
                return;
            }
            if (!(descriptors[0].revents & POLLIN)) {
                continue;
            }
            v4l2_buffer buffer{};
            buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buffer.memory = V4L2_MEMORY_MMAP;
            if (video_ioctl(v4l2_fd_, VIDIOC_DQBUF, &buffer) < 0) {
                if (errno == EAGAIN) {
                    continue;
                }
                fault(device_error("VIDIOC_DQBUF", config_.device));
                return;
            }
            if (buffer.index >= v4l2_buffers_.size() || buffer.bytesused == 0 ||
                buffer.bytesused > v4l2_buffers_[buffer.index].length ||
                (buffer.flags & V4L2_BUF_FLAG_ERROR)) {
                fault("V4L2 返回无效采集缓冲: " + config_.device);
                return;
            }
            std::vector<uint8_t> bytes;
            if (!repair_mjpeg_frame(
                    static_cast<const uint8_t*>(v4l2_buffers_[buffer.index].data),
                    buffer.bytesused, mjpeg_ref_header_, bytes)) {
                fault("V4L2 MJPEG 帧头无法修复: " + config_.device);
                return;
            }
            const auto sequence = buffer.sequence;
            const auto flags = buffer.flags;
            const auto timestamp = buffer.timestamp;
            if (video_ioctl(v4l2_fd_, VIDIOC_QBUF, &buffer) < 0) {
                fault(device_error("VIDIOC_QBUF", config_.device));
                return;
            }
            std::lock_guard<std::mutex> timestamp_lock(timestamp_mutex_);
            enqueue_encoded_frame(std::move(bytes), VIDEO_MEDIA_TYPE_MJPG,
                selected_video_.u_Width, selected_video_.u_Height,
                sequence, flags, timestamp);
        }
    } catch (const std::exception& error) {
        fault(std::string("V4L2 采集异常: ") + error.what());
    } catch (...) {
        fault("V4L2 采集发生未知异常");
    }
}

}  // namespace mosas::app
