#include <mosas/output/local_video_recorder.hpp>

#include <mosas/output/output_mapping.hpp>
#include <mosas/vision/opencv_image_frame.hpp>
#include <mosas/vision/vision_visualizer.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <csetjmp>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <jpeglib.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace mosas::output {
namespace {

constexpr int kJpegQuality = 90;
constexpr std::uint32_t kAviMaxBytes = 0x7FFF0000U;
constexpr std::uint32_t kAviHasIndexFlag = 0x00000010U;
constexpr std::uint32_t kAviKeyframeFlag = 0x00000010U;
constexpr std::size_t kOffsetRiffSize = 4;
constexpr std::size_t kOffsetAvihTotalFrames = 48;
constexpr std::size_t kOffsetAvihSuggestedBuffer = 60;
constexpr std::size_t kOffsetStrhLength = 140;
constexpr std::size_t kOffsetStrhSuggestedBuffer = 144;
constexpr std::size_t kOffsetMoviSize = 216;
constexpr std::size_t kOffsetMoviFourcc = 220;
constexpr std::size_t kAviHeaderBytes = 224;

void write_u16_le(std::uint8_t* dst, std::uint16_t value) noexcept {
    dst[0] = static_cast<std::uint8_t>(value & 0xFFU);
    dst[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

void write_u32_le(std::uint8_t* dst, std::uint32_t value) noexcept {
    dst[0] = static_cast<std::uint8_t>(value & 0xFFU);
    dst[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    dst[2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    dst[3] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

void write_fourcc(std::uint8_t* dst, const char (&tag)[5]) noexcept {
    std::memcpy(dst, tag, 4);
}

/** @brief 对 BGR8 图像执行快速 180 度翻转，避免 OpenCV 通用路径的逐字节慢循环。 */
void flip_180_bgr24(const cv::Mat& source, cv::Mat& dst) {
    dst.create(source.rows, source.cols, CV_8UC3);
    const int height = source.rows;
    const int width = source.cols;
    for (int y = 0; y < height; ++y) {
        const std::uint8_t* src = source.ptr<std::uint8_t>(y);
        std::uint8_t* out = dst.ptr<std::uint8_t>(height - 1 - y) + width * 3;
        int x = 0;
        for (; x + 4 <= width; x += 4, src += 12) {
            out -= 12;
            out[9] = src[0];
            out[10] = src[1];
            out[11] = src[2];
            out[6] = src[3];
            out[7] = src[4];
            out[8] = src[5];
            out[3] = src[6];
            out[4] = src[7];
            out[5] = src[8];
            out[0] = src[9];
            out[1] = src[10];
            out[2] = src[11];
        }
        for (; x < width; ++x, src += 3) {
            out -= 3;
            out[0] = src[0];
            out[1] = src[1];
            out[2] = src[2];
        }
    }
}

}  // namespace

namespace detail {

/** @brief 复用 libjpeg-turbo 压缩上下文与目标缓冲区，降低逐帧 JPEG 编码开销。 */
class JpegEncoder final {
public:
    JpegEncoder() {
        cinfo_.err = jpeg_std_error(&error_.manager);
        error_.manager.error_exit = [](j_common_ptr info) {
            auto* failure = reinterpret_cast<Error*>(info->err);
            info->err->format_message(info, failure->message);
            std::longjmp(failure->jump, 1);
        };
        if (setjmp(error_.jump)) {
            jpeg_destroy_compress(&cinfo_);
            throw std::runtime_error(error_.message);
        }
        jpeg_create_compress(&cinfo_);
    }

    ~JpegEncoder() {
        jpeg_destroy_compress(&cinfo_);
        std::free(dest_buffer_);
    }

    JpegEncoder(const JpegEncoder&) = delete;
    JpegEncoder& operator=(const JpegEncoder&) = delete;

    bool encode(const cv::Mat& image, std::vector<std::uint8_t>* output,
                std::string* error) {
        if (output == nullptr || image.empty() || image.type() != CV_8UC3) {
            if (error != nullptr) {
                *error = "invalid frame for MJPEG encoding";
            }
            return false;
        }
        // MJPEG 后端会截断奇数尺寸；仅对编码副本补边，保留传感器原始像素、
        // 算法几何关系及起飞窗口缓冲区的容量统计。
        const cv::Mat* encoded = &image;
        if (image.cols % 2 || image.rows % 2) {
            cv::copyMakeBorder(image, padded_, 0, image.rows % 2, 0,
                               image.cols % 2, cv::BORDER_REPLICATE);
            encoded = &padded_;
        }
        return encode_aligned(*encoded, output, error);
    }

private:
    bool encode_aligned(const cv::Mat& encoded,
                        std::vector<std::uint8_t>* output,
                        std::string* error) {
        if (setjmp(error_.jump)) {
            jpeg_abort_compress(&cinfo_);
            if (error != nullptr) {
                *error = error_.message[0] != '\0'
                             ? error_.message
                             : "libjpeg-turbo MJPEG encode failed";
            }
            return false;
        }

        unsigned long out_size = dest_capacity_;
        jpeg_mem_dest(&cinfo_, &dest_buffer_, &out_size);
        cinfo_.image_width = static_cast<JDIMENSION>(encoded.cols);
        cinfo_.image_height = static_cast<JDIMENSION>(encoded.rows);
        cinfo_.input_components = 3;
        cinfo_.in_color_space = JCS_EXT_BGR;
        jpeg_set_defaults(&cinfo_);
        jpeg_set_quality(&cinfo_, kJpegQuality, TRUE);
        jpeg_start_compress(&cinfo_, TRUE);
        while (cinfo_.next_scanline < cinfo_.image_height) {
            JSAMPROW row = const_cast<JSAMPROW>(
                encoded.ptr<std::uint8_t>(static_cast<int>(cinfo_.next_scanline)));
            jpeg_write_scanlines(&cinfo_, &row, 1);
        }
        jpeg_finish_compress(&cinfo_);
        if (out_size > dest_capacity_) {
            dest_capacity_ = out_size;
        }
        if (dest_buffer_ == nullptr || out_size == 0) {
            if (error != nullptr) {
                *error = "libjpeg-turbo MJPEG encode produced empty buffer";
            }
            return false;
        }
        output->assign(dest_buffer_, dest_buffer_ + out_size);
        return true;
    }

    struct Error {
        jpeg_error_mgr manager;
        std::jmp_buf jump;
        char message[JMSG_LENGTH_MAX];
    } error_{};
    jpeg_compress_struct cinfo_{};
    cv::Mat padded_;
    unsigned char* dest_buffer_ = nullptr;
    unsigned long dest_capacity_ = 0;
};

/**
 * @brief 直接复用 libjpeg-turbo 编码后的 JPEG 字节流封装标准 RIFF AVI（MJPG + idx1）。
 * @note 避免 OpenCV VideoWriter/libavcodec 纯软件编码路径，同时保留完整索引以兼容 VideoCapture。
 */
class AviMjpegWriter final {
public:
    AviMjpegWriter() = default;
    ~AviMjpegWriter() { close(); }

    AviMjpegWriter(const AviMjpegWriter&) = delete;
    AviMjpegWriter& operator=(const AviMjpegWriter&) = delete;

    bool is_open() const noexcept { return file_.is_open(); }

    bool open(const std::string& path, int width, int height, double fps,
              std::string* error) {
        close();
        if (width <= 0 || height <= 0 || !std::isfinite(fps) || fps <= 0.0) {
            if (error != nullptr) {
                *error = "invalid AVI dimensions or FPS";
            }
            return false;
        }
        file_.open(path, std::ios::binary | std::ios::out | std::ios::trunc);
        if (!file_.is_open()) {
            if (error != nullptr) {
                *error = "open recording writer failed: " + path;
            }
            return false;
        }

        const auto microsec_per_frame = static_cast<std::uint32_t>(
            std::max<long long>(1LL, std::llround(1'000'000.0 / fps)));
        constexpr std::uint32_t kRateScale = 1000U;
        const long long raw_rate =
            std::llround(fps * static_cast<double>(kRateScale));
        const auto clamped_rate = static_cast<std::uint32_t>(
            std::clamp<long long>(raw_rate, 1LL,
                                  std::numeric_limits<std::uint32_t>::max()));
        const std::uint64_t raw_image_bytes =
            static_cast<std::uint64_t>(width) *
            static_cast<std::uint64_t>(height) * 3ULL;
        const auto suggested_bytes = static_cast<std::uint32_t>(std::min<std::uint64_t>(
            raw_image_bytes, std::numeric_limits<std::uint32_t>::max()));
        const std::uint64_t est_bytes_per_sec =
            raw_image_bytes *
            static_cast<std::uint64_t>(std::max<long long>(1LL, std::llround(fps)));
        const auto max_bytes_per_sec = static_cast<std::uint32_t>(std::min<std::uint64_t>(
            est_bytes_per_sec, std::numeric_limits<std::uint32_t>::max()));

        std::array<std::uint8_t, kAviHeaderBytes> hdr{};
        // RIFF header (0..11)
        write_fourcc(hdr.data() + 0, "RIFF");
        write_u32_le(hdr.data() + 4, 0);
        write_fourcc(hdr.data() + 8, "AVI ");
        // hdrl LIST (12..23)
        write_fourcc(hdr.data() + 12, "LIST");
        write_u32_le(hdr.data() + 16, 192);
        write_fourcc(hdr.data() + 20, "hdrl");
        // avih chunk (24..87)
        write_fourcc(hdr.data() + 24, "avih");
        write_u32_le(hdr.data() + 28, 56);
        write_u32_le(hdr.data() + 32, microsec_per_frame);
        write_u32_le(hdr.data() + 36, max_bytes_per_sec);
        write_u32_le(hdr.data() + 44, kAviHasIndexFlag);
        write_u32_le(hdr.data() + 56, 1);
        write_u32_le(hdr.data() + 60, suggested_bytes);
        write_u32_le(hdr.data() + 64, static_cast<std::uint32_t>(width));
        write_u32_le(hdr.data() + 68, static_cast<std::uint32_t>(height));
        // strl LIST (88..99)
        write_fourcc(hdr.data() + 88, "LIST");
        write_u32_le(hdr.data() + 92, 116);
        write_fourcc(hdr.data() + 96, "strl");
        // strh chunk (100..163)
        write_fourcc(hdr.data() + 100, "strh");
        write_u32_le(hdr.data() + 104, 56);
        write_fourcc(hdr.data() + 108, "vids");
        write_fourcc(hdr.data() + 112, "MJPG");
        write_u32_le(hdr.data() + 128, kRateScale);
        write_u32_le(hdr.data() + 132, clamped_rate);
        write_u32_le(hdr.data() + 144, suggested_bytes);
        write_u32_le(hdr.data() + 148, 9000);
        write_u16_le(hdr.data() + 160, static_cast<std::uint16_t>(width));
        write_u16_le(hdr.data() + 162, static_cast<std::uint16_t>(height));
        // strf BITMAPINFOHEADER chunk (164..211)
        write_fourcc(hdr.data() + 164, "strf");
        write_u32_le(hdr.data() + 168, 40);
        write_u32_le(hdr.data() + 172, 40);
        write_u32_le(hdr.data() + 176, static_cast<std::uint32_t>(width));
        write_u32_le(hdr.data() + 180, static_cast<std::uint32_t>(height));
        write_u16_le(hdr.data() + 184, 1);
        write_u16_le(hdr.data() + 186, 24);
        write_fourcc(hdr.data() + 188, "MJPG");
        write_u32_le(hdr.data() + 192, suggested_bytes);
        // movi LIST (212..223)
        write_fourcc(hdr.data() + 212, "LIST");
        write_u32_le(hdr.data() + 216, 4);
        write_fourcc(hdr.data() + 220, "movi");

        file_.write(reinterpret_cast<const char*>(hdr.data()),
                    static_cast<std::streamsize>(hdr.size()));
        if (!file_.good()) {
            if (error != nullptr) {
                *error = "write AVI header failed: " + path;
            }
            close();
            return false;
        }
        current_pos_ = kAviHeaderBytes;
        max_chunk_size_ = 0;
        entries_.clear();
        return true;
    }

    bool write_jpeg(const std::uint8_t* data, std::size_t size,
                    std::string* error) {
        if (!file_.is_open() || data == nullptr || size == 0 ||
            size > std::numeric_limits<std::uint32_t>::max()) {
            if (error != nullptr) {
                *error = "recording output is not open or JPEG payload invalid";
            }
            return false;
        }
        const std::uint64_t pad = size & 1ULL;
        const std::uint64_t chunk_total = 8ULL + size + pad;
        const std::uint64_t next_idx_size =
            8ULL + (static_cast<std::uint64_t>(entries_.size()) + 1ULL) * 16ULL;
        if (current_pos_ + chunk_total + next_idx_size > kAviMaxBytes) {
            if (error != nullptr) {
                *error = "recording AVI exceeds RIFF 2GB limit";
            }
            return false;
        }

        const auto chunk_size = static_cast<std::uint32_t>(size);
        const auto rel_offset =
            static_cast<std::uint32_t>(current_pos_ - kOffsetMoviFourcc);
        std::array<std::uint8_t, 8> chunk_header{};
        write_fourcc(chunk_header.data(), "00dc");
        write_u32_le(chunk_header.data() + 4, chunk_size);
        file_.write(reinterpret_cast<const char*>(chunk_header.data()), 8);
        file_.write(reinterpret_cast<const char*>(data),
                    static_cast<std::streamsize>(size));
        if (pad != 0) {
            const char zero = 0;
            file_.write(&zero, 1);
        }
        if (!file_.good()) {
            if (error != nullptr) {
                *error = "write recording frame failed";
            }
            return false;
        }
        entries_.push_back({rel_offset, chunk_size});
        max_chunk_size_ = std::max(max_chunk_size_, chunk_size);
        current_pos_ += chunk_total;
        return true;
    }

    bool finalize(std::string* error) {
        if (!file_.is_open()) {
            return true;
        }
        const std::uint64_t movi_end = current_pos_;
        const std::uint64_t idx_bytes =
            static_cast<std::uint64_t>(entries_.size()) * 16ULL;
        if (movi_end - kOffsetMoviFourcc >
                std::numeric_limits<std::uint32_t>::max() ||
            idx_bytes > std::numeric_limits<std::uint32_t>::max() ||
            entries_.size() > std::numeric_limits<std::uint32_t>::max()) {
            if (error != nullptr) {
                *error = "recording AVI index exceeds RIFF limit";
            }
            close();
            return false;
        }

        std::array<std::uint8_t, 8> idx_hdr{};
        write_fourcc(idx_hdr.data(), "idx1");
        write_u32_le(idx_hdr.data() + 4, static_cast<std::uint32_t>(idx_bytes));
        file_.write(reinterpret_cast<const char*>(idx_hdr.data()), 8);
        if (!entries_.empty()) {
            std::vector<std::uint8_t> idx_buf(entries_.size() * 16);
            for (std::size_t i = 0; i < entries_.size(); ++i) {
                std::uint8_t* p = idx_buf.data() + i * 16;
                write_fourcc(p + 0, "00dc");
                write_u32_le(p + 4, kAviKeyframeFlag);
                write_u32_le(p + 8, entries_[i].offset);
                write_u32_le(p + 12, entries_[i].size);
            }
            file_.write(reinterpret_cast<const char*>(idx_buf.data()),
                        static_cast<std::streamsize>(idx_buf.size()));
        }

        const std::uint64_t file_end = movi_end + 8ULL + idx_bytes;
        const auto riff_size = static_cast<std::uint32_t>(file_end - 8ULL);
        const auto total_frames = static_cast<std::uint32_t>(entries_.size());
        const auto movi_size =
            static_cast<std::uint32_t>(movi_end - kOffsetMoviFourcc);
        const std::uint32_t suggested =
            max_chunk_size_ > 0 ? max_chunk_size_ : 1U;

        auto patch_u32 = [&](std::size_t offset, std::uint32_t value) {
            std::array<std::uint8_t, 4> buf{};
            write_u32_le(buf.data(), value);
            file_.seekp(static_cast<std::streamoff>(offset), std::ios::beg);
            file_.write(reinterpret_cast<const char*>(buf.data()), 4);
        };
        patch_u32(kOffsetRiffSize, riff_size);
        patch_u32(kOffsetAvihTotalFrames, total_frames);
        patch_u32(kOffsetAvihSuggestedBuffer, suggested);
        patch_u32(kOffsetStrhLength, total_frames);
        patch_u32(kOffsetStrhSuggestedBuffer, suggested);
        patch_u32(kOffsetMoviSize, movi_size);
        file_.flush();
        const bool ok = file_.good();
        file_.close();
        if (!ok && error != nullptr) {
            *error = "finalize recording AVI failed";
        }
        return ok;
    }

    void close() noexcept {
        if (file_.is_open()) {
            file_.close();
        }
        entries_.clear();
        current_pos_ = 0;
        max_chunk_size_ = 0;
    }

private:
    struct IndexEntry {
        std::uint32_t offset = 0;
        std::uint32_t size = 0;
    };

    std::ofstream file_;
    std::uint64_t current_pos_ = 0;
    std::uint32_t max_chunk_size_ = 0;
    std::vector<IndexEntry> entries_;
};

}  // namespace detail

LocalVideoRecorder::LocalVideoRecorder(
    std::shared_ptr<LocalRecordingSession> session,
    LocalVideoRecorderOptions options)
    : session_(std::move(session)),
      options_(std::move(options)),
      recording_writer_(std::make_unique<detail::AviMjpegWriter>()),
      jpeg_encoder_(std::make_unique<detail::JpegEncoder>()) {
    if (session_ == nullptr) {
        set_error("local recording session is null");
    } else if (!session_->valid()) {
        set_error(session_->configuration_error());
    }
}

LocalVideoRecorder::~LocalVideoRecorder() { stop(); }

bool LocalVideoRecorder::start() {
    if (session_ == nullptr || !session_->valid()) {
        if (session_ != nullptr) {
            set_error(session_->configuration_error());
        }
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_.clear();
    }
    failed_ = false;
    stopped_ = false;
    cancelled_.store(false, std::memory_order_release);
    started_ = true;
    return true;
}

void LocalVideoRecorder::reset() noexcept {
    stop();
    if (session_ != nullptr) {
        session_->reset();
    }
    recording_bgr_frame_.release();
    buffered_frames_.clear();
    buffered_pixel_bytes_ = 0;
    recording_frame_index_ = 0;
    frames_skipped_for_memory_limit_ = 0;
    recording_generation_ = 0;
    launch_window_active_ = false;
    started_ = false;
    stopped_ = false;
    cancelled_.store(false, std::memory_order_release);
    failed_ = false;
    {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_.clear();
    }
}

bool LocalVideoRecorder::record(const runtime::ProcessedFrame& frame) {
    if (cancelled_.load(std::memory_order_acquire)) {
        return true;
    }
    if (!started_ || stopped_ || failed_) {
        if (!started_ && !stopped_) {
            set_error("local video recorder is not started");
        }
        return stopped_;
    }
    try {
        if (session_->config().mode == LocalRecordingMode::continuous) {
            return record_continuous(frame);
        }
        return record_launch_window(frame);
    } catch (const cv::Exception& exception) {
        set_error(exception.what());
    } catch (const std::exception& exception) {
        set_error(exception.what());
    } catch (...) {
        set_error("local video recording failed");
    }
    release_recording();
    return false;
}

bool LocalVideoRecorder::finish_window(std::uint64_t generation) {
    if (cancelled_.load(std::memory_order_acquire)) return true;
    if (failed_) return false;
    if (session_->config().mode == LocalRecordingMode::continuous) return true;
    if (!launch_window_active_) {
        session_->mark_completed(LocalRecordingSinkKind::video, generation);
        return true;
    }
    return persist_buffered_window(true);
}

bool LocalVideoRecorder::record_continuous(
    const runtime::ProcessedFrame& frame) {
    if ((recording_writer_ == nullptr || !recording_writer_->is_open()) &&
        !open_recording(0)) {
        return false;
    }
    if (!prepare_recording_frame(frame, &recording_bgr_frame_)) {
        return false;
    }
    if (!write_recording_frame(recording_bgr_frame_)) {
        release_recording();
        return false;
    }
    ++recording_frame_index_;
    return true;
}

bool LocalVideoRecorder::record_launch_window(
    const runtime::ProcessedFrame& frame) {
    const LocalWindowDecision decision =
        session_->classify(frame, LocalRecordingSinkKind::video);
    if (decision.action == LocalWindowAction::invalid) {
        set_error(decision.error);
        return false;
    }
    if (decision.action == LocalWindowAction::ignore) {
        return true;
    }

    if (!launch_window_active_) {
        launch_window_active_ = true;
        recording_generation_ = decision.generation;
        recording_frame_index_ = 0;
        buffered_frames_.clear();
        buffered_pixel_bytes_ = 0;
    }
    if (decision.action == LocalWindowAction::complete) {
        return persist_buffered_window(true);
    }

    const auto& config = session_->config();
    const std::uint64_t frame_bytes =
        static_cast<std::uint64_t>(config.width) *
        static_cast<std::uint64_t>(config.height) * 3ULL;
    if (frame_bytes > config.max_buffer_bytes - buffered_pixel_bytes_) {
        ++frames_skipped_for_memory_limit_;
        return true;
    }

    cv::Mat image;
    if (!prepare_recording_frame(frame, &image)) {
        return false;
    }
    if (image.total() * image.elemSize() != frame_bytes) {
        set_error(
            "recording frame byte size does not match configured output size");
        return false;
    }
    buffered_frames_.push_back(std::move(image));
    buffered_pixel_bytes_ += static_cast<std::size_t>(frame_bytes);
    ++recording_frame_index_;
    return true;
}

bool LocalVideoRecorder::prepare_recording_frame(
    const runtime::ProcessedFrame& frame, cv::Mat* output) {
    if (output == nullptr) {
        set_error("local video output frame is null");
        return false;
    }
    cv::Mat source = vision::make_bgr8_mat_view(frame.frame.image.view());
    if (source.empty()) {
        set_error("camera frame must be a valid BGR8 image");
        return false;
    }

    // 翻转仅发生在内录私有副本上；控制与其他输出继续使用原始图像。
    const auto& config = session_->config();
    const bool exact_size =
        source.cols == config.width && source.rows == config.height;
    cv::Mat temp_rendered;
    cv::Mat& rendered = exact_size ? *output : temp_rendered;
    flip_180_bgr24(source, rendered);
    if (options_.draw_visualization) {
        auto detection = frame.vision_detection;
        detection.observation.center.u =
            source.cols - 1 - detection.observation.center.u;
        detection.observation.center.v =
            source.rows - 1 - detection.observation.center.v;
        const auto rotate_rect = [&](domain::PixelRect& rect) {
            rect.x = source.cols - rect.x - rect.width;
            rect.y = source.rows - rect.y - rect.height;
        };
        rotate_rect(detection.diagnostics.bounding_box);
        rotate_rect(detection.diagnostics.next_search_region);
        VisionVisualizer::draw_result(
            rendered, detail::make_legacy_vision_result(detection));
        VisionVisualizer::draw_guidance_overlay(
            rendered,
            detail::make_legacy_overlay(frame.overlay, frame.flight_state));
    }

    if (!exact_size) {
        cv::resize(rendered, *output, cv::Size(config.width, config.height),
                   0.0, 0.0, cv::INTER_LINEAR);
    }
    if (output->empty() || output->type() != CV_8UC3 ||
        output->size() != cv::Size(config.width, config.height)) {
        set_error("recording frame does not match configured output size");
        return false;
    }
    return true;
}

bool LocalVideoRecorder::open_recording(std::uint64_t generation) {
    const LocalRecordingPaths paths =
        session_->paths_for_generation(generation);
    if (!paths.video.parent_path().empty()) {
        std::error_code directory_error;
        std::filesystem::create_directories(paths.video.parent_path(),
                                            directory_error);
        if (directory_error) {
            set_error("create recording directory failed: " +
                      paths.video.parent_path().string() + " (" +
                      directory_error.message() + ")");
            return false;
        }
    }
    const auto& config = session_->config();
    std::string writer_error;
    if (recording_writer_ == nullptr) {
        recording_writer_ = std::make_unique<detail::AviMjpegWriter>();
    }
    if (!recording_writer_->open(paths.video.string(),
                                 config.width + config.width % 2,
                                 config.height + config.height % 2, config.fps,
                                 &writer_error)) {
        set_error(std::move(writer_error));
        return false;
    }
    recording_generation_ = generation;
    recording_frame_index_ = 0;
    return true;
}

bool LocalVideoRecorder::write_recording_frame(const cv::Mat& image) {
    if (recording_writer_ == nullptr || !recording_writer_->is_open() ||
        jpeg_encoder_ == nullptr) {
        set_error("recording output is not open");
        return false;
    }
    std::vector<std::uint8_t> jpeg;
    std::string error;
    if (!jpeg_encoder_->encode(image, &jpeg, &error) ||
        !recording_writer_->write_jpeg(jpeg.data(), jpeg.size(), &error)) {
        set_error(std::move(error));
        return false;
    }
    return true;
}

bool LocalVideoRecorder::finalize_recording(
    std::uint64_t expected_frame_count) {
    const LocalRecordingPaths paths =
        session_->paths_for_generation(recording_generation_);
    std::string finalize_error;
    if (recording_writer_ != nullptr && recording_writer_->is_open() &&
        !recording_writer_->finalize(&finalize_error)) {
        set_error(std::move(finalize_error));
        return false;
    }

    std::error_code file_error;
    const std::uintmax_t video_size =
        std::filesystem::file_size(paths.video, file_error);
    if (file_error || video_size == 0) {
        set_error("finalized recording AVI is missing or empty: " +
                  paths.video.string());
        return false;
    }

    cv::VideoCapture video(paths.video.string());
    if (!video.isOpened()) {
        set_error("finalized recording AVI cannot be reopened: " +
                  paths.video.string());
        return false;
    }
    const auto& config = session_->config();
    const cv::Size encoded_size(config.width + config.width % 2,
                                config.height + config.height % 2);
    const double prop_width = video.get(cv::CAP_PROP_FRAME_WIDTH);
    const double prop_height = video.get(cv::CAP_PROP_FRAME_HEIGHT);
    const double prop_count = video.get(cv::CAP_PROP_FRAME_COUNT);
    if (std::llround(prop_width) != encoded_size.width ||
        std::llround(prop_height) != encoded_size.height) {
        set_error("finalized recording AVI dimensions mismatch: " +
                  paths.video.string());
        return false;
    }
    if (prop_count < 0 ||
        static_cast<std::uint64_t>(std::llround(prop_count)) !=
            expected_frame_count) {
        set_error("finalized recording AVI frame count mismatch: " +
                  paths.video.string());
        return false;
    }
    if (expected_frame_count > 0) {
        cv::Mat decoded_frame;
        if (!video.read(decoded_frame) || decoded_frame.size() != encoded_size) {
            set_error("finalized recording AVI dimensions mismatch: " +
                      paths.video.string());
            return false;
        }
        if (expected_frame_count > 1) {
            video.set(cv::CAP_PROP_POS_FRAMES,
                      static_cast<double>(expected_frame_count - 1));
            if (!video.read(decoded_frame) ||
                decoded_frame.size() != encoded_size) {
                set_error("finalized recording AVI frame count mismatch: " +
                          paths.video.string());
                return false;
            }
        }
    }
    video.release();
    return true;
}

bool LocalVideoRecorder::persist_buffered_window(bool complete) {
    const std::uint64_t generation = recording_generation_;
    if (buffered_frames_.empty()) {
        launch_window_active_ = false;
        buffered_pixel_bytes_ = 0;
        if (complete) {
            session_->mark_completed(LocalRecordingSinkKind::video, generation);
        }
        return true;
    }
    if (!open_recording(generation)) {
        release_recording();
        buffered_frames_.clear();
        buffered_pixel_bytes_ = 0;
        launch_window_active_ = false;
        return false;
    }

    const std::size_t frame_count = buffered_frames_.size();
    std::vector<std::vector<std::uint8_t>> encoded_frames(frame_count);
    std::atomic<std::size_t> next_index{0};
    std::atomic<bool> encode_failed{false};
    std::mutex encode_error_mutex;
    std::string encode_error;

    const auto encode_worker = [&]() {
        detail::JpegEncoder encoder;
        while (true) {
            const std::size_t index =
                next_index.fetch_add(1, std::memory_order_relaxed);
            if (index >= frame_count ||
                encode_failed.load(std::memory_order_relaxed)) {
                return;
            }
            std::string local_error;
            if (!encoder.encode(buffered_frames_[index],
                                &encoded_frames[index], &local_error)) {
                encode_failed.store(true, std::memory_order_relaxed);
                std::lock_guard<std::mutex> lock(encode_error_mutex);
                if (encode_error.empty()) {
                    encode_error = std::move(local_error);
                }
                return;
            }
        }
    };

    // 保留部分 CPU 核心给 100 Hz 相机采集与视觉流水线，避免持久化期间丢帧。
    const std::size_t worker_count =
        frame_count >= 8
            ? std::min<std::size_t>(
                  frame_count,
                  std::clamp<std::size_t>(
                      std::thread::hardware_concurrency() / 2, 1, 2))
            : 1;
    if (worker_count > 1) {
        std::vector<std::thread> workers;
        workers.reserve(worker_count - 1);
        for (std::size_t i = 1; i < worker_count; ++i) {
            workers.emplace_back(encode_worker);
        }
        encode_worker();
        for (auto& worker : workers) {
            worker.join();
        }
    } else {
        encode_worker();
    }

    buffered_frames_.clear();
    buffered_pixel_bytes_ = 0;

    if (encode_failed.load(std::memory_order_relaxed)) {
        set_error(encode_error.empty() ? "encode match video failed"
                                       : encode_error);
        release_recording();
        launch_window_active_ = false;
        return false;
    }

    for (std::size_t i = 0; i < frame_count; ++i) {
        std::string write_error;
        if (!recording_writer_->write_jpeg(encoded_frames[i].data(),
                                           encoded_frames[i].size(),
                                           &write_error)) {
            set_error(std::move(write_error));
            release_recording();
            launch_window_active_ = false;
            return false;
        }
        std::vector<std::uint8_t>().swap(encoded_frames[i]);
    }
    encoded_frames.clear();

    if (!finalize_recording(static_cast<std::uint64_t>(frame_count))) {
        release_recording();
        launch_window_active_ = false;
        return false;
    }
    launch_window_active_ = false;
    if (complete) {
        session_->mark_completed(LocalRecordingSinkKind::video, generation);
    }
    return true;
}

void LocalVideoRecorder::release_recording() noexcept {
    if (recording_writer_ != nullptr) {
        recording_writer_->close();
    }
}

void LocalVideoRecorder::cancel() noexcept {
    cancelled_.store(true, std::memory_order_release);
}

void LocalVideoRecorder::stop() noexcept {
    if (stopped_) {
        return;
    }
    stopped_ = true;
    if (session_ != nullptr &&
        session_->config().mode == LocalRecordingMode::launch_window &&
        launch_window_active_) {
        try {
            if (!persist_buffered_window(false)) {
                failed_ = true;
            }
        } catch (const std::exception& exception) {
            set_error(exception.what());
            release_recording();
            buffered_frames_.clear();
            buffered_pixel_bytes_ = 0;
            launch_window_active_ = false;
        } catch (...) {
            set_error("save partial launch video failed");
            release_recording();
            buffered_frames_.clear();
            buffered_pixel_bytes_ = 0;
            launch_window_active_ = false;
        }
    } else if (session_ != nullptr &&
               session_->config().mode == LocalRecordingMode::continuous &&
               recording_writer_ != nullptr && recording_writer_->is_open()) {
        try {
            if (!finalize_recording(recording_frame_index_)) {
                failed_ = true;
                release_recording();
            }
        } catch (const std::exception& exception) {
            set_error(exception.what());
            release_recording();
        } catch (...) {
            set_error("finalize continuous video failed");
            release_recording();
        }
    }
    release_recording();
}

std::string LocalVideoRecorder::last_error() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return last_error_;
}

std::size_t LocalVideoRecorder::buffered_pixel_bytes() const noexcept {
    return buffered_pixel_bytes_;
}

std::size_t LocalVideoRecorder::buffered_frame_count() const noexcept {
    return buffered_frames_.size();
}

std::uint64_t LocalVideoRecorder::frames_skipped_for_memory_limit() const noexcept {
    return frames_skipped_for_memory_limit_;
}

bool LocalVideoRecorder::launch_window_active() const noexcept {
    return launch_window_active_;
}

void LocalVideoRecorder::set_error(std::string error) noexcept {
    failed_ = true;
    try {
        std::lock_guard<std::mutex> lock(error_mutex_);
        if (last_error_.empty()) {
            last_error_ = std::move(error);
        }
    } catch (...) {
    }
}

}  // namespace mosas::output
