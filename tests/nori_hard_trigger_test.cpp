#include <mosas/adapters/nori_camera_source.hpp>
#include <mosas/runtime/async_info_logger.hpp>
#include "test_support.hpp"
#include <algorithm>
#include <cstring>
#include <deque>
#include <linux/v4l2-controls.h>
#include <opencv2/imgcodecs.hpp>
#include <sstream>
#include <string>
#include <vector>

namespace {
/** @brief 确定性的 SDK 替身，不调用真实设备。 */
class CameraSdk final : public mosas::app::NoriSdkApi {
public:
    PCall_Back_Frame callback = nullptr;
    void* user = nullptr;
    E_TRIGGER_MODE trigger_mode = NON_TRIIGER_MODE;
    uint32_t media_type = VIDEO_MEDIA_TYPE_YUYV;
    uint32_t width = 2;
    uint32_t height = 2;
    float fps = 100;
    std::vector<std::uint8_t> encoded_pixels;
    std::vector<std::string> startup_calls;
    uint32_t shutter_result = NORI_OK;
    bool ignore_trigger_write = false;
    bool emit_on_start = false;
    bool stale_on_stop = false;
    std::deque<FRAME_BUFFER_DATA> stale_frames;
    std::size_t freed_buffers = 0;
    uint32_t free_result = NORI_OK;
    uint32_t stop_result = NORI_OK;
    bool repeat_buffers = false;
    FRAME_BUFFER_DATA repeated_buffer{};
    uint32_t init(uint32_t, uint32_t* count) override { *count = 1; return NORI_OK; }
    uint32_t uninit() override { return NORI_OK; }
    uint32_t get_device_info(uint32_t, DEVICE_INFO*) override { return NORI_OK; }
    uint32_t get_device_video_info_size(uint32_t, uint32_t* size) override { *size=1; return NORI_OK; }
    uint32_t get_device_video_info(uint32_t, uint32_t, VIDEO_INFO* info) override {
        info->u_Format=media_type; info->u_Width=width; info->u_Height=height; info->f_Fps=fps;
        return NORI_OK;
    }
    uint32_t device_video_init(uint32_t, VIDEO_INFO) override {
        startup_calls.push_back("video_init"); return NORI_OK;
    }
    uint32_t device_video_uninit(uint32_t) override {
        stale_frames.clear(); return NORI_OK;
    }
    uint32_t video_callback(uint32_t, PCall_Back_Frame cb, void* context) override {
        startup_calls.push_back("callback");
        callback=cb; user=context; return NORI_OK;
    }
    uint32_t get_trigger_mode(uint32_t, E_TRIGGER_MODE* mode) override {
        startup_calls.push_back("trigger_readback"); *mode=trigger_mode; return NORI_OK;
    }
    uint32_t set_trigger_mode(uint32_t, E_TRIGGER_MODE mode) override {
        startup_calls.push_back("trigger");
        if (!ignore_trigger_write) trigger_mode=mode;
        return NORI_OK;
    }
    uint32_t video_start(uint32_t) override {
        startup_calls.push_back("start");
        if (emit_on_start) emit(7, 0);
        return NORI_OK;
    }
    uint32_t video_stop(uint32_t) override {
        if (stop_result != NORI_OK) return stop_result;
        if (stale_on_stop) stale_frames.resize(2);
        return NORI_OK;
    }
    FRAME_BUFFER_DATA* get_frame_buff(uint32_t, bool block, uint32_t timeout_ms) override {
        if (block || timeout_ms != 0) return nullptr;
        startup_calls.push_back("drain");
        if (repeat_buffers) return &repeated_buffer;
        return stale_frames.empty() ? nullptr : &stale_frames.front();
    }
    uint32_t free_frame_buff(uint32_t, FRAME_BUFFER_DATA* frame) override {
        if (free_result != NORI_OK) return free_result;
        if (repeat_buffers && frame == &repeated_buffer) {
            ++freed_buffers;
            return NORI_OK;
        }
        if (stale_frames.empty() || frame != &stale_frames.front()) return NORI_E_CONTROL;
        stale_frames.pop_front();
        ++freed_buffers;
        return NORI_OK;
    }
    uint32_t get_processing_unit_control(uint32_t, int32_t, int32_t* current, int32_t*, int32_t*,
                                       int32_t*, int32_t*, int32_t*) override {
        *current=V4L2_EXPOSURE_AUTO; return NORI_OK;
    }
    uint32_t set_processing_unit_control(uint32_t, int32_t, int32_t) override {
        startup_calls.push_back("manual_exposure"); return NORI_OK;
    }
    uint32_t set_sensor_shutter(uint32_t, uint32_t) override {
        startup_calls.push_back("shutter"); return shutter_result;
    }
    uint32_t get_sensor_shutter(uint32_t, uint32_t* value) override { *value=1000; return NORI_OK; }
    uint32_t set_sensor_gain(uint32_t, uint32_t) override {
        startup_calls.push_back("gain"); return NORI_OK;
    }
    uint32_t get_sensor_gain(uint32_t, uint32_t* current, uint32_t*, uint32_t*, uint32_t*) override {
        *current=1; return NORI_OK;
    }
    void yuyv_to_bgr24(uint8_t*, uint8_t* out, int width, int height) override {
        for (int i = 0; i < width*height*3; ++i) out[i] = static_cast<uint8_t>(i);
    }
    /**
     * @brief 通过已注册回调交付一张测试帧。
     * @param sequence 原始设备帧号。
     * @param flags SDK 时间标志。
     * @param seconds SDK 原始时间的秒数。
     * @param microseconds SDK 原始时间的微秒部分。
     */
    void emit(std::uint32_t sequence, std::uint32_t flags,
              std::int64_t seconds = 10, std::int64_t microseconds = 123) {
        FRAME_BUFFER_DATA frame{};
        std::vector<std::uint8_t> pixels(width * height * 2);
        get_device_video_info(0,0,&frame.PixFormat);
        frame.pBufAddr=encoded_pixels.empty() ? pixels.data() : encoded_pixels.data();
        frame.buff_Length=frame.buffer.length=encoded_pixels.empty() ? pixels.size() : encoded_pixels.size();
        frame.buffer.sequence=sequence;
        frame.buffer.timestamp.tv_sec=seconds; frame.buffer.timestamp.tv_usec=microseconds;
        frame.Frame_Time.tv_sec=999; // 不得使用这个不同域的旧字段。
        frame.buffer.flags=flags;
        callback(nullptr,&frame,user);
    }
};

/** @return 初始化及重启排空旧缓冲、开流同步回调保留首帧且清理失败不启动时为 0。 */
int verify_buffer_cleanup() {
    using namespace mosas;
    app::CameraAppConfig config;
    config.width = config.height = 2;
    config.fps = 100;
    config.pixel_format = "YUYV";
    config.callback_queue_capacity = 1;
    auto sdk = std::make_shared<CameraSdk>();
    sdk->stale_frames.resize(3);
    sdk->emit_on_start = true;
    app::NoriSdkCameraSource camera(config, sdk);
    CHECK(camera.configure().status == runtime::SourceStatus::ok);
    CHECK(sdk->freed_buffers == 3);
    CHECK(camera.camera_timing().sdk_buffers_drained == 3);
    runtime::CameraFrame first;
    CHECK(camera.capture(&first).status == runtime::SourceStatus::ok);
    CHECK(first.trigger_event.hw_frame_cnt == 7);
    CHECK(first.trigger_event.first_hw_frame_cnt == 7);
    sdk->emit(8, 0); // 旧应用队列中的帧不能跨运行。
    sdk->stale_on_stop = true;
    camera.stop();
    CHECK(sdk->freed_buffers == 5);
    sdk->stale_on_stop = false;
    CHECK(camera.configure().status == runtime::SourceStatus::ok);
    CHECK(camera.capture(&first).status == runtime::SourceStatus::ok);
    CHECK(first.trigger_event.hw_frame_cnt == 7 && first.trigger_event.first_hw_frame_cnt == 7);
    camera.stop();

    // match 重布防直接走 cancel -> configure，不让旧软件队列或旧首帧基准跨轮。
    sdk->emit_on_start = false;
    CHECK(camera.configure().status == runtime::SourceStatus::ok);
    sdk->emit(111, 0);
    camera.cancel();
    sdk->stale_on_stop = true;
    CHECK(camera.configure().status == runtime::SourceStatus::ok);
    sdk->emit(900, 0);
    sdk->emit(901, 0); // 首帧图像被淘汰，基准仍应保留为本轮的 900。
    CHECK(camera.capture(&first).status == runtime::SourceStatus::ok);
    CHECK(first.trigger_event.hw_frame_cnt == 901 && first.trigger_event.first_hw_frame_cnt == 900);
    sdk->stale_on_stop = false;
    camera.stop();
    sdk->startup_calls.clear();
    sdk->stale_frames.resize(1);
    sdk->free_result = NORI_E_CONTROL;
    const auto failed = camera.configure();
    CHECK(failed.status == runtime::SourceStatus::fatal);
    CHECK(failed.message.find("FreeFrameBuff") != std::string::npos);
    CHECK(std::find(sdk->startup_calls.begin(), sdk->startup_calls.end(), "start") == sdk->startup_calls.end());

    sdk->free_result = NORI_OK;
    sdk->repeat_buffers = true;
    sdk->startup_calls.clear();
    const auto unlimited = camera.configure();
    CHECK(unlimited.status == runtime::SourceStatus::fatal);
    CHECK(unlimited.message.find("排空超限") != std::string::npos);
    CHECK(std::find(sdk->startup_calls.begin(), sdk->startup_calls.end(), "start") == sdk->startup_calls.end());
    sdk->repeat_buffers = false;
    CHECK(camera.configure().status == runtime::SourceStatus::ok);
    sdk->stop_result = NORI_E_CONTROL;
    sdk->startup_calls.clear();
    const auto stop_failed = camera.configure();
    CHECK(stop_failed.status == runtime::SourceStatus::fatal);
    CHECK(stop_failed.message.find("VideoStop") != std::string::npos);
    CHECK(sdk->startup_calls.empty()); // 上轮停流失败不能覆盖错误并重建新会话。
    sdk->stop_result = NORI_OK;
    camera.stop();
    return 0;
}

/** @return 320×240 YUYV 120 fps 档位按原生尺寸转换、交付且保持帧所有权时为 0。 */
int verify_qvga_capture() {
    using namespace mosas;
    app::CameraAppConfig config;
    config.width = 320;
    config.height = 240;
    config.fps = 120;
    config.pixel_format = "YUYV";
    auto sdk = std::make_shared<CameraSdk>();
    sdk->width = 320;
    sdk->height = 240;
    sdk->fps = 120;
    app::NoriSdkCameraSource camera(config, sdk);
    CHECK(camera.configure().status == runtime::SourceStatus::ok);
    const auto selected = camera.sdk_configuration();
    CHECK(selected.media_type == VIDEO_MEDIA_TYPE_YUYV);
    CHECK(selected.width == 320 && selected.height == 240 && selected.fps == 120);
    sdk->emit(0, 0);
    runtime::CameraFrame first;
    CHECK(camera.capture(&first).status == runtime::SourceStatus::ok);
    CHECK(camera.prepare(&first).status == runtime::SourceStatus::ok);
    CHECK(first.image.width == 320 && first.image.height == 240);
    CHECK(first.image.stride_bytes == 320 * 3);
    CHECK(first.image.data_size_bytes == 320 * 240 * 3);
    CHECK(first.image.data[320 * 240 * 3 - 1] == 255);
    sdk->emit(1, 0);
    runtime::CameraFrame second;
    CHECK(camera.capture(&second).status == runtime::SourceStatus::ok);
    CHECK(first.image.data != second.image.data);
    CHECK(first.image.data[320 * 240 * 3 - 1] == 255);
    camera.stop();
    return 0;
}

/** @return 800×600 MJPEG 档位按原生尺寸解码，旧 VGA 档位不能静默替代时为 0。 */
int verify_svga_capture() {
    using namespace mosas;
    app::CameraAppConfig config;
    config.fps = 120;
    auto sdk = std::make_shared<CameraSdk>();
    sdk->media_type = VIDEO_MEDIA_TYPE_MJPG;
    sdk->width = 800;
    sdk->height = 600;
    sdk->fps = 120;
    const cv::Mat pixels(600, 800, CV_8UC3, cv::Scalar(20, 220, 30));
    CHECK(cv::imencode(".jpg", pixels, sdk->encoded_pixels));
    app::NoriSdkCameraSource camera(config, sdk);
    CHECK(camera.configure().status == runtime::SourceStatus::ok);
    const auto selected = camera.sdk_configuration();
    CHECK(selected.media_type == VIDEO_MEDIA_TYPE_MJPG);
    CHECK(selected.width == 800 && selected.height == 600 && selected.fps == 120);
    sdk->emit(0, 0);
    runtime::CameraFrame frame;
    CHECK(camera.capture(&frame).status == runtime::SourceStatus::ok);
    CHECK(camera.prepare(&frame).status == runtime::SourceStatus::ok);
    CHECK(frame.image.width == 800 && frame.image.height == 600);
    CHECK(frame.image.stride_bytes == 800 * 3);
    CHECK(frame.image.data_size_bytes == 800 * 600 * 3);
    const auto last = frame.image.data_size_bytes - 3;
    CHECK_NEAR(frame.image.data[last], 20, 3);
    CHECK_NEAR(frame.image.data[last + 1], 220, 3);
    CHECK_NEAR(frame.image.data[last + 2], 30, 3);
    camera.stop();
    sdk->width = 640;
    sdk->height = 480;
    sdk->startup_calls.clear();
    CHECK(camera.configure().status == runtime::SourceStatus::fatal);
    CHECK(sdk->startup_calls.empty());
    return 0;
}

/** @return 每次开流前配置曝光/增益、明确设置并读回硬触发，失败时不启动取流。 */
int verify_startup_order() {
    using namespace mosas;
    app::CameraAppConfig config;
    config.width=config.height=2; config.fps=100; config.pixel_format="YUYV";
    config.exposure_us=1000; config.gain=1;
    auto sdk=std::make_shared<CameraSdk>();
    app::NoriSdkCameraSource camera(config,sdk);
    const std::vector<std::string> expected{
        "video_init", "manual_exposure", "shutter", "gain",
        "trigger", "trigger_readback", "drain", "callback", "start"};
    for (int run=0; run<2; ++run) {
        sdk->startup_calls.clear();
        CHECK(camera.configure().status==runtime::SourceStatus::ok);
        CHECK(sdk->startup_calls==expected); // 第二次已是硬触发，也必须明确写入，不能跳过。
        const auto selected=camera.sdk_configuration();
        CHECK(selected.media_type==VIDEO_MEDIA_TYPE_YUYV);
        CHECK(selected.width==2 && selected.height==2 && selected.fps==100);
        CHECK(selected.exposure_us==1000 && selected.gain==1);
        camera.stop();
    }
    sdk->startup_calls.clear();
    sdk->shutter_result=NORI_E_CONTROL;
    CHECK(camera.configure().status==runtime::SourceStatus::fatal);
    CHECK(std::find(sdk->startup_calls.begin(),sdk->startup_calls.end(),"start")==sdk->startup_calls.end());
    sdk->startup_calls.clear();
    sdk->shutter_result=NORI_OK;
    sdk->trigger_mode=NON_TRIIGER_MODE;
    sdk->ignore_trigger_write=true;
    const auto mismatch=camera.configure();
    CHECK(mismatch.status==runtime::SourceStatus::fatal);
    CHECK(mismatch.message.find("硬触发模式读回不一致")!=std::string::npos);
    CHECK(std::find(sdk->startup_calls.begin(),sdk->startup_calls.end(),"start")==sdk->startup_calls.end());
    return 0;
}
}
int main() {
    using namespace mosas;
    CHECK(verify_startup_order()==0);
    CHECK(verify_buffer_cleanup()==0);
    CHECK(verify_qvga_capture()==0);
    CHECK(verify_svga_capture()==0);
    app::CameraAppConfig config;
    config.width=config.height=2; config.fps=100; config.pixel_format="YUYV";
    config.auto_exposure=false; config.callback_queue_capacity=1;
    auto sdk=std::make_shared<CameraSdk>();
    std::ostringstream log_output;
    runtime::AsyncInfoLogger logger(log_output);
    CHECK(logger.start());
    app::NoriSdkCameraSource camera(config,sdk);
    camera.set_logger(logger);
    CHECK(camera.configure().status==runtime::SourceStatus::ok);
    CHECK(sdk->trigger_mode==HARDWARE_TRIGGER_MODE);
    constexpr auto flags=V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC|V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
    sdk->emit(UINT32_MAX - 1,V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC);
    CHECK(camera.camera_timing().timestamp_unavailable==1);
    CHECK(logger.diagnostics().accepted_count==1);
    runtime::CameraFrame first;
    CHECK(camera.capture(&first).status==runtime::SourceStatus::ok);
    CHECK(!first.time.is_valid());
    CHECK(first.trigger_event.hw_frame_cnt==UINT32_MAX - 1); // SDK 时间无效的首帧仍交付。
    CHECK(first.trigger_event.exposure_start_ns==-1);
    CHECK(first.trigger_event.first_hw_frame_cnt==UINT32_MAX - 1);
    CHECK(first.trigger_event.exposure_us==1000 && !first.trigger_event.hw_frame_cnt_is_16bit);
    CHECK(first.trigger_event.host_rx_ms>0);
    CHECK(camera.prepare(&first).status==runtime::SourceStatus::ok);
    CHECK(first.image.data[0]==0);
    CHECK(first.image.data[first.image.stride_bytes + 3]==9);
    sdk->emit(UINT32_MAX,V4L2_BUF_FLAG_TSTAMP_SRC_SOE);
    sdk->emit(0,flags,10,1'000'000);
    CHECK(camera.camera_timing().timestamp_unavailable==3);
    CHECK(logger.diagnostics().accepted_count==1);
    runtime::CameraFrame no_sdk_time;
    CHECK(camera.capture(&no_sdk_time).status==runtime::SourceStatus::ok);
    CHECK(no_sdk_time.trigger_event.hw_frame_cnt==0);
    CHECK(no_sdk_time.trigger_event.exposure_start_ns==-1);
    CHECK(no_sdk_time.trigger_event.first_hw_frame_cnt==UINT32_MAX - 1);
    sdk->emit(1,flags); sdk->emit(65536,flags);
    runtime::CameraFrame later;
    CHECK(camera.capture(&later).status==runtime::SourceStatus::ok);
    CHECK(later.trigger_event.hw_frame_cnt==65536);
    CHECK(camera.camera_timing().callback_queue_dropped==2);
    CHECK(later.trigger_event.first_hw_frame_cnt==UINT32_MAX - 1);
    CHECK(later.trigger_event.exposure_start_ns==10'000'123'000);
    camera.stop();
    CHECK(camera.configure().status==runtime::SourceStatus::ok);
    sdk->emit(42,0,-1,456);
    CHECK(camera.camera_timing().timestamp_unavailable==1);
    CHECK(logger.diagnostics().accepted_count==2);
    sdk->emit(0,flags);
    CHECK(camera.capture(&later).status==runtime::SourceStatus::ok);
    CHECK(later.trigger_event.hw_frame_cnt==0 && !later.time.is_valid());
    CHECK(later.trigger_event.first_hw_frame_cnt==42); // 重启也不能因 SDK 时间缺失跳过真正首帧。
    CHECK(later.trigger_event.exposure_start_ns==10'000'123'000);
    camera.stop();
    logger.stop_and_flush();
    const auto logs = log_output.str();
    CHECK(std::count(logs.begin(), logs.end(), '\n')==2);
    CHECK(logs.find("诊断: SDK首帧时间不可用，仅影响主机时间对照，设备序号同步继续")!=std::string::npos);
    CHECK(logs.find("device=" + config.device)!=std::string::npos);
    CHECK(logs.find("seq=4294967294 flags=0x00002000 ts=10/123")!=std::string::npos);
    CHECK(logs.find("seq=42 flags=0x00000000 ts=-1/456")!=std::string::npos);
    CHECK(logger.diagnostics().dropped_count==0);
    config.auto_exposure=true;
    app::NoriSdkCameraSource automatic(config,sdk);
    CHECK(automatic.configure().status==runtime::SourceStatus::fatal);

    config.auto_exposure=false;
    config.pixel_format="MJPEG";
    auto jpeg_sdk=std::make_shared<CameraSdk>();
    jpeg_sdk->media_type=VIDEO_MEDIA_TYPE_MJPG;
    app::NoriSdkCameraSource jpeg_camera(config,jpeg_sdk);
    CHECK(jpeg_camera.configure().status==runtime::SourceStatus::ok);
    CHECK(jpeg_camera.sdk_configuration().media_type==VIDEO_MEDIA_TYPE_MJPG);
    const cv::Mat blue(2,2,CV_8UC3,cv::Scalar(240,20,10));
    CHECK(cv::imencode(".jpg",blue,jpeg_sdk->encoded_pixels));
    jpeg_sdk->emit(10,flags);
    runtime::CameraFrame blue_frame;
    CHECK(jpeg_camera.capture(&blue_frame).status==runtime::SourceStatus::ok);
    CHECK(blue_frame.image.is_valid());
    CHECK(blue_frame.image.width==2 && blue_frame.image.height==2);
    CHECK_NEAR(blue_frame.image.data[0],240,3);
    CHECK_NEAR(blue_frame.image.data[1],20,3);
    CHECK_NEAR(blue_frame.image.data[2],10,3);
    CHECK(blue_frame.trigger_event.hw_frame_cnt==10);
    CHECK(blue_frame.trigger_event.first_hw_frame_cnt==10);
    CHECK(blue_frame.trigger_event.exposure_start_ns==10'000'123'000);
    const std::vector<std::uint8_t> saved_blue(
        blue_frame.image.data,blue_frame.image.data+blue_frame.image.data_size_bytes);

    const cv::Mat red(2,2,CV_8UC3,cv::Scalar(10,20,240));
    CHECK(cv::imencode(".jpg",red,jpeg_sdk->encoded_pixels));
    jpeg_sdk->emit(11,flags);
    runtime::CameraFrame red_frame;
    CHECK(jpeg_camera.capture(&red_frame).status==runtime::SourceStatus::ok);
    CHECK_NEAR(red_frame.image.data[0],10,3);
    CHECK_NEAR(red_frame.image.data[2],240,3);
    CHECK(blue_frame.image.data!=red_frame.image.data);
    CHECK(std::equal(saved_blue.begin(),saved_blue.end(),blue_frame.image.data));

    jpeg_sdk->encoded_pixels={1,2,3,4};
    jpeg_sdk->emit(12,flags);
    runtime::CameraFrame failed_frame;
    const auto corrupt=jpeg_camera.capture(&failed_frame);
    CHECK(corrupt.status==runtime::SourceStatus::fatal);
    CHECK(corrupt.message.find("解码 MJPG 帧失败")!=std::string::npos);
    CHECK(!failed_frame.image.is_valid());

    const cv::Mat wrong_size(3,2,CV_8UC3,cv::Scalar(0,0,0));
    CHECK(cv::imencode(".jpg",wrong_size,jpeg_sdk->encoded_pixels));
    jpeg_sdk->emit(13,flags);
    const auto mismatch=jpeg_camera.capture(&failed_frame);
    CHECK(mismatch.status==runtime::SourceStatus::fatal);
    CHECK(mismatch.message.find("JPEG 尺寸与 SDK 帧描述不匹配")!=std::string::npos);
    CHECK(!failed_frame.image.is_valid());

    // 错误帧中止后仍能复用解码状态，且不覆盖此前交付的图像。
    CHECK(cv::imencode(".jpg",blue,jpeg_sdk->encoded_pixels));
    jpeg_sdk->emit(14,flags);
    runtime::CameraFrame recovered_frame;
    CHECK(jpeg_camera.capture(&recovered_frame).status==runtime::SourceStatus::ok);
    CHECK_NEAR(recovered_frame.image.data[0],240,3);
    CHECK(std::equal(saved_blue.begin(),saved_blue.end(),blue_frame.image.data));
    jpeg_camera.stop();
    CHECK(std::equal(saved_blue.begin(),saved_blue.end(),blue_frame.image.data));
    return 0;
}
