#include <mosas/adapters/nori_camera_source.hpp>
#include <mosas/runtime/async_info_logger.hpp>
#include "test_support.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <linux/v4l2-controls.h>
#include <sstream>
#include <string>

namespace {
/** @brief 确定性的 SDK 替身，不调用真实设备。 */
class CameraSdk final : public mosas::app::NoriSdkApi {
public:
    PCall_Back_Frame callback = nullptr;
    void* user = nullptr;
    E_TRIGGER_MODE trigger_mode = NON_TRIIGER_MODE;
    uint32_t init(uint32_t, uint32_t* count) override { *count = 1; return NORI_OK; }
    uint32_t uninit() override { return NORI_OK; }
    uint32_t get_device_info(uint32_t, DEVICE_INFO*) override { return NORI_OK; }
    uint32_t get_device_video_info_size(uint32_t, uint32_t* size) override { *size=1; return NORI_OK; }
    uint32_t get_device_video_info(uint32_t, uint32_t, VIDEO_INFO* info) override {
        info->u_Format=VIDEO_MEDIA_TYPE_YUYV; info->u_Width=info->u_Height=2; info->f_Fps=100;
        return NORI_OK;
    }
    uint32_t device_video_init(uint32_t, VIDEO_INFO) override { return NORI_OK; }
    uint32_t device_video_uninit(uint32_t) override { return NORI_OK; }
    uint32_t video_callback(uint32_t, PCall_Back_Frame cb, void* context) override {
        callback=cb; user=context; return NORI_OK;
    }
    uint32_t get_trigger_mode(uint32_t, E_TRIGGER_MODE* mode) override { *mode=trigger_mode; return NORI_OK; }
    uint32_t set_trigger_mode(uint32_t, E_TRIGGER_MODE mode) override { trigger_mode=mode; return NORI_OK; }
    uint32_t video_start(uint32_t) override { return NORI_OK; }
    uint32_t video_stop(uint32_t) override { return NORI_OK; }
    uint32_t get_processing_unit_control(uint32_t, int32_t, int32_t* current, int32_t*, int32_t*,
                                       int32_t*, int32_t*, int32_t*) override {
        *current=V4L2_EXPOSURE_AUTO; return NORI_OK;
    }
    uint32_t set_processing_unit_control(uint32_t, int32_t, int32_t) override { return NORI_OK; }
    uint32_t set_sensor_shutter(uint32_t, uint32_t) override { return NORI_OK; }
    uint32_t get_sensor_shutter(uint32_t, uint32_t* value) override { *value=1000; return NORI_OK; }
    uint32_t set_sensor_gain(uint32_t, uint32_t) override { return NORI_OK; }
    uint32_t get_sensor_gain(uint32_t, uint32_t* current, uint32_t*, uint32_t*, uint32_t*) override {
        *current=1; return NORI_OK;
    }
    void yuyv_to_bgr24(uint8_t*, uint8_t* out, int width, int height) override {
        std::memset(out,0,width*height*3);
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
        std::array<std::uint8_t,8> pixels{};
        get_device_video_info(0,0,&frame.PixFormat);
        frame.pBufAddr=pixels.data(); frame.buff_Length=frame.buffer.length=pixels.size();
        frame.buffer.sequence=sequence;
        frame.buffer.timestamp.tv_sec=seconds; frame.buffer.timestamp.tv_usec=microseconds;
        frame.Frame_Time.tv_sec=999; // 不得使用这个不同域的旧字段。
        frame.buffer.flags=flags;
        callback(nullptr,&frame,user);
    }
};
}
int main() {
    using namespace mosas;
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
    sdk->emit(0,V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC);
    sdk->emit(0,V4L2_BUF_FLAG_TSTAMP_SRC_SOE);
    constexpr auto flags=V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC|V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
    sdk->emit(7,flags,10,1'000'000);
    CHECK(camera.camera_timing().timestamp_dropped==3);
    CHECK(logger.diagnostics().accepted_count==3);
    sdk->emit(UINT32_MAX - 1,flags);
    sdk->emit(UINT32_MAX,flags);
    runtime::CameraFrame first;
    CHECK(camera.capture(&first).status==runtime::SourceStatus::ok);
    CHECK(!first.time.is_valid());
    CHECK(first.trigger_event.hw_frame_cnt==UINT32_MAX);
    CHECK(first.trigger_event.exposure_start_ns==10'000'123'000);
    CHECK(first.trigger_event.first_hw_frame_cnt==UINT32_MAX - 1);
    CHECK(first.trigger_event.first_exposure_start_ns==10'000'123'000);
    CHECK(first.trigger_event.exposure_us==1000 && !first.trigger_event.hw_frame_cnt_is_16bit);
    CHECK(first.trigger_event.host_rx_ms>0);
    sdk->emit(0,0);
    CHECK(camera.camera_timing().timestamp_dropped==4);
    CHECK(logger.diagnostics().accepted_count==3);
    sdk->emit(0,flags); sdk->emit(65536,flags);
    runtime::CameraFrame later;
    CHECK(camera.capture(&later).status==runtime::SourceStatus::ok);
    CHECK(later.trigger_event.hw_frame_cnt==65536);
    CHECK(camera.camera_timing().callback_queue_dropped==2);
    CHECK(later.trigger_event.first_hw_frame_cnt==UINT32_MAX - 1);
    CHECK(later.trigger_event.first_exposure_start_ns==10'000'123'000);
    camera.stop();
    CHECK(camera.configure().status==runtime::SourceStatus::ok);
    sdk->emit(42,0,-1,456);
    CHECK(camera.camera_timing().timestamp_dropped==1);
    CHECK(logger.diagnostics().accepted_count==4);
    sdk->emit(0,flags);
    CHECK(camera.capture(&later).status==runtime::SourceStatus::ok);
    CHECK(later.trigger_event.hw_frame_cnt==0 && !later.time.is_valid());
    CHECK(later.trigger_event.first_hw_frame_cnt==0);
    CHECK(later.trigger_event.first_exposure_start_ns==10'000'123'000);
    camera.stop();
    logger.stop_and_flush();
    const auto logs = log_output.str();
    CHECK(std::count(logs.begin(), logs.end(), '\n')==4);
    CHECK(logs.find("错误: SDK首帧时间无效，后续触发配对可能错位")!=std::string::npos);
    CHECK(logs.find("device=" + config.device)!=std::string::npos);
    CHECK(logs.find("seq=0 flags=0x00002000 ts=10/123")!=std::string::npos);
    CHECK(logs.find("seq=0 flags=0x00010000 ts=10/123")!=std::string::npos);
    CHECK(logs.find("seq=7 flags=0x00012000 ts=10/1000000")!=std::string::npos);
    CHECK(logs.find("seq=42 flags=0x00000000 ts=-1/456")!=std::string::npos);
    CHECK(logger.diagnostics().dropped_count==0);
    config.auto_exposure=true;
    app::NoriSdkCameraSource automatic(config,sdk);
    CHECK(automatic.configure().status==runtime::SourceStatus::fatal);
    return 0;
}
