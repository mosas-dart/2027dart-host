/**
 * @file    telemetry_csv_recorder.hpp
 * @brief   声明帧级遥测 CSV 记录器。
 * @details 支持连续记录和窗口内记录，与本地视频记录共用会话状态。
 */

#ifndef MOSAS_OUTPUT_TELEMETRY_CSV_RECORDER_HPP
#define MOSAS_OUTPUT_TELEMETRY_CSV_RECORDER_HPP

#include <mosas/output/local_recording_session.hpp>
#include <mosas/runtime/output_ports.hpp>

#include <atomic>
#include <cstdint>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace mosas::output {

/// 本地逐帧制导遥测 CSV sink，与视频 sink 共享窗口代际和文件路径。
class TelemetryCsvRecorder final : public runtime::ITelemetryRecorder {
public:
    /**
     * @brief 创建遥测记录器。
     * @param session 与本地视频 sink 共享的路径和窗口协调会话。
     */
    explicit TelemetryCsvRecorder(
        std::shared_ptr<LocalRecordingSession> session);
    ~TelemetryCsvRecorder() override;

    TelemetryCsvRecorder(const TelemetryCsvRecorder&) = delete;
    TelemetryCsvRecorder& operator=(const TelemetryCsvRecorder&) = delete;

    bool start() override;
    void reset() noexcept override;
    /**
     * @brief 将处理帧的制导状态追加到 CSV 或起飞窗口缓存。
     * @param frame 当前帧及其时间、姿态、视觉和制导快照。
     * @return 记录成功时为 true；文件、窗口状态或序列化失败时为 false。
     * @note 执行文本序列化和文件 I/O；仅由遥测输出 worker 调用。
     */
    bool record(const runtime::ProcessedFrame& frame) override;
    /** @brief 保存到时的缓存窗口。 @param generation 发射代际。 @return 保存是否成功。 */
    bool finish_window(std::uint64_t generation) override;
    void cancel() noexcept override;
    void stop() noexcept override;
    std::string last_error() const override;

private:
    bool record_continuous(const runtime::ProcessedFrame& frame);
    bool record_launch_window(const runtime::ProcessedFrame& frame);
    /**
     * @brief 序列化同帧惯性系 LOS、补偿速率、曝光姿态和匹配的输出尝试。
     * @param frame_index 本录制文件内的递增帧序号。
     * @param frame 不可变的处理快照；姿态须已插值到相机曝光时刻。
     * @return 与 CSV 表头匹配的 39 列及换行符；状态列始终写原因码，无效姿态、缺失输出物理量及未计算诊断留空。
     * @note 原始加速度和舵机反馈仅由全流程 IMU CSV 记录；按 generation 与设备时标关联。
     * @note frame_timestamp_ns 为曝光时刻，output_attitude_timestamp_ns 为输出映射采用的姿态时刻，不是实际发送时刻。
     */
    std::string make_csv_row(std::uint64_t frame_index,
                             const runtime::ProcessedFrame& frame) const;
    bool open_recording(std::uint64_t generation);
    bool write_csv_row(const std::string& row);
    bool finalize_recording(std::uint64_t expected_row_count);
    bool persist_buffered_window(bool complete);
    void release_recording() noexcept;
    void set_error(std::string error) noexcept;

    std::shared_ptr<LocalRecordingSession> session_;
    std::ofstream writer_;
    std::vector<std::string> buffered_rows_;
    std::uint64_t recording_frame_index_ = 0;
    std::uint64_t recording_generation_ = 0;
    bool launch_window_active_ = false;
    bool started_ = false;
    bool stopped_ = false;
    std::atomic<bool> cancelled_{false};
    bool failed_ = false;
    mutable std::mutex error_mutex_;
    std::string last_error_;
};

}  // namespace mosas::output

#endif  // MOSAS_OUTPUT_TELEMETRY_CSV_RECORDER_HPP
