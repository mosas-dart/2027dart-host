/**
 * @file    hard_sync_interface.hpp
 * @brief   定义相机与 IMU 硬同步引擎接口。
 * @details 包含传感器输入、同步配置、对齐结果和诊断类型。
 */

#ifndef MOSAS_HARD_SYNC_HARD_SYNC_INTERFACE_HPP
#define MOSAS_HARD_SYNC_HARD_SYNC_INTERFACE_HPP

#include <mosas/domain/time.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mosas::domain {
struct ImuKinematicSample;
}

namespace mosas::hard_sync {

/** @brief 三维双精度向量。 */
struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/** @brief 单位四元数，表示 R_w_from_b（机体系 B -> 世界系 W，坐标系：+X前 +Y上 +Z右）。 */
struct Quatd {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/** @brief 行优先 3x3 旋转矩阵，满足 v_W = R_w_from_b * v_B。 */
using Mat3d = std::array<double, 9>;

/** @brief IMU 同步输入包。 */
struct ImuSyncPacket {
    std::uint32_t imu_seq = 0;                  ///< 1000 Hz 递增序号（1 ms 虚拟时钟，允许 uint32 回绕）。
    std::optional<std::uint16_t> last_trig_seq = std::nullopt; ///< 空=协议未提供；0=待机；1..65535 循环。
    double gyro_rad_s[3] = {0.0, 0.0, 0.0};     ///< 机体系三轴角速度 [x, y, z]，单位：rad/s。
    double acc_mps2[3] = {0.0, 0.0, 0.0};       ///< 机体系三轴比力 [x, y, z]，单位：m/s²。
    double host_rx_ms = 0.0;                    ///< 上位机单调时钟接收时刻（ms），用于首帧校验与延迟统计。
    const domain::ImuKinematicSample* raw_sample = nullptr;  ///< 原始领域样本指针（可选）。
    domain::SensorTime sample_time{};           ///< 自由采集/仿真的采样时间；硬同步只使用 imu_seq 计时。
};

/** @brief 相机硬件触发事件。 */
struct CameraTriggerEvent {
    std::uint32_t hw_frame_cnt = 0;      ///< 相机硬件帧号。
    bool hw_frame_cnt_is_16bit = false;  ///< true 时按 65536 回绕展开；false 按 uint32 展开。
    std::uint32_t exposure_us = 0;       ///< 本帧实际曝光时长，单位：微秒。
    double host_rx_ms = 0.0;             ///< 相机回调/取帧的上位机单调时钟时刻（ms）。
    domain::SensorTime capture_time{};   ///< 硬同步首帧的 SDK 单调曝光开始时间；自由采集/仿真为采集时间。
};

/** @brief 硬同步参数配置。 */
struct HardSyncConfig {
    std::uint32_t trig_div = 8;             ///< 锁相分频：8 对应 125 Hz，10 对应 100 Hz。
    double imu_period_s = 0.001;            ///< 固定 1000 Hz 采样周期（0.001 s）。
    std::uint32_t max_seq_gap = 20;         ///< 超过 20 ms 断联告警并跳过积分。
    std::uint32_t max_trig_backfill = 8;    ///< 跨周期连续丢包最多回填次数。

    double stationary_gyro_max_rad_s = 0.05;
    double stationary_acc_min_mps2 = 9.0;
    double stationary_acc_max_mps2 = 10.6;
    std::size_t stationary_window_size = 500;
    std::size_t pre_motion_buffer_size = 25;
    std::size_t motion_backtrack_frames = 15;
    double motion_start_acc_threshold_mps2 = 35.0;
    bool use_axial_x_for_motion_start = false;  ///< false=合加速度，true=轴向 X 加速度。
    double gyro_saturation_rad_s = 34.2;        ///< ±2000 dps 的 98%。

    double launch_speed_mps = 20.0;             ///< 发射确认初速度，单位：m/s。
    double gravity_mps2 = 9.80665;              ///< 重力加速度标称值，单位：m/s²。

    double dt_cal_ms = 0.0;                     ///< 残余时间标定偏移（ms，可正可负）。
    double t_net_ms = 0.0;                      ///< 台架标定正常净延迟（ms）。
    bool enable_first_frame_check = true;
    std::int64_t max_first_frame_missed = 3;
    bool enable_latency_profiling = false;      ///< 开启后每 50 帧统计延迟均值/标准差/极值。
    std::uint32_t trig_map_wait_ms = 2;
    std::uint32_t imu_ring_wait_ms = 3;

    double cam_to_body_roll_rad = 0.0;
    double cam_to_body_pitch_rad = 0.0;
    double cam_to_body_yaw_rad = 0.0;
};

/** @brief 姿态估计工作模式。 */
enum class AttitudeMode : std::uint8_t {
    static_calib = 0,         ///< 静止校准中，未发射。
    dynamic_integration = 1,  ///< 动态积分中，已确认发射。
};

/** @brief 相机帧对齐状态。 */
enum class AlignStatus : std::uint8_t {
    ok = 0,
    discarded_pre_trigger_dirty_frame,
    first_frame_missed_out_of_range,
    trig_seq_not_found_timeout,
    imu_ring_out_of_range_or_timeout,
    attitude_not_initialized,
    invalid_input,
    trigger_metadata_unavailable,
};

/** @brief 与相机曝光中点时间对齐的位姿与运动状态。 */
struct SyncAlignedPose {
    AlignStatus status = AlignStatus::invalid_input;
    std::uint64_t matched_trig_seq = 0;
    std::uint32_t trig_imu_seq = 0;
    domain::SensorTime time{};          ///< 曝光中点或 IMU 采样时间；下游计算、记录和命令共用。
    Quatd q_w_from_b{};
    Mat3d r_w_from_b{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    Vec3d gyro_unbiased_rad_s{};
    double speed_mps = 0.0;                     ///< 沿弹体前向插值飞行速度，单位：m/s。
    AttitudeMode mode = AttitudeMode::static_calib;
    std::int64_t launch_transition_time_ns = -1;
    bool first_frame_healed = false;
    std::int64_t healed_missed_pulses = 0;
    std::uint64_t camera_dropped_frames = 0;
};

/** @brief 硬同步诊断监控指标。 */
struct HardSyncDiagnostics {
    bool sync_locked = false;
    bool attitude_initialized = false;
    AttitudeMode mode = AttitudeMode::static_calib;
    std::int64_t seq_offset = 0;
    std::uint64_t imu_packets_total = 0;
    std::uint64_t imu_gap_warnings = 0;
    std::uint64_t gyro_saturation_warnings = 0;
    std::uint64_t trig_backfill_count = 0;
    std::uint64_t camera_frames_aligned = 0;
    std::uint64_t camera_frames_failed = 0;
    std::uint64_t camera_dropped_frames = 0;
    std::uint64_t auto_reset_count = 0;
    bool latency_profile_ready = false;
    double latency_mean_ms = 0.0;
    double latency_stddev_ms = 0.0;
    double latency_min_ms = 0.0;
    double latency_max_ms = 0.0;
};

using LogCallback = std::function<void(const std::string&)>;

/** @brief 独立硬件触发与姿态同步引擎契约。 */
class IHardSyncEngine {
public:
    virtual ~IHardSyncEngine() = default;
    /** @brief 接收已解码的 IMU 同步数据包推进虚拟时钟与姿态/速度积分。 */
    virtual void on_imu_packet(const ImuSyncPacket& packet) noexcept = 0;
    /** @brief 对齐相机硬件触发帧并返回插值姿态与速度。 */
    virtual SyncAlignedPose align_camera_frame(const CameraTriggerEvent& event) noexcept = 0;
    /** @brief 重置静止校准、序号时钟、触发映射和 SDK 首帧基线。 */
    virtual void reset_to_static_calib() noexcept = 0;
    /** @brief 返回最新 IMU 位姿与速度；硬同步尚未获得 SDK 首帧基线时为空。 */
    virtual std::optional<SyncAlignedPose> latest_imu_pose() const noexcept = 0;
    /** @brief 返回配置的相机到机体旋转矩阵。 */
    virtual Mat3d r_body_from_cam() const noexcept = 0;
    /** @brief 获取当前同步诊断快照。 */
    virtual HardSyncDiagnostics diagnostics() const noexcept = 0;
};

/**
 * @brief 创建 IHardSyncEngine 实例。
 * @param config 硬同步配置。
 * @param logger 可选非阻塞日志回调。
 * @return 构造成功的同步引擎实例。
 */
std::unique_ptr<IHardSyncEngine> create_hard_sync_engine(
    const HardSyncConfig& config,
    LogCallback logger = nullptr);

}  // namespace mosas::hard_sync

#endif  // MOSAS_HARD_SYNC_HARD_SYNC_INTERFACE_HPP
