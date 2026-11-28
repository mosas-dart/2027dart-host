/**
 * @file    hard_sync_interface.hpp
 * @brief   定义相机与 IMU 硬同步引擎接口。
 * @details 包含传感器输入、同步配置、对齐结果和诊断类型。
 */

#ifndef MOSAS_HARD_SYNC_HARD_SYNC_INTERFACE_HPP
#define MOSAS_HARD_SYNC_HARD_SYNC_INTERFACE_HPP

#include <mosas/common/math/quaternion.hpp>
#include <mosas/domain/time.hpp>
#include <mosas/ports/flight_state_estimator.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mosas::hard_sync {

/** @brief 三维双精度向量。 */
struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/** @brief 行优先 3x3 旋转矩阵，满足 v_W = R_w_from_b * v_B。 */
using Mat3d = std::array<double, 9>;

/** @brief IMU 同步输入包。 */
struct ImuSyncPacket {
    std::uint32_t imu_seq = 0;                  ///< 1000 Hz 递增序号（1 ms 虚拟时钟，允许 uint32 回绕）。
    std::uint16_t last_trig_seq = 0;            ///< 每次触发加 1，65535 后回绕到 0；0 不代表复位。
    double gyro_rad_s[3] = {0.0, 0.0, 0.0};     ///< 机体系三轴角速度 [x, y, z]，单位：rad/s。
    double acc_mps2[3] = {0.0, 0.0, 0.0};       ///< 机体系三轴比力 [x, y, z]，单位：m/s²。
    double host_rx_ms = 0.0;                    ///< 上位机单调时钟接收时刻（ms），仅用于延迟统计。
};

/** @brief 相机硬件触发事件。 */
struct CameraTriggerEvent {
    std::uint32_t hw_frame_cnt = 0;      ///< 相机硬件帧号。
    bool hw_frame_cnt_is_16bit = false;  ///< true 时按 65536 回绕展开；false 按 uint32 展开。
    std::uint32_t exposure_us = 0;       ///< 本帧实际曝光时长，单位：微秒。
    double host_rx_ms = -1.0;            ///< 相机回调/取帧的上位机单调时钟时刻（ms）；未提供时无效。
    std::int64_t exposure_start_ns = -1; ///< 可选的本帧 SDK 单调曝光开始时间，仅供主机诊断；不参与同步。
    std::uint32_t first_hw_frame_cnt = 0; ///< callback 保存的采集首帧号，对应本轮首个真实触发沿。
};

/** @brief 硬同步参数配置。 */
struct HardSyncConfig {
    std::uint32_t trig_div = 10;             ///< 锁相分频：8 对应 125 Hz，10 对应 100 Hz。
    std::uint32_t max_seq_gap = 20;         ///< 超过 20 个采样槽告警；积分连续性由估计器判定。
    std::uint32_t max_trig_backfill = 8;    ///< 跨周期连续丢包最多回填次数。
    std::uint32_t initial_trig_skip = 0;    ///< 开流后硬件/驱动吞掉的首批触发脉冲数；首帧按首个触发沿加此偏移配对。

    double gyro_saturation_rad_s = 34.2;        ///< ±2000 dps 的 98%，只用于诊断。

    double dt_cal_ms = 0.0;                     ///< 触发沿到曝光开始/实测中点的残余标定偏移（ms，可正可负）。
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
    trig_seq_not_found_timeout,
    imu_ring_out_of_range_or_timeout,
    attitude_not_initialized,
    invalid_input,
};

/** @brief 与相机曝光中点时间对齐的位姿与运动状态。 */
struct SyncAlignedPose {
    AlignStatus status = AlignStatus::invalid_input;
    std::uint64_t matched_trig_seq = 0;
    std::uint32_t trig_imu_seq = 0;
    domain::SensorTime time{};          ///< 设备相对轴上的曝光中点或 IMU 采样时间；仿真使用会话时间。
    common::math::Quaternion q_w_from_b{}; ///< 机体系 B -> 世界系 W，+X前 +Y上 +Z右。
    Mat3d r_w_from_b{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    Vec3d gyro_unbiased_rad_s{};
    double speed_mps = 0.0;                     ///< 沿弹体前向插值飞行速度，单位：m/s。
    AttitudeMode mode = AttitudeMode::static_calib;
    domain::SensorTime launch_transition_time{}; ///< 与输出时间同域的发射时刻；未发射时无效。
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
    /** @brief 接收 IMU 包推进序号时钟与积分。 @param packet 原始设备输入。
     * @return 数据被接受时为 true；非法计数或物理量被拒绝时为 false，不发布旧位姿配新数据。
     */
    virtual bool on_imu_packet(const ImuSyncPacket& packet) noexcept = 0;
    /** @brief 对齐相机硬件触发帧并返回插值姿态与速度。 */
    virtual SyncAlignedPose align_camera_frame(const CameraTriggerEvent& event) noexcept = 0;
    /** @brief 显式重置静止校准、设备序号时间和触发映射；触发计数为 0 不会自动复位。 */
    virtual void reset_to_static_calib() noexcept = 0;
    /** @brief 返回最近接受样本的时间及状态；尚无样本时为空，静止初始化期间时间有效但姿态无效。
     * @return on_imu_packet() 接受数据后必须有状态；时间不依赖相机或 SDK 标志。
     */
    virtual std::optional<SyncAlignedPose> latest_imu_pose() const noexcept = 0;
    /** @brief 返回配置的相机到机体旋转矩阵。 */
    virtual Mat3d r_body_from_cam() const noexcept = 0;
    /** @brief 获取当前同步诊断快照。 */
    virtual HardSyncDiagnostics diagnostics() const noexcept = 0;
};

/**
 * @brief 创建 IHardSyncEngine 实例。
 * @param config 硬同步配置。
 * @param estimator 非空的唯一状态估计器，由引擎接管，每个有效 IMU 样本只更新一次。
 * @param logger 可选非阻塞日志回调。
 * @return 构造成功的同步引擎实例。
 */
std::unique_ptr<IHardSyncEngine> create_hard_sync_engine(
    const HardSyncConfig& config,
    std::unique_ptr<ports::IFlightStateEstimator> estimator,
    LogCallback logger = nullptr);

}  // namespace mosas::hard_sync

#endif  // MOSAS_HARD_SYNC_HARD_SYNC_INTERFACE_HPP
