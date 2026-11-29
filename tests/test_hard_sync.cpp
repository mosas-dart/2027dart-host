#include <mosas/hard_sync/hard_sync_engine.hpp>
#include <mosas/common/math/quaternion.hpp>
#include <mosas/runtime/flight_state_estimator.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>

namespace {

using namespace mosas::hard_sync;
using mosas::common::math::Quaternion;
using mosas::runtime::FlightStateEstimator;

#define CHECK(expr) do {                                                        \
    if (!(expr)) {                                                              \
        std::fprintf(stderr, "%s:%d: %s failed\n", __func__, __LINE__, #expr);   \
        std::exit(EXIT_FAILURE);                                                \
    }                                                                           \
} while (false)

constexpr double gravity = 9.80665;
constexpr double host_origin_ms = 10000.0;

bool near(double a, double b, double tolerance = 1e-9) {
    return std::abs(a - b) <= tolerance;
}

bool imu(IHardSyncEngine& engine, std::uint64_t seq, std::uint16_t trig, double rx,
         Vec3d gyro = {}, Vec3d acc = {0.0, gravity, 0.0}) {
    ImuSyncPacket packet{static_cast<std::uint32_t>(seq), trig,
                         {gyro.x, gyro.y, gyro.z}, {acc.x, acc.y, acc.z}, rx};
    return engine.on_imu_packet(packet);
}

SyncAlignedPose frame(IHardSyncEngine& engine, std::uint32_t hw_count, double capture_ms, double rx,
                      std::uint32_t exposure_us = 0, bool count_is_16bit = false,
                      std::optional<std::uint32_t> first_count = std::nullopt) {
    CameraTriggerEvent event{hw_count, count_is_16bit, exposure_us, rx};
    event.exposure_start_ns = static_cast<std::int64_t>(capture_ms * 1e6);
    const auto diag = engine.diagnostics();
    event.first_hw_frame_cnt = first_count.value_or(diag.sync_locked
        ? static_cast<std::uint32_t>(1 - diag.seq_offset) : hw_count);
    return engine.align_camera_frame(event);
}

/**
 * @brief 完成指定静止窗口；仅姿态需 200 ms，验证发射时需完整 1 s 零偏标定。
 * @param engine 待校准引擎。 @param last_seq 静止段末尾原始序号。
 * @param duration_ms 连续静止时长，单位 ms。
 */
void calibrate(IHardSyncEngine& engine, std::uint32_t last_seq = 0,
               std::uint32_t duration_ms = 200, std::uint16_t baseline = 0) {
    for (std::uint32_t i = 0; i <= duration_ms; ++i) {
        CHECK(imu(engine, last_seq - duration_ms + i, baseline, host_origin_ms - duration_ms + i));
    }
    CHECK(engine.diagnostics().attitude_initialized);
    CHECK(engine.latest_imu_pose()->status == AlignStatus::ok);
    CHECK(engine.latest_imu_pose()->time.monotonic_ns == static_cast<std::int64_t>(duration_ms) * 1'000'000);
}

// Analytic R_Z(pitch) R_X(roll) R_Z(angle) for a body spinning about +Z.
Quaternion expected_spin(double roll, double pitch, double angle) {
    const double r = roll / 2.0, p = pitch / 2.0, z = angle / 2.0;
    const Quaternion q0{std::cos(p) * std::cos(r), std::cos(p) * std::sin(r),
                   std::sin(p) * std::sin(r), std::sin(p) * std::cos(r)};
    const double c = std::cos(z), s = std::sin(z);
    return {q0.w * c - q0.z * s, q0.x * c + q0.y * s,
            q0.y * c - q0.x * s, q0.z * c + q0.w * s};
}

double rotation_error(const Quaternion& a, const Quaternion& b) {
    const double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    return 2.0 * std::acos(std::min(1.0, std::abs(dot)));
}

/** @brief 原估计器矩阵转换在单位、组合和半周旋转下保持同一旋转。 */
void matrix_conversion() {
    constexpr double pi = 3.14159265358979323846;
    for (const auto angles : {Vec3d{}, Vec3d{0.35, -0.27, 1.2},
                              Vec3d{pi, 0, 0}, Vec3d{0, pi, 0}, Vec3d{0, 0, pi},
                              Vec3d{pi - 1e-9, 0.4, -0.2}}) {
        const auto original = Quaternion::from_euler(angles.x, angles.y, angles.z).to_matrix();
        const auto restored = Quaternion::from_matrix(original).to_matrix();
        for (std::size_t i = 0; i < original.size(); ++i) CHECK(near(original[i], restored[i], 1e-12));
    }
}

/** @brief 16 位触发计数经 0 连续回绕，重复的 0 不产生触发或解除锁相。 */
void trigger_uint16_wrap() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 0, 200, UINT16_MAX - 2);
    const double first_rx = host_origin_ms + 8.0 * (UINT16_MAX - 2ULL);
    for (std::uint32_t i = 0; i < 4; ++i) {
        const auto raw = static_cast<std::uint16_t>(UINT16_MAX - 1U + i);
        const auto tick = 8U * (i + 1);
        imu(*engine, tick, raw, first_rx + i * 8.0);
        const auto pose = frame(*engine, 100 + i, first_rx + i * 8.0, first_rx + i * 8.0,
                                0, false, 100);
        CHECK(pose.status == AlignStatus::ok);
        CHECK(pose.matched_trig_seq == static_cast<std::uint64_t>(UINT16_MAX) - 1 + i);
        CHECK(pose.trig_imu_seq == tick);
        CHECK(engine->diagnostics().sync_locked);
        if (raw == 0) {
            const auto count = engine->diagnostics().trig_backfill_count;
            CHECK(imu(*engine, tick + 1, 0, first_rx + i * 8.0 + 1.0));
            CHECK(engine->diagnostics().trig_backfill_count == count);
            CHECK(engine->diagnostics().sync_locked);
        }
    }
}

/** @brief 跨回绕丢失触发包时，65535 和 0 的触发沿均可补回且不改变锁相偏移。 */
void trigger_backfill_at_wrap() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 0, 200, UINT16_MAX - 2);
    CHECK(imu(*engine, 8, UINT16_MAX - 1, host_origin_ms + 8));
    CHECK(frame(*engine, 100, host_origin_ms + 8, host_origin_ms + 8).status == AlignStatus::ok);
    const auto offset = engine->diagnostics().seq_offset;
    const auto backfilled = engine->diagnostics().trig_backfill_count;
    CHECK(imu(*engine, 32, 1, host_origin_ms + 32));
    for (std::uint32_t i = 1; i <= 3; ++i) {
        const auto tick = 8U * (i + 1);
        const auto pose = frame(*engine, 100 + i, host_origin_ms + tick, host_origin_ms + tick);
        CHECK(pose.status == AlignStatus::ok);
        CHECK(pose.matched_trig_seq == static_cast<std::uint64_t>(UINT16_MAX) - 1 + i);
        CHECK(pose.trig_imu_seq == tick);
        CHECK(pose.time.monotonic_ns == 200'000'000 + static_cast<std::int64_t>(tick) * 1'000'000);
        CHECK(engine->diagnostics().seq_offset == offset);
    }
    CHECK(engine->diagnostics().sync_locked);
    CHECK(engine->diagnostics().trig_backfill_count == backfilled + 2);
}

/** @brief 非零待机基线不锁相，校准起飞后按真实触发沿连续对齐并统计延迟。 */
void nonzero_standby_baseline() {
    for (const std::uint16_t baseline : {500, UINT16_MAX - 1, UINT16_MAX}) {
        HardSyncConfig cfg;
        cfg.trig_div = 8;
        cfg.enable_latency_profiling = true;
        auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
        // 同时验证启动和显式复位后的首包基线。
        for (int round = 0; round < 2; ++round) {
            if (round != 0) engine->reset_to_static_calib();
            constexpr double rx_origin = 1'000'000.0;
            constexpr std::uint32_t first_hw = 65533;
            for (int seq = -800; seq < 0; ++seq)
                CHECK(imu(*engine, static_cast<std::uint32_t>(seq), baseline, rx_origin + seq));
            for (std::uint32_t seq = 0; seq <= 223; ++seq) {
                CHECK(imu(*engine, seq, baseline, rx_origin + seq, {},
                          seq <= 200 ? Vec3d{0, gravity, 0} : Vec3d{40, 0, 0}));
                if (seq == 200) {
                    CHECK(engine->diagnostics().attitude_initialized);
                    CHECK(engine->diagnostics().mode == AttitudeMode::static_calib);
                }
                if (seq == 0 || seq == 200 || seq == 223) {
                    CHECK(frame(*engine, first_hw - 1, rx_origin + seq, rx_origin + seq,
                                0, true).status == AlignStatus::discarded_pre_trigger_dirty_frame);
                    CHECK(!engine->diagnostics().sync_locked);
                    CHECK(engine->diagnostics().trig_backfill_count == 0);
                }
            }
            CHECK(engine->diagnostics().attitude_initialized);
            CHECK(engine->diagnostics().mode == AttitudeMode::dynamic_integration);
            // 首个触发沿 224 的包缺失，225 的包须扣除相位后建立延迟基准。
            for (std::uint32_t seq = 225; seq <= 617; ++seq) {
                const auto trig = static_cast<std::uint64_t>(baseline) + (seq - 224) / 8 + 1;
                const auto raw = static_cast<std::uint16_t>(trig);
                CHECK(imu(*engine, seq, raw, rx_origin + seq, {}, {}));
                if ((seq - 225) % 8 != 0) continue;
                const auto hw = static_cast<std::uint16_t>(first_hw + (seq - 225) / 8);
                const auto pose = frame(*engine, hw, rx_origin + seq - 1,
                                        rx_origin + seq - 1 + 2.25, 1000, true, first_hw);
                CHECK(pose.status == AlignStatus::ok);
                CHECK(pose.matched_trig_seq == trig && pose.trig_imu_seq == seq - 1);
                CHECK(pose.time.monotonic_ns == static_cast<std::int64_t>(seq + 799) * 1'000'000 + 500'000);
                CHECK(pose.mode == AttitudeMode::dynamic_integration);
                CHECK(pose.launch_transition_time.monotonic_ns == 1'021'000'000);
            }
            const auto diag = engine->diagnostics();
            CHECK(diag.seq_offset == static_cast<std::int64_t>(baseline) + 1 - first_hw);
            CHECK(diag.camera_dropped_frames == 0 && diag.trig_backfill_count == 0);
            CHECK(diag.latency_profile_ready && near(diag.latency_mean_ms, 2.25));
            CHECK(near(diag.latency_stddev_ms, 0.0));
            CHECK(near(diag.latency_min_ms, 2.25) && near(diag.latency_max_ms, 2.25));
            engine->reset_to_static_calib();
            CHECK(!engine->diagnostics().sync_locked);
            calibrate(*engine, 618);
            CHECK(frame(*engine, 776, rx_origin + 618, rx_origin + 618).status ==
                  AlignStatus::discarded_pre_trigger_dirty_frame);
            CHECK(imu(*engine, 624, 1, rx_origin + 624, {}, {}));
            const auto restarted = frame(*engine, 777, rx_origin + 624, rx_origin + 624);
            CHECK(restarted.status == AlignStatus::ok && restarted.matched_trig_seq == 1);
            CHECK(restarted.trig_imu_seq == 624);
        }
    }
}

void normal_alignment() {
    HardSyncConfig cfg;
    cfg.dt_cal_ms = -1.0;
    cfg.trig_div = 8;
    cfg.enable_latency_profiling = true;
    cfg.cam_to_body_yaw_rad = 0.4;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    const auto extrinsic = engine->r_body_from_cam();
    CHECK(near(extrinsic[0], std::cos(0.4)) && near(extrinsic[6], std::sin(0.4)));
    CHECK(!engine->latest_imu_pose());

    constexpr double roll = 0.35;
    constexpr double pitch = -0.27;
    constexpr double bias = 0.03125;
    const Vec3d still{gravity * std::sin(pitch), gravity * std::cos(pitch) * std::cos(roll),
                      -gravity * std::cos(pitch) * std::sin(roll)};
    constexpr std::uint32_t first_edge = 528;
    constexpr std::uint32_t last_edge = first_edge + 8 * 49;
    std::uint16_t trig = 0;
    for (int seq = -800; seq < 0; ++seq)
        CHECK(imu(*engine, static_cast<std::uint32_t>(seq), 0, host_origin_ms + seq, {0.0, 0.0, bias}, still));
    for (std::uint32_t seq = 0; seq <= last_edge; ++seq) {
        if (seq >= first_edge && seq % 8 == 0) {
            ++trig;
        }
        const double rate = seq >= 500 ? 7.0 : 0.0;
        const Vec3d acc = seq > 520 ? Vec3d{} : seq >= 500 ? Vec3d{36.0, 0.0, 0.0} : still;
        const double rx = host_origin_ms + seq + (seq == first_edge ? 0.0 : (seq % 5) * 3.0);
        imu(*engine, seq, trig, rx, {0.0, 0.0, bias + rate}, acc);
        if (seq == 499) {
            CHECK(engine->diagnostics().attitude_initialized);
            CHECK(engine->diagnostics().mode == AttitudeMode::static_calib);
            CHECK(engine->latest_imu_pose()->time.monotonic_ns == 1'299'000'000);
        }
        if (trig != 0 && seq % 8 == 0) {
            const double latency = trig % 2 != 0 ? 1.25 : 3.25;
            const auto pose = frame(*engine, 1000U + trig, host_origin_ms + seq, host_origin_ms + seq + latency, 1500);
            CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == trig);
            CHECK(pose.trig_imu_seq == seq);
            CHECK(pose.time.monotonic_ns == static_cast<std::int64_t>(seq + 800) * 1'000'000 - 250'000);
            CHECK(pose.time.source == mosas::domain::TimestampSource::hardware_sync);
            CHECK(pose.time.quality == mosas::domain::TimestampQuality::estimated);
            CHECK(pose.mode == AttitudeMode::dynamic_integration && near(pose.gyro_unbiased_rad_s.z, 7.0));
            // 设备时间 1320 ms 确认帧不积分，1321 ms 起使用当前角速度传播，不回溯。
            const double theta = 7.0 * 0.001 * (seq - 520.25);
            CHECK(rotation_error(pose.q_w_from_b, expected_spin(roll, pitch, theta)) < 1e-4);
        }
    }
    const auto diag = engine->diagnostics();
    CHECK(diag.camera_frames_aligned == 50 && diag.camera_frames_failed == 0);
    CHECK(diag.latency_profile_ready && near(diag.latency_mean_ms, 2.25));
    CHECK(near(diag.latency_stddev_ms, 1.0));
    CHECK(near(diag.latency_min_ms, 1.25) && near(diag.latency_max_ms, 3.25));
}

void imu_counter_wrap() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    cfg.dt_cal_ms = -1.0;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    constexpr std::uint32_t base = 0xfffffff0U;
    calibrate(*engine, base - 25U, 1000);
    for (std::uint32_t i = 24; i >= 4; --i) {
        imu(*engine, base - i, 0, host_origin_ms - i, {0, 0, 12}, {36, 0, 0});
    }
    std::uint16_t trig = 0;
    for (std::uint32_t t = 0; t <= 51; ++t) {
        const auto seq = base + t - 3U;
        if (t >= 11 && (t - 3) % 8 == 0) ++trig;
        imu(*engine, seq, trig, host_origin_ms + t - 3, {0, 0, 12}, {});
        if (trig != 0 && (t - 3) % 8 == 0) {
            const auto pose = frame(*engine, trig, host_origin_ms + t - 3, host_origin_ms + t - 3, 1500);
            CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == trig);
            CHECK(pose.trig_imu_seq == seq);
            CHECK(pose.time.monotonic_ns == static_cast<std::int64_t>(t + 1022) * 1'000'000 - 250'000);
            CHECK(rotation_error(pose.q_w_from_b, expected_spin(0, 0, 12.0 * 0.001 * (t + 0.75))) < 1e-4);
        }
    }
    CHECK(engine->diagnostics().imu_gap_warnings == 0);
    CHECK(!imu(*engine, base + 48U, trig, host_origin_ms + 49));
    CHECK(!imu(*engine, base + 47U, trig, host_origin_ms + 50));
    const auto latest = engine->latest_imu_pose();
    CHECK(latest && latest->time.monotonic_ns == 1'073'000'000);
}

void trigger_counter_wrap() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine);
    for (std::uint32_t trig = 1; trig <= 65537; ++trig) {
        const auto tick = trig * 8;
        const auto raw = static_cast<std::uint16_t>(trig);
        imu(*engine, tick, raw, host_origin_ms + tick);
        if (trig == 1 || trig >= 65534) {
            const auto pose = frame(*engine, 50000U + trig, host_origin_ms + tick, host_origin_ms + tick);
            CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == trig);
            CHECK(pose.trig_imu_seq == tick);
        }
    }
    const auto diag = engine->diagnostics();
    CHECK(diag.camera_frames_aligned == 5 && diag.sync_locked && diag.trig_backfill_count == 0);
}

void trigger_backfill() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine);
    for (std::uint32_t tick = 1; tick <= 32; ++tick) {
        if ((tick >= 16 && tick <= 18) || (tick >= 20 && tick <= 31)) {
            continue;
        }
        imu(*engine, tick, static_cast<std::uint16_t>(tick / 8), host_origin_ms + tick,
            {tick < 8 ? 0.0 : 0.01 * tick, 0.0, 0.0});
        if (tick == 8) {
            const auto pose = frame(*engine, 100, host_origin_ms + 8, host_origin_ms + 8);
            CHECK(pose.status == AlignStatus::ok && pose.trig_imu_seq == 8);
        }
        if (tick == 19) {
            const auto pose = frame(*engine, 101, host_origin_ms + 16, host_origin_ms + 16, 1500);
            CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == 2 && pose.trig_imu_seq == 16);
            CHECK(pose.time.monotonic_ns == 216'750'000);
            CHECK(near(pose.gyro_unbiased_rad_s.x, 0.1675, 1e-7));
            CHECK(engine->diagnostics().trig_backfill_count == 0);
        }
    }
    const auto backfill = frame(*engine, 102, host_origin_ms + 24, host_origin_ms + 24, 1500);
    CHECK(backfill.status == AlignStatus::ok && backfill.matched_trig_seq == 3 && backfill.trig_imu_seq == 24);
    CHECK(backfill.time.monotonic_ns == 224'750'000);
    CHECK(near(backfill.gyro_unbiased_rad_s.x, 0.2475, 1e-7));
    const auto latest = frame(*engine, 103, host_origin_ms + 32, host_origin_ms + 32);
    CHECK(latest.status == AlignStatus::ok && latest.matched_trig_seq == 4 && latest.trig_imu_seq == 32);
    CHECK(engine->diagnostics().trig_backfill_count == 1 && engine->diagnostics().imu_gap_warnings == 0);
}

void camera_drops_at_wrap() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine);
    std::uint64_t dropped = 0;
    for (std::uint16_t trig = 1; trig <= 10; ++trig) {
        const std::uint32_t tick = trig * 8;
        imu(*engine, tick, trig, host_origin_ms + tick);
        if (trig == 2 || trig == 4 || trig == 7) {
            ++dropped;
            continue;
        }
        const auto hw = static_cast<std::uint16_t>(65533U + trig - 1);
        const auto pose = frame(*engine, hw, host_origin_ms + tick, host_origin_ms + tick, 0, true);
        CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == trig && pose.trig_imu_seq == tick);
        CHECK(pose.camera_dropped_frames == dropped);
        CHECK(engine->diagnostics().seq_offset == -65532);
    }
    CHECK(engine->diagnostics().camera_dropped_frames == 3);
    CHECK(engine->diagnostics().camera_frames_aligned == 7);
}

/** @brief 只有显式复位清除锁相，重校准后可按新首帧号重新建立映射。 */
void explicit_reset_and_relock() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine);
    CHECK(frame(*engine, 990, host_origin_ms, host_origin_ms).status == AlignStatus::discarded_pre_trigger_dirty_frame);
    imu(*engine, 8, 1, host_origin_ms + 8);
    CHECK(frame(*engine, 1000, host_origin_ms + 8, host_origin_ms + 11).status == AlignStatus::ok);
    imu(*engine, 16, 2, host_origin_ms + 16);
    CHECK(frame(*engine, 1001, host_origin_ms + 16, host_origin_ms + 19).matched_trig_seq == 2);
    engine->reset_to_static_calib();
    CHECK(!engine->diagnostics().sync_locked && !engine->diagnostics().attitude_initialized);
    CHECK(!engine->latest_imu_pose());
    calibrate(*engine, 17);
    CHECK(frame(*engine, 1002, host_origin_ms + 17, host_origin_ms + 20).status == AlignStatus::discarded_pre_trigger_dirty_frame);
    imu(*engine, 24, 1, host_origin_ms + 24);
    imu(*engine, 32, 2, host_origin_ms + 32);
    const auto healed = frame(*engine, 10, host_origin_ms + 32, host_origin_ms + 100,
                              0, false, 9);
    CHECK(healed.status == AlignStatus::ok && healed.matched_trig_seq == 2 && healed.trig_imu_seq == 32);
    CHECK(healed.camera_dropped_frames == 1);
    CHECK(engine->diagnostics().seq_offset == -8 && engine->diagnostics().sync_locked);
    imu(*engine, 40, 3, host_origin_ms + 40);
    const auto next = frame(*engine, 11, host_origin_ms + 40, host_origin_ms + 150);
    CHECK(next.status == AlignStatus::ok && next.matched_trig_seq == 3 && next.trig_imu_seq == 40);
    CHECK(next.camera_dropped_frames == 1);

    engine->reset_to_static_calib();
    const auto diag = engine->diagnostics();
    CHECK(diag.mode == AttitudeMode::static_calib && !diag.attitude_initialized && !diag.sync_locked);
    CHECK(!engine->latest_imu_pose());
}

/** @brief 两种原发射判据共用确认帧边界与初速，曝光速度继续线性插值。 */
void launch_speed_dynamics_and_interpolation() {
    using mosas::runtime::LaunchDetectionMode;
    for (const auto mode : {LaunchDetectionMode::acceleration, LaunchDetectionMode::two_stage}) {
        mosas::runtime::FlightStateEstimatorConfig attitude;
        attitude.launch_detection_mode = mode;
        attitude.launch_speed_mps = 25.0;
        HardSyncConfig cfg;
        cfg.trig_div = 8;
        auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>(attitude));
        calibrate(*engine, 0, 1000);
        const std::uint32_t confirmed = mode == LaunchDetectionMode::acceleration ? 21 : 32;
        for (std::uint32_t seq = 1; seq <= 41; ++seq) {
            const double ax = seq <= 21 ? 40.0 : seq <= 32 ? 0.0 : 20.0;
            imu(*engine, seq, seq / 8, host_origin_ms + seq, {}, {ax, 0, 0});
            if (seq >= 8 && seq < 40 && seq % 8 == 0) {
                const auto pose = frame(*engine, seq / 8, host_origin_ms + seq, host_origin_ms + seq);
                CHECK(pose.status == AlignStatus::ok);
                CHECK((pose.mode == AttitudeMode::dynamic_integration) == (seq >= confirmed));
            }
            if (seq == confirmed) {
                const auto pose = engine->latest_imu_pose();
                CHECK(pose && near(pose->speed_mps, 25.0));
                CHECK(pose->launch_transition_time.monotonic_ns == static_cast<std::int64_t>(1000 + confirmed) * 1'000'000);
            }
        }
        const auto midpoint = frame(*engine, 5, host_origin_ms + 40, host_origin_ms + 41, 1000);
        CHECK(midpoint.status == AlignStatus::ok && midpoint.matched_trig_seq == 5);
        CHECK(midpoint.mode == AttitudeMode::dynamic_integration);
        CHECK(near(midpoint.speed_mps, 25.17));
        const auto speed = engine->latest_imu_pose()->speed_mps;
        imu(*engine, 70, 8, host_origin_ms + 70, {}, {20, 0, 0});
        CHECK(near(engine->latest_imu_pose()->speed_mps, speed));
        CHECK(engine->diagnostics().imu_gap_warnings == 1);
        imu(*engine, 71, 8, host_origin_ms + 71, {}, {20, 0, 0});
        CHECK(near(engine->latest_imu_pose()->speed_mps, speed + 0.02));
    }
}

/** @brief 设备采样时间从首包有效，但不能绕过原估计器的静止确认。 */
void initialization_gating() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    for (std::uint32_t seq = 0; seq <= 200; ++seq) {
        imu(*engine, seq, seq < 8 ? 0 : seq / 8, host_origin_ms + seq);
        if (seq == 8) {
            const auto pose = frame(*engine, 1, host_origin_ms + seq, host_origin_ms + seq);
            CHECK(pose.status == AlignStatus::attitude_not_initialized && pose.time.is_valid());
        }
        if (seq < 200) {
            CHECK(engine->latest_imu_pose()->time.monotonic_ns == seq * 1'000'000LL);
            CHECK(engine->latest_imu_pose()->status == AlignStatus::attitude_not_initialized);
        }
    }
    CHECK(engine->diagnostics().attitude_initialized);
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == 200'000'000);
}

/** @brief 不能跨发射确认边界插值，也不能把后来的发射状态写回旧曝光。 */
void launch_boundary() {
    HardSyncConfig cfg;
    cfg.trig_div = 1;
    cfg.dt_cal_ms = -0.5;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 0, 1000);
    for (std::uint32_t seq = 1; seq <= 22; ++seq) {
        imu(*engine, seq, seq, host_origin_ms + seq, {}, {40, 0, 0});
        if (seq == 1) CHECK(frame(*engine, 1, host_origin_ms + 1, host_origin_ms + 1).status == AlignStatus::ok);
    }
    const auto before = frame(*engine, 20, host_origin_ms + 20, host_origin_ms + 20);
    CHECK(before.status == AlignStatus::ok && before.mode == AttitudeMode::static_calib);
    CHECK(frame(*engine, 21, host_origin_ms + 21, host_origin_ms + 21).status == AlignStatus::attitude_not_initialized);
    const auto after = frame(*engine, 22, host_origin_ms + 22, host_origin_ms + 22);
    CHECK(after.status == AlignStatus::ok && after.mode == AttitudeMode::dynamic_integration);
    CHECK(after.launch_transition_time.monotonic_ns == 1'021'000'000);
}

/** @brief SDK 时间缺失或任意跳变都不改变设备采样时间、积分和发射时刻。 */
void sdk_time_is_diagnostic_only() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 200, 1000);
    for (std::uint32_t seq = 201; seq <= 232; ++seq) {
        const auto trig = static_cast<std::uint16_t>(seq < 224 ? 0 : (seq - 224) / 8 + 1);
        imu(*engine, seq, trig, host_origin_ms + seq + (seq % 3) * 10.0, {},
            seq <= 221 ? Vec3d{40, 0, 0} : Vec3d{});
    }
    CHECK(engine->diagnostics().mode == AttitudeMode::dynamic_integration);
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == 1'032'000'000);
    CHECK(!engine->diagnostics().sync_locked);
    CameraTriggerEvent first_event{10, false, 1000, 20'010.0};
    first_event.first_hw_frame_cnt = 10;
    const auto first = engine->align_camera_frame(first_event);
    CHECK(first.status == AlignStatus::ok && first.time.monotonic_ns == 1'024'500'000);
    CHECK(first.launch_transition_time.monotonic_ns == 1'021'000'000);
    const auto latest = engine->latest_imu_pose();
    CHECK(latest && latest->time.monotonic_ns == 1'032'000'000);
    CHECK(latest->launch_transition_time.monotonic_ns == first.launch_transition_time.monotonic_ns);
    imu(*engine, 240, 3, 20'500.0);
    imu(*engine, 241, 3, 20'501.0);
    const auto later = engine->align_camera_frame({12, false, 1000, 20'600.0, 99'000'000'000});
    CHECK(later.status == AlignStatus::ok && later.time.monotonic_ns == 1'040'500'000);
    CHECK(later.camera_dropped_frames == 1);
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == 1'041'000'000);
    engine->reset_to_static_calib();
    CHECK(!engine->latest_imu_pose() && !engine->diagnostics().sync_locked);
    calibrate(*engine);
    imu(*engine, 8, 1, 25'008.0);
    const auto restarted = frame(*engine, 0, 25'008.0, 25'010.0);
    CHECK(restarted.status == AlignStatus::ok && restarted.time.monotonic_ns == 208'000'000);
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == restarted.time.monotonic_ns);
}

/** @brief 首帧图像被淘汰且帧号回绕时，仍按 callback 基准匹配 10 分频触发。 */
void callback_origin_survives_first_frame_drop() {
    auto engine = create_hard_sync_engine({}, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 200);
    for (std::uint32_t seq = 201; seq <= 231; ++seq) {
        CHECK(imu(*engine, seq, seq < 210 ? 0 : (seq - 210) / 10 + 1,
                  host_origin_ms + seq));
    }
    CameraTriggerEvent event{1, false, 1000, 30'000.0, -1, UINT32_MAX};
    const auto pose = engine->align_camera_frame(event);
    CHECK(pose.status == AlignStatus::ok);
    CHECK(pose.matched_trig_seq == 3 && pose.trig_imu_seq == 230);
    CHECK(pose.time.monotonic_ns == 230'500'000);
    CHECK(pose.camera_dropped_frames == 2);
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == 231'000'000);
}

/** @brief 主机接收时间缺失、回退或非有限值不影响硬件配对；仅跳过无效延迟统计。 */
void host_receive_time_does_not_gate_alignment() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    cfg.enable_latency_profiling = true;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 200);
    for (std::uint32_t seq = 201; seq <= 241; ++seq) {
        CHECK(imu(*engine, seq, seq < 208 ? 0 : (seq - 208) / 8 + 1,
                  std::numeric_limits<double>::quiet_NaN()));
    }
    std::uint32_t count = 0;
    for (const double rx : {-1.0, 0.0, 1e12, std::numeric_limits<double>::quiet_NaN(),
                            std::numeric_limits<double>::infinity()}) {
        const auto pose = frame(*engine, 100 + count, 20'000.0 + count * 8, rx,
                                0, false, 100);
        CHECK(pose.status == AlignStatus::ok);
        CHECK(pose.trig_imu_seq == 208 + count * 8);
        ++count;
    }
    CHECK(!engine->diagnostics().latency_profile_ready);
}

}  // namespace

/** @brief 首个有效 IMU 包即有设备时间，SDK 时间缺失不妨碍触发配对。 */
void device_time_without_camera_clock() {
    HardSyncConfig cfg;
    cfg.trig_div = 8;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    CHECK(!engine->latest_imu_pose());
    CHECK(imu(*engine, 100, 0, -1));
    const auto first = engine->latest_imu_pose();
    CHECK(first && first->time.monotonic_ns == 0);
    CHECK(first->time.source_domain == mosas::domain::ClockDomain::device_sequence);
    CHECK(first->status == AlignStatus::attitude_not_initialized);
    for (std::uint32_t seq = 101; seq <= 209; ++seq) CHECK(imu(*engine, seq, 0, -1));
    CameraTriggerEvent event{42, false, 1500, -1};
    event.first_hw_frame_cnt = 42;
    CHECK(imu(*engine, 210, 1, -1));
    const auto pose = engine->align_camera_frame(event);
    CHECK(pose.time.monotonic_ns == 108'750'000);
    CHECK(pose.status == AlignStatus::attitude_not_initialized);
    CHECK(pose.matched_trig_seq == 1 && pose.trig_imu_seq == 208);
}

/** @brief initial_trig_skip 跳过首轮及重布防开流丢弃的脉冲，并叠加 dt_cal_ms 对齐实测曝光时刻。 */
void initial_trig_skip_and_trigger_delay_alignment() {
    HardSyncConfig cfg;
    cfg.trig_div = 10;
    cfg.initial_trig_skip = 2;
    cfg.dt_cal_ms = 4.5;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 200);
    for (std::uint32_t seq = 201; seq <= 240; ++seq) {
        const auto trig = static_cast<std::uint16_t>(seq < 210 ? 0 : (seq - 210) / 10 + 1);
        CHECK(imu(*engine, seq, trig, host_origin_ms + seq, {0.0, 0.0, 2.0}));
    }
    CameraTriggerEvent round1_frame{10, false, 1000, host_origin_ms + 260.0};
    round1_frame.first_hw_frame_cnt = 10;
    const auto aligned1 = engine->align_camera_frame(round1_frame);
    CHECK(aligned1.status == AlignStatus::ok);
    CHECK(aligned1.matched_trig_seq == 3 && aligned1.trig_imu_seq == 230);
    CHECK(aligned1.time.monotonic_ns == 235'000'000);
    CHECK(aligned1.camera_dropped_frames == 0);

    engine->reset_to_static_calib();
    for (std::uint32_t i = 0; i <= 200; ++i) {
        CHECK(imu(*engine, 1000U + i, 401, host_origin_ms + 5000.0 + i));
    }
    for (std::uint32_t seq = 1201; seq <= 1240; ++seq) {
        const auto trig = static_cast<std::uint16_t>(seq < 1210 ? 401 : 402 + (seq - 1210) / 10);
        CHECK(imu(*engine, seq, trig, host_origin_ms + 5000.0 + (seq - 1000U), {0.0, 0.0, 2.0}));
    }
    CameraTriggerEvent round2_frame{0, false, 1000, host_origin_ms + 5260.0};
    round2_frame.first_hw_frame_cnt = 0;
    const auto aligned2 = engine->align_camera_frame(round2_frame);
    CHECK(aligned2.status == AlignStatus::ok);
    CHECK(aligned2.matched_trig_seq == 404 && aligned2.trig_imu_seq == 1230);
    CHECK(aligned2.time.monotonic_ns == 235'000'000);
    CHECK(aligned2.camera_dropped_frames == 0);
}

/** @brief 相机帧号重复、回退或位宽不匹配均拒绝且不污染锁相，合法 16/32 位回绕正常对齐。 */
void camera_duplicate_rollback_and_wrap() {
    for (const bool is_16bit : {false, true}) {
        HardSyncConfig cfg;
        cfg.trig_div = 10;
        cfg.trig_map_wait_ms = 0;
        auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
        calibrate(*engine, 200);
        for (std::uint32_t seq = 201; seq <= 260; ++seq) {
            const auto trig = static_cast<std::uint16_t>(seq < 210 ? 0 : (seq - 210) / 10 + 1);
            CHECK(imu(*engine, seq, trig, host_origin_ms + seq));
        }

        const std::uint32_t first_cnt = is_16bit ? 65534U : UINT32_MAX - 1U;
        const std::uint32_t before_first = is_16bit ? 65533U : UINT32_MAX - 2U;
        const auto bad_first = frame(*engine, before_first, host_origin_ms + 210,
                                     host_origin_ms + 210, 1000, is_16bit, first_cnt);
        CHECK(bad_first.status == AlignStatus::invalid_input && !bad_first.time.is_valid());
        CHECK(!engine->diagnostics().sync_locked);
        CHECK(engine->diagnostics().seq_offset == 0);
        CHECK(engine->diagnostics().camera_dropped_frames == 0);
        CHECK(engine->diagnostics().camera_frames_failed == 1);

        const auto f1 = frame(*engine, first_cnt, host_origin_ms + 210,
                              host_origin_ms + 210, 1000, is_16bit, first_cnt);
        CHECK(f1.status == AlignStatus::ok && f1.matched_trig_seq == 1 && f1.trig_imu_seq == 210);
        CHECK(engine->diagnostics().sync_locked);

        const std::uint32_t at_max = is_16bit ? 65535U : UINT32_MAX;
        const auto f2 = frame(*engine, at_max, host_origin_ms + 220,
                              host_origin_ms + 220, 1000, is_16bit, first_cnt);
        CHECK(f2.status == AlignStatus::ok && f2.matched_trig_seq == 2 && f2.trig_imu_seq == 220);

        const auto dup = frame(*engine, at_max, host_origin_ms + 220,
                               host_origin_ms + 220, 1000, is_16bit, first_cnt);
        CHECK(dup.status == AlignStatus::invalid_input && !dup.time.is_valid());
        const auto rollback = frame(*engine, first_cnt, host_origin_ms + 210,
                                    host_origin_ms + 210, 1000, is_16bit, first_cnt);
        CHECK(rollback.status == AlignStatus::invalid_input && !rollback.time.is_valid());
        const auto wrong_width = frame(*engine, 0, host_origin_ms + 230,
                                       host_origin_ms + 230, 1000, !is_16bit, first_cnt);
        CHECK(wrong_width.status == AlignStatus::invalid_input && !wrong_width.time.is_valid());
        CHECK(engine->diagnostics().camera_dropped_frames == 0);

        // 跨越回绕边界后继续合法推进，且跨边界回退同样被拒绝。
        const auto wrapped = frame(*engine, 0, host_origin_ms + 230,
                                   host_origin_ms + 230, 1000, is_16bit, first_cnt);
        CHECK(wrapped.status == AlignStatus::ok && wrapped.matched_trig_seq == 3 &&
              wrapped.trig_imu_seq == 230);
        const auto rollback_across_zero = frame(*engine, at_max, host_origin_ms + 220,
                                                host_origin_ms + 220, 1000, is_16bit, first_cnt);
        CHECK(rollback_across_zero.status == AlignStatus::invalid_input);
        const auto after = frame(*engine, 1, host_origin_ms + 240,
                                 host_origin_ms + 240, 1000, is_16bit, first_cnt);
        CHECK(after.status == AlignStatus::ok && after.matched_trig_seq == 4 &&
              after.trig_imu_seq == 240);
        CHECK(engine->diagnostics().camera_dropped_frames == 0);
    }
}

/** @brief 触发计数回退、超前和同周期连跳均被拒绝，且不污染 IMU 时序与后续匹配。 */
void trigger_rollback_and_invalid_jump() {
    HardSyncConfig cfg;
    cfg.trig_div = 10;
    cfg.trig_map_wait_ms = 0;
    auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
    calibrate(*engine, 200);
    for (std::uint32_t seq = 201; seq <= 220; ++seq) {
        CHECK(imu(*engine, seq, seq < 210 ? 0 : (seq - 210) / 10 + 1, host_origin_ms + seq));
    }
    const auto before_diag = engine->diagnostics();
    const auto before_pose = engine->latest_imu_pose();

    // 触发计数回退、同周期跳变及跨零倒退均不得接受或污染同步状态。
    CHECK(!imu(*engine, 221, 1, host_origin_ms + 221));
    CHECK(!imu(*engine, 221, 3, host_origin_ms + 221));
    CHECK(!imu(*engine, 221, UINT16_MAX, host_origin_ms + 221));
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == before_pose->time.monotonic_ns);
    CHECK(engine->diagnostics().trig_backfill_count == before_diag.trig_backfill_count);
    CHECK(engine->diagnostics().imu_gap_warnings == before_diag.imu_gap_warnings);

    // 后续正常 IMU 与相机帧仍按原序列连续对齐。
    for (std::uint32_t seq = 221; seq <= 231; ++seq) {
        CHECK(imu(*engine, seq, seq < 230 ? 2 : 3, host_origin_ms + seq));
    }
    for (std::uint32_t i = 0; i < 3; ++i) {
        const auto pose = frame(*engine, 100 + i, host_origin_ms + 210 + i * 10,
                                host_origin_ms + 210 + i * 10, 1000, false, 100);
        CHECK(pose.status == AlignStatus::ok);
        CHECK(pose.matched_trig_seq == i + 1);
        CHECK(pose.trig_imu_seq == 210 + i * 10);
    }
}

/** @brief 首批触发 IMU 丢包时首锚点仍指向首个触发脉冲，信息不足明确超时报错。 */
void first_trigger_drop_anchor_and_insufficient_backfill() {
    // 1. 待机 0 后丢失前两个触发包，首次收到触发计数 3：首帧仍绑定脉冲 1。
    {
        HardSyncConfig cfg;
        cfg.trig_div = 10;
        cfg.max_trig_backfill = 8;
        cfg.trig_map_wait_ms = 0;
        auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
        calibrate(*engine, 200);
        CHECK(imu(*engine, 230, 3, host_origin_ms + 230));
        CHECK(imu(*engine, 231, 3, host_origin_ms + 231));
        for (std::uint32_t i = 0; i < 3; ++i) {
            const auto pose = frame(*engine, 100 + i, host_origin_ms + 210 + i * 10,
                                    host_origin_ms + 210 + i * 10, 1000, false, 100);
            CHECK(pose.status == AlignStatus::ok);
            CHECK(pose.matched_trig_seq == i + 1);
            CHECK(pose.trig_imu_seq == 210 + i * 10);
            CHECK(pose.time.monotonic_ns == (210 + static_cast<std::int64_t>(i) * 10) * 1'000'000 + 500'000);
        }
        CHECK(engine->diagnostics().seq_offset == -99);
        CHECK(engine->diagnostics().trig_backfill_count == 2);
    }

    // 2. 配合 initial_trig_skip 与非零回绕待机基线同样锚定首脉冲。
    {
        HardSyncConfig cfg;
        cfg.trig_div = 10;
        cfg.initial_trig_skip = 2;
        cfg.max_trig_backfill = 8;
        cfg.trig_map_wait_ms = 0;
        auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
        calibrate(*engine, 200, 200, UINT16_MAX - 1);
        CHECK(imu(*engine, 230, 1, host_origin_ms + 230));
        CHECK(imu(*engine, 231, 1, host_origin_ms + 231));
        const auto first = frame(*engine, 50, host_origin_ms + 230,
                                 host_origin_ms + 230, 1000, false, 50);
        CHECK(first.status == AlignStatus::ok);
        CHECK(first.matched_trig_seq == static_cast<std::uint64_t>(UINT16_MAX) + 2);
        CHECK(first.trig_imu_seq == 230);
    }

    // 3. 丢包数超出 max_trig_backfill 时不改绑到第 3 脉冲或用主机时间猜测，明确超时报错。
    {
        HardSyncConfig cfg;
        cfg.trig_div = 10;
        cfg.max_trig_backfill = 2;
        cfg.trig_map_wait_ms = 0;
        cfg.enable_latency_profiling = true;
        auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
        calibrate(*engine, 200);
        CHECK(imu(*engine, 230, 3, host_origin_ms + 230));
        CHECK(imu(*engine, 231, 3, host_origin_ms + 231));
        const auto f1 = frame(*engine, 100, host_origin_ms + 210,
                              host_origin_ms + 212, 1000, false, 100);
        CHECK(f1.status == AlignStatus::trig_seq_not_found_timeout);
        CHECK(!f1.time.is_valid());
        CHECK(f1.matched_trig_seq == 1);
        const auto f2 = frame(*engine, 101, host_origin_ms + 220,
                              host_origin_ms + 222, 1000, false, 100);
        CHECK(f2.status == AlignStatus::ok);
        CHECK(f2.matched_trig_seq == 2 && f2.trig_imu_seq == 220);
        const auto f3 = frame(*engine, 102, host_origin_ms + 230,
                              host_origin_ms + 232, 1000, false, 100);
        CHECK(f3.status == AlignStatus::ok);
        CHECK(f3.matched_trig_seq == 3 && f3.trig_imu_seq == 230);
    }

    // 4. 触发脉冲落在首包 IMU 之前的异常计数直接拒绝。
    {
        HardSyncConfig cfg;
        cfg.trig_div = 10;
        auto engine = create_hard_sync_engine(cfg, std::make_unique<FlightStateEstimator>());
        CHECK(imu(*engine, 0, 0, host_origin_ms));
        CHECK(!imu(*engine, 10, 3, host_origin_ms + 10));
        CHECK(!engine->diagnostics().sync_locked);
        CHECK(frame(*engine, 1, host_origin_ms + 10, host_origin_ms + 10).status ==
              AlignStatus::discarded_pre_trigger_dirty_frame);
    }
}

int main() {
    device_time_without_camera_clock();
    matrix_conversion();
    trigger_uint16_wrap();
    trigger_backfill_at_wrap();
    nonzero_standby_baseline();
    normal_alignment();
    imu_counter_wrap();
    trigger_counter_wrap();
    trigger_backfill();
    camera_drops_at_wrap();
    explicit_reset_and_relock();
    launch_speed_dynamics_and_interpolation();
    initialization_gating();
    launch_boundary();
    sdk_time_is_diagnostic_only();
    callback_origin_survives_first_frame_drop();
    host_receive_time_does_not_gate_alignment();
    initial_trig_skip_and_trigger_delay_alignment();
    camera_duplicate_rollback_and_wrap();
    trigger_rollback_and_invalid_jump();
    first_trigger_drop_anchor_and_insufficient_backfill();
    std::puts("21 hard sync scenarios passed (device time, trigger wrap and callback origin)");
    return 0;
}
