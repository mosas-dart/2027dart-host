#include <mosas/hard_sync/hard_sync_engine.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace {

using namespace mosas::hard_sync;

#define CHECK(expr) do {                                                        \
    if (!(expr)) {                                                              \
        std::fprintf(stderr, "%s:%d: %s failed\n", __func__, __LINE__, #expr);   \
        std::exit(EXIT_FAILURE);                                                \
    }                                                                           \
} while (false)

constexpr float gravity = 9.80665F;
constexpr double host_origin_ms = 10000.0;

bool near(double a, double b, double tolerance = 1e-9) {
    return std::abs(a - b) <= tolerance;
}

void imu(IHardSyncEngine& engine, std::uint64_t seq, std::optional<std::uint16_t> trig, double rx,
         Vec3d gyro = {}, Vec3d acc = {0.0, gravity, 0.0}) {
    ImuSyncPacket packet{static_cast<std::uint32_t>(seq), trig,
                         {gyro.x, gyro.y, gyro.z}, {acc.x, acc.y, acc.z}, rx};
    packet.sample_time.monotonic_ns = static_cast<std::int64_t>(host_origin_ms * 1e6) + seq * 1'000'000;
    engine.on_imu_packet(packet);
}

SyncAlignedPose frame(IHardSyncEngine& engine, std::uint32_t hw_count, double capture_ms, double rx,
                      std::uint32_t exposure_us = 0, bool count_is_16bit = false) {
    CameraTriggerEvent event{hw_count, count_is_16bit, exposure_us, rx};
    event.capture_time.monotonic_ns = static_cast<std::int64_t>(capture_ms * 1e6);
    return engine.align_camera_frame(event);
}

// Analytic R_Z(pitch) R_X(roll) R_Z(angle) for a body spinning about +Z.
Quatd expected_spin(double roll, double pitch, double angle) {
    const double r = roll / 2.0, p = pitch / 2.0, z = angle / 2.0;
    const Quatd q0{std::cos(p) * std::cos(r), std::cos(p) * std::sin(r),
                   std::sin(p) * std::sin(r), std::sin(p) * std::cos(r)};
    const double c = std::cos(z), s = std::sin(z);
    return {q0.w * c - q0.z * s, q0.x * c + q0.y * s,
            q0.y * c - q0.x * s, q0.z * c + q0.w * s};
}

double rotation_error(const Quatd& a, const Quatd& b) {
    const double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    return 2.0 * std::acos(std::min(1.0, std::abs(dot)));
}

/** @brief 未提供计数不能冒充待机；恢复提供后才允许锁定。 */
void missing_trigger_metadata() {
    auto engine = create_hard_sync_engine({});
    imu(*engine, 0, std::nullopt, host_origin_ms);
    CHECK(engine->diagnostics().attitude_initialized && !engine->latest_imu_pose());
    CHECK(frame(*engine, 1, host_origin_ms, host_origin_ms).status == AlignStatus::trigger_metadata_unavailable);
    CHECK(!engine->diagnostics().sync_locked);
    imu(*engine, 8, 1, host_origin_ms + 8);
    CHECK(frame(*engine, 1, host_origin_ms + 8, host_origin_ms + 8).status == AlignStatus::ok);
    imu(*engine, 9, std::nullopt, host_origin_ms + 9);
    CHECK(frame(*engine, 2, host_origin_ms + 9, host_origin_ms + 9).status == AlignStatus::trigger_metadata_unavailable);
    CHECK(!engine->diagnostics().sync_locked);
}

void normal_alignment() {
    HardSyncConfig cfg;
    cfg.dt_cal_ms = -1.0;
    cfg.t_net_ms = 1.25;
    cfg.enable_latency_profiling = true;
    cfg.cam_to_body_yaw_rad = 0.4;
    auto engine = create_hard_sync_engine(cfg);
    const auto extrinsic = engine->r_body_from_cam();
    CHECK(near(extrinsic[0], std::cos(0.4)) && near(extrinsic[6], std::sin(0.4)));
    CHECK(!engine->latest_imu_pose());

    constexpr double roll = 0.35;
    constexpr double pitch = -0.27;
    constexpr double bias = 0.03125;
    const Vec3d still{gravity * std::sin(pitch), gravity * std::cos(pitch) * std::cos(roll),
                      -gravity * std::cos(pitch) * std::sin(roll)};
    constexpr std::uint32_t motion_gyro = 510;
    constexpr std::uint32_t first_edge = 520;
    constexpr std::uint32_t last_edge = first_edge + 8 * 49;
    std::uint16_t trig = 0;
    for (std::uint32_t seq = 0; seq <= last_edge; ++seq) {
        if (seq >= first_edge && seq % 8 == 0) {
            ++trig;
        }
        const double rate = seq >= motion_gyro ? 7.0 : 0.0;
        const Vec3d acc = seq >= 517 ? Vec3d{} : seq >= 515 ? Vec3d{36.0, 0.0, 0.0} : still;
        // Only the first trigger's receive time is stable; other times are deliberately jittered.
        const double rx = host_origin_ms + seq + (seq == first_edge ? 0.0 : (seq % 5) * 3.0);
        imu(*engine, seq, trig, rx, {0.0, 0.0, bias + rate}, acc);
        if (seq == motion_gyro - 1) {
            CHECK(engine->diagnostics().attitude_initialized);
            CHECK(engine->diagnostics().mode == AttitudeMode::static_calib);
            CHECK(!engine->latest_imu_pose());
        }
        if (trig != 0 && seq % 8 == 0) {
            const double latency = trig % 2 != 0 ? 1.25 : 3.25;
            const auto pose = frame(*engine, 1000U + trig, host_origin_ms + seq, host_origin_ms + seq + latency, 1500);
            CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == trig);
            CHECK(pose.trig_imu_seq == seq);
            CHECK(pose.time.monotonic_ns == static_cast<std::int64_t>((host_origin_ms + seq) * 1e6) - 250'000);
            CHECK(pose.time.source == mosas::domain::TimestampSource::hardware_sync);
            CHECK(pose.time.quality == mosas::domain::TimestampQuality::estimated);
            CHECK(pose.mode == AttitudeMode::dynamic_integration && near(pose.gyro_unbiased_rad_s.z, 7.0));
            // Midpoint integration gives a half-step on the first nonzero gyro sample.
            const double theta = 7.0 * 0.001 * (seq - 0.25 - (motion_gyro - 0.5));
            CHECK(rotation_error(pose.q_w_from_b, expected_spin(roll, pitch, theta)) < 1e-4);
            CHECK(!pose.first_frame_healed);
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
    cfg.dt_cal_ms = -1.0;
    auto engine = create_hard_sync_engine(cfg);
    std::uint16_t trig = 0;
    for (std::uint32_t t = 0; t <= 48; ++t) {
        const std::uint32_t seq = 0xfffffff0U + t;
        if (t >= 8 && t % 8 == 0) {
            ++trig;
        }
        const double rate = t < 2 ? 0.0 : 12.0;
        const Vec3d acc = t == 2 || t == 3 ? Vec3d{36.0, 0.0, 0.0} : Vec3d{0.0, gravity, 0.0};
        imu(*engine, 0xfffffff0ULL + t, trig, host_origin_ms + t, {0.0, 0.0, rate}, acc);
        if (trig != 0 && t % 8 == 0) {
            const auto pose = frame(*engine, trig, host_origin_ms + t, host_origin_ms + t, 1500);
            CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == trig);
            CHECK(pose.trig_imu_seq == seq);
            CHECK(pose.time.monotonic_ns == static_cast<std::int64_t>(host_origin_ms * 1e6) +
                  t * 1'000'000 - 250'000);
            const double theta = 12.0 * 0.001 * (t - 0.25 - 1.5);
            CHECK(rotation_error(pose.q_w_from_b, expected_spin(0.0, 0.0, theta)) < 1e-4);
        }
    }
    CHECK(engine->diagnostics().imu_gap_warnings == 0);
    const auto latest = engine->latest_imu_pose();
    CHECK(latest && latest->time.monotonic_ns == static_cast<std::int64_t>(host_origin_ms * 1e6) +
          48 * 1'000'000);
}

void trigger_counter_wrap() {
    auto engine = create_hard_sync_engine({});
    imu(*engine, 0, 0, host_origin_ms);
    for (std::uint32_t trig = 1; trig <= 65537; ++trig) {
        const auto tick = trig * 8;
        const auto raw = static_cast<std::uint16_t>((trig - 1) % 65535U + 1);
        imu(*engine, tick, raw, host_origin_ms + tick);
        if (trig == 1 || trig >= 65534) {
            const auto pose = frame(*engine, 50000U + trig, host_origin_ms + tick, host_origin_ms + tick);
            CHECK(pose.status == AlignStatus::ok && pose.matched_trig_seq == trig);
            CHECK(pose.trig_imu_seq == tick);
        }
    }
    const auto diag = engine->diagnostics();
    CHECK(diag.camera_frames_aligned == 5 && diag.auto_reset_count == 0 && diag.trig_backfill_count == 0);
}

void trigger_backfill() {
    auto engine = create_hard_sync_engine({});
    for (std::uint32_t tick = 0; tick <= 32; ++tick) {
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
            CHECK(pose.time.monotonic_ns == 10'016'750'000);
            CHECK(near(pose.gyro_unbiased_rad_s.x, 0.1675, 1e-7));
            CHECK(engine->diagnostics().trig_backfill_count == 0);
        }
    }
    const auto backfill = frame(*engine, 102, host_origin_ms + 24, host_origin_ms + 24, 1500);
    CHECK(backfill.status == AlignStatus::ok && backfill.matched_trig_seq == 3 && backfill.trig_imu_seq == 24);
    CHECK(backfill.time.monotonic_ns == 10'024'750'000);
    CHECK(near(backfill.gyro_unbiased_rad_s.x, 0.2475, 1e-7));
    const auto latest = frame(*engine, 103, host_origin_ms + 32, host_origin_ms + 32);
    CHECK(latest.status == AlignStatus::ok && latest.matched_trig_seq == 4 && latest.trig_imu_seq == 32);
    CHECK(engine->diagnostics().trig_backfill_count == 1 && engine->diagnostics().imu_gap_warnings == 0);
}

void camera_drops_at_wrap() {
    auto engine = create_hard_sync_engine({});
    imu(*engine, 0, 0, host_origin_ms);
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
        CHECK(pose.camera_dropped_frames == dropped && !pose.first_frame_healed);
        CHECK(engine->diagnostics().seq_offset == -65532);
    }
    CHECK(engine->diagnostics().camera_dropped_frames == 3);
    CHECK(engine->diagnostics().camera_frames_aligned == 7);
}

void standby_and_heal() {
    HardSyncConfig cfg;
    cfg.t_net_ms = 3.0;
    bool logged_heal = false;
    auto engine = create_hard_sync_engine(cfg, [&](const std::string& message) {
        logged_heal |= message.find("offset healed") != std::string::npos;
    });
    imu(*engine, 0, 0, host_origin_ms);
    CHECK(frame(*engine, 990, host_origin_ms, host_origin_ms).status == AlignStatus::discarded_pre_trigger_dirty_frame);
    imu(*engine, 8, 1, host_origin_ms + 8);
    CHECK(frame(*engine, 1000, host_origin_ms + 8, host_origin_ms + 11).status == AlignStatus::ok);
    imu(*engine, 16, 2, host_origin_ms + 16);
    CHECK(frame(*engine, 1001, host_origin_ms + 16, host_origin_ms + 19).matched_trig_seq == 2);
    imu(*engine, 17, 0, host_origin_ms + 17);
    CHECK(!engine->diagnostics().sync_locked && engine->diagnostics().auto_reset_count == 1);
    CHECK(engine->diagnostics().attitude_initialized && engine->latest_imu_pose());
    CHECK(frame(*engine, 1002, host_origin_ms + 17, host_origin_ms + 20).status == AlignStatus::discarded_pre_trigger_dirty_frame);

    imu(*engine, 24, 1, host_origin_ms + 24);
    imu(*engine, 32, 2, host_origin_ms + 32);
    const auto healed = frame(*engine, 10, host_origin_ms + 32, host_origin_ms + 32 + cfg.t_net_ms);
    CHECK(healed.status == AlignStatus::ok && healed.matched_trig_seq == 2 && healed.trig_imu_seq == 32);
    CHECK(healed.first_frame_healed && healed.healed_missed_pulses == 1 && logged_heal);
    CHECK(engine->diagnostics().seq_offset == -8 && engine->diagnostics().sync_locked);
    imu(*engine, 40, 3, host_origin_ms + 40);
    const auto next = frame(*engine, 11, host_origin_ms + 40, host_origin_ms + 40 + cfg.t_net_ms);
    CHECK(next.status == AlignStatus::ok && next.matched_trig_seq == 3 && next.trig_imu_seq == 40);
    CHECK(!next.first_frame_healed && next.camera_dropped_frames == 0);

    engine->reset_to_static_calib();
    const auto diag = engine->diagnostics();
    CHECK(diag.mode == AttitudeMode::static_calib && !diag.attitude_initialized && !diag.sync_locked);
    CHECK(!engine->latest_imu_pose());
}

void launch_speed_dynamics_and_interpolation() {
    HardSyncConfig cfg;
    cfg.launch_speed_mps = 25.0;
    cfg.gravity_mps2 = 9.80665;
    auto engine = create_hard_sync_engine(cfg);

    // 1. Static calibration: 500 samples with acc_y = +g -> pitch = 0, roll = 0, speed = 0.
    for (std::uint32_t i = 0; i < 500; ++i) {
        imu(*engine, i, 0, host_origin_ms + i, {}, {0.0, gravity, 0.0});
    }
    CHECK(engine->diagnostics().attitude_initialized);
    CHECK(engine->diagnostics().mode == AttitudeMode::static_calib);
    CHECK(!engine->latest_imu_pose());

    // 2. Trigger motion start with two consecutive high acceleration samples (> 35 m/s^2).
    // Let trigger 1 start at 504 (504 % 8 == 0).
    imu(*engine, 500, 0, host_origin_ms + 500, {}, {0.0, gravity, 0.0});
    imu(*engine, 501, 0, host_origin_ms + 501, {}, {0.0, gravity, 0.0});
    imu(*engine, 502, 0, host_origin_ms + 502, {}, {40.0, gravity, 0.0});
    imu(*engine, 503, 0, host_origin_ms + 503, {}, {40.0, gravity, 0.0});
    CHECK(engine->diagnostics().mode == AttitudeMode::dynamic_integration);

    // 3. Flat forward flight from 504 to 516.
    // Trigger 1 is at 504, trigger 2 is at 512.
    for (std::uint32_t i = 504; i <= 516; ++i) {
        const std::uint16_t trig = i >= 512 ? 2 : 1;
        imu(*engine, i, trig, host_origin_ms + i, {}, {20.0, gravity, 0.0});
    }

    // 4. Align frame 1 (exposure midpoint at 504.75) and frame 2 (midpoint at 512.75).
    const auto f1 = frame(*engine, 1, host_origin_ms + 504, host_origin_ms + 504, 1500);
    CHECK(f1.status == AlignStatus::ok && f1.matched_trig_seq == 1);
    CHECK(f1.speed_mps >= 25.0);

    const auto f2 = frame(*engine, 2, host_origin_ms + 512, host_origin_ms + 512, 1500);
    CHECK(f2.status == AlignStatus::ok && f2.matched_trig_seq == 2);
    CHECK(f2.mode == AttitudeMode::dynamic_integration);
    CHECK(f2.speed_mps > f1.speed_mps);
}

/** @brief 首帧 SDK 锚定必须覆盖串口估算，并统一历史发射时刻及后续序号时间。 */
void sdk_baseline() {
    HardSyncConfig cfg;
    cfg.enable_first_frame_check = false;
    auto engine = create_hard_sync_engine(cfg);
    for (std::uint32_t seq = 100; seq <= 112; ++seq) {
        const auto trig = static_cast<std::uint16_t>(seq < 104 ? 0 : (seq - 104) / 8 + 1);
        const Vec3d acc = seq == 102 || seq == 103 ? Vec3d{40.0, gravity, 0.0}
                                                  : Vec3d{0.0, gravity, 0.0};
        imu(*engine, seq, trig, host_origin_ms + seq + (seq % 3) * 10.0, {}, acc);
    }
    CHECK(engine->diagnostics().mode == AttitudeMode::dynamic_integration);
    CHECK(!engine->latest_imu_pose());
    CHECK(engine->align_camera_frame({10, false, 1000, 20'010.0}).status == AlignStatus::invalid_input);
    CHECK(!engine->diagnostics().sync_locked);
    const auto first = frame(*engine, 10, 20'000.0, 20'010.0, 1000);
    CHECK(first.status == AlignStatus::ok && first.time.monotonic_ns == 20'000'500'000);
    CHECK(first.launch_transition_time_ns == 19'999'000'000);
    const auto latest = engine->latest_imu_pose();
    CHECK(latest && latest->time.monotonic_ns == 20'008'000'000);
    CHECK(latest->launch_transition_time_ns == first.launch_transition_time_ns);

    imu(*engine, 120, 3, 20'500.0);
    imu(*engine, 121, 3, 20'501.0);
    // 首帧之后连无效 SDK 时间也不重新锚定；丢失的相机帧仍保留采样时长。
    const auto later = engine->align_camera_frame({12, false, 1000, 20'600.0});
    CHECK(later.status == AlignStatus::ok && later.time.monotonic_ns == 20'016'500'000);
    CHECK(later.camera_dropped_frames == 1);
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == 20'017'000'000);

    engine->reset_to_static_calib();
    CHECK(!engine->latest_imu_pose() && !engine->diagnostics().sync_locked);
    imu(*engine, 0, 0, 25'000.0);
    imu(*engine, 8, 1, 25'008.0);
    const auto restarted = frame(*engine, 0, 25'008.0, 25'010.0);
    CHECK(restarted.status == AlignStatus::ok && restarted.time.monotonic_ns == 25'008'000'000);
    CHECK(engine->latest_imu_pose()->time.monotonic_ns == restarted.time.monotonic_ns);
}

}  // namespace

int main() {
    missing_trigger_metadata();
    normal_alignment();
    imu_counter_wrap();
    trigger_counter_wrap();
    trigger_backfill();
    camera_drops_at_wrap();
    standby_and_heal();
    launch_speed_dynamics_and_interpolation();
    sdk_baseline();
    std::puts("9 hard sync scenarios passed (including SDK baseline and startup publication gating)");
    return 0;
}
