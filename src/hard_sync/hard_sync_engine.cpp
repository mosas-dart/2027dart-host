#include <mosas/hard_sync/hard_sync_engine.hpp>
#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/domain/acquisition_sequence.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <limits>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace mosas::hard_sync {
namespace {

// 上行设备协议固定为 1000 Hz；不由接收间隔或估计器配置重建周期。
constexpr std::int64_t kImuPeriodNs = 1'000'000;

std::int32_t seq_diff(std::uint32_t a, std::uint32_t b) noexcept {
    return static_cast<std::int32_t>(a - b);
}

Vec3d operator+(const Vec3d& a, const Vec3d& b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3d operator-(const Vec3d& a, const Vec3d& b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3d operator*(const Vec3d& a, double scale) noexcept {
    return {a.x * scale, a.y * scale, a.z * scale};
}

bool finite(const Vec3d& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

struct PoseSample {
    std::uint32_t imu_seq = 0;
    common::math::Quaternion q;
    Vec3d gyro;
    double speed_mps = 0.0;
    AttitudeMode mode = AttitudeMode::static_calib;
    std::int64_t launch_transition_time_ns = -1;
};

void store_attitude(SyncAlignedPose& pose, const common::math::Quaternion& q, const Vec3d& gyro,
                    double speed_mps, AttitudeMode mode) noexcept {
    pose.q_w_from_b = q;
    pose.r_w_from_b = q.to_matrix();
    pose.gyro_unbiased_rad_s = gyro;
    pose.speed_mps = speed_mps;
    pose.mode = mode;
    pose.status = AlignStatus::ok;
}

// 两个环形缓冲均在持有引擎互斥锁的状态下访问，包括条件变量等待谓词。
class ImuSyncBuffer {
public:
    std::condition_variable updated;

    void clear() noexcept { head_ = size_ = 0; }
    bool empty() const noexcept { return size_ == 0; }
    const PoseSample& newest() const noexcept { return at(size_ - 1); }

    void push(const PoseSample& sample) noexcept {
        if (!empty()) {
            if (seq_diff(sample.imu_seq, newest().imu_seq) == 0) {
                at(size_ - 1) = sample;
                return;
            }
            if (seq_diff(sample.imu_seq, newest().imu_seq) < 0 ||
                seq_diff(sample.imu_seq, at(0).imu_seq) <= 0) {
                clear();
            }
        }
        if (size_ == samples_.size()) {
            head_ = (head_ + 1) % samples_.size();
            --size_;
        }
        at(size_++) = sample;
    }

    bool reached(std::uint32_t hi) const noexcept {
        return !empty() && seq_diff(hi, newest().imu_seq) <= 0;
    }

    std::optional<std::pair<PoseSample, PoseSample>> bracket(std::uint32_t lo,
                                                            std::uint32_t hi) const noexcept {
        if (seq_diff(lo, at(0).imu_seq) < 0 || seq_diff(hi, at(0).imu_seq) < 0) {
            return std::nullopt;
        }
        const auto i = lower_bound(lo);
        if (seq_diff(at(i).imu_seq, lo) != 0) {
            return std::pair{at(i - 1), at(i)};
        }
        return std::pair{at(i), at(i + (seq_diff(hi, lo) != 0))};
    }

private:
    PoseSample& at(std::size_t i) noexcept { return samples_[(head_ + i) % samples_.size()]; }
    const PoseSample& at(std::size_t i) const noexcept {
        return samples_[(head_ + i) % samples_.size()];
    }

    std::size_t lower_bound(std::uint32_t seq) const noexcept {
        std::size_t lo = 0;
        std::size_t hi = size_;
        while (lo < hi) {
            const auto mid = lo + (hi - lo) / 2;
            if (seq_diff(at(mid).imu_seq, seq) < 0) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    std::array<PoseSample, 512> samples_{};
    std::size_t head_ = 0;
    std::size_t size_ = 0;
};

class TrigSeqMap {
public:
    enum class Update { unchanged, advanced };
    std::condition_variable updated;

    /** @brief 清除采集会话的触发映射，并推进等待者检查的代际。 */
    void reset() noexcept {
        records_.fill({});
        observed_ = false;
        last_raw_ = 0;
        unwrapped_ = 0;
        first_active_trig_ = 0;
        last_edge_time_ns_.reset();
        first_host_ms_ = 0.0;
        ++generation_;
    }

    /** @brief 校验触发计数推进是否满足合法回绕及单调触发沿约束，不修改内部状态。 */
    bool validate(const ImuSyncPacket& packet, std::int64_t sequence_time_ns,
                  const HardSyncConfig& cfg) const noexcept {
        if (!observed_) {
            return true;
        }
        const auto raw = packet.last_trig_seq;
        if (raw == last_raw_) {
            return true;
        }
        const auto advance = static_cast<std::uint16_t>(raw - last_raw_);
        if (advance >= 0x8000u ||
            unwrapped_ > std::numeric_limits<std::uint64_t>::max() - advance) {
            return false;
        }
        const std::uint32_t phase = packet.imu_seq % cfg.trig_div;
        const std::int64_t period_ns = static_cast<std::int64_t>(cfg.trig_div) * kImuPeriodNs;
        const std::int64_t edge_time_ns =
            sequence_time_ns - static_cast<std::int64_t>(phase) * kImuPeriodNs;
        if (static_cast<std::uint64_t>(advance - 1) >
            static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max() / period_ns)) {
            return false;
        }
        const std::int64_t span_ns = static_cast<std::int64_t>(advance - 1) * period_ns;
        if (edge_time_ns < span_ns) {
            return false;
        }
        const std::int64_t earliest_edge_time_ns = edge_time_ns - span_ns;
        if (last_edge_time_ns_ && earliest_edge_time_ns <= *last_edge_time_ns_) {
            return false;
        }
        return true;
    }

    /** @brief 首包只建立基线，后续按 uint16 回绕差值生成真实触发映射。
     * @param packet 当前 IMU 包，触发计数在 0..65535 循环，0 不代表复位；调用前须通过 validate()。
     * @param sequence_time_ns 当前包的设备相对采样时间。
     * @param cfg 分频、回填上限和延迟统计配置。
     * @param diag 累计触发回填诊断。
     * @return 映射未变或真实触发推进。
     */
    Update observe(const ImuSyncPacket& packet, std::int64_t sequence_time_ns, const HardSyncConfig& cfg,
                   HardSyncDiagnostics& diag) noexcept {
        const auto raw = packet.last_trig_seq;
        if (!observed_) {
            observed_ = true;
            last_raw_ = raw;
            unwrapped_ = raw;
            return Update::unchanged;
        }
        if (raw == last_raw_) {
            return Update::unchanged;
        }
        const std::uint32_t phase = packet.imu_seq % cfg.trig_div;
        const auto advance = static_cast<std::uint16_t>(raw - last_raw_);
        const std::uint64_t first_jump_trig = unwrapped_ + 1;
        unwrapped_ += advance;
        last_raw_ = raw;
        if (!active()) {
            // 首批触发包丢失时仍锚定本次跳变的首脉冲，不能偏移到最新计数。
            first_active_trig_ = first_jump_trig;
            if (cfg.enable_latency_profiling) {
                // 延迟参考仍以展开序号 1 为原点，不能在非零基线回绕时使用 raw。
                first_host_ms_ = packet.host_rx_ms -
                    (static_cast<double>(phase) + static_cast<double>(unwrapped_ - 1) * cfg.trig_div) *
                        kImuPeriodNs / 1e6;
            }
        }
        const std::uint32_t edge = packet.imu_seq - phase;
        last_edge_time_ns_ = sequence_time_ns - static_cast<std::int64_t>(phase) * kImuPeriodNs;
        const auto count = std::min<std::uint64_t>(
            {advance, cfg.max_trig_backfill, records_.size()});
        for (auto remaining = count; remaining != 0; --remaining) {
            const auto j = remaining - 1;
            const auto trig = unwrapped_ - j;
            const auto back_ms = phase + static_cast<std::uint32_t>(j) * cfg.trig_div;
            records_[trig % records_.size()] = {
                trig, edge - static_cast<std::uint32_t>(j) * cfg.trig_div,
                sequence_time_ns - static_cast<std::int64_t>(back_ms) * kImuPeriodNs};
        }
        if (count > 1) {
            diag.trig_backfill_count += count - 1;
        }
        return Update::advanced;
    }

    struct Record {
        std::uint64_t trig = 0;
        std::uint32_t imu = 0;
        std::int64_t timestamp_ns = -1;
    };

    std::optional<Record> find(std::uint64_t trig) const noexcept {
        const auto& record = records_[trig % records_.size()];
        if (trig != 0 && record.trig == trig) {
            return record;
        }
        return std::nullopt;
    }

    bool active() const noexcept { return first_active_trig_ != 0; }
    /** @brief 首次真实跳变的展开触发序号；待机时为 0。 */
    std::uint64_t first_active_trig() const noexcept { return first_active_trig_; }
    double first_host_ms() const noexcept { return first_host_ms_; }
    std::uint64_t generation() const noexcept { return generation_; }

private:
    std::array<Record, 64> records_{};
    bool observed_ = false;
    std::uint16_t last_raw_ = 0;
    std::uint64_t unwrapped_ = 0;
    std::uint64_t first_active_trig_ = 0;
    std::optional<std::int64_t> last_edge_time_ns_;
    std::uint64_t generation_ = 0;
    double first_host_ms_ = 0.0;
};

struct CameraUpdate {
    SyncAlignedPose pose;
    std::uint64_t dropped = 0;
    bool latency_ready = false;
    double latency_mean_ms = 0.0;
    double latency_stddev_ms = 0.0;
    double latency_min_ms = 0.0;
    double latency_max_ms = 0.0;
};

class SyncAligner {
public:
    explicit SyncAligner(const HardSyncConfig& cfg) : cfg_(cfg) {}

    void reset_round(HardSyncDiagnostics& diag) noexcept {
        diag.sync_locked = false;
        diag.seq_offset = 0;
        hw_count_ = 0;
        locked_16bit_ = false;
        latency_count_ = 0;
    }

    CameraUpdate align(const CameraTriggerEvent& event, TrigSeqMap& trigs, ImuSyncBuffer& imu,
                       HardSyncDiagnostics& diag, std::unique_lock<std::mutex>& lock) noexcept {
        CameraUpdate update;
        auto& pose = update.pose;
        const double offset = (event.exposure_us * 500.0 + cfg_.dt_cal_ms * 1e6) / kImuPeriodNs;
        const double whole = std::floor(offset);
        if (!std::isfinite(offset) ||
            whole < std::numeric_limits<std::int32_t>::min() ||
            whole > std::numeric_limits<std::int32_t>::max()) {
            pose.status = AlignStatus::invalid_input;
            return update;
        }
        const auto whole_samples = static_cast<std::int32_t>(whole);
        const double fraction = offset - whole;
        const std::uint32_t mask = event.hw_frame_cnt_is_16bit ? 0xffffU : 0xffffffffU;
        const std::uint32_t half_space = event.hw_frame_cnt_is_16bit ? 0x8000U : 0x80000000U;
        const std::uint32_t raw = event.hw_frame_cnt & mask;

        if (!diag.sync_locked) {
            if (!trigs.active()) {
                pose.status = AlignStatus::discarded_pre_trigger_dirty_frame;
                return update;
            }
            const std::uint32_t first_raw = event.first_hw_frame_cnt & mask;
            const std::uint32_t missed = (raw - first_raw) & mask;
            if (missed >= half_space) {
                pose.status = AlignStatus::invalid_input;
                return update;
            }
            // 部分 UVC/ISP 管线在 STREAMON 后会吞掉首批触发脉冲，首帧需跳过 initial_trig_skip 个脉冲再配对。
            const std::int64_t seq_offset =
                static_cast<std::int64_t>(trigs.first_active_trig() + cfg_.initial_trig_skip) -
                static_cast<std::int64_t>(first_raw);
            locked_16bit_ = event.hw_frame_cnt_is_16bit;
            diag.seq_offset = seq_offset;
            hw_count_ = static_cast<std::uint64_t>(first_raw) + missed;
            diag.camera_dropped_frames += missed;
            diag.sync_locked = true;
        } else {
            if (event.hw_frame_cnt_is_16bit != locked_16bit_) {
                pose.status = AlignStatus::invalid_input;
                return update;
            }
            const std::uint32_t prev_raw = static_cast<std::uint32_t>(hw_count_) & mask;
            const std::uint32_t advance = (raw - prev_raw) & mask;
            if (advance == 0 || advance >= half_space ||
                hw_count_ > std::numeric_limits<std::uint64_t>::max() - advance) {
                pose.status = AlignStatus::invalid_input;
                return update;
            }
            hw_count_ += advance;
            if (advance > 1) {
                update.dropped = advance - 1;
                diag.camera_dropped_frames += update.dropped;
            }
        }

        pose.matched_trig_seq = hw_count_ + static_cast<std::uint64_t>(diag.seq_offset);
        // 接收时钟只影响诊断，缺失或非法值不得阻断硬件序号配对。
        if (cfg_.enable_latency_profiling && std::isfinite(event.host_rx_ms) &&
            event.host_rx_ms >= 0.0 && std::isfinite(trigs.first_host_ms()) &&
            trigs.first_host_ms() >= 0.0) {
            const double ref = trigs.first_host_ms() + static_cast<double>(pose.matched_trig_seq - 1) *
                cfg_.trig_div * kImuPeriodNs / 1e6;
            profile(event.host_rx_ms - ref, diag, update);
        }

        const auto generation = trigs.generation();
        std::optional<TrigSeqMap::Record> edge;
        const auto mapped = [&] {
            if (generation != trigs.generation()) {
                return true;
            }
            edge = trigs.find(pose.matched_trig_seq);
            return edge.has_value();
        };
        if (!trigs.updated.wait_for(lock, std::chrono::milliseconds(cfg_.trig_map_wait_ms), mapped) ||
            generation != trigs.generation()) {
            pose.status = AlignStatus::trig_seq_not_found_timeout;
            return update;
        }
        pose.trig_imu_seq = edge->imu;
        // 触发沿已携带设备相对时间；SDK 曝光时间不参与配对、插值或时间有效性。
        const auto target_ns = static_cast<long double>(edge->timestamp_ns) + offset * kImuPeriodNs;
        if (target_ns < 0 || target_ns > std::numeric_limits<std::int64_t>::max()) {
            return update;
        }
        pose.time = domain::make_device_sequence_time(static_cast<std::int64_t>(std::round(target_ns)));
        const std::uint32_t lo = edge->imu + static_cast<std::uint32_t>(whole_samples);
        const std::uint32_t hi = fraction > 1e-9 ? lo + 1U : lo;
        if (!diag.attitude_initialized) {
            pose.status = AlignStatus::attitude_not_initialized;
            return update;
        }

        const auto reached = [&] {
            return generation != trigs.generation() || !diag.attitude_initialized || imu.reached(hi);
        };
        if (!imu.updated.wait_for(lock, std::chrono::milliseconds(cfg_.imu_ring_wait_ms), reached) ||
            generation != trigs.generation()) {
            pose.status = AlignStatus::imu_ring_out_of_range_or_timeout;
            return update;
        }
        if (!diag.attitude_initialized) {
            pose.status = AlignStatus::attitude_not_initialized;
            return update;
        }
        const auto samples = imu.bracket(lo, hi);
        if (!samples) {
            pose.status = AlignStatus::imu_ring_out_of_range_or_timeout;
            return update;
        }
        const auto& [a, b] = *samples;
        if (a.mode != b.mode || a.launch_transition_time_ns != b.launch_transition_time_ns) {
            pose.status = AlignStatus::attitude_not_initialized;
            return update;
        }
        const double rel = seq_diff(lo, a.imu_seq) + fraction;
        const double span = seq_diff(b.imu_seq, a.imu_seq);
        const double alpha = span > 0.0 ? std::clamp(rel / span, 0.0, 1.0) : 0.0;
        store_attitude(pose, a.q.slerp(b.q, alpha),
                       a.gyro + (b.gyro - a.gyro) * alpha,
                       a.speed_mps + (b.speed_mps - a.speed_mps) * alpha,
                       a.mode);
        pose.launch_transition_time = b.launch_transition_time_ns >= 0
            ? domain::make_device_sequence_time(b.launch_transition_time_ns) : domain::SensorTime{};
        pose.mode = pose.launch_transition_time.is_valid() &&
                    pose.time.monotonic_ns >= pose.launch_transition_time.monotonic_ns
                        ? AttitudeMode::dynamic_integration : AttitudeMode::static_calib;
        return update;
    }

private:
    void profile(double latency, HardSyncDiagnostics& diag, CameraUpdate& update) noexcept {
        latency_[latency_count_++] = latency;
        if (latency_count_ != latency_.size()) {
            return;
        }
        const double sum = std::accumulate(latency_.begin(), latency_.end(), 0.0);
        const double mean = sum / static_cast<double>(latency_.size());
        double sq = 0.0;
        for (const auto v : latency_) {
            sq += (v - mean) * (v - mean);
        }
        const auto [min_it, max_it] = std::minmax_element(latency_.begin(), latency_.end());
        update.latency_ready = true;
        diag.latency_profile_ready = true;
        update.latency_mean_ms = diag.latency_mean_ms = mean;
        update.latency_stddev_ms = diag.latency_stddev_ms = std::sqrt(sq / static_cast<double>(latency_.size()));
        update.latency_min_ms = diag.latency_min_ms = *min_it;
        update.latency_max_ms = diag.latency_max_ms = *max_it;
        latency_count_ = 0;
    }

    const HardSyncConfig& cfg_;
    std::uint64_t hw_count_ = 0;
    bool locked_16bit_ = false;
    std::array<double, 50> latency_{};
    std::size_t latency_count_ = 0;
};

class HardSyncEngine final : public IHardSyncEngine {
public:
    HardSyncEngine(const HardSyncConfig& config,
                   std::unique_ptr<ports::IFlightStateEstimator> estimator, LogCallback logger)
        : cfg_(config),
          logger_(std::move(logger)),
          r_body_from_cam_(common::math::Quaternion::from_euler(
              cfg_.cam_to_body_roll_rad, cfg_.cam_to_body_pitch_rad, cfg_.cam_to_body_yaw_rad).to_matrix()),
          estimator_(std::move(estimator)),
          aligner_(cfg_) {}

    bool on_imu_packet(const ImuSyncPacket& packet) noexcept override {
        const Vec3d gyro{packet.gyro_rad_s[0], packet.gyro_rad_s[1], packet.gyro_rad_s[2]};
        const Vec3d acc{packet.acc_mps2[0], packet.acc_mps2[1], packet.acc_mps2[2]};
        bool gap = false;
        bool saturation = false;
        bool wrote_pose = false;
        TrigSeqMap::Update trigger;
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            ++diag_.imu_packets_total;
            if (!finite(gyro) || !finite(acc)) return false;
            const auto candidate_sequence = imu_sequence_.peek(packet.imu_seq);
            if (!candidate_sequence || *candidate_sequence > static_cast<std::uint64_t>(
                    std::numeric_limits<std::int64_t>::max() / kImuPeriodNs)) {
                ++diag_.imu_gap_warnings;
                return false;
            }
            const auto sequence_time_ns = static_cast<std::int64_t>(*candidate_sequence) * kImuPeriodNs;
            if (!trigs_.validate(packet, sequence_time_ns, cfg_)) {
                return false;
            }
            const auto sequence = imu_sequence_.push(packet.imu_seq);
            gap = last_sequence_ && *sequence - *last_sequence_ > cfg_.max_seq_gap;
            last_sequence_ = *sequence;
            saturation = std::max({std::abs(gyro.x), std::abs(gyro.y), std::abs(gyro.z)}) >
                         cfg_.gyro_saturation_rad_s;
            diag_.imu_gap_warnings += gap;
            diag_.gyro_saturation_warnings += saturation;

            domain::ImuKinematicSample sample;
            sample.time = domain::make_device_sequence_time(static_cast<std::int64_t>(*sequence) * kImuPeriodNs);
            sample.acceleration = {acc.x, acc.y, acc.z};
            sample.angular_velocity = {gyro.x, gyro.y, gyro.z};
            sample.imu_index = packet.imu_seq;
            sample.last_trig_seq = packet.last_trig_seq;
            const auto state = estimator_->update(sample);
            diag_.attitude_initialized = state.attitude.valid;
            diag_.mode = state.launch.phase == domain::LaunchPhase::launched
                ? AttitudeMode::dynamic_integration : AttitudeMode::static_calib;
            SyncAlignedPose pose;
            pose.time = sample.time;
            pose.launch_transition_time = state.launch.transition_time;
            pose.mode = diag_.mode;
            pose.status = AlignStatus::attitude_not_initialized;
            if (state.attitude.valid) {
                const auto& corrected = state.attitude.corrected_angular_velocity;
                const auto q = common::math::Quaternion::from_matrix(state.attitude.navigation_from_dart.matrix());
                const Vec3d gyro_unbiased{corrected.x, corrected.y, corrected.z};
                imu_.push({packet.imu_seq, q, gyro_unbiased, state.speed_mps.value,
                           diag_.mode, state.launch.transition_time.monotonic_ns});
                store_attitude(pose, q, gyro_unbiased, state.speed_mps.value, diag_.mode);
                wrote_pose = true;
            }
            // 时间和原始样本从首包即可发布，姿态有效性独立于采样时间。
            latest_pose_ = pose;
            trigger = trigs_.observe(packet, sample.time.monotonic_ns, cfg_, diag_);
        }
        if (wrote_pose) {
            imu_.updated.notify_all();
        }
        if (trigger != TrigSeqMap::Update::unchanged) {
            trigs_.updated.notify_all();
        }
        if (gap) {
            log("hard_sync: IMU sequence gap exceeded warning threshold");
        }
        if (saturation) {
            log("hard_sync: IMU gyro saturation threshold exceeded");
        }
        return true;
    }

    SyncAlignedPose align_camera_frame(const CameraTriggerEvent& event) noexcept override {
        CameraUpdate update;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            update = aligner_.align(event, trigs_, imu_, diag_, lock);
            update.pose.camera_dropped_frames = diag_.camera_dropped_frames;
            if (update.pose.status == AlignStatus::ok) {
                ++diag_.camera_frames_aligned;
            } else {
                ++diag_.camera_frames_failed;
            }
        }
        char message[256];
        if (update.dropped != 0) {
            std::snprintf(message, sizeof(message), "hard_sync: dropped %llu camera frame(s)",
                          static_cast<unsigned long long>(update.dropped));
            log(message);
        }
        if (update.latency_ready) {
            std::snprintf(message, sizeof(message), "hard_sync: 50-frame latency (ms) mean=%g stddev=%g min=%g max=%g",
                          update.latency_mean_ms, update.latency_stddev_ms, update.latency_min_ms,
                          update.latency_max_ms);
            log(message);
        }
        return update.pose;
    }

    void reset_to_static_calib() noexcept override {
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            estimator_->reset();
            diag_.attitude_initialized = false;
            diag_.mode = AttitudeMode::static_calib;
            imu_.clear();
            imu_sequence_.reset();
            last_sequence_.reset();
            latest_pose_.reset();
            trigs_.reset();
            aligner_.reset_round(diag_);
        }
        imu_.updated.notify_all();
        trigs_.updated.notify_all();
    }

    std::optional<SyncAlignedPose> latest_imu_pose() const noexcept override {
        const std::lock_guard<std::mutex> lock(mutex_);
        auto pose = latest_pose_;
        if (pose) pose->camera_dropped_frames = diag_.camera_dropped_frames;
        return pose;
    }

    Mat3d r_body_from_cam() const noexcept override { return r_body_from_cam_; }

    HardSyncDiagnostics diagnostics() const noexcept override {
        const std::lock_guard<std::mutex> lock(mutex_);
        return diag_;
    }

private:
    void log(const char* message) const noexcept {
        if (logger_) {
            try {
                logger_(message);
            } catch (...) {
            }
        }
    }

    const HardSyncConfig cfg_;
    const LogCallback logger_;
    const Mat3d r_body_from_cam_;
    mutable std::mutex mutex_;
    HardSyncDiagnostics diag_;
    TrigSeqMap trigs_;
    domain::AcquisitionSequence imu_sequence_;
    std::optional<std::uint64_t> last_sequence_;
    std::optional<SyncAlignedPose> latest_pose_;
    ImuSyncBuffer imu_;
    std::unique_ptr<ports::IFlightStateEstimator> estimator_;
    SyncAligner aligner_;
};

}  // namespace

std::unique_ptr<IHardSyncEngine> create_hard_sync_engine(
    const HardSyncConfig& config,
    std::unique_ptr<ports::IFlightStateEstimator> estimator,
    LogCallback logger) {
    if (config.trig_div == 0 || estimator == nullptr) {
        throw std::invalid_argument("hard sync requires a trigger divider and state estimator");
    }
    return std::make_unique<HardSyncEngine>(config, std::move(estimator), std::move(logger));
}

}  // namespace mosas::hard_sync
