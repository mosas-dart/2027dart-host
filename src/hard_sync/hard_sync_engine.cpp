#include <mosas/hard_sync/hard_sync_engine.hpp>
#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/hard_sync/hard_sync_math.hpp>
#include <mosas/domain/sequence_time.hpp>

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
#include <vector>

namespace mosas::hard_sync {
namespace {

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
    Quatd q;
    Vec3d gyro;
    double speed_mps = 0.0;
    AttitudeMode mode = AttitudeMode::static_calib;
    domain::SensorTime time{};
    std::int64_t launch_transition_time_ns = -1;
};

void store_attitude(SyncAlignedPose& pose, const Quatd& q, const Vec3d& gyro,
                    double speed_mps, AttitudeMode mode) noexcept {
    pose.q_w_from_b = q;
    pose.r_w_from_b = math::to_matrix(q);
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

    void rewrite(const PoseSample& sample) noexcept {
        const auto i = lower_bound(sample.imu_seq);
        if (i < size_ && seq_diff(at(i).imu_seq, sample.imu_seq) == 0) {
            at(i) = sample;
        }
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
    enum class Update { unchanged, advanced, standby };
    std::condition_variable updated;

    /** @brief 清除采集会话的触发映射，并推进等待者检查的代际。 */
    void reset() noexcept {
        available_ = false;
        records_.fill({});
        last_raw_ = 0;
        unwrapped_ = 0;
        ++generation_;
    }

    Update observe(const ImuSyncPacket& packet, const HardSyncConfig& cfg,
                   HardSyncDiagnostics& diag) noexcept {
        available_ = packet.last_trig_seq.has_value();
        if (!available_) {
            records_.fill({});
            last_raw_ = 0;
            unwrapped_ = 0;
            ++generation_;
            return Update::standby;
        }
        const auto raw = *packet.last_trig_seq;
        if (raw == last_raw_) {
            return Update::unchanged;
        }
        if (raw == 0) {
            records_.fill({});
            last_raw_ = 0;
            unwrapped_ = 0;
            ++generation_;
            ++diag.auto_reset_count;
            return Update::standby;
        }
        const std::uint32_t phase = packet.imu_seq % cfg.trig_div;
        if (last_raw_ == 0 && (cfg.enable_first_frame_check || cfg.enable_latency_profiling)) {
            first_host_ms_ = packet.host_rx_ms - static_cast<double>(phase) -
                             static_cast<double>(raw - 1) * cfg.trig_div;
        }
        const std::uint64_t advance = raw > last_raw_ ? raw - last_raw_ : 65535U - last_raw_ + raw;
        unwrapped_ += advance;
        last_raw_ = raw;
        const std::uint32_t edge = packet.imu_seq - phase;
        const auto count = std::min<std::uint64_t>(advance, cfg.max_trig_backfill);
        for (auto remaining = count; remaining != 0; --remaining) {
            const auto j = remaining - 1;
            const auto trig = unwrapped_ - j;
            const auto back_ms = phase + static_cast<std::uint32_t>(j) * cfg.trig_div;
            records_[trig % records_.size()] = {
                trig, edge - static_cast<std::uint32_t>(j) * cfg.trig_div,
                packet.sample_time.monotonic_ns - static_cast<std::int64_t>(back_ms) * 1'000'000};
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

    bool available() const noexcept { return available_; }
    bool active() const noexcept { return last_raw_ != 0; }
    double first_host_ms() const noexcept { return first_host_ms_; }
    std::uint64_t generation() const noexcept { return generation_; }

private:
    bool available_ = false;
    std::array<Record, 64> records_{};
    std::uint16_t last_raw_ = 0;
    std::uint64_t unwrapped_ = 0;
    std::uint64_t generation_ = 0;
    double first_host_ms_ = 0.0;
};

struct ImuUpdate {
    bool gap = false;
    bool saturation = false;
    bool wrote_pose = false;
};

class AttitudeEstimator {
public:
    explicit AttitudeEstimator(const HardSyncConfig& cfg)
        : cfg_(cfg), stationary_(cfg.stationary_window_size), pre_(cfg.pre_motion_buffer_size) {}

    void reset(HardSyncDiagnostics& diag) noexcept {
        stat_next_ = stat_size_ = pre_next_ = pre_size_ = 0;
        gyro_sum_ = acc_sum_ = bias_ = {};
        q_ = {};
        speed_mps_ = 0.0;
        previous_.reset();
        previous_high_ = false;
        launch_transition_time_ns_ = -1;
        diag.attitude_initialized = false;
        diag.mode = AttitudeMode::static_calib;
    }

    ImuUpdate update(std::uint32_t seq, const Vec3d& gyro, const Vec3d& acc,
                     const domain::SensorTime& time,
                     ImuSyncBuffer& imu, HardSyncDiagnostics& diag) noexcept {
        const ImuKinSample curr{seq, gyro, acc, time};
        const auto d_seq = previous_ ? valid_step(*previous_, curr) : 0U;
        ImuUpdate result;
        result.gap = previous_.has_value() && d_seq == 0;
        result.saturation = std::max({std::abs(gyro.x), std::abs(gyro.y), std::abs(gyro.z)}) >
                            cfg_.gyro_saturation_rad_s;
        diag.imu_gap_warnings += result.gap;
        diag.gyro_saturation_warnings += result.saturation;

        if (diag.mode == AttitudeMode::static_calib) {
            speed_mps_ = 0.0;
            push_pre(curr);
            const double acc_norm = std::hypot(acc.x, acc.y, acc.z);
            if (acc_norm >= cfg_.stationary_acc_min_mps2 && acc_norm <= cfg_.stationary_acc_max_mps2 &&
                std::hypot(gyro.x, gyro.y, gyro.z) < cfg_.stationary_gyro_max_rad_s) {
                calibrate(gyro, acc);
                diag.attitude_initialized = true;
            }
            const double motion_acc = cfg_.use_axial_x_for_motion_start ? acc.x : acc_norm;
            const bool high = motion_acc > cfg_.motion_start_acc_threshold_mps2;
            if (high && previous_high_ && diag.attitude_initialized) {
                diag.mode = AttitudeMode::dynamic_integration;
                launch_transition_time_ns_ = time.monotonic_ns;
                replay(imu);
            }
            previous_high_ = high;
        } else if (d_seq != 0) {
            integrate(*previous_, curr, d_seq);
        }
        previous_ = curr;
        if (diag.attitude_initialized) {
            imu.push({seq, q_, gyro - bias_, speed_mps_, diag.mode, time,
                      launch_transition_time_ns_});
            result.wrote_pose = true;
        }
        return result;
    }

private:
    struct ImuKinSample {
        std::uint32_t seq = 0;
        Vec3d gyro;
        Vec3d acc;
        domain::SensorTime time;
    };
    struct StaticSample {
        Vec3d gyro;
        Vec3d acc;
    };

    std::uint32_t valid_step(const ImuKinSample& prev, const ImuKinSample& curr) const noexcept {
        const std::uint32_t d_seq = curr.seq - prev.seq;
        return seq_diff(curr.seq, prev.seq) > 0 && d_seq <= cfg_.max_seq_gap ? d_seq : 0U;
    }

    void integrate(const ImuKinSample& prev, const ImuKinSample& curr, std::uint32_t d_seq) noexcept {
        const double dt = static_cast<double>(d_seq) * cfg_.imu_period_s;
        const Vec3d mid_gyro = (prev.gyro + curr.gyro) * 0.5 - bias_;
        q_ = math::normalize(math::multiply(q_, math::rotation_vector(mid_gyro * dt)));

        const Mat3d r = math::to_matrix(q_);
        const double pitch = std::atan2(r[3], std::hypot(r[0], r[6]));
        const double mid_acc_x = (prev.acc.x + curr.acc.x) * 0.5;
        speed_mps_ += (mid_acc_x - cfg_.gravity_mps2 * std::sin(pitch)) * dt;
    }

    void calibrate(const Vec3d& gyro, const Vec3d& acc) noexcept {
        auto& slot = stationary_[stat_next_];
        if (stat_size_ == stationary_.size()) {
            gyro_sum_ = gyro_sum_ - slot.gyro;
            acc_sum_ = acc_sum_ - slot.acc;
        } else {
            ++stat_size_;
        }
        slot = {gyro, acc};
        stat_next_ = (stat_next_ + 1) % stationary_.size();
        gyro_sum_ = gyro_sum_ + gyro;
        acc_sum_ = acc_sum_ + acc;
        const double inv_size = 1.0 / static_cast<double>(stat_size_);
        bias_ = gyro_sum_ * inv_size;
        const Vec3d mean = acc_sum_ * inv_size;
        q_ = math::from_euler(std::atan2(-mean.z, mean.y),
                              std::atan2(mean.x, std::hypot(mean.y, mean.z)), 0.0);
    }

    void push_pre(const ImuKinSample& sample) noexcept {
        pre_[pre_next_] = sample;
        pre_next_ = (pre_next_ + 1) % pre_.size();
        pre_size_ = std::min(pre_size_ + 1, pre_.size());
    }

    const ImuKinSample& before_current(std::size_t back) const noexcept {
        return pre_[(pre_next_ + pre_.size() - 1 - back) % pre_.size()];
    }

    void replay(ImuSyncBuffer& imu) noexcept {
        auto back = std::min(cfg_.motion_backtrack_frames, pre_size_ - 1);
        speed_mps_ = cfg_.launch_speed_mps;
        for (; back != 0; --back) {
            const auto& a = before_current(back);
            const auto& b = before_current(back - 1);
            imu.rewrite({a.seq, q_, a.gyro - bias_, speed_mps_, AttitudeMode::dynamic_integration,
                         a.time, launch_transition_time_ns_});
            if (const auto d_seq = valid_step(a, b); d_seq != 0) {
                integrate(a, b, d_seq);
            }
        }
    }

    const HardSyncConfig& cfg_;
    std::vector<StaticSample> stationary_;
    std::vector<ImuKinSample> pre_;
    std::size_t stat_next_ = 0;
    std::size_t stat_size_ = 0;
    std::size_t pre_next_ = 0;
    std::size_t pre_size_ = 0;
    Vec3d gyro_sum_;
    Vec3d acc_sum_;
    Vec3d bias_;
    Quatd q_;
    double speed_mps_ = 0.0;
    std::optional<ImuKinSample> previous_;
    bool previous_high_ = false;
    std::int64_t launch_transition_time_ns_ = -1;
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
        latency_count_ = 0;
    }

    /** @brief 重启采集时清除 SDK 锚点；单纯停触发不改变已发布的时间轴。 */
    void reset(HardSyncDiagnostics& diag) noexcept {
        reset_round(diag);
        baseline_offset_ns_.reset();
    }

    /** @param sequence_time_ns 内部序号时钟时间。 @return SDK 基线上的时间；未锚定或越界时无效。 */
    domain::SensorTime time_at(std::int64_t sequence_time_ns) const noexcept {
        if (!baseline_offset_ns_) return {};
        const auto timestamp_ns = *baseline_offset_ns_ + sequence_time_ns;
        if (timestamp_ns < 0 || timestamp_ns > std::numeric_limits<std::int64_t>::max()) return {};
        return {static_cast<std::int64_t>(timestamp_ns), -1, -1,
                domain::ClockDomain::monotonic, domain::TimestampSource::hardware_sync,
                domain::TimestampQuality::estimated};
    }

    CameraUpdate align(const CameraTriggerEvent& event, TrigSeqMap& trigs, ImuSyncBuffer& imu,
                       HardSyncDiagnostics& diag, std::unique_lock<std::mutex>& lock) noexcept {
        CameraUpdate update;
        auto& pose = update.pose;
        if (!trigs.available()) {
            pose.status = AlignStatus::trigger_metadata_unavailable;
            return update;
        }
        if (!baseline_offset_ns_ && !event.capture_time.is_valid()) return update;
        const double offset = (static_cast<double>(event.exposure_us) * 1e-3) * 0.5 + cfg_.dt_cal_ms;
        const double whole = std::floor(offset);
        const bool host_time_used = cfg_.enable_latency_profiling ||
                                    (!diag.sync_locked && cfg_.enable_first_frame_check);
        if ((host_time_used && (!std::isfinite(event.host_rx_ms) || event.host_rx_ms < 0.0 ||
                                (trigs.active() && (!std::isfinite(trigs.first_host_ms()) ||
                                                    trigs.first_host_ms() < 0.0)))) ||
            whole < std::numeric_limits<std::int32_t>::min() ||
            whole > std::numeric_limits<std::int32_t>::max()) {
            return update;
        }
        const auto whole_ms = static_cast<std::int32_t>(whole);
        const double frac_ms = offset - whole;
        const auto raw = event.hw_frame_cnt_is_16bit ? event.hw_frame_cnt & 0xffffU : event.hw_frame_cnt;

        if (!diag.sync_locked) {
            if (!trigs.active()) {
                pose.status = AlignStatus::discarded_pre_trigger_dirty_frame;
                return update;
            }
            if (!lock_first(event, raw, trigs, diag, pose)) {
                return update;
            }
        } else {
            const std::uint32_t delta = raw - static_cast<std::uint32_t>(hw_count_);
            const std::uint32_t advance = event.hw_frame_cnt_is_16bit ? delta & 0xffffU : delta;
            hw_count_ += advance;
            if (advance > 1) {
                update.dropped = advance - 1;
                diag.camera_dropped_frames += update.dropped;
            }
        }

        pose.matched_trig_seq = hw_count_ + static_cast<std::uint64_t>(diag.seq_offset);
        if (cfg_.enable_latency_profiling) {
            const double ref = trigs.first_host_ms() + static_cast<double>(pose.matched_trig_seq - 1) * cfg_.trig_div;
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
        // 触发沿与曝光开始重合；锚点只取首个成功匹配且曝光时间有效的 SDK 帧。
        const auto baseline_offset_ns = baseline_offset_ns_ ? *baseline_offset_ns_
            : static_cast<long double>(event.capture_time.monotonic_ns) - edge->timestamp_ns;
        const auto target_ns = baseline_offset_ns + edge->timestamp_ns + offset * 1e6L;
        if (target_ns < 0 || target_ns > std::numeric_limits<std::int64_t>::max()) {
            return update;
        }
        baseline_offset_ns_ = baseline_offset_ns;
        pose.time = {static_cast<std::int64_t>(std::round(target_ns)), -1, -1,
                     domain::ClockDomain::monotonic, domain::TimestampSource::hardware_sync,
                     domain::TimestampQuality::estimated};
        const std::uint32_t lo = edge->imu + static_cast<std::uint32_t>(whole_ms);
        const std::uint32_t hi = frac_ms > 1e-9 ? lo + 1U : lo;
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
        const double rel = seq_diff(lo, a.imu_seq) + frac_ms;
        const double span = seq_diff(b.imu_seq, a.imu_seq);
        const double alpha = span > 0.0 ? std::clamp(rel / span, 0.0, 1.0) : 0.0;
        store_attitude(pose, math::slerp(a.q, b.q, alpha),
                       a.gyro + (b.gyro - a.gyro) * alpha,
                       a.speed_mps + (b.speed_mps - a.speed_mps) * alpha,
                       a.mode);
        pose.launch_transition_time_ns = b.launch_transition_time_ns >= 0
            ? time_at(b.launch_transition_time_ns).monotonic_ns : -1;
        pose.mode = pose.launch_transition_time_ns >= 0 &&
                    pose.time.monotonic_ns >= pose.launch_transition_time_ns
                        ? AttitudeMode::dynamic_integration : AttitudeMode::static_calib;
        return update;
    }

private:
    bool lock_first(const CameraTriggerEvent& event, std::uint32_t raw, const TrigSeqMap& trigs,
                    HardSyncDiagnostics& diag, SyncAlignedPose& pose) noexcept {
        std::int64_t missed = 0;
        if (cfg_.enable_first_frame_check) {
            const double pulses = ((event.host_rx_ms - trigs.first_host_ms()) - cfg_.t_net_ms) / cfg_.trig_div;
            if (pulses >= 0.5) {
                if (pulses >= 0x1p63 || (missed = std::llround(pulses)) > cfg_.max_first_frame_missed) {
                    pose.status = AlignStatus::first_frame_missed_out_of_range;
                    return false;
                }
                pose.first_frame_healed = true;
                pose.healed_missed_pulses = missed;
            }
        }
        hw_count_ = raw;
        diag.seq_offset = 1 + missed - static_cast<std::int64_t>(raw);
        diag.sync_locked = true;
        return true;
    }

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
    std::optional<long double> baseline_offset_ns_;
    std::uint64_t hw_count_ = 0;
    std::array<double, 50> latency_{};
    std::size_t latency_count_ = 0;
};

class HardSyncEngine final : public IHardSyncEngine {
public:
    explicit HardSyncEngine(const HardSyncConfig& config, LogCallback logger)
        : cfg_(config),
          logger_(std::move(logger)),
          r_body_from_cam_(math::to_matrix(math::from_euler(
              cfg_.cam_to_body_roll_rad, cfg_.cam_to_body_pitch_rad, cfg_.cam_to_body_yaw_rad))),
          attitude_(cfg_),
          aligner_(cfg_) {}

    void on_imu_packet(const ImuSyncPacket& packet) noexcept override {
        const Vec3d gyro{packet.gyro_rad_s[0], packet.gyro_rad_s[1], packet.gyro_rad_s[2]};
        const Vec3d acc{packet.acc_mps2[0], packet.acc_mps2[1], packet.acc_mps2[2]};
        ImuUpdate sample;
        TrigSeqMap::Update trigger;
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            ++diag_.imu_packets_total;
            const auto sequence = imu_sequence_.push(packet.imu_seq);
            if (!sequence || *sequence > static_cast<std::uint64_t>(
                    std::numeric_limits<std::int64_t>::max() / 1'000'000)) {
                ++diag_.imu_gap_warnings;
                return;
            }
            // 内部只按设备序号计时；SDK 首帧到来前不依赖任何串口采样时间估算。
            auto timed_packet = packet;
            timed_packet.sample_time.monotonic_ns = static_cast<std::int64_t>(*sequence) * 1'000'000;
            if (finite(gyro) && finite(acc)) {
                sample = attitude_.update(packet.imu_seq, gyro, acc, timed_packet.sample_time, imu_, diag_);
            }
            trigger = trigs_.observe(timed_packet, cfg_, diag_);
            if (trigger == TrigSeqMap::Update::standby) {
                aligner_.reset_round(diag_);
            }
        }
        if (sample.wrote_pose || trigger == TrigSeqMap::Update::standby) {
            imu_.updated.notify_all();
        }
        if (trigger != TrigSeqMap::Update::unchanged) {
            trigs_.updated.notify_all();
        }
        if (sample.gap) {
            log("hard_sync: invalid IMU sequence gap; skipped integration");
        }
        if (sample.saturation) {
            log("hard_sync: IMU gyro saturation threshold exceeded");
        }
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
        if (update.pose.first_frame_healed) {
            std::snprintf(message, sizeof(message), "hard_sync: first camera frame missed %lld pulse(s); offset healed",
                          static_cast<long long>(update.pose.healed_missed_pulses));
            log(message);
        }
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
            attitude_.reset(diag_);
            imu_.clear();
            imu_sequence_.reset();
            trigs_.reset();
            aligner_.reset(diag_);
        }
        imu_.updated.notify_all();
        trigs_.updated.notify_all();
    }

    std::optional<SyncAlignedPose> latest_imu_pose() const noexcept override {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (imu_.empty()) {
            return std::nullopt;
        }
        const auto& sample = imu_.newest();
        SyncAlignedPose pose;
        pose.time = aligner_.time_at(sample.time.monotonic_ns);
        if (!pose.time.is_valid()) return std::nullopt;
        pose.launch_transition_time_ns = sample.launch_transition_time_ns >= 0
            ? aligner_.time_at(sample.launch_transition_time_ns).monotonic_ns : -1;
        pose.camera_dropped_frames = diag_.camera_dropped_frames;
        store_attitude(pose, sample.q, sample.gyro, sample.speed_mps, sample.mode);
        if (!diag_.attitude_initialized) {
            pose.status = AlignStatus::attitude_not_initialized;
        }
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
    ImuSyncBuffer imu_;
    AttitudeEstimator attitude_;
    SyncAligner aligner_;
};

}  // namespace

std::unique_ptr<IHardSyncEngine> create_hard_sync_engine(
    const HardSyncConfig& config,
    LogCallback logger) {
    if (config.trig_div == 0 || config.imu_period_s <= 0.0 ||
        config.stationary_window_size == 0 || config.pre_motion_buffer_size == 0 ||
        config.launch_speed_mps < 0.0 || !std::isfinite(config.launch_speed_mps)) {
        throw std::invalid_argument("invalid hard sync configuration");
    }
    return std::make_unique<HardSyncEngine>(config, std::move(logger));
}

}  // namespace mosas::hard_sync
