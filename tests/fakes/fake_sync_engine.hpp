/** @file fake_sync_engine.hpp @brief 显式注入的运行时测试同步替身。 */
#ifndef MOSAS_TEST_FAKE_SYNC_ENGINE_HPP
#define MOSAS_TEST_FAKE_SYNC_ENGINE_HPP
#include "../command_output_test_support.hpp"
#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/ports/flight_state_estimator.hpp>
#include <algorithm>
#include <deque>
#include <mutex>

namespace mosas::test {
/** @brief 测试中接收时刻即预置采样时刻；不在生产接口上增加采样时间。 */
class EstimatorSyncEngine final : public hard_sync::IHardSyncEngine {
public:
    EstimatorSyncEngine(std::unique_ptr<ports::IFlightStateEstimator> estimator, std::size_t capacity)
        : estimator_(std::move(estimator)), capacity_(capacity) {}
    bool on_imu_packet(const hard_sync::ImuSyncPacket& packet) noexcept override {
        domain::ImuKinematicSample sample;
        sample.time=command_test_time(static_cast<std::int64_t>(std::llround(packet.host_rx_ms*1e6)));
        sample.acceleration={packet.acc_mps2[0],packet.acc_mps2[1],packet.acc_mps2[2]};
        sample.angular_velocity={packet.gyro_rad_s[0],packet.gyro_rad_s[1],packet.gyro_rad_s[2]};
        sample.imu_index=packet.imu_seq;sample.last_trig_seq=packet.last_trig_seq;
        std::lock_guard<std::mutex> lock(mutex_);
        auto snapshot=estimator_->update(sample);
        snapshot.time=sample.time;snapshot.imu_sample=sample;
        history_.push_back(snapshot);
        if(history_.size()>capacity_)history_.pop_front();
        return true;
    }
    hard_sync::SyncAlignedPose align_camera_frame(const hard_sync::CameraTriggerEvent& event) noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        hard_sync::SyncAlignedPose invalid;invalid.time=command_test_time(event.exposure_start_ns);
        if(history_.empty()){
            invalid.status=hard_sync::AlignStatus::attitude_not_initialized;return invalid;
        }
        if(event.exposure_start_ns<history_.front().time.monotonic_ns||
           event.exposure_start_ns>history_.back().time.monotonic_ns){
            invalid.status=hard_sync::AlignStatus::imu_ring_out_of_range_or_timeout;return invalid;
        }
        auto it=std::lower_bound(history_.begin(),history_.end(),event.exposure_start_ns,
            [](const auto& s,auto t){return s.time.monotonic_ns<t;});
        if(it->time.monotonic_ns==event.exposure_start_ns)return pose(*it);
        const auto& a=*(it-1);const auto& b=*it;
        if(!a.attitude.valid||!b.attitude.valid||a.launch.phase!=b.launch.phase){
            invalid.status=hard_sync::AlignStatus::attitude_not_initialized;return invalid;
        }
        const double alpha=static_cast<double>(event.exposure_start_ns-a.time.monotonic_ns)/
            (b.time.monotonic_ns-a.time.monotonic_ns);
        auto result=pose(b);result.time=invalid.time;
        result.speed_mps=a.speed_mps.value+alpha*(b.speed_mps.value-a.speed_mps.value);
        result.gyro_unbiased_rad_s={
            a.attitude.corrected_angular_velocity.x+alpha*(b.attitude.corrected_angular_velocity.x-a.attitude.corrected_angular_velocity.x),
            a.attitude.corrected_angular_velocity.y+alpha*(b.attitude.corrected_angular_velocity.y-a.attitude.corrected_angular_velocity.y),
            a.attitude.corrected_angular_velocity.z+alpha*(b.attitude.corrected_angular_velocity.z-a.attitude.corrected_angular_velocity.z)};
        if(alpha<0.5)result.r_w_from_b=a.attitude.navigation_from_dart.matrix();
        return result;
    }
    void reset_to_static_calib() noexcept override {std::lock_guard<std::mutex> lock(mutex_);estimator_->reset();history_.clear();}
    std::optional<hard_sync::SyncAlignedPose> latest_imu_pose() const noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);if(history_.empty())return {};return pose(history_.back());
    }
    hard_sync::Mat3d r_body_from_cam() const noexcept override {return {1,0,0,0,1,0,0,0,1};}
    hard_sync::HardSyncDiagnostics diagnostics() const noexcept override {return {};}
private:
    static hard_sync::SyncAlignedPose pose(const domain::FlightStateSnapshot& snapshot) {
        hard_sync::SyncAlignedPose result;result.time=snapshot.time;
        result.r_w_from_b=snapshot.attitude.navigation_from_dart.matrix();
        const auto& rate=snapshot.attitude.corrected_angular_velocity;
        result.gyro_unbiased_rad_s={rate.x,rate.y,rate.z};result.speed_mps=snapshot.speed_mps.value;
        result.launch_transition_time=snapshot.launch.transition_time;
        result.mode=snapshot.launch.phase==domain::LaunchPhase::launched&&
                    snapshot.launch.transition_time.is_valid()&&
                    snapshot.time.monotonic_ns>=snapshot.launch.transition_time.monotonic_ns
            ?hard_sync::AttitudeMode::dynamic_integration:hard_sync::AttitudeMode::static_calib;
        result.status=snapshot.attitude.valid?hard_sync::AlignStatus::ok:hard_sync::AlignStatus::attitude_not_initialized;
        return result;
    }
    std::unique_ptr<ports::IFlightStateEstimator> estimator_;
    std::size_t capacity_;
    mutable std::mutex mutex_;
    std::deque<domain::FlightStateSnapshot> history_;
};
} // namespace mosas::test
#endif
