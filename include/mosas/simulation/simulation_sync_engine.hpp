/** @file simulation_sync_engine.hpp @brief 会话时间上的软件估计与图像插值适配。 */
#ifndef MOSAS_SIMULATION_SYNC_ENGINE_HPP
#define MOSAS_SIMULATION_SYNC_ENGINE_HPP
#include <mosas/hard_sync/hard_sync_interface.hpp>
#include <mosas/ports/flight_state_estimator.hpp>
#include <mosas/simulation/simulation_session.hpp>
#include <deque>
#include <mutex>

namespace mosas::adapters {
/** @brief 仅仿真组装使用；原始会话时间通过 session 内的序号关联查询。 */
class SimulationSyncEngine final : public hard_sync::IHardSyncEngine {
public:
    /** @param session 输入序号所属的一次性会话。
     * @param estimator 仿真用软件估计器，单线程更新。
     * @param body_from_camera 相机到镖体旋转。
     */
    SimulationSyncEngine(std::shared_ptr<SimulationSession> session,
                         std::unique_ptr<ports::IFlightStateEstimator> estimator,
                         hard_sync::Mat3d body_from_camera);
    /** @brief 消费刚从同一 session 交付的 IMU 序号，按原始会话时间更新软件估计。 */
    bool on_imu_packet(const hard_sync::ImuSyncPacket& packet) noexcept override;
    /** @brief 查询本地帧号的会话时间并插值；关联淘汰或历史不足时返回明确失败状态。 */
    hard_sync::SyncAlignedPose align_camera_frame(const hard_sync::CameraTriggerEvent& event) noexcept override;
    void reset_to_static_calib() noexcept override;
    std::optional<hard_sync::SyncAlignedPose> latest_imu_pose() const noexcept override;
    hard_sync::Mat3d r_body_from_cam() const noexcept override;
    hard_sync::HardSyncDiagnostics diagnostics() const noexcept override;
private:
    static hard_sync::SyncAlignedPose snapshot_to_pose(const domain::FlightStateSnapshot& snapshot) noexcept;
    std::shared_ptr<SimulationSession> session_;
    std::unique_ptr<ports::IFlightStateEstimator> estimator_;
    hard_sync::Mat3d body_from_camera_;
    mutable std::mutex mutex_;
    std::deque<domain::FlightStateSnapshot> history_;
};
} // namespace mosas::adapters
#endif
