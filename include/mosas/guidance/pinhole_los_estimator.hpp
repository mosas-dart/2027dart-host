/**
 * @file    pinhole_los_estimator.hpp
 * @brief   声明针孔相机模型的视线估计器。
 * @details 实现视线估计端口，将图像观测表示为视线估计结果。
 */

#ifndef MOSAS_GUIDANCE_PINHOLE_LOS_ESTIMATOR_HPP
#define MOSAS_GUIDANCE_PINHOLE_LOS_ESTIMATOR_HPP

#include <mosas/ports/los_estimator.hpp>

namespace mosas::guidance {

/** @brief 单点去畸变、针孔反投影及安装旋转，直接生成镖体系单位视线。 */
class PinholeLosEstimator final : public ports::ILosEstimator {
public:
    /**
     * @brief 将原始目标像素去畸变、反投影、旋转并单位化为镖体系方向。
     * @param observation 目标检测；像素 u 向右、v 向下。
     * @param intrinsics 原始图像的有限内参及 Brown–Conrady 系数，fx 和 fy 必须为正。
     * @param dart_from_camera 相机系至镖体系的 SO(3) 安装旋转。
     * @return 相机光心指向目标的单位向量；无效输入、去畸变不收敛或数值异常时 valid=false。
     * @note 相机系和镖体系均采用 X 前、Y 上、Z 右；不平移视线起点。
     */
    domain::DartLineOfSight estimate(
        const domain::VisionDetection& observation,
        const domain::CameraIntrinsics& intrinsics,
        const domain::Rotation3<domain::DartFrameTag,
                                domain::CameraFrameTag>& dart_from_camera) override;
};

}  // namespace mosas::guidance

#endif  // MOSAS_GUIDANCE_PINHOLE_LOS_ESTIMATOR_HPP
