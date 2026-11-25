#include <mosas/guidance/pinhole_los_estimator.hpp>

#include "rotation_validation.hpp"

#include <algorithm>
#include <cmath>

namespace mosas::guidance {

domain::DartLineOfSight PinholeLosEstimator::estimate(
    const domain::VisionDetection& observation,
    const domain::CameraIntrinsics& intrinsics,
    const domain::Rotation3<domain::DartFrameTag,
                            domain::CameraFrameTag>& dart_from_camera) {
    const auto& target = observation.observation;
    const auto& k = intrinsics;
    if (!target.valid || !std::isfinite(target.center.u) || !std::isfinite(target.center.v) ||
        !std::isfinite(k.fx) || !std::isfinite(k.fy) ||
        !std::isfinite(k.cx) || !std::isfinite(k.cy) || k.fx <= 0.0 || k.fy <= 0.0 ||
        !detail::valid_rotation(dart_from_camera.matrix())) {
        return {};
    }

    const auto& d = k.distortion;
    if (!std::all_of(d.begin(), d.end(), [](double c) { return std::isfinite(c); })) {
        return {};
    }
    const double xd = (target.center.u - k.cx) / k.fx;
    const double yd = (target.center.v - k.cy) / k.fy;
    if (!std::isfinite(xd) || !std::isfinite(yd)) return {};
    double x = xd;
    double y = yd;
    if (std::any_of(d.begin(), d.end(), [](double c) { return c != 0.0; })) {
        // 在原始像素坐标约定下反解 Brown–Conrady 模型；重投影残差确保不输出未收敛方向。
        bool converged = false;
        for (int iteration = 0; iteration < 50; ++iteration) {
            const double r2 = x * x + y * y;
            const double radial = 1.0 + r2 * (d[0] + r2 * (d[1] + r2 * d[4]));
            const double tx = 2.0 * d[2] * x * y + d[3] * (r2 + 2.0 * x * x);
            const double ty = d[2] * (r2 + 2.0 * y * y) + 2.0 * d[3] * x * y;
            if (!std::isfinite(radial) || radial <= 0.0 ||
                !std::isfinite(tx) || !std::isfinite(ty)) return {};
            if (std::hypot(x * radial + tx - xd, y * radial + ty - yd) <= 1e-12) {
                converged = true;
                break;
            }
            x = (xd - tx) / radial;
            y = (yd - ty) / radial;
        }
        if (!converged) return {};
    }
    // 像素 v 向下，而项目相机 Y 轴向上；X 是光轴，Z 向右。安装旋转在去畸变后应用。
    const domain::Vector3<domain::CameraFrameTag, domain::Dimensionless> camera_direction{
        1.0, -y, x};
    const auto direction = dart_from_camera.apply(camera_direction);
    const double norm = std::hypot(std::hypot(direction.x, direction.y), direction.z);
    if (!std::isfinite(norm) || norm < 1e-12) return {};
    return {true, {direction.x / norm, direction.y / norm, direction.z / norm}};
}

}  // namespace mosas::guidance
