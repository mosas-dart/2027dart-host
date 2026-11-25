/**
 * @file    body_vector_test_support.hpp
 * @brief   提供坐标系与向量相关测试的辅助函数。
 * @details 生成测试姿态和方向向量，供多个测试复用。
 */

#ifndef MOSAS_BODY_VECTOR_TEST_SUPPORT_HPP
#define MOSAS_BODY_VECTOR_TEST_SUPPORT_HPP

#include <mosas/domain/algorithm_results.hpp>
#include <mosas/common/math/rotation_matrix3.hpp>

#include <array>
#include <cmath>

namespace mosas::test {

/** @brief 构造 R_N_from_D=R_Y(-yaw) R_Z(pitch) R_X(roll) 的有效测试姿态。 */
inline domain::AttitudeState vector_test_attitude(double pitch = 0.0, double roll = 0.0,
                                                  double yaw = 0.0) {
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    domain::AttitudeState result;
    result.valid = true;
    result.pitch_rad.value = pitch;
    result.roll_rad.value = roll;
    result.navigation_from_dart =
        domain::Rotation3<domain::NavigationFrameTag, domain::DartFrameTag>(
            {cy * cp, -cy * sp * cr - sy * sr, cy * sp * sr - sy * cr, sp, cp * cr, -cp * sr,
             sy * cp, -sy * sp * cr + cy * sr, sy * sp * sr + cy * cr});
    return result;
}

/**
 * @brief 构造运行时类型的完整测试姿态矩阵。
 * @param pitch 俯仰角，单位 rad。
 * @param roll 滚转角，单位 rad。
 * @param yaw 航向角，单位 rad。
 * @return 从镖体系到导航系的旋转矩阵。
 */
inline common::math::RotationMatrix3 runtime_test_rotation(double pitch = 0.0, double roll = 0.0,
                                            double yaw = 0.0) {
    const auto attitude = vector_test_attitude(pitch, roll, yaw);
    const auto& m = attitude.navigation_from_dart.matrix();
    return {m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8]};
}

/** @brief 将同一导航系物理向量转换到给定测试姿态的镖体系。 */
inline std::array<double, 3> to_test_dart(const domain::AttitudeState &attitude,
                                          const std::array<double, 3> &value) {
    const auto &r = attitude.navigation_from_dart.matrix();
    return {r[0] * value[0] + r[3] * value[1] + r[6] * value[2],
            r[1] * value[0] + r[4] * value[1] + r[7] * value[2],
            r[2] * value[0] + r[5] * value[1] + r[8] * value[2]};
}

/** @brief 将镖体系结果转换回同一导航系，用于检验旋转一致性。 */
inline std::array<double, 3> to_test_navigation(const domain::AttitudeState &attitude,
                                                const std::array<double, 3> &value) {
    const auto &r = attitude.navigation_from_dart.matrix();
    return {r[0] * value[0] + r[1] * value[1] + r[2] * value[2],
            r[3] * value[0] + r[4] * value[1] + r[5] * value[2],
            r[6] * value[0] + r[7] * value[1] + r[8] * value[2]};
}

/**
 * @brief 将测试方向单位化为镖体系 LOS 观测，不经过角度表示。
 * @param direction 相机光心指向目标的镖体系非零有限方向。
 * @return 单位方向观测；退化或非有限输入返回无效观测。
 */
inline domain::DartLineOfSight test_dart_los(const std::array<double, 3>& direction) {
    const double norm = std::hypot(std::hypot(direction[0], direction[1]), direction[2]);
    if (!std::isfinite(norm) || norm < 1e-12) return {};
    return {true, {direction[0] / norm, direction[1] / norm, direction[2] / norm}};
}

/**
 * @brief 仅为角运动测试生成镖体系单位方向。
 * @param elevation 仰角，单位 rad。
 * @param azimuth 方位角，单位 rad。
 * @return 对应角运动的单位方向观测。
 */
inline domain::DartLineOfSight test_dart_los_from_angles(double elevation, double azimuth) {
    return {true, {std::cos(elevation) * std::cos(azimuth), std::sin(elevation),
                   std::cos(elevation) * std::sin(azimuth)}};
}

} // namespace mosas::test
#endif
