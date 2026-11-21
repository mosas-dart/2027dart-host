/**
 * @file    hard_sync_math.hpp
 * @brief   提供硬同步模块使用的数学辅助函数。
 * @details 集中实现向量和四元数运算。
 */

#ifndef MOSAS_HARD_SYNC_HARD_SYNC_MATH_HPP
#define MOSAS_HARD_SYNC_HARD_SYNC_MATH_HPP

#include <mosas/hard_sync/hard_sync_interface.hpp>

#include <algorithm>
#include <cmath>

namespace mosas::hard_sync::math {

/**
 * @brief 计算两个四元数的乘积。
 * @param a 左操作数四元数。
 * @param b 右操作数四元数。
 * @return 旋转复合四元数 a * b。
 */
inline Quatd multiply(const Quatd& a, const Quatd& b) noexcept {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

/**
 * @brief 计算两个四元数的点积。
 */
inline double dot(const Quatd& a, const Quatd& b) noexcept {
    return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

/**
 * @brief 将四元数归一化为单位四元数。
 */
inline Quatd normalize(const Quatd& q) noexcept {
    const double inv = 1.0 / std::sqrt(dot(q, q));
    return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

/**
 * @brief 将等效旋转矢量转换为单位四元数。
 * @param dtheta 旋转矢量增量（弧度）。
 * @return 对应的单位旋转四元数；角度小于 1e-6 时使用一阶近似。
 */
inline Quatd rotation_vector(const Vec3d& dtheta) noexcept {
    const double angle = std::hypot(dtheta.x, dtheta.y, dtheta.z);
    if (angle < 1e-6) {
        return {1.0, 0.5 * dtheta.x, 0.5 * dtheta.y, 0.5 * dtheta.z};
    }
    const double scale = std::sin(0.5 * angle) / angle;
    return {std::cos(0.5 * angle), dtheta.x * scale, dtheta.y * scale, dtheta.z * scale};
}

/**
 * @brief 四元数最短路径球面线性插值 (SLERP)。
 * @param a 起始四元数。
 * @param b 终止四元数。
 * @param alpha 插值系数 [0, 1]。
 * @return 插值单位四元数。
 */
inline Quatd slerp(const Quatd& a, Quatd b, double alpha) noexcept {
    double cosine = dot(a, b);
    if (cosine < 0.0) {
        cosine = -cosine;
        b = {-b.w, -b.x, -b.y, -b.z};
    }
    if (cosine > 1.0 - 1e-12) {
        return normalize({a.w + alpha * (b.w - a.w), a.x + alpha * (b.x - a.x),
                          a.y + alpha * (b.y - a.y), a.z + alpha * (b.z - a.z)});
    }
    const double angle = std::acos(cosine);
    const double wa = std::sin((1.0 - alpha) * angle) / std::sin(angle);
    const double wb = std::sin(alpha * angle) / std::sin(angle);
    return normalize({wa * a.w + wb * b.w, wa * a.x + wb * b.x,
                      wa * a.y + wb * b.y, wa * a.z + wb * b.z});
}

/**
 * @brief 按 R_Y(-yaw) * R_Z(pitch) * R_X(roll) 构造主动旋转四元数。
 * @param roll 滚转角（绕 X，弧度）。
 * @param pitch 俯仰角（绕 Z，弧度）。
 * @param yaw 偏航角（绕 Y，弧度）。
 * @return 单位四元数。
 */
inline Quatd from_euler(double roll, double pitch, double yaw) noexcept {
    const Quatd q_x{std::cos(roll * 0.5), std::sin(roll * 0.5), 0.0, 0.0};
    const Quatd q_z{std::cos(pitch * 0.5), 0.0, 0.0, std::sin(pitch * 0.5)};
    const Quatd q_y{std::cos(yaw * 0.5), 0.0, -std::sin(yaw * 0.5), 0.0};
    return normalize(multiply(multiply(q_y, q_z), q_x));
}

/**
 * @brief 将四元数转换为 3x3 行优先旋转矩阵。
 * @param q 单位四元数。
 * @return 行优先存储的 9 元素数组。
 */
inline Mat3d to_matrix(const Quatd& q) noexcept {
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    return {1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy),
            2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
            2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)};
}

}  // namespace mosas::hard_sync::math

#endif  // MOSAS_HARD_SYNC_HARD_SYNC_MATH_HPP
