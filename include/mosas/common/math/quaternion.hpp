/**
 * @file    quaternion.hpp
 * @brief   提供硬同步和姿态估计共用的双精度四元数及旋转运算。
 */

#ifndef MOSAS_COMMON_MATH_QUATERNION_HPP
#define MOSAS_COMMON_MATH_QUATERNION_HPP

#include <array>
#include <cmath>

namespace mosas::common::math {

/**
 * @brief 四元数，分量顺序为 w、x、y、z；单位四元数表示列向量的主动旋转。
 * @note 默认值为单位旋转；运算不校验内部输入，调用方须满足各方法的前置条件。
 */
struct Quaternion {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    /** @brief 计算 Hamilton 乘积。 @param rhs 右操作数。 @return 当前四元数 * rhs。 */
    Quaternion multiply(const Quaternion& rhs) const noexcept {
        return {w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z,
                w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
                w * rhs.y - x * rhs.z + y * rhs.w + z * rhs.x,
                w * rhs.z + x * rhs.y - y * rhs.x + z * rhs.w};
    }

    /** @brief 计算四维点积。 @param rhs 另一四元数。 @return 分量乘积之和。 */
    double dot(const Quaternion& rhs) const noexcept {
        return w * rhs.w + x * rhs.x + y * rhs.y + z * rhs.z;
    }

    /**
     * @brief 归一化有限、非零且模长计算不溢出的四元数，不修改自身。
     * @return 对应单位四元数；不对违反前置条件的输入提供备用姿态。
     */
    Quaternion normalized() const noexcept {
        const double inv = 1.0 / std::sqrt(dot(*this));
        return {w * inv, x * inv, y * inv, z * inv};
    }

    /**
     * @brief 单位四元数间的最短路径球面线性插值 (SLERP)。
     * @param b 终止单位四元数；自身为起始单位四元数。
     * @param alpha 插值系数 [0, 1]。
     * @return 插值单位四元数。
     */
    Quaternion slerp(Quaternion b, double alpha) const noexcept {
        double cosine = dot(b);
        if (cosine < 0.0) {
            cosine = -cosine;
            b = {-b.w, -b.x, -b.y, -b.z};
        }
        if (cosine > 1.0 - 1e-12) {
            // 近重合时避免球面插值中的 sin(angle) 趋近零。
            return Quaternion{w + alpha * (b.w - w), x + alpha * (b.x - x),
                              y + alpha * (b.y - y), z + alpha * (b.z - z)}.normalized();
        }
        const double angle = std::acos(cosine);
        const double wa = std::sin((1.0 - alpha) * angle) / std::sin(angle);
        const double wb = std::sin(alpha * angle) / std::sin(angle);
        return Quaternion{wa * w + wb * b.w, wa * x + wb * b.x,
                          wa * y + wb * b.y, wa * z + wb * b.z}.normalized();
    }

    /**
     * @brief 按项目约定 R_Y(-yaw) * R_Z(pitch) * R_X(roll) 构造主动旋转。
     * @param roll 绕 X 的滚转角，弧度。
     * @param pitch 绕 Z 的俯仰角，弧度。
     * @param yaw 绕 Y 的偏航角，弧度；组合时取负号。
     * @return 单位四元数；输入角度须有限。
     */
    static Quaternion from_euler(double roll, double pitch, double yaw) noexcept {
        const Quaternion q_x{std::cos(roll * 0.5), std::sin(roll * 0.5), 0.0, 0.0};
        const Quaternion q_z{std::cos(pitch * 0.5), 0.0, 0.0, std::sin(pitch * 0.5)};
        const Quaternion q_y{std::cos(yaw * 0.5), 0.0, -std::sin(yaw * 0.5), 0.0};
        return q_y.multiply(q_z).multiply(q_x).normalized();
    }

    /**
     * @brief 将旋转矩阵转换为等价四元数。
     * @param m 有效的行优先 SO(3) 旋转矩阵。
     * @return 单位四元数；选择最大对角项避免半周旋转时除以近零值。
     */
    static Quaternion from_matrix(const std::array<double, 9>& m) noexcept {
        const double trace = m[0] + m[4] + m[8];
        if (trace > 0.0) {
            const double s = 2.0 * std::sqrt(1.0 + trace);
            return Quaternion{0.25 * s, (m[7] - m[5]) / s,
                              (m[2] - m[6]) / s, (m[3] - m[1]) / s}.normalized();
        }
        if (m[0] >= m[4] && m[0] >= m[8]) {
            const double s = 2.0 * std::sqrt(1.0 + m[0] - m[4] - m[8]);
            return Quaternion{(m[7] - m[5]) / s, 0.25 * s,
                              (m[1] + m[3]) / s, (m[2] + m[6]) / s}.normalized();
        }
        if (m[4] >= m[8]) {
            const double s = 2.0 * std::sqrt(1.0 + m[4] - m[0] - m[8]);
            return Quaternion{(m[2] - m[6]) / s, (m[1] + m[3]) / s,
                              0.25 * s, (m[5] + m[7]) / s}.normalized();
        }
        const double s = 2.0 * std::sqrt(1.0 + m[8] - m[0] - m[4]);
        return Quaternion{(m[3] - m[1]) / s, (m[2] + m[6]) / s,
                          (m[5] + m[7]) / s, 0.25 * s}.normalized();
    }

    /**
     * @brief 将自身表示的单位四元数转换为旋转矩阵。
     * @return 行优先存储的 3x3 矩阵，满足目标列向量 = R * 源列向量。
     */
    std::array<double, 9> to_matrix() const noexcept {
        const double xx = x * x, yy = y * y, zz = z * z;
        const double xy = x * y, xz = x * z, yz = y * z;
        const double wx = w * x, wy = w * y, wz = w * z;
        return {1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy),
                2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
                2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)};
    }
};

}  // namespace mosas::common::math

#endif  // MOSAS_COMMON_MATH_QUATERNION_HPP
