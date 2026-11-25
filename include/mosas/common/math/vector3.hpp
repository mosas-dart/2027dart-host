/**
 * @file    vector3.hpp
 * @brief   定义通用三分量向量值类型。
 * @details 为 IMU 和姿态相关代码提供不带坐标系或单位标签的向量存储。
 */

#ifndef MOSAS_COMMON_MATH_VECTOR3_HPP
#define MOSAS_COMMON_MATH_VECTOR3_HPP

namespace mosas::common::math {

/** @brief 三维向量基础类型；不携带坐标系、单位或飞行状态语义。 */
struct Vector3 {
    double x;
    double y;
    double z;
};

}  // namespace mosas::common::math

#endif  // MOSAS_COMMON_MATH_VECTOR3_HPP
