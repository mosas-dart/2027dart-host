/**
 * @file    vector3.hpp
 * @brief   定义运行时使用的三分量向量值类型。
 * @details 为 IMU 和姿态相关代码提供不带坐标系或单位标签的向量存储。
 */

#ifndef MOSAS_RUNTIME_VECTOR3_HPP
#define MOSAS_RUNTIME_VECTOR3_HPP

// 三维向量基础类型；不携带姿态、速度或飞行状态语义。
struct Vector3 {
    double x;
    double y;
    double z;
};

#endif  // MOSAS_RUNTIME_VECTOR3_HPP
