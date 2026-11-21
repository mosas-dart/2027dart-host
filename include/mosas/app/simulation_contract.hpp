/**
 * @file    simulation_contract.hpp
 * @brief   声明仿真握手元数据的校验接口。
 * @details 检查仿真传输层报告的传感器与会话参数是否符合应用配置。
 */

#pragma once
#include <mosas/app/app_config.hpp>
#include <dart_sim_transport/endpoint.hpp>

namespace mosas::app {
/**
 * @brief 拒绝与原始应用配置不一致的仿真握手信息。
 * @param app 已校验的原始配置，不激活硬件设备。
 * @param metadata 来自 Gazebo 传输层的实际会话及传感器元数据。
 * @throws std::runtime_error 几何参数、频率、标定或重力单位不匹配时抛出。
 */
void validate_simulation_metadata(const AppConfig& app,
                                  const dart_sim_transport::ServerSnapshot& metadata);
}  // namespace mosas::app
