/**
 * @file    output_factory.hpp
 * @brief   声明运行时输出端口的组装接口。
 * @details 根据应用配置组装记录、可视化和日志等输出组件。
 */

#ifndef MOSAS_APP_OUTPUT_FACTORY_HPP
#define MOSAS_APP_OUTPUT_FACTORY_HPP

#include <mosas/app/app_config.hpp>
#include <mosas/runtime/output_ports.hpp>

#include <iosfwd>
#include <memory>

namespace mosas::app {

/**
 * @brief 根据 output.mode 创建该次运行的录像、遥测、可视化、IMU 记录和日志端口。
 * @param config 已解析并校验的应用配置。
 * @param log_output 异步日志 worker 使用的输出流引用；其生命周期须覆盖输出端口。
 * @param visualization_override 可选的 RTSP 模式替代 sink，常用于测试或自定义组装。
 * @param recording_fps_override 可选的本地录像容器帧率覆盖值（>0 且有限时生效）；
 *        设备端传入硬触发实际帧率 1000/trig_div，默认 0 沿用 camera.fps。
 * @return 由 RuntimeSupervisor 接管的输出端口集合。
 * @throws std::invalid_argument 输出模式不可用，或本地录像模式未配置必需路径。
 * @note 此函数只组装组件；RTSP 网络启动延后到首帧发布，函数本身不启动 worker。
 */
runtime::RuntimeOutputPorts make_runtime_output_ports(
    const AppConfig& config, std::ostream& log_output,
    std::unique_ptr<runtime::IVisualizationSink> visualization_override =
        nullptr,
    double recording_fps_override = 0.0);

}  // namespace mosas::app

#endif  // MOSAS_APP_OUTPUT_FACTORY_HPP
