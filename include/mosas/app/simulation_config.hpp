/**
 * @file    simulation_config.hpp
 * @brief   定义仿真应用配置及加载接口。
 * @details 在共用应用配置之外提供仿真入口需要的配置类型。
 */

#pragma once

#include <mosas/app/app_config.hpp>

namespace mosas::app {

/** @brief 原始应用配置及仅供仿真使用的连接设置。 */
struct SimulationConfig {
    std::string socket_directory;
    runtime::TimestampNs sync_budget_ns = 10'000'000;
    std::filesystem::path app_config_path;
    AppConfig app{};
    SimulationConfig();
};

class SimulationConfigLoader {
public:
    /**
     * @brief 加载仿真包装配置及其引用的原始应用 INI 配置。
     * @param path 包装 INI 文件；相对路径以该文件的父目录为基准解析。
     * @param config 非空输出指针，仅在完整校验通过后替换其内容。
     * @param error 可选的文件及行号诊断信息。
     * @return 加载和校验是否成功；不会启动硬件或工作线程。
     */
    static bool load(const std::filesystem::path& path, SimulationConfig* config,
                     std::string* error);
};

}  // namespace mosas::app
