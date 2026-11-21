/**
 * @file    config_parsing.hpp
 * @brief   声明应用配置解析的内部辅助接口。
 * @details 集中提供 INI 读取、数值转换、配置校验及带路径的错误报告。
 */

#pragma once
#include <mosas/app/app_config.hpp>
#include <functional>
#include <set>

namespace mosas::app::config_parsing {
using IniVisitor=std::function<bool(std::size_t,const std::string&,const std::string&,const std::string&)>;
/** @brief 严格的共享 INI 读取器；遍历允许节中的非空键并提供行号。 */
bool read_ini(const std::filesystem::path& path,const std::set<std::string>& sections,const IniVisitor& visitor,std::string* error);
/** @brief 共享键映射，包含配对的制导选择；记录重复键。 */
bool parse_key(const std::filesystem::path& path,std::size_t line,const std::string& section,
  const std::string& key,const std::string& value,AppConfig* config,std::set<std::string>* seen,std::string* error);
/** @brief 共享的算法及运行时校验，不包含硬件和输出要求。 */
bool validate_guidance(const std::filesystem::path& path,const AppConfig& config,std::string* error);
/** @brief 保留 Nori、串口及输出校验的硬件配置加载器。 */
bool load_hardware_config(const std::filesystem::path& path,AppConfig* config,std::string* error);
bool fail(const std::filesystem::path& path,std::size_t line,const std::string& message,std::string* error);
bool fail_global(const std::filesystem::path& path,const std::string& message,std::string* error);
bool parse_double(const std::string& text,double* value);
} // namespace mosas::app::config_parsing
