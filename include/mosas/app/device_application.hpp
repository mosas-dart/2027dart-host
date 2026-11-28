/**
 * @file    device_application.hpp
 * @brief   声明设备应用的运行入口。
 */

#ifndef MOSAS_APP_DEVICE_APPLICATION_HPP
#define MOSAS_APP_DEVICE_APPLICATION_HPP

namespace mosas::app {

/**
 * @brief 加载配置、组装并运行设备应用，直到收到停止信号或发生故障。
 * @param argc 命令行参数数量，包含程序名。
 * @param argv 命令行参数；支持 --config PATH 和 --help。
 * @return 正常退出或帮助返回 0，启动或运行失败返回 1，参数或配置错误返回 2。
 * @note --config 显式选择文件，相对路径基于调用时工作目录，不回退、不覆盖文件。
 *       未指定时源码版读取当前目录下的 config/mosas_guidance.conf，
 *       安装版读取安装配置目录中的同名文件，缺失时不回退到当前目录。
 *       管理 SIGINT/SIGTERM 处理器及设备、线程和输出资源的启停。
 */
int run_device_application(int argc, const char* const argv[]);

}  // namespace mosas::app

#endif  // MOSAS_APP_DEVICE_APPLICATION_HPP
