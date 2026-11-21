/**
 * @file    command_output_mapper.hpp
 * @brief   定义命令输出映射端口。
 * @details 声明命令映射、配置状态查询和重置接口。
 */

#ifndef MOSAS_PORTS_COMMAND_OUTPUT_MAPPER_HPP
#define MOSAS_PORTS_COMMAND_OUTPUT_MAPPER_HPP
#include <mosas/domain/command_output.hpp>
namespace mosas::ports {
/** @brief 设备无关的输出边界映射接口；调用不得等待传感器或执行 I/O。 */
class ICommandOutputMapper {
public:
    virtual ~ICommandOutputMapper() = default;
    /** @return 构造配置可用于安全输出时为 true。 */
    virtual bool valid() const noexcept = 0;
    /** @brief 清除本轮运行的全部触发状态，不改变配置。
     * @note 在会话或代际边界调用，调用方须排除并发输出尝试。
     */
    virtual void reset() noexcept = 0;
    /** @param request 未限幅弹道请求。 @param context 同次输出的完整上下文。
     * @return 无效输入或保护触发时为无效零命令，保留相应原因及来源。
     */
    virtual domain::CommandMappingResult map(const domain::BallisticOverloadG& request,
        const domain::CommandOutputContext& context) const noexcept = 0;
};
}
#endif
