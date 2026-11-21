/**
 * @file    acquisition_time_report.hpp
 * @brief   声明采集时间诊断报告接口。
 * @details 将采集序号时间模型的诊断结果写入调用方提供的输出流。
 */

#ifndef MOSAS_APP_ACQUISITION_TIME_REPORT_HPP
#define MOSAS_APP_ACQUISITION_TIME_REPORT_HPP
#include <mosas/domain/sequence_time.hpp>
#include <iosfwd>

namespace mosas::app {
/** @brief 输出时间质量信息，不暗示硬件已同步，也不修正采集时间。
 * @param output 退出时同步写入的日志流；流错误由调用方处理。
 * @param source 便于阅读的数据源名称。
 * @param timing 数据源停止后的稳定诊断快照。
 */
void write_acquisition_time_report(std::ostream& output, const char* source,
                                   const domain::SequenceTimeDiagnostics& timing);
}
#endif
