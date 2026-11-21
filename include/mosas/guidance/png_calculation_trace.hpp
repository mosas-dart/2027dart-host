/**
 * @file    png_calculation_trace.hpp
 * @brief   定义 PNG 计算跟踪的观察者类型。
 * @details 回调接收本次计算的输入和跟踪记录，供诊断或审计使用。
 */

#pragma once
#include <mosas/guidance/ballistic_png_math.hpp>
#include <functional>
namespace mosas::domain { struct GuidanceInput; }
namespace mosas::guidance {
/** @brief 曝光时刻计算的只读观察接口，不包含尚未发生的最终输出。
 * @note 观察失败可触发运行故障，但不能修改控制值、重复计算或参与反馈。
 */
using PngTraceObserver = std::function<void(const domain::GuidanceInput&, const PngCalculationTrace&)>;
}
