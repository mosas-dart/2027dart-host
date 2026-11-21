/**
 * @file    recording_session_id.hpp
 * @brief   声明记录会话标识生成接口。
 * @details 为本地记录路径和记录器提供共用的会话标识生成入口。
 */

#ifndef MOSAS_OUTPUT_RECORDING_SESSION_ID_HPP
#define MOSAS_OUTPUT_RECORDING_SESSION_ID_HPP

#include <string>

namespace mosas::output::detail {

std::string make_session_id();

}  // namespace mosas::output::detail

#endif  // MOSAS_OUTPUT_RECORDING_SESSION_ID_HPP
