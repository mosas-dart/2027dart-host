#ifndef MOSAS_HARD_SYNC_HARD_SYNC_ENGINE_HPP
#define MOSAS_HARD_SYNC_HARD_SYNC_ENGINE_HPP

#include <mosas/hard_sync/hard_sync_interface.hpp>

// 按各自流顺序输入 IMU 数据包与相机帧。
// 校验非法配置时抛出 std::invalid_argument。
// 日志回调在未持有引擎互斥锁时并发调用。

#endif  // MOSAS_HARD_SYNC_HARD_SYNC_ENGINE_HPP
