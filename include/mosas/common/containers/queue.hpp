/**
 * @file    queue.hpp
 * @brief   定义满时淘汰最旧元素的通用有界队列。
 * @details 队列满时淘汰最旧元素，并支持阻塞读取和关闭唤醒。
 */

#ifndef MOSAS_COMMON_CONTAINERS_QUEUE_HPP
#define MOSAS_COMMON_CONTAINERS_QUEUE_HPP

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <utility>

namespace mosas::common::containers {

/**
 * @brief 线程安全的有界 FIFO；容量不足时淘汰最旧元素，不阻塞生产者等待空位。
 * @tparam T 可移动的元素类型，不限于图像帧。
 * @note pop 在队列为空时等待；close 唤醒消费者，已入队元素仍可取走。
 */
template <typename T>
class Queue {
public:
    /** @brief 创建队列。 @param capacity 容量；默认或传入 0 时使用 1。 */
    explicit Queue(std::size_t capacity = 1)
        : capacity_(capacity == 0 ? 1 : capacity) {}

    Queue(const Queue&) = delete;
    Queue& operator=(const Queue&) = delete;

    /** @brief 入队，满时淘汰最旧元素。 @param value 待入队值。 @return 关闭后返回 false。 */
    bool push(T value) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closed_) {
                return false;
            }
            if (items_.size() >= capacity_) {
                ++dropped_count_;
                items_.pop_front();
            }
            items_.push_back(std::move(value));
        }
        condition_.notify_one();
        return true;
    }

    /**
     * @brief 等待并取走队首元素。
     * @param value 输出位置；为空时不等待并返回 false。
     * @return 成功取值时为 true；关闭且已排空时为 false。
     */
    bool pop(T* value) {
        if (value == nullptr) {
            return false;
        }

        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] {
            return closed_ || !items_.empty();
        });
        if (items_.empty()) {
            return false;
        }

        *value = std::move(items_.front());
        items_.pop_front();
        return true;
    }

    /** @brief 禁止后续入队并唤醒全部等待中的消费者。 */
    void close() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }
        condition_.notify_all();
    }

    /** @brief 清空队列与淘汰计数并重新打开；仅在生产者、消费者均停止后调用。 */
    void reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        items_.clear();
        dropped_count_ = 0;
        closed_ = false;
    }

    std::size_t dropped_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_count_;
    }

    std::size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return items_.size();
    }

    std::size_t capacity() const noexcept { return capacity_; }

private:
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    const std::size_t capacity_;
    std::deque<T> items_;
    std::size_t dropped_count_ = 0;
    bool closed_ = false;
};

}  // namespace mosas::common::containers

#endif  // MOSAS_COMMON_CONTAINERS_QUEUE_HPP
