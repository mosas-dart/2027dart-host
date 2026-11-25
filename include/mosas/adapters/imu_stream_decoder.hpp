/**
 * @file    imu_stream_decoder.hpp
 * @brief   声明 IMU 串口字节流解码器。
 * @details 将分块接收的字节解码为 IMU 样本，并提供解析、序号缺口和丢样计数。
 */

#ifndef MOSAS_ADAPTERS_IMU_STREAM_DECODER_HPP
#define MOSAS_ADAPTERS_IMU_STREAM_DECODER_HPP

#include <mosas/common/containers/spsc_ring.hpp>
#include <mosas/runtime/imu_angular_velocity.hpp>
#include <mosas/runtime/raw_serial_chunk.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace mosas::app {

/** @brief 解码 CRC 有效的物理量和设备计数；接收时间不作为测量时间。 */
class ImuStreamDecoder final {
public:
    /**
     * @brief 创建固定协议解码器和有界样本输出队列。
     * @param wire_byte_period_ns 线上单字节传输周期估值，用于恢复帧首字节时刻（ns）。
     * @param output_capacity 解码样本队列容量；队列满时新样本会被丢弃并计数。
     */
    ImuStreamDecoder(runtime::TimestampNs wire_byte_period_ns,
                     std::size_t output_capacity);

    ImuStreamDecoder(const ImuStreamDecoder&) = delete;
    ImuStreamDecoder& operator=(const ImuStreamDecoder&) = delete;

    /**
     * @brief 将一个接收块追加到解析缓冲并解码其中完整的 IMU 协议帧。
     * @param chunk 带首字节单调接收时刻和接收序号的原始串口块。
     * @note 仅由 IMU 消费线程调用；设备计数原样交给硬同步引擎，不猜测补号。
     */
    void consume(const runtime::RawSerialChunk& chunk) noexcept;

    /** @return 帧头、帧尾完整但 CRC 错误的候选帧数。 */
    std::uint64_t crc_error_count() const noexcept {
        return crc_error_count_.load();
    }

    /**
     * @brief 非阻塞地取出一个已解码 IMU 样本。
     * @param sample 非空输出指针；成功时写入样本。
     * @return 有样本可取时为 true，否则为 false。
     */
    bool try_pop(runtime::ImuAngularVelocitySample* sample) noexcept;

    /**
     * @brief 清除解析缓冲、样本队列和诊断计数。
     * @note 仅在线程停止消费输出后调用。
     */
    void reset() noexcept;

    /** @return 无效接收块、缓冲溢出或解码失败的累计次数。 */
    std::uint64_t parse_error_count() const noexcept {
        return parse_error_count_.load(std::memory_order_relaxed);
    }

    /** @return 原始接收块序号不连续的次数，不代表丢失的 IMU 样本数。 */
    std::uint64_t sequence_gap_count() const noexcept {
        return sequence_gap_count_.load(std::memory_order_relaxed);
    }

    /** @return 已解码但因输出队列已满而丢弃的样本数。 */
    std::uint64_t dropped_sample_count() const noexcept {
        return dropped_sample_count_.load(std::memory_order_relaxed);
    }

private:
    /** @brief 清除未解析字节，并使缓冲首字节时间失效。 */
    void clear_buffer() noexcept;
    /** @brief 移除前缀，并按线上字节周期推进剩余字节的起始时间。 @param count 移除字节数。 */
    void discard_prefix(std::size_t count) noexcept;
    /** @brief 丢弃帧头前的字节；未找到帧头时仅保留可能的帧头首字节。 */
    void align_buffer() noexcept;
    /** @param chunk 已通过入口校验的接收块。 @return 缓冲空间足够并已追加时为 true。 */
    bool append(const runtime::RawSerialChunk& chunk) noexcept;
    /** @param sample 已完成解码的样本。 @return 成功入队时为 true，队列满时为 false。 */
    bool publish(const runtime::ImuAngularVelocitySample& sample) noexcept;

    static constexpr std::size_t kRawBufferSize = 4096;

    runtime::TimestampNs wire_byte_period_ns_ = 0;
    common::containers::SpscRing<runtime::ImuAngularVelocitySample> output_queue_;

    std::array<std::uint8_t, kRawBufferSize> buffer_{};
    std::size_t buffered_size_ = 0;
    runtime::TimestampNs buffer_first_timestamp_ns_ = -1;  ///< 当前缓冲首字节的接收时刻。

    bool has_chunk_sequence_ = false;
    std::uint64_t expected_chunk_sequence_ = 0;  ///< 接收块序号，仅用于识别字节流缺口。

    std::atomic<std::uint64_t> parse_error_count_{0};
    std::atomic<std::uint64_t> sequence_gap_count_{0};
    std::atomic<std::uint64_t> crc_error_count_{0};
    std::atomic<std::uint64_t> dropped_sample_count_{0};
};

}  // namespace mosas::app

#endif  // MOSAS_ADAPTERS_IMU_STREAM_DECODER_HPP
