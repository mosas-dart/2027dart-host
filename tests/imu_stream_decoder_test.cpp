#include <mosas/adapters/imu_stream_decoder.hpp>
#include "imu_frame_fixture.hpp"
#include "test_support.hpp"
#include <algorithm>
#include <vector>

namespace {
using namespace mosas;
/** @brief 独立控制字节块的接收序号与首字节时刻。 */
void feed(app::ImuStreamDecoder& decoder, const std::vector<std::uint8_t>& bytes,
          std::uint64_t sequence, std::int64_t time) {
    runtime::RawSerialChunk chunk{};
    chunk.first_byte_timestamp_ns = time;
    chunk.sequence = sequence;
    chunk.size = static_cast<std::uint16_t>(bytes.size());
    std::copy(bytes.begin(), bytes.end(), chunk.bytes.begin());
    decoder.consume(chunk);
}
}
int main() {
    using namespace mosas;
    app::ImuStreamDecoder decoder(100, 2);
    decoder.reset();
    const auto frame = test::make_imu_frame(UINT32_MAX, 0xCDEFu, 0);
    runtime::ImuAngularVelocitySample sample;
    feed(decoder, {frame.begin(), frame.begin()+7}, 0, 100'000);
    CHECK(!decoder.try_pop(&sample));
    feed(decoder, {frame.begin()+7, frame.end()}, 1, 200'000);
    CHECK(decoder.try_pop(&sample));
    CHECK(sample.received_timestamp_ns == 100'000);
    CHECK(sample.imu_index == UINT32_MAX && sample.last_trig_seq == 0xCDEFu);
    CHECK(sample.trigger_flag == 0);
    CHECK_NEAR(sample.outer_loop_y_rad_s, -1.234, 1e-12);
    CHECK_NEAR(sample.outer_loop_p_rad_s, 2.345, 1e-12);

    auto bad = frame;
    bad[26] ^= 0x01;
    feed(decoder, {bad.begin(), bad.end()}, 2, 300'000);
    CHECK(!decoder.try_pop(&sample));
    CHECK(decoder.crc_error_count() == 1);
    const auto wrapped = test::make_imu_frame(0, 1);
    feed(decoder, {wrapped.begin(), wrapped.end()}, 3, 400'000);
    CHECK(decoder.try_pop(&sample));
    CHECK(sample.imu_index == 0 && sample.last_trig_seq == 1);
    CHECK(sample.trigger_flag == 1);

    feed(decoder, {frame.begin(), frame.begin()+7}, 4, 500'000);
    feed(decoder, {wrapped.begin(), wrapped.end()}, 6, 600'000);
    CHECK(decoder.try_pop(&sample));
    CHECK(sample.imu_index == 0 && sample.received_timestamp_ns == 600'000);
    CHECK(decoder.sequence_gap_count() == 1);

    std::vector<std::uint8_t> glued{1,2,3};
    for (unsigned i=0; i<4; ++i) {
        const auto bytes = test::make_imu_frame(10+i, i);
        glued.insert(glued.end(),bytes.begin(),bytes.end());
    }
    feed(decoder, glued, 7, 700'000);
    CHECK(decoder.dropped_sample_count() == 2);
    CHECK(decoder.try_pop(&sample));
    CHECK(sample.imu_index == 10 && sample.received_timestamp_ns == 700'300);
    CHECK(decoder.try_pop(&sample));
    CHECK(sample.imu_index == 11 && sample.received_timestamp_ns == 703'400);
    CHECK(!decoder.try_pop(&sample));
    decoder.reset();
    CHECK(decoder.crc_error_count() == 0 && decoder.sequence_gap_count() == 0);
    CHECK(decoder.dropped_sample_count() == 0 && !decoder.try_pop(&sample));
    // 主机接收时间只作诊断，不能阻断 CRC 有效的设备采样。
    feed(decoder, {frame.begin(), frame.end()}, 0, -1);
    CHECK(decoder.try_pop(&sample));
    CHECK(sample.imu_index == UINT32_MAX && sample.received_timestamp_ns == -1);
    CHECK(decoder.parse_error_count() == 0);
    return 0;
}
