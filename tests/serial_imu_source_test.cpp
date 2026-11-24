#include <mosas/adapters/serial_imu_source.hpp>
#include "imu_frame_fixture.hpp"
#include "test_support.hpp"
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <thread>
#include <unistd.h>

int main() {
    using namespace mosas;
    using namespace std::chrono_literals;
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
    CHECK(master >= 0 && ::grantpt(master) == 0 && ::unlockpt(master) == 0);
    auto port = std::make_shared<serial_package::SerialPort>();
    serial_package::SerialPortConfig serial;
    serial.device = ::ptsname(master);
    CHECK(port->open(serial));
    const auto old = test::make_imu_frame(999, 0);
    CHECK(::write(master, old.data(), old.size()) == static_cast<ssize_t>(old.size()));
    app::SerialImuSource source(port, true, {256, 0, false});
    CHECK(source.start().status == runtime::SourceStatus::ok);
    std::this_thread::sleep_for(10ms);
    runtime::ImuAngularVelocitySample sample;
    CHECK(!source.try_pop(&sample));
    CHECK(source.diagnostics().received_chunk_count == 0);
    unsigned delivered = 0;
    std::int64_t previous_receive = -1;
    for (unsigned i=0; i<20; ++i) {
        const auto bytes = test::make_imu_frame(1000+i+(i>=10?2:0), i/8, i%2);
        CHECK(::write(master, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()));
        CHECK(source.wait_for_data());
        while (source.try_pop(&sample)) {
            CHECK(sample.imu_index == 1000+i+(i>=10?2:0));
            CHECK(sample.last_trig_seq == i/8);
            CHECK(sample.trigger_flag == i%2);
            CHECK(sample.received_timestamp_ns > previous_receive);
            CHECK_NEAR(sample.outer_loop_y_rad_s,-1.234,1e-12);
            previous_receive=sample.received_timestamp_ns;
            ++delivered;
        }
        std::this_thread::sleep_for(1ms);
    }
    source.stop();
    CHECK(delivered == 20);
    CHECK(source.diagnostics().latest_receive_timestamp_ns == previous_receive);
    CHECK(source.diagnostics().crc_error_count == 0);
    CHECK(source.interval_statistics().interval_count == delivered-1);
    CHECK(source.interval_statistics().minimum_interval_ns > 0);
    port->close(); ::close(master);
    return 0;
}
