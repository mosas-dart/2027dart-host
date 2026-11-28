#include <mosas/output/imu_csv_recorder.hpp>
#include <mosas/runtime/async_info_logger.hpp>

#include "test_support.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <streambuf>
#include <string>
#include <thread>
#include <vector>

namespace {

class TemporaryDirectory {
public:
    TemporaryDirectory() {
        path_ = std::filesystem::temp_directory_path() /
                ("mosas-output-diagnostics-" +
                 std::to_string(std::chrono::steady_clock::now()
                                    .time_since_epoch()
                                    .count()));
        std::filesystem::create_directories(path_);
    }

    ~TemporaryDirectory() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }

    const std::filesystem::path& path() const noexcept { return path_; }

private:
    std::filesystem::path path_;
};

class BlockingStreamBuffer final : public std::streambuf {
public:
    bool wait_until_blocked(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, timeout, [this] { return blocked_; });
    }

    void release() {
        std::lock_guard<std::mutex> lock(mutex_);
        released_ = true;
        condition_.notify_all();
    }

protected:
    std::streamsize xsputn(const char*, std::streamsize count) override {
        std::unique_lock<std::mutex> lock(mutex_);
        blocked_ = true;
        condition_.notify_all();
        condition_.wait(lock, [this] { return released_; });
        return count;
    }

    int_type overflow(int_type value) override {
        return traits_type::eq_int_type(value, traits_type::eof())
                   ? traits_type::not_eof(value)
                   : value;
    }
    int sync() override { return 0; }

private:
    std::mutex mutex_;
    std::condition_variable condition_;
    bool blocked_ = false;
    bool released_ = false;
};

class BlockingStreamRelease final {
public:
    explicit BlockingStreamRelease(BlockingStreamBuffer& stream_buffer)
        : stream_buffer_(stream_buffer) {}
    ~BlockingStreamRelease() { stream_buffer_.release(); }

private:
    BlockingStreamBuffer& stream_buffer_;
};

class FailingStreamBuffer final : public std::streambuf {
protected:
    std::streamsize xsputn(const char*, std::streamsize) override { return 0; }
    int_type overflow(int_type) override { return traits_type::eof(); }
    int sync() override { return -1; }
};

class FlushFailingStreamBuffer final : public std::streambuf {
protected:
    std::streamsize xsputn(const char*, std::streamsize count) override {
        return count;
    }
    int_type overflow(int_type value) override {
        return traits_type::eq_int_type(value, traits_type::eof())
                   ? traits_type::not_eof(value)
                   : value;
    }
    int sync() override { return -1; }
};

mosas::domain::ImuKinematicSample make_imu_sample(std::int64_t timestamp) {
    mosas::domain::ImuKinematicSample sample{};
    sample.time.monotonic_ns = timestamp;
    sample.acceleration = {1.0, 2.0, 3.0};
    sample.angular_velocity = {0.1, 0.2, 0.3};
    sample.servo_control_p_normalized = 0.25;
    sample.servo_control_y_normalized = -0.25;
    sample.outer_loop_y_rad_s = -1.234;
    sample.outer_loop_p_rad_s = 2.345;
    sample.imu_index = UINT32_MAX;
    sample.last_trig_seq = 0xCDEFu;
    sample.trigger_flag = 1;
    return sample;
}

std::vector<std::filesystem::path> find_csv_files(
    const std::filesystem::path& directory) {
    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        if (entry.path().extension() == ".csv") {
            files.push_back(entry.path());
        }
    }
    return files;
}

bool wait_for_unhealthy(mosas::runtime::AsyncInfoLogger& logger,
                        std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (!logger.diagnostics().healthy) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return !logger.diagnostics().healthy;
}

}  // namespace

int main() {
    using namespace std::chrono_literals;
    using namespace mosas;

    {
        TemporaryDirectory temporary_directory;
        output::ImuCsvRecorder recorder(
            (temporary_directory.path() / "flight.avi").string());
        CHECK(recorder.start());
        auto diagnostics = recorder.diagnostics();
        CHECK(diagnostics.enabled);
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 0);
        CHECK(diagnostics.dropped_count == 0);
        CHECK(diagnostics.failure_count == 0);
        CHECK(diagnostics.queue_depth == 0);
        CHECK(diagnostics.queue_capacity > 0);
        CHECK(diagnostics.last_error.empty());
        auto serial_sample = make_imu_sample(100);
        serial_sample.time = domain::make_device_sequence_time(100);
        serial_sample.received_timestamp_ns = 9'000'000'125;
        CHECK(recorder.try_record(serial_sample));
        CHECK(recorder.diagnostics().accepted_count == 1);
        recorder.stop();
        diagnostics = recorder.diagnostics();
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 1);
        CHECK(diagnostics.queue_depth == 0);
        CHECK(diagnostics.last_error.empty());
        const auto files = find_csv_files(temporary_directory.path());
        CHECK(files.size() == 1);
        std::ifstream csv(files.front());
        std::string header;
        std::string row;
        CHECK(std::getline(csv, header));
        CHECK(std::getline(csv, row));
        CHECK(header.find("sample_index,timestamp_ns,") == 0);
        CHECK(row.find("0,100,") == 0);
        CHECK(header.find(
            "outer_loop_y_rad_s,outer_loop_p_rad_s,imu_index,trigger_flag,last_trig_seq,received_timestamp_ns") != std::string::npos);
        CHECK(row.find(",0.25,-0.25,-1.234,2.345,4294967295,1,52719,9000000125,0") != std::string::npos);
        CHECK(std::count(row.begin(), row.end(), ',') == 16);

        CHECK(recorder.start());
        diagnostics = recorder.diagnostics();
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 0);
        CHECK(diagnostics.dropped_count == 0);
        CHECK(diagnostics.failure_count == 0);
        auto simulated = make_imu_sample(200);
        simulated.time = domain::make_simulation_time(200);
        simulated.imu_index = 0;
        simulated.last_trig_seq = 0;
        simulated.trigger_flag = 0;
        CHECK(recorder.try_record(simulated));
        CHECK(recorder.try_record(make_imu_sample(300)));
        recorder.stop();
        CHECK(recorder.diagnostics().accepted_count == 2);
        CHECK(recorder.diagnostics().healthy);
        const auto restarted_files = find_csv_files(temporary_directory.path());
        CHECK(restarted_files.size() == 2);
        const auto restarted_path = restarted_files[0] == files.front()
            ? restarted_files[1] : restarted_files[0];
        std::ifstream restarted_csv(restarted_path);
        CHECK(std::getline(restarted_csv, header));
        CHECK(std::getline(restarted_csv, row));
        CHECK(row.find(",-1.234,2.345,0,0,0,,0") != std::string::npos);
        CHECK(std::count(row.begin(), row.end(), ',') == 16);
        CHECK(std::getline(restarted_csv, row));
        CHECK(row.find("1,300,") == 0);
        CHECK(row.substr(row.size() - 3) == ",,0");
        CHECK(std::count(row.begin(), row.end(), ',') == 16);
    }

    {
        TemporaryDirectory temporary_directory;
        output::ImuCsvRecorder recorder(
            (temporary_directory.path() / "queue_full.avi").string(), 1);
        CHECK(recorder.start());
        bool rejected = false;
        for (std::int64_t index = 0; index < 1'000'000 && !rejected;
             ++index) {
            rejected = !recorder.try_record(make_imu_sample(index));
        }
        CHECK(rejected);
        auto diagnostics = recorder.diagnostics();
        CHECK(!diagnostics.healthy);
        CHECK(diagnostics.accepted_count > 0);
        CHECK(diagnostics.dropped_count == 1);
        CHECK(diagnostics.failure_count == 1);
        CHECK(diagnostics.last_error.find("队列已满") != std::string::npos);
        recorder.stop();
        CHECK(recorder.diagnostics().queue_depth == 0);
    }

    {
        TemporaryDirectory temporary_directory;
        const auto blocker = temporary_directory.path() / "not_a_directory";
        {
            std::ofstream file(blocker);
            file << "file";
        }
        output::ImuCsvRecorder recorder((blocker / "flight.avi").string());
        CHECK(!recorder.start());
        const auto diagnostics = recorder.diagnostics();
        CHECK(diagnostics.enabled);
        CHECK(!diagnostics.healthy);
        CHECK(diagnostics.failure_count == 1);
        CHECK(!diagnostics.last_error.empty());
    }

    {
        std::ostringstream output_stream;
        runtime::AsyncInfoLogger logger(output_stream, 4);
        CHECK(logger.diagnostics().enabled);
        CHECK(!logger.try_submit_text(0, "before start"));
        CHECK(logger.start());
        CHECK(!logger.start());
        CHECK(logger.try_submit_text(1, "message"));
        CHECK(logger.try_submit_text(2, ""));

        runtime::RuntimeLogEvent event{};
        const std::string long_message(event.text.size() + 16, 'x');
        CHECK(logger.try_submit_text(3, long_message));
        event.timestamp_ns = 42;
        event.count = 3;
        event.value0 = 1.25;
        event.value1 = -2.5;
        CHECK(logger.try_submit(event));
        logger.stop_and_flush();

        CHECK(!logger.running());
        CHECK(!logger.try_submit_text(4, "after stop"));
        const auto diagnostics = logger.diagnostics();
        CHECK(diagnostics.enabled);
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 4);
        CHECK(diagnostics.dropped_count == 0);
        CHECK(diagnostics.queue_depth == 0);
        CHECK(output_stream.str() ==
              "message\n\n" + long_message.substr(0, event.text.size() - 1) +
                  "\n[异步诊断] timestamp_ns=42 count=3 values=1.25,-2.5,0\n");
    }

    {
        BlockingStreamBuffer stream_buffer;
        std::ostream output_stream(&stream_buffer);
        runtime::AsyncInfoLogger logger(output_stream, 1);
        BlockingStreamRelease release_on_exit(stream_buffer);
        CHECK(logger.start());
        CHECK(logger.try_submit_text(1, "first"));
        CHECK(stream_buffer.wait_until_blocked(1s));
        CHECK(logger.try_submit_text(2, "second"));
        CHECK(!logger.try_submit_text(3, "dropped"));
        auto diagnostics = logger.diagnostics();
        CHECK(diagnostics.enabled);
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 2);
        CHECK(diagnostics.dropped_count == 1);
        CHECK(diagnostics.failure_count == 0);
        CHECK(diagnostics.queue_depth == 1);
        CHECK(diagnostics.queue_capacity == 1);
        stream_buffer.release();
        logger.stop_and_flush();
        diagnostics = logger.diagnostics();
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.queue_depth == 0);
        CHECK(diagnostics.accepted_count == 2);
        CHECK(diagnostics.dropped_count == 1);
    }

    {
        FailingStreamBuffer stream_buffer;
        std::ostream output_stream(&stream_buffer);
        runtime::AsyncInfoLogger logger(output_stream, 4);
        CHECK(logger.start());
        CHECK(logger.try_submit_text(4, "write failure"));
        CHECK(wait_for_unhealthy(logger, 1s));
        logger.stop_and_flush();
        const auto diagnostics = logger.diagnostics();
        CHECK(!diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 1);
        CHECK(diagnostics.failure_count == 1);
        CHECK(!diagnostics.last_error.empty());
    }

    {
        FlushFailingStreamBuffer stream_buffer;
        std::ostream output_stream(&stream_buffer);
        runtime::AsyncInfoLogger logger(output_stream, 4);
        CHECK(logger.start());
        CHECK(logger.try_submit_text(4, "flush failure"));
        logger.stop_and_flush();
        const auto diagnostics = logger.diagnostics();
        CHECK(!diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 1);
        CHECK(diagnostics.failure_count == 1);
        CHECK(diagnostics.last_error.find("flush failed") !=
              std::string::npos);
    }

    {
        std::ostringstream output_stream;
        runtime::AsyncInfoLogger logger(output_stream, 4);
        CHECK(logger.start());
        CHECK(logger.try_submit_text(5, "first run"));
        logger.stop_and_flush();
        CHECK(logger.diagnostics().accepted_count == 1);
        CHECK(logger.start());
        auto diagnostics = logger.diagnostics();
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.accepted_count == 0);
        CHECK(diagnostics.dropped_count == 0);
        CHECK(diagnostics.failure_count == 0);
        CHECK(diagnostics.queue_depth == 0);
        CHECK(diagnostics.last_error.empty());
        CHECK(logger.try_submit_text(6, "second run"));
        logger.stop_and_flush();
        CHECK(logger.diagnostics().accepted_count == 1);
    }

    {
        std::ostringstream output_stream;
        runtime::AsyncInfoLogger logger(output_stream, 512);
        CHECK(logger.start());
        constexpr std::size_t producer_count = 4;
        constexpr std::size_t events_per_producer = 100;
        std::atomic<std::size_t> rejected_count{0};
        std::atomic<std::size_t> remaining_producers{producer_count};
        std::vector<std::thread> producers;
        for (std::size_t producer = 0; producer < producer_count; ++producer) {
            producers.emplace_back([&, producer] {
                remaining_producers.fetch_sub(1, std::memory_order_acq_rel);
                while (remaining_producers.load(std::memory_order_acquire) != 0) {
                    std::this_thread::yield();
                }
                for (std::size_t event = 0; event < events_per_producer; ++event) {
                    const auto timestamp = static_cast<std::int64_t>(
                        producer * events_per_producer + event);
                    if (!logger.try_submit_text(timestamp, "concurrent event " + std::to_string(timestamp))) {
                        rejected_count.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            });
        }
        for (std::thread& producer : producers) {
            producer.join();
        }
        logger.stop_and_flush();
        const auto diagnostics = logger.diagnostics();
        // 抢锁竞争允许拒绝提交，但每次尝试必须计入接收或丢弃，且不能破坏已接收事件。
        CHECK(diagnostics.healthy);
        CHECK(diagnostics.accepted_count > 0);
        CHECK(diagnostics.accepted_count + diagnostics.dropped_count ==
              producer_count * events_per_producer);
        CHECK(diagnostics.dropped_count == rejected_count.load(std::memory_order_relaxed));
        CHECK(diagnostics.queue_depth == 0);
        std::istringstream logged_output(output_stream.str());
        std::set<std::size_t> event_ids;
        std::string line;
        while (std::getline(logged_output, line)) {
            const std::string prefix = "concurrent event ";
            CHECK(line.rfind(prefix, 0) == 0);
            const auto event_id = std::stoul(line.substr(prefix.size()));
            CHECK(event_id < producer_count * events_per_producer);
            CHECK(event_ids.insert(event_id).second);
        }
        CHECK(event_ids.size() == diagnostics.accepted_count);
    }

    return 0;
}
