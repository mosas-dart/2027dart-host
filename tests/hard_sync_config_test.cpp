#include <mosas/app/app_config.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

namespace {

#define CHECK(expr) do {                                                        \
    if (!(expr)) {                                                              \
        std::fprintf(stderr, "%s:%d: %s failed\n", __func__, __LINE__, #expr);   \
        std::exit(EXIT_FAILURE);                                                \
    }                                                                           \
} while (false)

void test_default_config_loading() {
    const auto config_path = std::filesystem::path(MOSAS_SOURCE_DIR) / "config/mosas_guidance.conf";
    mosas::app::AppConfig cfg;
    std::string error;
    const bool ok = mosas::app::AppConfigLoader::load(config_path, &cfg, &error);
    if (!ok) {
        std::fprintf(stderr, "Load failed: %s\n", error.c_str());
    }
    CHECK(ok);
    CHECK(!cfg.camera.auto_exposure);
    CHECK(cfg.hard_sync.trig_div == 10);
    CHECK(cfg.hard_sync.max_seq_gap == 20);
    CHECK(cfg.hard_sync.max_trig_backfill == 8);
    CHECK(cfg.hard_sync.initial_trig_skip == 2);
    CHECK(std::abs(cfg.hard_sync.dt_cal_ms - 4.5) < 1e-9);
    CHECK(cfg.algorithms.attitude.stationary_confirm_ns == 200'000'000);
    CHECK(cfg.algorithms.attitude.launch_detection_mode == mosas::runtime::LaunchDetectionMode::two_stage);
    CHECK(std::abs(cfg.algorithms.attitude.launch_speed_mps - 16.0) < 1e-6);
    CHECK(std::abs(cfg.algorithms.attitude.gravity_mps2 - 9.80665) < 1e-6);
}

void test_invalid_hard_sync_config() {
    const auto temp_path = std::filesystem::temp_directory_path() /
                           ("test_invalid_hard_sync_" + std::to_string(::getpid()) + ".conf");
    {
        std::ifstream base(std::filesystem::path(MOSAS_SOURCE_DIR) / "config/mosas_guidance.conf");
        std::string content((std::istreambuf_iterator<char>(base)), std::istreambuf_iterator<char>());
        const std::string divider = "trig_div=10";
        const auto pos = content.find(divider);
        CHECK(pos != std::string::npos);
        content.replace(pos, divider.size(), "trig_div=0");
        std::ofstream out(temp_path);
        out << content;
    }

    mosas::app::AppConfig cfg;
    std::string error;
    const bool ok = mosas::app::AppConfigLoader::load(temp_path, &cfg, &error);
    std::filesystem::remove(temp_path);
    CHECK(!ok);
    CHECK(!error.empty());

    const auto bad_skip_path = std::filesystem::temp_directory_path() /
                               ("test_invalid_trig_skip_" + std::to_string(::getpid()) + ".conf");
    {
        std::ifstream base(std::filesystem::path(MOSAS_SOURCE_DIR) / "config/mosas_guidance.conf");
        std::string content((std::istreambuf_iterator<char>(base)), std::istreambuf_iterator<char>());
        const std::string key = "initial_trig_skip=2";
        const auto pos = content.find(key);
        CHECK(pos != std::string::npos);
        content.replace(pos, key.size(), "initial_trig_skip=-1");
        std::ofstream out(bad_skip_path);
        out << content;
    }
    const bool bad_skip_ok = mosas::app::AppConfigLoader::load(bad_skip_path, &cfg, &error);
    std::filesystem::remove(bad_skip_path);
    CHECK(!bad_skip_ok);
    CHECK(!error.empty());
}

}  // namespace

int main() {
    test_default_config_loading();
    test_invalid_hard_sync_config();
    std::puts("hard_sync_config_test passed");
    return 0;
}
