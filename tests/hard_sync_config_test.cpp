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
    CHECK(cfg.camera.capture_mode == mosas::runtime::CameraCaptureMode::hardware_trigger);
    CHECK(cfg.hard_sync.trig_div == 8);
    CHECK(cfg.hard_sync.imu_period_s == 0.001);
    CHECK(cfg.hard_sync.max_seq_gap == 20);
    CHECK(cfg.hard_sync.max_trig_backfill == 8);
    CHECK(cfg.hard_sync.stationary_window_size == 500);
    CHECK(cfg.hard_sync.motion_backtrack_frames == 15);
    CHECK(std::abs(cfg.hard_sync.launch_speed_mps - 20.0) < 1e-6);
    CHECK(std::abs(cfg.hard_sync.gravity_mps2 - 9.80665) < 1e-6);
    CHECK(cfg.hard_sync.enable_first_frame_check == true);
    CHECK(cfg.hard_sync.max_first_frame_missed == 3);
}

void test_invalid_hard_sync_config() {
    const auto temp_path = std::filesystem::temp_directory_path() /
                           ("test_invalid_hard_sync_" + std::to_string(::getpid()) + ".conf");
    {
        std::ifstream base(std::filesystem::path(MOSAS_SOURCE_DIR) / "config/mosas_guidance.conf");
        std::string content((std::istreambuf_iterator<char>(base)), std::istreambuf_iterator<char>());
        // Replace trig_div=8 with invalid trig_div=0
        const auto pos = content.find("trig_div=8");
        CHECK(pos != std::string::npos);
        content.replace(pos, 10, "trig_div=0");
        std::ofstream out(temp_path);
        out << content;
    }

    mosas::app::AppConfig cfg;
    std::string error;
    const bool ok = mosas::app::AppConfigLoader::load(temp_path, &cfg, &error);
    std::filesystem::remove(temp_path);
    CHECK(!ok);
    CHECK(!error.empty());
}

}  // namespace

int main() {
    test_default_config_loading();
    test_invalid_hard_sync_config();
    std::puts("hard_sync_config_test passed");
    return 0;
}
