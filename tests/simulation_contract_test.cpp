#include <mosas/simulation/simulation_contract.hpp>
#include "test_support.hpp"
#include <limits>

bool rejects(const mosas::app::AppConfig& app, const dart_sim_transport::ServerSnapshot& snapshot,
             const std::string& field) {
    try {mosas::app::validate_simulation_metadata(app,snapshot);}
    catch(const std::runtime_error& e){return std::string(e.what()).find(field)!=std::string::npos;}
    return false;
}
int main() {
    using namespace mosas; using namespace dart_sim_transport;
    app::AppConfig original;std::string error;
    CHECK(app::AppConfigLoader::load(std::filesystem::path(MOSAS_SOURCE_DIR)/"config/mosas_guidance.conf",&original,&error));
    CameraInfo camera;camera.width=800;camera.height=600;camera.stride=2400;camera.camera_hz=120;camera.imu_hz=200;
    camera.fx=599.4809;camera.fy=599.2263;camera.cx=429.6670;camera.cy=305.4388;
    camera.R_S_from_C={1,0,0,0,-1,0,0,0,-1}; // 默认相机绕光轴倒装。
    ServerSnapshot good{101,0,Session{0,Phase::ready,3},camera};
    app::validate_simulation_metadata(original,good);
    auto bad=good;bad.camera.width=320;CHECK(rejects(original,bad,"width"));
    bad=good;bad.camera.height=240;CHECK(rejects(original,bad,"height"));
    for(const auto pair : {std::make_pair(&CameraInfo::camera_hz,"camera_hz"),
                          std::make_pair(&CameraInfo::fx,"fx"),std::make_pair(&CameraInfo::fy,"fy"),
                          std::make_pair(&CameraInfo::cx,"cx"),std::make_pair(&CameraInfo::cy,"cy")}) {
        bad=good;bad.camera.*pair.first+=1;CHECK(rejects(original,bad,pair.second));
        bad=good;bad.camera.*pair.first=std::numeric_limits<double>::quiet_NaN();CHECK(rejects(original,bad,pair.second));
    }
    for (double hz : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        bad=good;bad.camera.imu_hz=hz;CHECK(rejects(original,bad,"imu_hz"));
    }
    bad=good;bad.camera.imu_hz=137;app::validate_simulation_metadata(original,bad);
    bad=good;bad.camera.fx+=0.0001;app::validate_simulation_metadata(original,bad);
    bad=good;bad.camera.fx+=0.001;CHECK(rejects(original,bad,"fx"));
    bad=good;bad.camera.R_S_from_C={0,-1,0,1,0,0,0,0,1};CHECK(rejects(original,bad,"rotation"));
    bad=good;bad.session.g0_mps2=10;CHECK(rejects(original,bad,"gravity"));
    for(int i=0;i<3;++i){bad=good;bad.session.world_gravity_mps2[i]+=1;CHECK(rejects(original,bad,"gravity"));}
    bad=good;bad.camera.stride+=1;CHECK(rejects(original,bad,"stride"));
    return 0;
}
