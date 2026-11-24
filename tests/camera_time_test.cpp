#include <mosas/runtime/frame_timing.hpp>
#include "test_support.hpp"
#include <limits>
int main() {
    using namespace mosas::runtime;
    CHECK(validate_camera_timestamp(5'000'000'000LL,5'100'000'000LL,4'900'000'000LL,50'000'000,200'000'000));
    CHECK(!validate_camera_timestamp(5'000'000'000LL,5'100'000'000LL,5'000'000'000LL,50'000'000,200'000'000));
    CHECK(!validate_camera_timestamp(-1,0,-1,50,200));
    CHECK(!validate_camera_timestamp(0,-1,-1,50,200));
    CHECK(validate_camera_timestamp(150,100,-1,50,200));
    CHECK(!validate_camera_timestamp(151,100,-1,50,200));
    CHECK(validate_camera_timestamp(100,300,-1,50,200));
    CHECK(!validate_camera_timestamp(100,301,-1,50,200));
    const auto maximum=std::numeric_limits<TimestampNs>::max();
    CHECK(validate_camera_timestamp(maximum,maximum,-1,50,200));
    CHECK(!validate_camera_timestamp(maximum,0,-1,50,200));
    return 0;
}
