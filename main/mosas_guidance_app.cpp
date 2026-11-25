#include <mosas/app/device_application.hpp>

/** @brief 进入设备应用流程。 @return 应用层定义的进程退出码。 */
int main() {
    return mosas::app::run_device_application();
}
