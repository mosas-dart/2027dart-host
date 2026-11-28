#include <mosas/app/device_application.hpp>

/** @brief 进入设备应用流程。 @param argc 参数数量。 @param argv 参数数组。
 * @return 应用层定义的进程退出码。
 */
int main(int argc, char** argv) {
    return mosas::app::run_device_application(argc, argv);
}
