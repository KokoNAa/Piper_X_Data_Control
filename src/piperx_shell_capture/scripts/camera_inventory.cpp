#include <librealsense2/rs.hpp>
#include <iostream>

int main() {
    try {
        rs2::log_to_console(RS2_LOG_SEVERITY_NONE);
        rs2::context context;
        for (const auto& device : context.query_devices()) {
            std::cout << device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER) << '\t'
                      << device.get_info(RS2_CAMERA_INFO_NAME) << '\t'
                      << device.get_info(RS2_CAMERA_INFO_PHYSICAL_PORT) << '\n';
        }
    } catch (const rs2::error& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
