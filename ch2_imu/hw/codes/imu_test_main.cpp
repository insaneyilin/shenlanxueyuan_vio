#include "imu.h"

#include <filesystem>
#include <fstream>
#include <iostream>

namespace fs = std::filesystem;

int main(int argc, char **argv) {
    const fs::path out_dir = (argc > 1) ? fs::path(argv[1]) : fs::path("test_output");
    fs::create_directories(out_dir);

    const fs::path imu_input = out_dir / "imu_samples.txt";
    const fs::path imu_output = out_dir / "imu_integrated.txt";

    // Generate a simple synthetic IMU sequence:
    // timestamp gx gy gz ax ay az
    // With zero angular velocity and accel = +g in body z, the world acceleration is near zero.
    {
        std::ofstream ofs(imu_input);
        constexpr double dt = 0.01;
        constexpr int steps = 1000;
        for (int i = 0; i <= steps; ++i) {
            const double t = i * dt;
            ofs << t << " "
                << 0.0 << " " << 0.0 << " " << 0.0 << " "
                << 0.0 << " " << 0.0 << " " << 9.81 << "\n";
        }
    }

    Param p;
    p.imu_timestep = 0.01;
    p.gyro_noise_sigma = 0.015;
    p.acc_noise_sigma = 0.019;
    p.gyro_bias_sigma = 0.00005;
    p.acc_bias_sigma = 0.0005;

    IMU imu(p);
    imu.testImu(imu_input.string(), imu_output.string());

    std::cout << "IMU test finished." << std::endl;
    std::cout << "Input:  " << imu_input << std::endl;
    std::cout << "Output: " << imu_output << std::endl;
    return 0;
}
