#include "utilities.h"

#include <fstream>
#include <iostream>
#include <sstream>

void LoadPose(const std::string &path, std::vector<MotionData> &data) {
    data.clear();

    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open IMU input file: " << path << std::endl;
        return;
    }

    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }

        std::istringstream iss(line);
        MotionData m;
        if (!(iss >> m.timestamp
                  >> m.imu_gyro.x() >> m.imu_gyro.y() >> m.imu_gyro.z()
                  >> m.imu_acc.x() >> m.imu_acc.y() >> m.imu_acc.z())) {
            // Skip malformed lines.
            continue;
        }
        data.push_back(m);
    }
}
