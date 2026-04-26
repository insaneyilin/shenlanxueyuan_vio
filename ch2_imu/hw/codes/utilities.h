#pragma once

#include "imu.h"

#include <string>
#include <vector>

void LoadPose(const std::string &path, std::vector<MotionData> &data);
