#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <string>

struct MotionData {
    Eigen::Vector3d imu_gyro = Eigen::Vector3d::Zero();
    Eigen::Vector3d imu_acc = Eigen::Vector3d::Zero();
    Eigen::Matrix3d Rwb = Eigen::Matrix3d::Identity();
    Eigen::Vector3d twb = Eigen::Vector3d::Zero();
    Eigen::Vector3d imu_velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d imu_gyro_bias = Eigen::Vector3d::Zero();
    Eigen::Vector3d imu_acc_bias = Eigen::Vector3d::Zero();
    double timestamp = 0.0;
};

struct Param {
    double gyro_noise_sigma = 0.0;
    double acc_noise_sigma = 0.0;
    double gyro_bias_sigma = 0.0;
    double acc_bias_sigma = 0.0;
    double imu_timestep = 0.01;
};

class IMU {
public:
    explicit IMU(Param p);

    void addIMUnoise(MotionData &data);
    MotionData MotionModel(double t);
    void testImu(std::string src, std::string dist);

private:
    Param param_;
    Eigen::Vector3d gyro_bias_;
    Eigen::Vector3d acc_bias_;
    Eigen::Vector3d init_twb_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d init_Rwb_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d init_velocity_ = Eigen::Vector3d::Zero();
};
