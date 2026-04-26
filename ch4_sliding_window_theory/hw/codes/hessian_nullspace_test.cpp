#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

struct Pose {
    Eigen::Matrix3d Rwc;
    Eigen::Vector3d twc;
};

namespace {

constexpr int kPoseDim = 6;
constexpr int kPointDim = 3;
constexpr int kFeatureNums = 20;
constexpr int kPoseNums = 10;
constexpr double kFx = 1.0;
constexpr double kFy = 1.0;
constexpr double kRadius = 8.0;

std::vector<Pose> BuildCameraTrajectory(int pose_nums) {
    std::vector<Pose> camera_pose;
    camera_pose.reserve(pose_nums);
    for (int n = 0; n < pose_nums; ++n) {
        const double theta = n * 2.0 * M_PI / (pose_nums * 4.0);  // 1/4 circle
        const Eigen::Matrix3d Rwc = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Vector3d twc(
            kRadius * std::cos(theta) - kRadius,
            kRadius * std::sin(theta),
            std::sin(2.0 * theta));
        camera_pose.push_back({Rwc, twc});
    }
    return camera_pose;
}

Eigen::MatrixXd BuildMonocularBAHessian(const std::vector<Pose>& camera_pose, int feature_nums) {
    const int pose_nums = static_cast<int>(camera_pose.size());
    const int total_dim = pose_nums * kPoseDim + feature_nums * kPointDim;
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(total_dim, total_dim);

    std::default_random_engine generator(42);
    std::uniform_real_distribution<double> xy_rand(-4.0, 4.0);
    std::uniform_real_distribution<double> z_rand(8.0, 10.0);

    for (int j = 0; j < feature_nums; ++j) {
        const Eigen::Vector3d Pw(xy_rand(generator), xy_rand(generator), z_rand(generator));
        const int point_offset = pose_nums * kPoseDim + j * kPointDim;

        for (int i = 0; i < pose_nums; ++i) {
            const int pose_offset = i * kPoseDim;
            const Eigen::Matrix3d Rcw = camera_pose[i].Rwc.transpose();
            const Eigen::Vector3d Pc = Rcw * (Pw - camera_pose[i].twc);

            const double x = Pc.x();
            const double y = Pc.y();
            const double z = Pc.z();
            const double z2 = z * z;

            Eigen::Matrix<double, 2, 3> jacobian_uv_Pc;
            jacobian_uv_Pc << kFx / z, 0.0, -x * kFx / z2,
                              0.0, kFy / z, -y * kFy / z2;

            const Eigen::Matrix<double, 2, 3> jacobian_Pj = jacobian_uv_Pc * Rcw;

            Eigen::Matrix<double, 2, 6> jacobian_Ti;
            jacobian_Ti << -x * y * kFx / z2, (1.0 + x * x / z2) * kFx, -y * kFx / z, kFx / z, 0.0, -x * kFx / z2,
                           -(1.0 + y * y / z2) * kFy, x * y * kFy / z2, x * kFy / z, 0.0, kFy / z, -y * kFy / z2;

            // Pose-pose block.
            H.block(pose_offset, pose_offset, kPoseDim, kPoseDim) += jacobian_Ti.transpose() * jacobian_Ti;
            // Point-point block.
            H.block(point_offset, point_offset, kPointDim, kPointDim) += jacobian_Pj.transpose() * jacobian_Pj;
            // Pose-point and point-pose blocks.
            H.block(pose_offset, point_offset, kPoseDim, kPointDim) += jacobian_Ti.transpose() * jacobian_Pj;
            H.block(point_offset, pose_offset, kPointDim, kPoseDim) += jacobian_Pj.transpose() * jacobian_Ti;
        }
    }
    return H;
}

void PrintSingularValues(const Eigen::VectorXd& singular_values, int tail_count) {
    std::cout << "Singular values of Hessian H:" << std::endl;
    std::cout << std::setprecision(12) << singular_values.transpose() << std::endl;
    std::cout << "Last " << tail_count << " singular values:" << std::endl;
    std::cout << singular_values.tail(tail_count).transpose() << std::endl;
}

}  // namespace

int main() {
    const std::vector<Pose> camera_pose = BuildCameraTrajectory(kPoseNums);
    const Eigen::MatrixXd H = BuildMonocularBAHessian(camera_pose, kFeatureNums);

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(H, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Eigen::VectorXd singular_values = svd.singularValues();
    PrintSingularValues(singular_values, 7);
    return 0;
}
