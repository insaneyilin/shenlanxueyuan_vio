#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

struct Pose {
    Pose(const Eigen::Matrix3d& R, const Eigen::Vector3d& t) : Rwc(R), qwc(R), twc(t), uv(0.0, 0.0) {}

    Eigen::Matrix3d Rwc;
    Eigen::Quaterniond qwc;
    Eigen::Vector3d twc;
    Eigen::Vector2d uv;  // Normalized image coordinate observed in this frame.
};

namespace {
constexpr int kPoseNums = 10;
constexpr int kStartFrameId = 3;
constexpr double kRadius = 8.0;
}  // namespace

std::vector<Pose> BuildCameraTrajectory() {
    std::vector<Pose> camera_poses;
    camera_poses.reserve(kPoseNums);
    for (int n = 0; n < kPoseNums; ++n) {
        const double theta = static_cast<double>(n) * 2.0 * M_PI / (static_cast<double>(kPoseNums) * 4.0);
        Eigen::Matrix3d R = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        Eigen::Vector3d t(kRadius * std::cos(theta) - kRadius, kRadius * std::sin(theta), std::sin(2.0 * theta));
        camera_poses.emplace_back(R, t);
    }
    return camera_poses;
}

Eigen::Vector3d SampleWorldPoint() {
    std::default_random_engine generator(42);
    std::uniform_real_distribution<double> xy_rand(-4.0, 4.0);
    std::uniform_real_distribution<double> z_rand(8.0, 10.0);
    return Eigen::Vector3d(xy_rand(generator), xy_rand(generator), z_rand(generator));
}

void ProjectPointToAllObservations(const Eigen::Vector3d& Pw, std::vector<Pose>& camera_poses) {
    for (int i = kStartFrameId; i < static_cast<int>(camera_poses.size()); ++i) {
        const Eigen::Matrix3d Rcw = camera_poses[i].Rwc.transpose();
        const Eigen::Vector3d Pc = Rcw * (Pw - camera_poses[i].twc);
        camera_poses[i].uv = Eigen::Vector2d(Pc.x() / Pc.z(), Pc.y() / Pc.z());
    }
}

Eigen::Vector3d TriangulateFromNormalizedObservations(const std::vector<Pose>& camera_poses) {
    const int observation_count = static_cast<int>(camera_poses.size()) - kStartFrameId;
    Eigen::MatrixXd D(observation_count * 2, 4);

    for (int j = 0; j < observation_count; ++j) {
        const int frame_id = j + kStartFrameId;
        const Eigen::Matrix3d Rcw = camera_poses[frame_id].Rwc.transpose();
        const Eigen::Vector3d tcw = -Rcw * camera_poses[frame_id].twc;

        Eigen::Matrix<double, 3, 4> P;
        P.block<3, 3>(0, 0) = Rcw;
        P.col(3) = tcw;

        const Eigen::RowVector4d P1 = P.row(0);
        const Eigen::RowVector4d P2 = P.row(1);
        const Eigen::RowVector4d P3 = P.row(2);

        D.row(2 * j) = camera_poses[frame_id].uv.x() * P3 - P1;
        D.row(2 * j + 1) = camera_poses[frame_id].uv.y() * P3 - P2;
    }

    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(D, Eigen::ComputeFullV);
    const Eigen::Vector4d homogeneous_point = svd.matrixV().col(3);
    return homogeneous_point.head<3>() / homogeneous_point(3);
}

int main() {
    std::vector<Pose> camera_pose = BuildCameraTrajectory();
    const Eigen::Vector3d Pw = SampleWorldPoint();
    ProjectPointToAllObservations(Pw, camera_pose);

    const Eigen::Vector3d P_est = TriangulateFromNormalizedObservations(camera_pose);
    const Eigen::Vector3d error = P_est - Pw;

    std::cout << "Ground truth: " << Pw.transpose() << std::endl;
    std::cout << "Estimated:    " << P_est.transpose() << std::endl;
    std::cout << "Error norm:   " << error.norm() << std::endl;
    return 0;
}
