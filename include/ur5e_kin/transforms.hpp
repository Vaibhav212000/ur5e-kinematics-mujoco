#pragma once
#include <Eigen/Dense>
#include <cmath>

namespace ur5e_kin {

// Elementary rotation about x by angle a [rad]
inline Eigen::Matrix3d rotX(double a) {
  Eigen::Matrix3d R;
  R << 1, 0,            0,
       0, std::cos(a), -std::sin(a),
       0, std::sin(a),  std::cos(a);
  return R;
}

// Elementary rotation about y
inline Eigen::Matrix3d rotY(double a) {
  Eigen::Matrix3d R;
  R <<  std::cos(a), 0, std::sin(a),
        0,           1, 0,
       -std::sin(a), 0, std::cos(a);
  return R;
}

// Elementary rotation about z
inline Eigen::Matrix3d rotZ(double a) {
  Eigen::Matrix3d R;
  R << std::cos(a), -std::sin(a), 0,
       std::sin(a),  std::cos(a), 0,
       0,            0,           1;
  return R;
}

// Pack rotation R and position p into a 4x4 homogeneous transform
inline Eigen::Matrix4d homogeneous(const Eigen::Matrix3d& R, const Eigen::Vector3d& p) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = R;   // top-left 3x3 = rotation
  T.block<3, 1>(0, 3) = p;   // last column  = position
  return T;
}

// Decompose R = Rz(yaw) * Ry(pitch) * Rx(roll) back into (yaw, pitch, roll)
inline Eigen::Vector3d eulerZYX(const Eigen::Matrix3d& R) {
  double yaw   = std::atan2(R(1, 0), R(0, 0));
  double pitch = std::atan2(-R(2, 0), std::sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2)));
  double roll  = std::atan2(R(2, 1), R(2, 2));
  return Eigen::Vector3d(yaw, pitch, roll);
}


// 4x4 transform that only rotates
inline Eigen::Matrix4d rotation(const Eigen::Matrix3d& R) {
  return homogeneous(R, Eigen::Vector3d::Zero());
}

// 4x4 transform that only translates
inline Eigen::Matrix4d translation(const Eigen::Vector3d& p) {
  return homogeneous(Eigen::Matrix3d::Identity(), p);
}

}
