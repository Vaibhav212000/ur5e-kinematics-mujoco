#include <iostream>
#include "ur5e_kin/kinematics.hpp"

using namespace ur5e_kin;

void printPose(const std::string& name, const JointVector& q) {
  const Eigen::IOFormat fmt(4);
  Eigen::Matrix4d T = forwardKinematics(q);
  Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  Eigen::Vector3d p = T.block<3, 1>(0, 3);
  std::cout << name << "\n";
  std::cout << "  position [m]: " << p.transpose().format(fmt) << "\n";
  std::cout << "  rotation check: |R*R^T - I| = "
            << (R * R.transpose() - Eigen::Matrix3d::Identity()).norm()
            << ", det(R) = " << R.determinant() << "\n\n";
}

int main() {
  JointVector zero = JointVector::Zero();
  printPose("Zero pose (all joints 0)", zero);

  JointVector home;
  home << -1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0;  // from ur5e.xml keyframe "home"
  printPose("Home pose (Menagerie keyframe)", home);
  return 0;
}
