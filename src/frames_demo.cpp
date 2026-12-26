#include <iostream>
#include "ur5e_kin/transforms.hpp"

using namespace ur5e_kin;

int main() {
  const double deg = M_PI / 180.0;   // multiply degrees by this to get radians
  const Eigen::IOFormat fmt(3);      // print with 3 significant digits

  // 1) Elementary rotation: columns = where the new x, y, z axes point
  std::cout << "1) Rz(90 deg):\n" << rotZ(90 * deg).format(fmt) << "\n\n";

  // 2) Properties of rotations (video 10)
  Eigen::Matrix3d R = rotZ(30 * deg) * rotY(20 * deg) * rotX(10 * deg);
  std::cout << "2) R * R^T (should be identity):\n" << (R * R.transpose()).format(fmt) << "\n";
  std::cout << "   det(R) (should be 1): " << R.determinant() << "\n\n";

  // 3) Order matters (phone experiment)
  Eigen::Matrix3d A = rotZ(90 * deg) * rotX(90 * deg);
  Eigen::Matrix3d B = rotX(90 * deg) * rotZ(90 * deg);
  std::cout << "3) Rz*Rx:\n" << A.format(fmt) << "\n   Rx*Rz:\n" << B.format(fmt) << "\n\n";

  // 4) Composition then decomposition (video 9)
  Eigen::Vector3d e = eulerZYX(R) / deg;
  std::cout << "4) Built with yaw=30 pitch=20 roll=10 -> decomposed: yaw=" << e(0)
            << " pitch=" << e(1) << " roll=" << e(2) << "\n\n";

  // 5) Chaining homogeneous transforms (video 11)
  Eigen::Matrix4d T1 = homogeneous(rotZ(90 * deg), Eigen::Vector3d(1, 0, 0));
  Eigen::Matrix4d T2 = homogeneous(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.5, 0, 0));
  Eigen::Matrix4d T  = T1 * T2;
  std::cout << "5) T1*T2 position: " << T.block<3, 1>(0, 3).transpose().format(fmt) << "\n";
  return 0;
}
