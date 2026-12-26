#pragma once
#include <array>
#include "ur5e_kin/transforms.hpp"

namespace ur5e_kin {

// One row of the DH table. theta is missing on purpose: it's the joint angle (input)
struct DHRow {
  double d;
  double a;
  double alpha;
};

// UR5e standard DH parameters (Universal Robots official values)
inline const std::array<DHRow, 6> kUR5eDH = {{
    {0.1625,  0.0,     M_PI / 2},
    {0.0,    -0.425,   0.0},
    {0.0,    -0.3922,  0.0},
    {0.1333,  0.0,     M_PI / 2},
    {0.0997,  0.0,    -M_PI / 2},
    {0.0996,  0.0,     0.0},
}};

// 6 joint angles [rad]
using JointVector = Eigen::Matrix<double, 6, 1>;

// One joint's transform, standard DH: rotZ(theta) * transZ(d) * transX(a) * rotX(alpha)
inline Eigen::Matrix4d dhTransform(double theta, double d, double a, double alpha) {
  return rotation(rotZ(theta)) * translation(Eigen::Vector3d(0, 0, d)) *
         translation(Eigen::Vector3d(a, 0, 0)) * rotation(rotX(alpha));
}

// Forward kinematics: base -> tool flange = T1 * T2 * ... * T6
inline Eigen::Matrix4d forwardKinematics(const JointVector& q) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  for (int i = 0; i < 6; ++i) {
    T = T * dhTransform(q(i), kUR5eDH[i].d, kUR5eDH[i].a, kUR5eDH[i].alpha);
  }
  return T;
}

}
