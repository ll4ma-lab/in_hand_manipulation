/*
 * ROS-free stand-ins for the parts of ROS tf that ll4ma_kdl's robot_kdl.cpp uses.
 *
 * Matrix3x3::{setEulerYPR, getEulerYPR, setRotation, getRotation} follow ROS tf's
 * LinearMath/Matrix3x3.h, which is derived from Bullet:
 *
 *   Copyright (c) 2003-2006 Gino van den Bergen / Erwin Coumans  http://continuousphysics.com/Bullet/
 *
 *   This software is provided 'as-is', without any express or implied warranty.
 *   In no event will the authors be held liable for any damages arising from the use of this software.
 *   Permission is granted to anyone to use this software for any purpose,
 *   including commercial applications, and to alter it and redistribute it freely,
 *   subject to the following restrictions:
 *   1. The origin of this software must not be misrepresented; you must not claim that you wrote the
 *      original software. If you use this software in a product, an acknowledgment in the product
 *      documentation would be appreciated but is not required.
 *   2. Altered source versions must be plainly marked as such, and must not be misrepresented as being
 *      the original software.
 *   3. This notice may not be removed or altered from any source distribution.
 *
 * Altered for in_grasp_py: reduced to the members robot_kdl.cpp calls, double only, no SIMD.
 */
#ifndef LL4MA_COMPAT_TF_MATRIX_HPP
#define LL4MA_COMPAT_TF_MATRIX_HPP

#include <cmath>
#include <cstdio>

#include <Eigen/Core>
#include <kdl/frames.hpp>

#ifndef ROS_ERROR
#define ROS_ERROR(...) (std::fprintf(stderr, __VA_ARGS__), std::fputc('\n', stderr))
#endif

namespace tf
{
class Quaternion
{
public:
  Quaternion() : v_{0.0, 0.0, 0.0, 1.0} {}
  Quaternion(double x, double y, double z, double w) : v_{x, y, z, w} {}
  void setValue(double x, double y, double z, double w)
  {
    v_[0] = x; v_[1] = y; v_[2] = z; v_[3] = w;
  }
  double x() const { return v_[0]; }
  double y() const { return v_[1]; }
  double z() const { return v_[2]; }
  double w() const { return v_[3]; }
  double length2() const { return v_[0] * v_[0] + v_[1] * v_[1] + v_[2] * v_[2] + v_[3] * v_[3]; }

private:
  double v_[4];
};

class Vector3
{
public:
  Vector3() : v_{0.0, 0.0, 0.0} {}
  Vector3(double x, double y, double z) : v_{x, y, z} {}
  double x() const { return v_[0]; }
  double y() const { return v_[1]; }
  double z() const { return v_[2]; }
  double &operator[](int i) { return v_[i]; }
  const double &operator[](int i) const { return v_[i]; }

private:
  double v_[3];
};

class Matrix3x3
{
public:
  Matrix3x3() {}
  Matrix3x3(double xx, double xy, double xz, double yx, double yy, double yz, double zx, double zy, double zz)
  {
    setValue(xx, xy, xz, yx, yy, yz, zx, zy, zz);
  }
  explicit Matrix3x3(const Quaternion &q) { setRotation(q); }

  Vector3 &operator[](int i) { return m_el[i]; }
  const Vector3 &operator[](int i) const { return m_el[i]; }

  void setValue(double xx, double xy, double xz, double yx, double yy, double yz, double zx, double zy, double zz)
  {
    m_el[0] = Vector3(xx, xy, xz);
    m_el[1] = Vector3(yx, yy, yz);
    m_el[2] = Vector3(zx, zy, zz);
  }

  void setRotation(const Quaternion &q)
  {
    double d = q.length2();
    double s = 2.0 / d;
    double xs = q.x() * s, ys = q.y() * s, zs = q.z() * s;
    double wx = q.w() * xs, wy = q.w() * ys, wz = q.w() * zs;
    double xx = q.x() * xs, xy = q.x() * ys, xz = q.x() * zs;
    double yy = q.y() * ys, yz = q.y() * zs, zz = q.z() * zs;
    setValue(1.0 - (yy + zz), xy - wz, xz + wy,
             xy + wz, 1.0 - (xx + zz), yz - wx,
             xz - wy, yz + wx, 1.0 - (xx + yy));
  }

  /// Rotation about fixed X (roll), then fixed Y (pitch), then fixed Z (yaw).
  void setEulerYPR(double yaw, double pitch, double roll)
  {
    double ci = std::cos(roll), cj = std::cos(pitch), ch = std::cos(yaw);
    double si = std::sin(roll), sj = std::sin(pitch), sh = std::sin(yaw);
    double cc = ci * ch, cs = ci * sh, sc = si * ch, ss = si * sh;
    setValue(cj * ch, sj * sc - cs, sj * cc + ss,
             cj * sh, sj * ss + cc, sj * cs - sc,
             -sj, cj * si, cj * ci);
  }
  void setRPY(double roll, double pitch, double yaw) { setEulerYPR(yaw, pitch, roll); }

  void getRotation(Quaternion &q) const
  {
    double trace = m_el[0].x() + m_el[1].y() + m_el[2].z();
    double temp[4];
    if (trace > 0.0)
    {
      double s = std::sqrt(trace + 1.0);
      temp[3] = s * 0.5;
      s = 0.5 / s;
      temp[0] = (m_el[2].y() - m_el[1].z()) * s;
      temp[1] = (m_el[0].z() - m_el[2].x()) * s;
      temp[2] = (m_el[1].x() - m_el[0].y()) * s;
    }
    else
    {
      int i = m_el[0].x() < m_el[1].y() ? (m_el[1].y() < m_el[2].z() ? 2 : 1) : (m_el[0].x() < m_el[2].z() ? 2 : 0);
      int j = (i + 1) % 3;
      int k = (i + 2) % 3;
      double s = std::sqrt(m_el[i][i] - m_el[j][j] - m_el[k][k] + 1.0);
      temp[i] = s * 0.5;
      s = 0.5 / s;
      temp[3] = (m_el[k][j] - m_el[j][k]) * s;
      temp[j] = (m_el[j][i] + m_el[i][j]) * s;
      temp[k] = (m_el[k][i] + m_el[i][k]) * s;
    }
    q.setValue(temp[0], temp[1], temp[2], temp[3]);
  }

  void getEulerYPR(double &yaw, double &pitch, double &roll, unsigned int solution_number = 1) const
  {
    struct Euler { double yaw, pitch, roll; };
    Euler euler_out, euler_out2;
    if (std::fabs(m_el[2].x()) >= 1)
    {
      euler_out.yaw = 0;
      euler_out2.yaw = 0;
      if (m_el[2].x() < 0)  // gimbal locked down
      {
        double delta = std::atan2(m_el[0].y(), m_el[0].z());
        euler_out.pitch = M_PI / 2.0;
        euler_out2.pitch = M_PI / 2.0;
        euler_out.roll = delta;
        euler_out2.roll = delta;
      }
      else  // gimbal locked up
      {
        double delta = std::atan2(-m_el[0].y(), -m_el[0].z());
        euler_out.pitch = -M_PI / 2.0;
        euler_out2.pitch = -M_PI / 2.0;
        euler_out.roll = delta;
        euler_out2.roll = delta;
      }
    }
    else
    {
      euler_out.pitch = -std::asin(m_el[2].x());
      euler_out2.pitch = M_PI - euler_out.pitch;
      euler_out.roll = std::atan2(m_el[2].y() / std::cos(euler_out.pitch), m_el[2].z() / std::cos(euler_out.pitch));
      euler_out2.roll = std::atan2(m_el[2].y() / std::cos(euler_out2.pitch), m_el[2].z() / std::cos(euler_out2.pitch));
      euler_out.yaw = std::atan2(m_el[1].x() / std::cos(euler_out.pitch), m_el[0].x() / std::cos(euler_out.pitch));
      euler_out2.yaw = std::atan2(m_el[1].x() / std::cos(euler_out2.pitch), m_el[0].x() / std::cos(euler_out2.pitch));
    }
    const Euler &e = solution_number == 1 ? euler_out : euler_out2;
    yaw = e.yaw;
    pitch = e.pitch;
    roll = e.roll;
  }
  void getRPY(double &roll, double &pitch, double &yaw, unsigned int solution_number = 1) const
  {
    getEulerYPR(yaw, pitch, roll, solution_number);
  }

private:
  Vector3 m_el[3];
};

/// tf_conversions/tf_eigen.h
template <typename Derived>
inline void matrixEigenToTF(const Eigen::MatrixBase<Derived> &e, Matrix3x3 &t)
{
  t.setValue(e(0, 0), e(0, 1), e(0, 2), e(1, 0), e(1, 1), e(1, 2), e(2, 0), e(2, 1), e(2, 2));
}

/// eigen_conversions/eigen_kdl.h: [vel; rot]
inline void twistKDLToEigen(const KDL::Twist &t, Eigen::Matrix<double, 6, 1> &e)
{
  for (int i = 0; i < 6; ++i)
    e[i] = t[i];
}
}  // namespace tf

#endif
