#pragma once

#include <cmath>
#include <cstdint>

namespace veng {

/// Row-major 3x3 matrix. Defaults to identity.
template <typename T>
class Matrix3 {
public:
  T m_data[3][3];

  Matrix3() { Identity(); }

  Matrix3(T m00, T m01, T m02, T m10, T m11, T m12, T m20, T m21, T m22) {
    m_data[0][0] = m00;
    m_data[0][1] = m01;
    m_data[0][2] = m02;
    m_data[1][0] = m10;
    m_data[1][1] = m11;
    m_data[1][2] = m12;
    m_data[2][0] = m20;
    m_data[2][1] = m21;
    m_data[2][2] = m22;
  }

  void Identity() {
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        m_data[i][j] = (i == j) ? T(1) : T(0);
  }

  T& operator()(int row, int col) { return m_data[row][col]; }
  const T& operator()(int row, int col) const { return m_data[row][col]; }

  Matrix3 operator*(const Matrix3& rhs) const {
    Matrix3 result;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        result.m_data[i][j] = T(0);
        for (int k = 0; k < 3; ++k) {
          result.m_data[i][j] += m_data[i][k] * rhs.m_data[k][j];
        }
      }
    }
    return result;
  }

  Matrix3& operator*=(const Matrix3& rhs) {
    *this = *this * rhs;
    return *this;
  }

  void TransformPoint(T& x, T& y, T& z) const {
    T rx = m_data[0][0] * x + m_data[0][1] * y + m_data[0][2] * z;
    T ry = m_data[1][0] * x + m_data[1][1] * y + m_data[1][2] * z;
    T rz = m_data[2][0] * x + m_data[2][1] * y + m_data[2][2] * z;
    x = rx;
    y = ry;
    z = rz;
  }

  /// Returns false for a near-zero determinant.
  bool Inverse(Matrix3& out) const {
    T det = m_data[0][0] * (m_data[1][1] * m_data[2][2] - m_data[1][2] * m_data[2][1]) -
            m_data[0][1] * (m_data[1][0] * m_data[2][2] - m_data[1][2] * m_data[2][0]) +
            m_data[0][2] * (m_data[1][0] * m_data[2][1] - m_data[1][1] * m_data[2][0]);

    if (std::abs(det) < T(1e-12))
      return false;

    T invDet = T(1) / det;
    out.m_data[0][0] = (m_data[1][1] * m_data[2][2] - m_data[1][2] * m_data[2][1]) * invDet;
    out.m_data[0][1] = -(m_data[0][1] * m_data[2][2] - m_data[0][2] * m_data[2][1]) * invDet;
    out.m_data[0][2] = (m_data[0][1] * m_data[1][2] - m_data[0][2] * m_data[1][1]) * invDet;
    out.m_data[1][0] = -(m_data[1][0] * m_data[2][2] - m_data[1][2] * m_data[2][0]) * invDet;
    out.m_data[1][1] = (m_data[0][0] * m_data[2][2] - m_data[0][2] * m_data[2][0]) * invDet;
    out.m_data[1][2] = -(m_data[0][0] * m_data[1][2] - m_data[0][2] * m_data[1][0]) * invDet;
    out.m_data[2][0] = (m_data[1][0] * m_data[2][1] - m_data[1][1] * m_data[2][0]) * invDet;
    out.m_data[2][1] = -(m_data[0][0] * m_data[2][1] - m_data[0][1] * m_data[2][0]) * invDet;
    out.m_data[2][2] = (m_data[0][0] * m_data[1][1] - m_data[0][1] * m_data[1][0]) * invDet;
    return true;
  }

  bool operator==(const Matrix3& o) const {
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        if (m_data[i][j] != o.m_data[i][j])
          return false;
    return true;
  }
  bool operator!=(const Matrix3& o) const { return !(*this == o); }
};

using Matrix3f = Matrix3<float>;

using Matrix3d = Matrix3<double>;

}  // namespace veng
