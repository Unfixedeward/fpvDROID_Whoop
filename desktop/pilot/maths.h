// HoverWhoop: the few vectors and matrices the autopilot needs. Body axes as Betaflight's: x forward, y right, z down.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace kp::pilot {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kGravity = 9.81;  // m/s2
constexpr double rad(double deg) { return deg * kPi / 180; }
constexpr double deg(double r) { return r * 180 / kPi; }
inline double wrap(double a) { return std::remainder(a, 2 * kPi); }  // into -pi..pi

struct Vec3 {
  double x = 0, y = 0, z = 0;
  Vec3 operator+(const Vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double k) const { return {x * k, y * k, z * k}; }
  double dot(const Vec3 &o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3 &o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
  double length() const { return std::sqrt(dot(*this)); }
  Vec3 unit() const { return *this * (1 / length()); }
};

struct Mat3 {
  double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  Vec3 operator*(const Vec3 &v) const {
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
  }
  Mat3 transposed() const {
    Mat3 r;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) r.m[i][j] = m[j][i];
    return r;
  }
};

// Body to level world axes, from Betaflight's angles: roll right side down, pitch nose DOWN (as its stick: forward), yaw
// nose right.
inline Mat3 body_to_world(double roll, double forward, double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(-forward), sp = std::sin(-forward),
               cy = std::cos(yaw), sy = std::sin(yaw);
  Mat3 r;
  r.m[0][0] = cp * cy, r.m[0][1] = sr * sp * cy - cr * sy, r.m[0][2] = cr * sp * cy + sr * sy;
  r.m[1][0] = cp * sy, r.m[1][1] = sr * sp * sy + cr * cy, r.m[1][2] = cr * sp * sy - sr * cy;
  r.m[2][0] = -sp, r.m[2][1] = sr * cp, r.m[2][2] = cr * cp;
  return r;
}

// a x = b for a symmetric positive a of n rows, in place (Cholesky). False: it is not positive.
template <int N>
bool solve(std::array<std::array<double, N>, N> a, const std::array<double, N> &b, std::array<double, N> &x) {
  for (int i = 0; i < N; i++)
    for (int j = 0; j <= i; j++) {
      double s = a[i][j];
      for (int k = 0; k < j; k++) s -= a[i][k] * a[j][k];
      if (i == j) {
        if (!(s > 1e-12)) return false;
        a[i][i] = std::sqrt(s);
      } else {
        a[i][j] = s / a[j][j];
      }
    }
  std::array<double, N> y{};
  for (int i = 0; i < N; i++) {
    double s = b[i];
    for (int k = 0; k < i; k++) s -= a[i][k] * y[k];
    y[i] = s / a[i][i];
  }
  for (int i = N - 1; i >= 0; i--) {
    double s = y[i];
    for (int k = i + 1; k < N; k++) s -= a[k][i] * x[k];
    x[i] = s / a[i][i];
  }
  return true;
}

}  // namespace kp::pilot
