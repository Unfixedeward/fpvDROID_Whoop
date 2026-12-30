// HoverWhoop: which way each point of the picture looks. An FPV lens bends straight lines: a point's distance from the
// middle goes with the angle itself (equidistant), not with its tangent.
#pragma once
#include "maths.h"

namespace kp::pilot {

struct Point {
  double u = 0, v = 0;  // of the picture's width and height, 0..1
};

class Camera {
public:
  // fov: corner to corner of a 4:3 picture, degrees; tilt: up from the drone's nose, degrees
  explicit Camera(double fov_deg = 160, double tilt_deg = 25)
      : _f(kDiagonal / (rad(std::clamp(fov_deg, 60., 230.)) / 2)), _ct(std::cos(rad(tilt_deg))), _st(std::sin(rad(tilt_deg))) {}

  // The direction a point looks in, in the drone's axes (x forward, y right, z down)
  Vec3 ray(Point p) const {
    const double x = (p.u - 0.5) * 2 * kHalfWide, y = (p.v - 0.5) * 2, r = std::hypot(x, y), a = r / _f;
    const double k = r > 1e-9 ? std::sin(a) / r : 1 / _f;
    return to_body({std::cos(a), x * k, y * k});
  }
  // Where a direction is in the picture. False: behind the lens.
  bool point(const Vec3 &body, Point &p) const {
    const Vec3 c = to_camera(body);
    const double side = std::hypot(c.y, c.z);
    if (side < 1e-12 && c.x < 0) return false;
    const double a = std::atan2(side, c.x), k = side > 1e-9 ? a * _f / side : _f / c.x;
    p = {c.y * k / (2 * kHalfWide) + 0.5, c.z * k / 2 + 0.5};
    return a < 2.6;
  }

private:
  static constexpr double kHalfWide = 4. / 3, kDiagonal = 5. / 3;  // in half heights
  // the camera's own axes: x along the lens, y right, z down
  Vec3 to_body(const Vec3 &c) const { return {c.x * _ct + c.z * _st, c.y, -c.x * _st + c.z * _ct}; }
  Vec3 to_camera(const Vec3 &b) const { return {b.x * _ct - b.z * _st, b.y, b.x * _st + b.z * _ct}; }
  double _f, _ct, _st;
};

}  // namespace kp::pilot
