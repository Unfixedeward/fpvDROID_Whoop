// HoverWhoop: course loops for Practice: loading, saving, exact swept-ball tube hits, and best-fit plane crossings.
#pragma once
#include <array>
#include <optional>
#include <string>
#include <vector>

#include "maths.h"

namespace kp::pilot {

struct Loop {
  std::string name;
  double tube_r = 0.015;
  std::array<Vec3, 8> corner;
};  // m, along the middle of the tube, in order

struct Crossing {
  int loop;
  int way;
};  // way: +1 going to larger x, -1 back

class Course {
public:
  static std::optional<Course> read(const std::string &text, std::string &why);  // one loop a line
  std::string text() const;
  const std::vector<Loop> &loops() const;
  // The drone is a ball of radius r whose middle goes straight from a to b.
  std::optional<int> hit(const Vec3 &a, const Vec3 &b, double r) const;  // the first tube touched on the way: which loop
  std::optional<Crossing> through(const Vec3 &a, const Vec3 &b) const;   // the middle went through this loop's opening

private:
  struct Plane {
    bool valid = false;
    Vec3 center;
    Vec3 normal;
    Vec3 u;
    Vec3 v;
    std::array<double, 8> pu{};
    std::array<double, 8> pv{};
  };

  std::vector<Loop> _loops;
  std::vector<Plane> _planes;
};

}  // namespace kp::pilot
