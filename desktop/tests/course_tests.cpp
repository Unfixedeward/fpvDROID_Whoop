// Tests for Course (loops, tube hits, plane crossings, text round-trip, and bad input rejection).
#include <cmath>
#include <string>

#include "checks.h"
#include "pilot/course.h"

namespace {

using kp::pilot::Course;
using kp::pilot::Crossing;
using kp::pilot::Loop;
using kp::pilot::Vec3;

const std::string kRealCourse =
    "red 0.015 0.000,-0.140,-1.207 0.000,0.140,-1.207 0.000,0.321,-1.027 0.000,0.321,-0.753 "
    "0.000,0.140,-0.573 0.000,-0.140,-0.573 0.000,-0.321,-0.753 0.000,-0.321,-1.027\n"
    "yellow 0.015 -0.008,-0.733,-1.113 0.019,-0.482,-1.098 0.036,-0.329,-0.926 0.036,-0.344,-0.680 "
    "0.019,-0.515,-0.527 -0.008,-0.766,-0.541 -0.025,-0.918,-0.713 -0.025,-0.904,-0.960\n"
    "blue 0.015 0.058,0.558,-0.857 0.061,0.761,-0.853 0.063,0.889,-0.720 0.063,0.886,-0.522 "
    "0.061,0.753,-0.393 0.058,0.550,-0.397 0.056,0.421,-0.530 0.056,0.425,-0.728\n";

Vec3 loop_center(const Loop &lp) {
  Vec3 c;
  for (const Vec3 &p : lp.corner) c = c + p;
  return c * (1.0 / 8.0);
}

void test_real_loops_through_and_outside(const Course &course) {
  SAME(course.loops().size(), static_cast<std::size_t>(3));
  SAME(course.loops()[0].name, std::string("red"));
  SAME(course.loops()[1].name, std::string("yellow"));
  SAME(course.loops()[2].name, std::string("blue"));

  // Through the middle of each loop both ways.
  for (int i = 0; i < 3; i++) {
    const Vec3 mid = loop_center(course.loops()[static_cast<std::size_t>(i)]);
    const Vec3 front = mid + Vec3{-0.4, 0.0, 0.0};
    const Vec3 back = mid + Vec3{0.4, 0.0, 0.0};

    const auto fwd = course.through(front, back);
    CHECK(fwd.has_value());
    if (fwd) {
      SAME(fwd->loop, i);
      SAME(fwd->way, 1);
    }

    const auto rev = course.through(back, front);
    CHECK(rev.has_value());
    if (rev) {
      SAME(rev->loop, i);
      SAME(rev->way, -1);
    }

    // No tube hit through the middle with a 5 cm ball.
    SAME(course.hit(front, back, 0.05), std::optional<int>{});
    SAME(course.hit(back, front, 0.05), std::optional<int>{});
  }

  // Past the outside: above, below, far left, far right.
  const Vec3 outside[] = {
      {0.0, 0.0, -1.50},   // above red
      {0.0, 0.0, -0.25},   // below red
      {0.0, -1.20, -0.82}, // left of yellow
      {0.0, 1.20, -0.62},  // right of blue
      {0.0, 0.37, -0.35},  // below gap between red and blue
  };
  for (const Vec3 &p : outside) {
    const Vec3 a = p + Vec3{-0.5, 0.0, 0.0};
    const Vec3 b = p + Vec3{0.5, 0.0, 0.0};
    CHECK(!course.through(a, b).has_value());
    CHECK(!course.through(b, a).has_value());
    SAME(course.hit(a, b, 0.02), std::optional<int>{});
  }
}

void test_hits_and_sweeps(const Course &course) {
  // Head-on into a tube of each loop (midpoint of top segment 0-1).
  for (int i = 0; i < 3; i++) {
    const Loop &lp = course.loops()[static_cast<std::size_t>(i)];
    const Vec3 tube_mid = (lp.corner[0] + lp.corner[1]) * 0.5;
    const Vec3 start = tube_mid + Vec3{-0.3, 0.0, 0.0};
    SAME(course.hit(start, tube_mid, 0.01), std::optional<int>{i});

    // A 1 m step that jumps completely over the tube still hits (even for r = 0).
    const Vec3 jump_a = tube_mid + Vec3{-0.5, 0.0, 0.0};
    const Vec3 jump_b = tube_mid + Vec3{0.5, 0.0, 0.0};
    SAME(course.hit(jump_a, jump_b, 0.0), std::optional<int>{i});
    SAME(course.hit(jump_a, jump_b, 0.02), std::optional<int>{i});
  }

  // A ball with r = 0.05 clears the middle of red, but touches within 0.05 of a tube.
  const Loop &red = course.loops()[0];
  const Vec3 red_mid = loop_center(red);
  SAME(course.hit(red_mid + Vec3{-0.4, 0, 0}, red_mid + Vec3{0.4, 0, 0}, 0.05), std::optional<int>{});

  // Top edge of red is at x = 0, z = -1.207, y in [-0.140, 0.140], tube_r = 0.015.
  // Surface of tube on the inside (toward center, larger z) is at z = -1.207 + 0.015 = -1.192.
  // Passing at z = -1.192 + 0.049 = -1.143 is within 0.05 of the tube surface -> hits!
  SAME(course.hit({-0.3, 0.0, -1.143}, {0.3, 0.0, -1.143}, 0.05), std::optional<int>{0});
  // Passing at z = -1.192 + 0.051 = -1.141 is more than 0.05 from the tube surface -> misses!
  SAME(course.hit({-0.3, 0.0, -1.141}, {0.3, 0.0, -1.141}, 0.05), std::optional<int>{});

  // Also check approaching from in front of the tube without crossing x = 0:
  // Tube front surface is at x = -0.015. Stopping at x = -0.064 (distance 0.049 to surface) hits with r = 0.05.
  SAME(course.hit({-0.3, 0.0, -1.207}, {-0.064, 0.0, -1.207}, 0.05), std::optional<int>{0});
  // Stopping at x = -0.066 (distance 0.051 to surface) misses with r = 0.05.
  SAME(course.hit({-0.3, 0.0, -1.207}, {-0.066, 0.0, -1.207}, 0.05), std::optional<int>{});

  // Sliding sideways in front of all three loops hits nothing and crosses nothing.
  // Minimum corner x across all three loops is -0.025 (yellow), tube_r = 0.015.
  // At x = -0.15 with r = 0.05, clearance is > 0.06 m everywhere.
  SAME(course.hit({-0.15, -1.5, -0.85}, {-0.15, 1.5, -0.85}, 0.05), std::optional<int>{});
  CHECK(!course.through({-0.15, -1.5, -0.85}, {-0.15, 1.5, -0.85}).has_value());

  // Zero-length steps work cleanly.
  const Vec3 on_tube = (red.corner[0] + red.corner[1]) * 0.5;
  SAME(course.hit(on_tube, on_tube, 0.0), std::optional<int>{0});
  SAME(course.hit(on_tube + Vec3{-0.064, 0.0, 0.0}, on_tube + Vec3{-0.064, 0.0, 0.0}, 0.05), std::optional<int>{0});
  SAME(course.hit(on_tube + Vec3{-0.066, 0.0, 0.0}, on_tube + Vec3{-0.066, 0.0, 0.0}, 0.05), std::optional<int>{});
  SAME(course.hit(red_mid, red_mid, 0.05), std::optional<int>{});
  CHECK(!course.through(red_mid, red_mid).has_value());
}

void test_plane_boundary_counts_once(const Course &course) {
  for (int i = 0; i < 3; i++) {
    const Vec3 mid = loop_center(course.loops()[static_cast<std::size_t>(i)]);
    const Vec3 front = mid + Vec3{-0.3, 0.0, 0.0};
    const Vec3 back = mid + Vec3{0.3, 0.0, 0.0};

    // Consecutive forward steps meeting right on the best-fit plane: count once, not twice.
    const auto f1 = course.through(front, mid);
    const auto f2 = course.through(mid, back);
    const int fwd_count = (f1 ? 1 : 0) + (f2 ? 1 : 0);
    SAME(fwd_count, 1);
    const Crossing fc = f1 ? *f1 : *f2;
    SAME(fc.loop, i);
    SAME(fc.way, 1);

    // Consecutive backward steps meeting right on the best-fit plane: count once, not twice.
    const auto r1 = course.through(back, mid);
    const auto r2 = course.through(mid, front);
    const int rev_count = (r1 ? 1 : 0) + (r2 ? 1 : 0);
    SAME(rev_count, 1);
    const Crossing rc = r1 ? *r1 : *r2;
    SAME(rc.loop, i);
    SAME(rc.way, -1);

    // Moving within the plane does not cross.
    const Vec3 mid2 = mid + Vec3{0.0, 0.0, -0.05};
    if (i == 0) CHECK(!course.through(mid, mid2).has_value());
  }
}

void test_first_touched_and_crossed_order() {
  // Loop 0 is further away (x = 1.0), loop 1 is closer (x = 0.0).
  const std::string stacked =
      "far 0.02 1,-0.1,-0.9 1,0.1,-0.9 1,0.3,-0.7 1,0.3,-0.5 1,0.1,-0.3 1,-0.1,-0.3 1,-0.3,-0.5 1,-0.3,-0.7\n"
      "near 0.02 0,-0.1,-0.9 0,0.1,-0.9 0,0.3,-0.7 0,0.3,-0.5 0,0.1,-0.3 0,-0.1,-0.3 0,-0.3,-0.5 0,-0.3,-0.7\n";
  std::string why;
  const auto c = Course::read(stacked, why);
  CHECK(c.has_value());
  if (!c) return;

  // Flying along the top tubes from x = -0.5 to x = 1.5 hits loop 1 (near, x=0) first.
  SAME(c->hit({-0.5, 0.0, -0.9}, {1.5, 0.0, -0.9}, 0.01), std::optional<int>{1});
  // Flying backwards from x = 1.5 to x = -0.5 hits loop 0 (far, x=1) first.
  SAME(c->hit({1.5, 0.0, -0.9}, {-0.5, 0.0, -0.9}, 0.01), std::optional<int>{0});

  // Flying through both middles returns the first loop crossed.
  const auto fwd = c->through({-0.5, 0.0, -0.6}, {1.5, 0.0, -0.6});
  CHECK(fwd.has_value());
  if (fwd) {
    SAME(fwd->loop, 1);
    SAME(fwd->way, 1);
  }
  const auto rev = c->through({1.5, 0.0, -0.6}, {-0.5, 0.0, -0.6});
  CHECK(rev.has_value());
  if (rev) {
    SAME(rev->loop, 0);
    SAME(rev->way, -1);
  }
}

void test_tilted_nonflat_and_skew_hit() {
  // 45-degree yawed octagon centered at (0, 0, -1), with slight out-of-plane warp (+/- 0.004 m).
  // Normal of unwarped plane is (cos 45, -sin 45, 0) = (0.7071, -0.7071, 0).
  // Tangent along plane is (sin 45, cos 45, 0) and (0, 0, 1).
  const double s = std::sqrt(0.5);
  const double offs[8][3] = {
      {-0.15, -0.35, 0.004},  {0.15, -0.35, -0.004}, {0.35, -0.15, 0.004},  {0.35, 0.15, -0.004},
      {0.15, 0.35, 0.004},    {-0.15, 0.35, -0.004}, {-0.35, 0.15, 0.004},  {-0.35, -0.15, -0.004},
  };
  std::string line = "tilted 0.015";
  for (int i = 0; i < 8; i++) {
    const double u = offs[i][0];
    const double v = offs[i][1];
    const double w = offs[i][2];  // slight warp along normal
    const double x = u * s + w * s;
    const double y = u * s - w * s;
    const double z = -1.0 + v;
    line += " " + std::to_string(x) + "," + std::to_string(y) + "," + std::to_string(z);
  }
  std::string why;
  const auto c = Course::read(line, why);
  CHECK(c.has_value());
  if (!c) return;

  // Step staying strictly on the front (smaller-x) side of the tilted plane, even though it crosses x = 0:
  // At (x=-0.05, y=0.05), n.p = -0.05*s - 0.05*s = -0.1*s < 0.
  // At (x=+0.05, y=0.15), n.p = +0.05*s - 0.15*s = -0.1*s < 0.
  CHECK(!c->through({-0.05, 0.05, -1.0}, {0.05, 0.15, -1.0}).has_value());

  // Step crossing the tilted plane perpendicular to it:
  const auto fwd = c->through({-0.1, 0.1, -1.0}, {0.1, -0.1, -1.0});
  CHECK(fwd.has_value());
  if (fwd) {
    SAME(fwd->loop, 0);
    SAME(fwd->way, 1);
  }
  const auto rev = c->through({0.1, -0.1, -1.0}, {-0.1, 0.1, -1.0});
  CHECK(rev.has_value());
  if (rev) {
    SAME(rev->loop, 0);
    SAME(rev->way, -1);
  }

  // Skew segment closest-distance test against red's top tube: (0,-0.14,-1.207) to (0,0.14,-1.207).
  // Segment from (-0.5, 0, -1.207 + 0.1) to (0.5, 0, -1.207 + 0.1) is skew with exact distance 0.1 m.
  std::string why2;
  const auto real_c = Course::read(kRealCourse, why2);
  CHECK(real_c.has_value());
  if (!real_c) return;
  // Combined radius = r + 0.015; distance = 0.1 -> threshold r = 0.085.
  SAME(real_c->hit({-0.5, 0.0, -1.107}, {0.5, 0.0, -1.107}, 0.0849), std::optional<int>{});
  SAME(real_c->hit({-0.5, 0.0, -1.107}, {0.5, 0.0, -1.107}, 0.0851), std::optional<int>{0});

  // Moving parallel above red's top tube (y from -0.14 to 0.14 at x=0, z=-1.207), clear of the bevels:
  // Passing at x = 0, z = -1.247 (0.04 m above axis) -> hits with r=0.05 (R=0.065), misses with r=0.02 (R=0.035).
  SAME(real_c->hit({0.0, -0.5, -1.247}, {0.0, 0.5, -1.247}, 0.05), std::optional<int>{0});
  SAME(real_c->hit({0.0, -0.5, -1.247}, {0.0, 0.5, -1.247}, 0.02), std::optional<int>{});
  // Approaching corner 0 (0, -0.140, -1.207) at z = -1.267 (dz = -0.060):
  // Stopping at y = -0.167 (dist = 0.0658 > 0.065) misses; stopping at y = -0.164 (dist = 0.0646 < 0.065) hits.
  SAME(real_c->hit({0.0, -0.5, -1.267}, {0.0, -0.167, -1.267}, 0.05), std::optional<int>{});
  SAME(real_c->hit({0.0, -0.5, -1.267}, {0.0, -0.164, -1.267}, 0.05), std::optional<int>{0});
}

void test_roundtrip(const Course &course) {
  const std::string serialized = course.text();
  std::string why = "should be cleared";
  const auto again = Course::read(serialized, why);
  CHECK(again.has_value());
  SAME(why, std::string{});
  if (!again) return;

  SAME(again->loops().size(), course.loops().size());
  for (std::size_t i = 0; i < course.loops().size(); i++) {
    const Loop &a = course.loops()[i];
    const Loop &b = again->loops()[i];
    SAME(b.name, a.name);
    SAME(b.tube_r, a.tube_r);
    for (int k = 0; k < 8; k++) {
      SAME(b.corner[static_cast<std::size_t>(k)].x, a.corner[static_cast<std::size_t>(k)].x);
      SAME(b.corner[static_cast<std::size_t>(k)].y, a.corner[static_cast<std::size_t>(k)].y);
      SAME(b.corner[static_cast<std::size_t>(k)].z, a.corner[static_cast<std::size_t>(k)].z);
    }
  }
  SAME(again->text(), serialized);

  // Empty course also round-trips cleanly.
  const Course empty;
  SAME(empty.text(), std::string{});
  const auto empty2 = Course::read(empty.text(), why);
  CHECK(empty2.has_value());
  if (empty2) SAME(empty2->loops().size(), static_cast<std::size_t>(0));
}

void test_bad_inputs() {
  const char *bad_cases[] = {
      // Only a name
      "red",
      // Fewer than 8 corners (7)
      "red 0.015 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1",
      // More than 8 corners (9)
      "red 0.015 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1 2,2,2",
      // Radius not a number
      "red nope 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      // Radius with trailing garbage
      "red 0.015m 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      // Radius zero
      "red 0 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      // Radius negative
      "red -0.015 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      // Radius NaN / Inf / overflow
      "red nan 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red inf 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red 1e500 0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      // Corner missing coordinate / extra coordinate / empty field
      "red 0.015 0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red 0.015 0,0,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red 0.015 0,,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      // Corner not a number
      "red 0.015 0,x,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      // Corner not finite / garbage after exponent
      "red 0.015 nan,0,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red 0.015 0,inf,0 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red 0.015 0,0,-inf 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red 0.015 0,0,1e500 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
      "red 0.015 0,0,1e-500xyz 1,0,0 1,1,0 0,1,0 0,0,1 1,0,1 1,1,1 0,1,1",
  };
  for (const char *bad : bad_cases) {
    std::string why;
    const auto c = Course::read(bad, why);
    CHECK(!c.has_value());
    CHECK(!why.empty());
  }

  // CRLF line endings and blank lines are accepted.
  std::string crlf = kRealCourse;
  for (std::size_t pos = 0; (pos = crlf.find('\n', pos)) != std::string::npos; pos += 2) {
    crlf.replace(pos, 1, "\r\n");
  }
  crlf = "\r\n" + crlf + "\r\n";
  std::string why;
  const auto c = Course::read(crlf, why);
  CHECK(c.has_value());
  if (c) SAME(c->loops().size(), static_cast<std::size_t>(3));
}

}  // namespace

int main() {
  std::string why;
  const auto course = Course::read(kRealCourse, why);
  CHECK(course.has_value());
  SAME(why, std::string{});
  if (course) {
    test_real_loops_through_and_outside(*course);
    test_hits_and_sweeps(*course);
    test_plane_boundary_counts_once(*course);
    test_roundtrip(*course);
  }
  test_first_touched_and_crossed_order();
  test_tilted_nonflat_and_skew_hit();
  test_bad_inputs();
  return done("course_tests");
}
