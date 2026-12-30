// HoverWhoop: how the camera moved from one picture to the next. Follows small patches of the picture (Lucas-Kanade on
// three sizes of it), and finds the one movement that explains most of them; the rest (someone walking by, the OSD, the
// ducts) are left out.
//
// What comes out is what one camera can tell apart: how far it seems to have turned about each axis, and how much nearer
// it came. Sliding right looks almost like turning right, and rising almost like nodding: how much of each lands where is in
// Motion::slide, and the estimator, which knows the turning from the flight controller, sorts them out.
#pragma once
#include <array>
#include <cstdint>
#include <random>
#include <vector>

#include "camera.h"
#include "drone.h"

namespace kp::pilot {

struct Motion {
  double t = 0;                      // the picture's time, s
  bool ok = false;                   // it could be told
  std::array<double, 4> moved{};     // since the picture before: roll, pitch (nose down), yaw (rad), forward (of the distance ahead)
  // What a slide to the right, and up, by one distance ahead adds to each of those
  std::array<std::array<double, 2>, 4> slide{};
  int followed = 0, agree = 0;       // patches, and those that say the same

  // Against a picture of a while ago, the anchor, which it does not creep away from: where the camera is, in the axes it had
  // then. roll, nose down, yaw (rad), forward, right, up (of the distance ahead). Turning moves all of the picture, sliding
  // hardly its edges: with a lens this wide the two can be told apart, and `sure` says how well (one over the variances).
  bool placed = false;
  int anchor = 0;
  std::array<double, 6> pose{};
  std::array<std::array<double, 6>, 6> sure{};
};

struct TrackedPoint {
  Point at;
  bool agrees = false;
};

class Tracker {
public:
  static constexpr int kWide = 360, kHigh = 242, kMost = 130;

  Tracker();
  void set_camera(const Camera &c);
  // Where not to look: the OSD's words, and the ducts at the bottom corners
  void set_still_parts(const std::vector<OsdPart> &osd, int osd_rows);
  // The next picture: rows of width x 4 bytes (R G B x), line 0 first.
  Motion next(const uint8_t *rgba, int width, int height, double t);
  Motion next_gray(const std::vector<uint8_t> &gray, double t);  // kWide x kHigh
  static void to_gray(const uint8_t *rgba, int width, int height, std::vector<uint8_t> &gray);
  void restart();
  const std::vector<TrackedPoint> &points() const { return _shown; }

private:
  static constexpr int kLevels = 3, kHalf = 8, kSide = 2 * kHalf + 1, kArea = kSide * kSide;
  struct Level {
    int w = 0, h = 0;
    std::vector<float> px;
    float at(int x, int y) const { return px[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)]; }
  };
  using Pyramid = std::array<Level, kLevels>;
  struct Patch {
    float val[kArea], gx[kArea], gy[kArea];
    float hxx = 0, hxy = 0, hyy = 0, mean = 0, contrast = 0;
  };
  struct Track {
    float x = 0, y = 0, px = 0, py = 0, vx = 0, vy = 0;
    int age = 0;           // pictures since its patch was taken
    int strange = 0;       // pictures in a row that it did not agree
    bool fresh = true;     // found in this picture: it has no movement yet
    bool anchored = false; // where it was, or would have been, in the anchor's picture:
    float ax = 0, ay = 0;
    int first = -1;        // its patch is the anchor's own picture of that place: which of _firsts
    std::array<Patch, kLevels> patch;
  };
  // The anchor's own patches. A patch that is taken anew now and then takes a little error with it each time, and in minutes
  // that adds up to half a metre; one that is always held against the same picture does not.
  struct First {
    float ax = 0, ay = 0;
    bool carried = false;  // a track has it
    std::array<Patch, kLevels> patch;
  };

  void build(const std::vector<uint8_t> &gray, Pyramid &p) const;
  bool take(const Pyramid &p, Track &t) const;
  bool follow(const Pyramid &p, Track &t) const;
  void find_firsts(const Pyramid &p);
  void find(const Pyramid &p);
  void learn_still(const std::vector<char> &agree, double turned_px);
  Motion explain(double t);
  void place(Motion &m);
  bool seen_from(float ax, float ay, const std::array<double, 6> &pose, double &x, double &y) const;
  bool blocked(float x, float y) const;

  Camera _camera;
  std::array<Pyramid, 2> _pictures;
  int _now = 0;
  bool _any = false;
  double _t = 0;
  std::vector<Track> _tracks;
  std::vector<uint8_t> _gray;
  static constexpr int kCell = 8, kCellsX = kWide / kCell + 1, kCellsY = kHigh / kCell + 1;
  std::vector<uint8_t> _still;   // cells never looked at
  std::vector<float> _seen_still;  // cells found to stand still while the rest moves
  std::vector<TrackedPoint> _shown;
  std::vector<First> _firsts;
  size_t _next_first = 0;
  int _anchor = 0;
  bool _anchor_any = false;
  std::array<double, 6> _pose{};
  std::mt19937 _dice{1};
};

}  // namespace kp::pilot
