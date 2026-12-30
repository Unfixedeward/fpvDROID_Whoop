// HoverWhoop: where the drone is, how fast, and how it leans, from what each source can say:
//   - the camera, 60 times a second, late by some hundredths: how it seems to have turned and come nearer (Motion)
//   - the flight controller's angles over the radio, 4 to 30 times a second and late by a tenth or two
//   - the sticks it was sent: which way it will have leaned, and how hard the motors push
// A Kalman filter with one state for all of it. What comes late is put where it belongs: the filter keeps the last second,
// goes back to that moment and works its way forward again.
//
// A single camera cannot tell metres: what it sees is places in "distances ahead" (how far off the scenery is). But a drone
// that leans by so much goes faster by so many metres a second, each second, and how fast the view slides then says how far
// off the scenery is. So that distance is one of the things found out, and what comes out is in metres.
#pragma once
#include <array>
#include <deque>

#include "drone.h"
#include "tracker.h"

namespace kp::pilot {

// What the drone is told: the four channels as they go out, in microseconds
struct Sticks {
  double roll = 1500, pitch = 1500, throttle = 988, yaw = 1500;
};

struct Attitude {
  double roll = 0, forward = 0, yaw = 0;  // rad: right side down, nose down, nose right
};

struct Estimate {
  bool ok = false;             // the camera has said something of late
  double t = 0;
  Attitude lean;
  double right = 0, forward = 0, up = 0;              // m, from where hold_here() was called
  double v_right = 0, v_forward = 0, v_up = 0;        // m/s
  double level_roll = 0, level_forward = 0;           // the angles at which it stays where it is (rad)
  double hover_us = 0;                                // the throttle at which it stays as high as it is
  double ahead_m = 0, ahead_spread = 0;               // how far off the scenery is, and how sure that is (a share of it)
};

class Estimator {
public:
  struct Settings {
    double ahead_m = 1.8;        // how far off the scenery is, to begin with
    double attitude_late = 0.14; // the angles arrive so much after the picture of the same moment
    double sticks_late = 0.025;    // what the radio says it sends out shows in the picture so much after that word of it
    double level_roll = 0, level_lean = 0;  // rad: the leans at which it stays where it is, as last known
    double throttle_gain = 0.043;  // m/s2 per us
    double hover_us = 1450;
  };
  explicit Estimator(const Drone &d = stock_air75()) : _drone(d) {}
  void set_drone(const Drone &d) { _drone = d; }
  void restart(const Settings &s);
  const Settings &settings() const { return _set; }

  void sticks(double t, const Sticks &s);        // as they went out at t
  void picture(const Motion &m);                 // in order of time
  void attitude(double arrived, const Attitude &a);
  void hold_here();                              // the place is counted from here on
  // The throttle it hovers at and the angles it is level at are known to be about these
  void believe(double hover_us, double spread_us);

  // Close to the ground: the air pushes, and it may stand on something
  void rough(bool on) { _rough = on; }

  Estimate now() const;                          // at the last picture
  Estimate ahead(double t) const;                // ... carried on to t by the sticks sent so far
  double last_picture() const { return _any ? _log.back().t : 0; }
  double last_attitude() const { return _attitude_t; }

private:
  // roll, forward lean, yaw; right, its speed, level roll; forward, its speed, level lean; up, its speed, hover throttle
  // ... what is near: one over the distance ahead in metres; what the camera's four counts began at, which nobody knows and
  // which creeps as it moves through the room; and where the anchor was
  enum { kRoll, kLean, kYaw, kRight, kVRight, kLevelRoll, kFwd, kVFwd, kLevelLean, kUp, kVUp, kHover, kZero, kPlace = kZero + 4, kNear = kPlace + 6, kN };
  using State = std::array<double, kN>;
  using Cov = std::array<std::array<double, kN>, kN>;
  struct Moment {
    double t = 0, dt = 0;
    std::array<double, 4> seen{};     // the camera's movements added up
    std::array<std::array<double, 2>, 4> slide{};
    bool see = false, break_before = false;
    bool placed = false;              // ... or its place against an anchor
    int anchor = 0;
    std::array<double, 6> pose{};
    std::array<std::array<double, 6>, 6> sure{};
    bool angles = false;
    Attitude angle;
    State x{};
    Cov p{};
    bool rough = false;
  };
  void predict(State &x, Cov *p, double t0, double dt, bool rough) const;
  void work(size_t from);
  static void place(Moment &m, bool same);
  static void update(State &x, Cov &p, const std::array<double, kN> &h, double error, double var);
  Sticks at(double t) const;
  Estimate as_estimate(const State &x, double t) const;

  Drone _drone;
  Settings _set;
  std::deque<Moment> _log;
  std::deque<std::pair<double, Sticks>> _sent;
  bool _any = false, _rough = false;
  double _attitude_t = 0, _last_ok = 0;
  double _yaw_from = 0;
  bool _yaw_any = false;
};

}  // namespace kp::pilot
