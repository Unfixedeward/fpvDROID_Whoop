// HoverWhoop: a drone that is not there, in a room that is not there: for the tests, and for Practice in the app. What it
// flies like is an Air75 II's (drone.h); its camera sees a furnished room, with the OSD and the ducts in the way.
#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <random>
#include <vector>

#include "autopilot.h"
#include "camera.h"
#include "course.h"
#include "drone.h"

namespace kp::pilot {

class SimDrone {
public:
  struct Setup {
    unsigned seed = 1;
    double wall_m = 1.8;           // the wall ahead
    double height_m = 1.0;
    double heavier = 1;            // than the drone's page says
    double off_level_roll = 1.0, off_level_lean = -0.8;  // degrees: its idea of level is off by so much
    double draught = 0.35;         // m/s2
    double bob = 0.7;              // ... up and down, of that
    double turn = 14;              // 1/s: how quickly ANGLE gets there
    double angles_per_s = 7, angles_late = 0.12;
    double picture_late = 0.03;
    double plain = 0;              // 0: a furnished room; 1: bare walls
    double yaw_drift = 0.3;        // degrees a second
    bool on_ground = false;
  };
  SimDrone(const Drone &d, const Setup &s);

  void sticks(double t, const Sticks &s) { _sent.emplace_back(t, s); }  // as the radio sends them out
  void arm(bool on) { _armed = on; }
  void run_to(double t);
  double t() const { return _t; }

  // ---- what is so ----
  Vec3 place() const { return _x; }        // m from where it began, x to the wall, y right, z down
  Vec3 speed() const { return _v; }
  double height() const { return _set.height_m - _x.z; }
  Attitude lean() const { return {_roll, _lean, _yaw}; }
  bool on_ground() const { return _ground; }
  double volts() const;

  // ---- loops to fly through ----
  // Theirs are the axes of the course: x to the wall, y right, z down from the floor, and it begins at x 0, y 0. They are
  // not in its picture yet. A tube that is touched stops the motors.
  void set_course(Course c) { _course = std::move(c), _passed.clear(), _crashed = -1; }
  const std::vector<Crossing> &passed() const { return _passed; }  // each loop flown through, in order
  int crashed() const { return _crashed; }                         // into which loop; -1: none

  // ---- what is said of it ----
  // The angles the flight controller sends, as they arrive; false: none new
  bool angles(double now, Attitude &a);
  // What the camera sees now: gray, Tracker's size; or in colour, width x height x 4
  void look(std::vector<uint8_t> &gray);
  void look(std::vector<uint8_t> &rgba, int width, int height);
  const Setup &setup() const { return _set; }

private:
  struct Rgb {
    float r, g, b;
  };
  static constexpr int kTex = 512;
  void step(double dt);
  void furnish();
  Rgb seen(const Vec3 &from, const Vec3 &dir) const;
  double chance(double sigma) { return std::normal_distribution<double>(0, sigma)(_dice); }

  Drone _drone;
  Setup _set;
  double _hover;
  std::mt19937 _dice;
  std::deque<std::pair<double, Sticks>> _sent;
  double _t = 0;
  Vec3 _x, _v, _wind;
  double _roll = 0, _lean = 0, _yaw = 0, _roll_rate = 0, _lean_rate = 0, _motor = 0;
  bool _armed = true, _ground = false;
  std::deque<std::pair<double, Attitude>> _angles;
  double _next_angles = 0;
  Course _course;
  std::vector<Crossing> _passed;
  int _crashed = -1;
  std::array<std::vector<Rgb>, 6> _walls;
  struct Box {
    Vec3 lo, hi;
    Rgb colour;
    int texture;
  };
  std::vector<Box> _boxes;
  int _ray_w = 0, _ray_h = 0;
  std::vector<Vec3> _rays;
  void rays(int w, int h);
};

}  // namespace kp::pilot
