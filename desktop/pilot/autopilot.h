// HoverWhoop: when the autopilot flies, and what it does then: holds the place it was switched on at, and lands. The pilot
// arms, takes off and can have the drone back at any moment, by the switch or by moving a stick; whatever goes wrong gives it
// back too. No threads, no clocks and no radio in here: tick() is told the time and what is known.
#pragma once
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "drone.h"
#include "estimator.h"
#include "tracker.h"

namespace kp::pilot {

// How much the autopilot is let do.
enum class Control {
  Watch,  // nothing: it shows what it would do
  Place,  // left and right, forward and back, and the heading; the pilot has the throttle
  Full,   // the throttle too
};

struct PilotSettings {
  Control control = Control::Watch;
  double ahead_m = 1.8;       // about how far the wall or furniture in front is, to begin with: it finds out itself
  double most_lean = 10;      // degrees
  double firmness = 1;        // of every correction
  double descent = 0.35;      // m/s
  double land_after_s = 0;    // by itself, after so long a hold; 0: never
  double land_below_v = 3.4;  // ... or below this, measured in flight; 0: never
  double angles_late = 0.14;  // see Estimator::Settings
  double level_roll = 0, level_lean = 0;  // degrees: the leans at which it stays where it is, learned in flight
  bool operator==(const PilotSettings &) const = default;
};

// What the radio says (radio_link.h), and when
struct RadioState {
  double t = -1;                // when the last word of it came; -1: never
  Sticks sticks;                // where the pilot's own sticks are
  Sticks out;                   // what goes to the drone now
  std::array<double, 8> aux{};  // channels 5 to 12, us
  bool hears = true;            // the radio has what is sent to it from here
  int hover_switch = 0;         // 0 off, 1 hover, 2 land
  bool has_switch = false;      // the set-up on the radio is done, with a switch
  int taken = 0;                // the radio lets the PC steer: 0 no, 1 place, 2 the throttle too
  bool drone_heard = false;     // telemetry from the drone comes in
  double volts = 0;             // 0: not known
  int link_quality = 0;
  double round_trip = 0;        // s: PC to radio and back; 0: not known
};

enum class Phase { Manual, Holding, Landing, Landed };

// One thing that has to be right before it takes over
struct Check {
  enum class What { Radio, Drone, Switch, Armed, Angle, Picture, Tracking, Tilt, Throttle, Sticks, Still, Battery } what;
  bool ok = false;
  std::string words;  // what is wrong, or how it stands
};

struct Command {
  int take = 0;  // 0: nothing, the pilot flies; 1: roll, pitch, yaw; 2: the throttle too
  Sticks sticks;
};

class Autopilot {
public:
  Autopilot();
  void set_drone(const Drone &d);
  void set_settings(const PilotSettings &s);

  // ---- what comes in ----
  void picture(const Motion &m);                       // each picture, as it is worked out
  void angles(double arrived, const Attitude &a);      // each new set of angles from the drone
  // ---- what the user asks for ----
  void hold();     // from the app, where the radio has no switch for it
  void land();
  void release();  // the pilot has it
  // ---- 50 times a second ----
  Command tick(double now, const RadioState &radio);

  // ---- for the screen ----
  Phase phase() const { return _phase; }
  const std::string &why() const { return _why; }     // why the pilot has it again ("": he had it all along)
  const std::vector<Check> &checks() const { return _checks; }
  bool ready() const { return _ready; }
  bool asked() const { return _asked; }              // hold() was, and it will as soon as all is well, or has
  double since() const { return _since; }             // when this phase began
  const Estimate &estimate() const { return _now; }
  const Command &wish() const { return _wish; }        // what it would send, also while it only watches
  double hover_throttle_us() const { return _hover_seen; }  // as flown by the pilot or the autopilot lately; 0: not known
  double angles_per_s() const;
  // Degrees: what it has learned of the drone's own idea of level; none: it has not flown long enough to say
  std::optional<std::pair<double, double>> learned() const;

private:
  void check(double now, const RadioState &r);
  void to(Phase p, double now, std::string why = {});
  std::optional<std::string> trouble(double now, const RadioState &r) const;
  Command steer(double now, const RadioState &r);
  void begin(double now, const RadioState &r);
  double steady_throttle() const;

  Drone _drone;
  PilotSettings _set;
  Estimator _est;
  bool _est_begun = false;

  Phase _phase = Phase::Manual;
  std::string _why;
  double _since = 0, _tick = 0;
  std::vector<Check> _checks;
  bool _ready = false;
  bool _asked = false;         // hold() without a switch
  double _asked_at = 0;
  bool _land_asked = false;
  bool _spent = true;          // the switch has to go off before it counts again
  bool _off_first = false;     // the pilot took it back with a stick: the switch has to go off before it counts again
  double _again_at = -1;       // not before then, after it had to give it back
  double _throttle_at = 0, _up_to = 0;  // the pilot's throttle as last taken in, and the height it asked for
  double _good_since = -1;     // the pictures can be followed without a gap since then
  double _last_picture = -1, _last_good = -1;
  std::deque<double> _angle_times;
  std::deque<std::pair<double, double>> _throttles;
  double _hover_seen = 0;
  double _low_since = -1, _down_t = -10;
  // landing
  double _ref_right = 0, _ref_forward = 0;  // the place held: a stick moves it
  bool _nudged[4] = {};
  double _steered = 0, _refused = 0;
  double _ref_up = 0, _land_from = 0, _land_hover = 0, _blind_since = -1, _down_since = -1, _probe_since = -1, _probe_up = 0;
  double _heading = 0;
  struct Sunk {
    double t, up, us;
  };
  std::deque<Sunk> _ups;
  Estimate _now;
  Command _wish, _last;
};

const char *words_for(Check::What w);

}  // namespace kp::pilot
