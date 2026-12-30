// HoverWhoop: the drone, as the Drone tab has it: what it weighs, what turns its props, how its Betaflight reads the
// sticks. The autopilot takes from it how hard each stick microsecond pushes; everything here can be changed by hand or read
// from a Betaflight backup ("diff all" / "dump").
#pragma once
#include <array>
#include <optional>
#include <string>
#include <vector>

namespace kp::pilot {

// How one axis of a Betaflight rate profile turns a stick into a rate.
enum class RatesType { Betaflight, Raceflight, Kiss, Actual, Quick };
struct AxisRates {
  double rc_rate = 7, expo = 0, srate = 67;  // as in the CLI
  bool operator==(const AxisRates &) const = default;
};
struct RateProfile {
  std::string name;
  RatesType type = RatesType::Actual;
  AxisRates roll, pitch, yaw;
  double thr_mid = 50, thr_expo = 0, thr_hover = 50;  // %
  double thr_limit = 100;                             // %, where throttle_limit_type is on
  bool thr_limit_scales = true;                       // SCALE; false: CLIP
  bool operator==(const RateProfile &) const = default;
};

// A range of a channel that turns a mode on. channel: 5 and up, as the radio counts them.
struct ModeRange {
  int channel = 0;  // 0: not set
  int from = 1700, to = 2100;
  bool on(double us) const { return channel > 0 && us >= from && us <= to; }
  bool operator==(const ModeRange &) const = default;
};

struct Battery {
  std::string name;
  double mah = 580, grams = 14.1;
  double sag = 1;  // how much its voltage gives under load, of a LAVA II 580's
  double full_v = 4.35;
  bool operator==(const Battery &) const = default;
};
const std::vector<Battery> &battery_presets();

// Words or marks that Betaflight draws over the picture, in its characters (30 across, 13 or 16 down). They stand still
// whatever the drone does, so the tracker does not look there.
struct OsdPart {
  int x = 0, y = 0, w = 1, h = 1;
  bool operator==(const OsdPart &) const = default;
};

struct Drone {
  std::string name = "Air75 II Racing";
  // the machine
  double frame_g = 20.9;     // without a battery
  Battery battery;
  std::string motors = "0802";
  double motor_kv = 25000;
  double power = 1;          // what the motors and props really lift, of what follows from the numbers here
  double prop_mm = 40, prop_pitch_in = 1.4;
  int blades = 3;
  double camera_tilt = 15;   // degrees up
  double camera_fov = 160;   // the lens, corner to corner
  // Betaflight
  std::vector<RateProfile> rates;  // never empty
  int rate_profile = 0;            // the one flown
  double angle_limit = 60;         // degrees, at full stick in ANGLE
  double angle_p = 50;             // how quickly ANGLE gets there
  double motor_idle = 5.5;         // %
  double min_check = 1050;
  ModeRange arm, angle, prearm, turtle;
  ModeRange rate_switch;           // while this is on, channel rate_pick chooses the rate profile (Betaflight's adjrange)
  int rate_pick = 0, rate_steps = 3;
  std::string firmware;            // "2026.6.0-alpha"; "": not known
  std::optional<bool> telemetry;   // `feature TELEMETRY` is on; none: not known
  std::string craft;               // craft_name
  std::vector<OsdPart> osd;
  int volts_x = -1, volts_y = -1;  // where of the OSD the battery's voltage stands: letters across and down; under 0: nowhere

  double weight_g() const { return frame_g + battery.grams; }
  const RateProfile &profile() const;
  bool operator==(const Drone &) const = default;
};
Drone stock_air75();
// The parts of a drone as it is sold; its Betaflight is not in it
struct Model {
  const char *name;
  double frame_g;
  const char *motors;
  double motor_kv, prop_mm, prop_pitch_in;
  int blades;
  double camera_tilt;
  double lifts;            // all four motors, of its own weight without a battery, as its maker gives it; 0: not given
  const char *battery;     // one of battery_presets()
  const char *props;
};
const std::vector<Model> &models();
void put_model(Drone &d, const Model &m);  // Betaflight's part stays as it is

// ---- what the sticks do, by Betaflight's own formulas (fc/rc.c, flight/pid.c) ----
// Degrees of lean for a stick offset from the middle (us, +-512), in ANGLE; and back.
double lean_for_stick(const Drone &d, bool pitch, double us);
double stick_for_lean(const Drone &d, bool pitch, double degrees);
double yaw_stick_for_rate(const Drone &d, double degrees_s);
double yaw_rate_for_stick(const Drone &d, double us);
// What the motors are asked for (0..1, idle included) at a throttle channel of so many us.
double motor_for_throttle(const Drone &d, double us);
double throttle_for_motor(const Drone &d, double motor);

// ---- what follows from the numbers ----
double full_thrust_g(const Drone &d);                        // about, all four, on a fresh battery
double hover_motor(const Drone &d);                          // 0..1
double hover_throttle(const Drone &d);                       // us, about
double throttle_gain(const Drone &d, double hover_us);       // m/s2 per us of throttle around a hover seen at hover_us
double hover_minutes(const Drone &d);                        // about

// The rate profile the switches choose, from channels 5 to 12 (us); -1: they do not choose one.
int profile_by_switch(const Drone &d, const std::array<double, 8> &aux);

// ---- a Betaflight backup ----
struct Imported {
  bool ok = false;
  std::string why;                 // not ok
  std::vector<std::string> notes;  // what was read, and what to look at, in words
};
// Reads what it knows of into d, and leaves the rest of d as it is.
Imported import_betaflight(const std::string &text, Drone &d);

}  // namespace kp::pilot
