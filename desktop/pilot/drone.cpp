#include "drone.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

#include "maths.h"

namespace kp::pilot {

const std::vector<Battery> &battery_presets() {
  // name, mAh, g, sag, full. The weights are BETAFPV's own; the GNB is one of his, changed over to BT2.0
  static const std::vector<Battery> all = {
      {"LAVA II 580 95C", 580, 14.1, 1.0},  {"LAVA II 680 95C", 680, 16.2, 0.9},  {"LAVA II 480 95C", 480, 12.6, 1.1},
      {"LAVA II 320 95C", 320, 8.2, 1.5},   {"LAVA II 280 95C", 280, 6.8, 1.7},   {"LAVA 550 75C", 550, 14.0, 1.2},
      {"LAVA 450 75C", 450, 12.2, 1.35},    {"LAVA 300 75C", 300, 8.3, 1.8},      {"LAVA 260 80C", 260, 7.1, 1.9},
      {"Modded GNB 660", 660, 15.1, 0.9},
  };
  return all;
}

const RateProfile &Drone::profile() const {
  static const RateProfile none;
  if (rates.empty()) return none;
  return rates[static_cast<size_t>(std::clamp(rate_profile, 0, static_cast<int>(rates.size()) - 1))];
}

Drone stock_air75() {
  Drone d;
  d.battery = battery_presets().front();
  RateProfile r;
  r.name = "stock";
  r.thr_mid = 28, r.thr_expo = 25, r.thr_hover = 17;
  r.roll.srate = r.pitch.srate = 68, r.yaw.srate = 66;
  d.rates = {r};
  return d;
}

// ------------------------------------------------------------------------------------------------ Betaflight's formulas
namespace {
constexpr double kMostRate = 1998;

// fc/rc.c apply*Rates: x from -1 to 1, degrees a second
double rate_for(RatesType type, const AxisRates &a, double x) {
  const double ax = std::fabs(x);
  switch (type) {
    case RatesType::Betaflight: {
      const double e = a.expo / 100;
      double v = a.expo > 0 ? x * ax * ax * ax * e + x * (1 - e) : x;
      double rc = a.rc_rate / 100;
      if (rc > 2) rc += 14.54 * (rc - 2);
      v *= 200 * rc;
      if (a.srate > 0) v /= std::clamp(1 - ax * a.srate / 100, 0.01, 1.);
      return v;
    }
    case RatesType::Raceflight: {
      const double v = (1 + 0.01 * a.expo * (x * x - 1)) * x;
      return 10 * a.rc_rate * v * (1 + ax * a.srate * 0.01);
    }
    case RatesType::Kiss: {
      const double e = a.expo / 100, use = 1 / std::clamp(1 - ax * a.srate / 100, 0.01, 1.);
      return std::clamp(2000 * use * (x * x * x * e + x * (1 - e)) * a.rc_rate / 1000, -kMostRate, kMostRate);
    }
    case RatesType::Actual: {
      const double e = a.expo / 100, curve = ax * (std::pow(x, 5) * e + x * (1 - e));
      const double centre = a.rc_rate * 10;
      return x * centre + std::max(0., a.srate * 10 - centre) * curve;
    }
    case RatesType::Quick: {
      const double rc = std::max(1., a.rc_rate * 2), most = std::max(a.srate * 10, rc), e = a.expo / 100;
      const double super = (most / rc - 1) / (most / rc);
      const double curve = ax * ax * ax * e + ax * (1 - e);
      return std::clamp(x * rc / std::clamp(1 - curve * super, 0.01, 1.), -kMostRate, kMostRate);
    }
  }
  return 0;
}

double bend(double t, double a, double b, double c) { return (1 - t) * (1 - t) * a + 2 * (1 - t) * t * b + t * t * c; }

// fc/rc.c initRcProcessing, flight/mixer.c applyThrottleLimit: 0..1 to 0..1
double throttle_curve(const RateProfile &r, double x) {
  const double mid = std::clamp(r.thr_mid / 100, 0.01, 0.99), hover = std::clamp(r.thr_hover / 100, 0., 1.),
               e = r.thr_expo / 100;
  x = std::clamp(x, 0., 1.);
  double y = x <= mid ? bend(x / mid, 0, hover * 0.5 * (1 + e), hover)
                      : bend((x - mid) / (1 - mid), hover, 1 + (hover - 1) * 0.5 * (1 + e), 1);
  const double limit = std::clamp(r.thr_limit / 100, 0.05, 1.);
  y = r.thr_limit_scales ? y * limit : std::min(y, limit);
  return y;
}

// What an Air75 II Racing of 35 g does around a hover, read off the OSD of a flight (throttle, G and volts, 2026-12-29):
// 0.6 G at 42 % of the stick, 0.8 at 47, 1.3 at 57, 2.2 at 72, on the indoor rate profile at 3.7 V. Thrust goes with the
// square of what the motors are asked for, and it hovers with them at 0.34; over 40 flights of the same evening at 0.29 to 0.33.
constexpr double kThrustPower = 2, kHoverMotor = 0.315, kHoverWeight = 35;
constexpr double kFullThrust = 125;  // g: from the Champion's 7.1 times its weight. (The square no longer holds up there, where the battery gives way)
}  // namespace

double lean_for_stick(const Drone &d, bool pitch, double us) {
  const RateProfile &r = d.profile();
  const AxisRates &a = pitch ? r.pitch : r.roll;
  const double most = rate_for(r.type, a, 1);
  if (!(most > 0)) return 0;
  return d.angle_limit * rate_for(r.type, a, std::clamp(us / 500, -1., 1.)) / most;
}

double stick_for_lean(const Drone &d, bool pitch, double degrees) {
  double lo = 0, hi = 500;
  const double want = std::min(std::fabs(degrees), d.angle_limit);
  for (int i = 0; i < 24; i++) {
    const double mid = (lo + hi) / 2;
    (lean_for_stick(d, pitch, mid) < want ? lo : hi) = mid;
  }
  return std::copysign((lo + hi) / 2, degrees);
}

double yaw_stick_for_rate(const Drone &d, double degrees_s) {
  const RateProfile &r = d.profile();
  double lo = 0, hi = 500;
  for (int i = 0; i < 24; i++) {
    const double mid = (lo + hi) / 2;
    (rate_for(r.type, r.yaw, mid / 500) < std::fabs(degrees_s) ? lo : hi) = mid;
  }
  return std::copysign((lo + hi) / 2, degrees_s);
}

double yaw_rate_for_stick(const Drone &d, double us) {
  const RateProfile &r = d.profile();
  return rate_for(r.type, r.yaw, std::clamp(us / 500, -1., 1.));
}

double motor_for_throttle(const Drone &d, double us) {
  const double low = std::clamp(d.min_check, 885., 1200.);
  const double idle = d.motor_idle / 100;
  return idle + (1 - idle) * throttle_curve(d.profile(), (std::clamp(us, low, 2000.) - low) / (2000 - low));
}

double throttle_for_motor(const Drone &d, double motor) {
  double lo = 988, hi = 2012;
  for (int i = 0; i < 24; i++) {
    const double mid = (lo + hi) / 2;
    (motor_for_throttle(d, mid) < motor ? lo : hi) = mid;
  }
  return (lo + hi) / 2;
}

namespace {
// How much these motors and props lift, of what the Racing's do
double lift(const Drone &d) {
  return std::pow(d.motor_kv / 25000, 1.2) * std::pow(d.prop_mm / 40, 3) * std::pow(d.prop_pitch_in / 1.4, 0.6) *
         std::pow(d.blades / 3., 0.5) / (1 + 0.1 * (d.battery.sag - 1)) * d.power;
}
}  // namespace

double full_thrust_g(const Drone &d) { return kFullThrust * lift(d); }

// As betafpv.com has them on 2026-12-29. What each lifts is given for some; the others of a kind go by those.
const std::vector<Model> &models() {
  static const std::vector<Model> all = {
      {"Air75 II Racing", 20.9, "0802", 25000, 40, 1.4, 3, 15, 0, "LAVA II 580 95C", "GF 1614-3"},
      {"Air75 II Champion", 20.2, "0802", 28000, 40, 1.4, 3, 15, 7.1, "LAVA II 580 95C", "GF 1614-3"},
      {"Air75 II Freestyle", 21.3, "0802", 22000, 40, 1.4, 3, 15, 0, "LAVA II 580 95C", "GF 1614-3"},
      {"Air75", 21.0, "0802SE", 23000, 40, 1.6, 2, 25, 0, "LAVA 450 75C", "Gemfan 40 mm, 2 blades"},
      {"Air65 II Racing", 17.7, "0702", 30000, 31, 0.7, 3, 15, 0, "LAVA II 320 95C", "GF 1207-3"},
      {"Air65 II Champion", 16.6, "0702", 36000, 31, 0.7, 3, 15, 6.3, "LAVA II 320 95C", "GF 1207-3"},
      {"Air65 II Freestyle", 17.8, "0702", 25000, 31, 1.9, 3, 15, 0, "LAVA II 320 95C", "GF 1219S-3"},
      {"Air65 Racing", 17.3, "0702SE II", 27000, 31, 1.9, 3, 25, 5.82, "LAVA 300 75C", "GF 1219S-3"},
      {"Air65 Champion", 17.4, "0702 II", 30000, 31, 1.9, 3, 25, 6.4, "LAVA 300 75C", "GF 1219S-3"},
      {"Air65 Freestyle", 17.3, "0702SE II", 23000, 31, 1.6, 3, 25, 5.26, "LAVA 300 75C", "HQ 31 mm Ultralight"},
  };
  return all;
}
void put_model(Drone &d, const Model &m) {
  d.name = m.name, d.frame_g = m.frame_g, d.motors = m.motors, d.motor_kv = m.motor_kv, d.prop_mm = m.prop_mm;
  d.prop_pitch_in = m.prop_pitch_in, d.blades = m.blades, d.camera_tilt = m.camera_tilt, d.camera_fov = 160;
  for (const Battery &b : battery_presets())
    if (b.name == m.battery) d.battery = b;
  const auto power_of = [&](const Model &k) {  // so that it comes to what its maker says
    Drone x = d;
    x.power = 1, x.battery.sag = 1, x.motor_kv = k.motor_kv, x.prop_mm = k.prop_mm, x.prop_pitch_in = k.prop_pitch_in, x.blades = k.blades;
    return k.lifts * k.frame_g / full_thrust_g(x);
  };
  d.power = 1;
  if (m.lifts > 0) {
    d.power = power_of(m);
  } else {  // the nearest that is given: of the same size, and with the same props if there is one
    double least = 1e9;
    for (const Model &k : models()) {
      const double far = std::fabs(k.prop_mm - m.prop_mm) * 100 + std::fabs(k.prop_pitch_in - m.prop_pitch_in) * 10 + std::fabs(k.motor_kv - m.motor_kv) / 1e4;
      if (k.lifts > 0 && k.blades == m.blades && far < least) least = far, d.power = power_of(k);
    }
  }
}

double hover_motor(const Drone &d) {
  return std::clamp(kHoverMotor * std::pow(d.weight_g() / kHoverWeight / lift(d), 1 / kThrustPower), 0.02, 0.98);
}
double hover_throttle(const Drone &d) { return throttle_for_motor(d, hover_motor(d)); }

double throttle_gain(const Drone &d, double hover_us) {
  const double at = motor_for_throttle(d, hover_us);
  const double slope = (motor_for_throttle(d, hover_us + 25) - motor_for_throttle(d, hover_us - 25)) / 50;
  return std::clamp(kGravity * kThrustPower * slope / std::max(at, 0.05), 0.005, 0.12);
}

double hover_minutes(const Drone &d) {
  // 7 minutes on a 480 at 33.5 g, as BETAFPV gives it; power in a hover goes with weight to the power of 1.5
  return 7 * (d.battery.mah / 480) * std::pow(33.5 / d.weight_g(), 1.5);
}

// ------------------------------------------------------------------------------------------------ a Betaflight backup
namespace {
std::string trim(std::string s) {
  const auto space = [](unsigned char c) { return std::isspace(c); };
  s.erase(s.begin(), std::find_if_not(s.begin(), s.end(), space));
  s.erase(std::find_if_not(s.rbegin(), s.rend(), space).base(), s.end());
  return s;
}
std::vector<std::string> words(const std::string &s) {
  std::istringstream in(s);
  std::vector<std::string> out;
  for (std::string w; in >> w;) out.push_back(w);
  return out;
}
// A whole number, or nothing: a file may say anything
std::optional<double> number(const std::string &s) {
  char *end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (s.empty() || !end || *end || !std::isfinite(v)) return std::nullopt;
  return v;
}
std::string shown(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%g", v);
  return b;
}

// How much room each part of the OSD takes, in characters. Those not named here: 8 by 1.
OsdPart osd_part(const std::string &what, int pos, const std::string &craft, const std::string &pilot) {
  OsdPart p{(pos & 31) | ((pos >> 5) & 32), (pos >> 5) & 31, 8, 1};
  const auto wide = [&](const std::string &s) { return std::clamp(static_cast<int>(s.size()), 1, 30); };
  if (what == "ah") return {p.x - 4, p.y + 2, 9, 5};  // (its line goes up and down there)
  if (what == "ah_sbar") return {p.x - 8, p.y - 4, 17, 9};
  if (what == "crosshairs") return {p.x - 1, p.y, 4, 1};
  if (what == "craft_name") p.w = wide(craft);
  if (what == "pilot_name") p.w = wide(pilot);
  if (what == "warnings") p.w = 13;
  if (what == "vbat" || what == "avg_cell_voltage" || what == "g_force" || what == "throttle" || what == "core_temp") p.w = 6;
  if (what == "flymode") p.w = 4;
  return p;
}
}  // namespace

int profile_by_switch(const Drone &d, const std::array<double, 8> &aux) {
  const auto at = [&](int channel) { return channel >= 5 && channel <= 12 ? aux[static_cast<size_t>(channel - 5)] : 0.; };
  if (!d.rate_switch.on(at(d.rate_switch.channel)) || at(d.rate_pick) <= 0) return -1;
  // (fc/rc_adjustments.c: the channel's 900 to 2100 in equal parts)
  const int step = static_cast<int>((std::clamp(at(d.rate_pick), 900., 2100.) - 900) / 1200 * d.rate_steps);
  const int profile = std::min(step, d.rate_steps - 1);
  return profile < static_cast<int>(d.rates.size()) ? profile : -1;
}

Imported import_betaflight(const std::string &text, Drone &drone) {
  Imported r;
  if (text.size() > 4 << 20) return r.why = "That file is too large to be a Betaflight backup.", r;
  Drone d = drone;
  std::istringstream in(text);
  std::vector<RateProfile> rates(1);
  size_t at = 0;
  int chosen = 0, lines_known = 0, pid_profile = 0;
  bool seen_defaults = false, limit_known = false, features = false, telemetry = false;
  std::string pilot;
  std::map<std::string, int> osd;
  std::vector<bool> limited(1, false);
  d.motor_idle = 5.5, d.min_check = 1050, d.angle_limit = 60, d.angle_p = 50;
  d.arm = d.angle = d.prearm = d.turtle = d.rate_switch = {};
  d.rate_pick = 0, d.rate_steps = 3;
  d.firmware.clear(), d.craft.clear();

  for (std::string line; std::getline(in, line);) {
    line = trim(line);
    if (const size_t f = line.find("Betaflight / "); f != std::string::npos && line[0] == '#') {
      const auto w = words(line.substr(f));  // "Betaflight / STM32G47X (G473) 2026.6.0-alpha May 15 2026 / ..."
      for (const std::string &s : w)
        if (std::isdigit(static_cast<unsigned char>(s[0])) && s.find('.') != std::string::npos) {
          d.firmware = s;
          break;
        }
      lines_known++;
    }
    if (line.empty() || line[0] == '#') continue;
    const auto w = words(line);
    if (w[0] == "defaults") seen_defaults = true;
    if (w[0] == "feature" && w.size() > 1) {
      features = true, lines_known++;
      if (w[1] == "TELEMETRY") telemetry = true;
      if (w[1] == "-TELEMETRY") telemetry = false;
    }
    if (w[0] == "profile" && w.size() > 1) pid_profile = std::atoi(w[1].c_str());
    if (w[0] == "rateprofile" && w.size() > 1) {
      at = static_cast<size_t>(std::clamp(std::atoi(w[1].c_str()), 0, 5));
      chosen = static_cast<int>(at);  // (the last one named is the one restored)
      if (rates.size() <= at) rates.resize(at + 1), limited.resize(at + 1, false);
    }
    if (w[0] == "aux" && w.size() >= 6) {  // index, mode, channel, from, to
      const int mode = std::atoi(w[2].c_str());
      const ModeRange m{std::atoi(w[3].c_str()) + 5, std::atoi(w[4].c_str()), std::atoi(w[5].c_str())};
      if (m.from >= m.to || m.channel < 5 || m.channel > 16) continue;
      lines_known++;
      ModeRange *into = mode == 0 ? &d.arm : mode == 1 ? &d.angle : mode == 35 ? &d.turtle : mode == 36 ? &d.prearm : nullptr;
      if (into && !into->channel) *into = m;  // (the first range of a mode that has two)
    }
    // adjrange: number, 0, the channel that switches it on, from, to, function (12: the rate profile), the channel that picks
    if (w[0] == "adjrange" && w.size() >= 8 && w[6] == "12" && !d.rate_pick) {
      const ModeRange m{std::atoi(w[3].c_str()) + 5, std::atoi(w[4].c_str()), std::atoi(w[5].c_str())};
      if (m.from < m.to) d.rate_switch = m, d.rate_pick = std::atoi(w[7].c_str()) + 5;
    }
    if (w[0] != "set") continue;
    const size_t eq = line.find('=');
    if (eq == std::string::npos || eq < 4) continue;
    const std::string name = trim(line.substr(3, eq - 3)), value = trim(line.substr(eq + 1));
    lines_known++;
    if (name == "craft_name" || name == "name") d.craft = value;
    if (name == "pilot_name" || name == "display_name") pilot = value;
    if (name.starts_with("osd_") && name.ends_with("_pos"))
      if (const auto v = number(value)) osd[name.substr(4, name.size() - 8)] = static_cast<int>(*v);
    RateProfile &rp = rates[at];
    if (name == "rateprofile_name") rp.name = value;
    if (name == "rate_6pos_switch") d.rate_steps = value == "ON" ? 6 : 3;
    if (name == "rates_type")
      rp.type = value == "BETAFLIGHT"   ? RatesType::Betaflight
                : value == "RACEFLIGHT" ? RatesType::Raceflight
                : value == "KISS"       ? RatesType::Kiss
                : value == "QUICK"      ? RatesType::Quick
                                        : RatesType::Actual;
    if (name == "throttle_limit_type") limited[at] = value != "OFF", rp.thr_limit_scales = value != "CLIP", limit_known = true;
    const auto v = number(value);
    if (!v) continue;
    const auto put = [&](const char *n, double &to, double lo, double hi) {
      if (name == n) to = std::clamp(*v, lo, hi);
    };
    put("roll_rc_rate", rp.roll.rc_rate, 1, 255), put("pitch_rc_rate", rp.pitch.rc_rate, 1, 255);
    put("yaw_rc_rate", rp.yaw.rc_rate, 1, 255);
    put("roll_expo", rp.roll.expo, 0, 100), put("pitch_expo", rp.pitch.expo, 0, 100), put("yaw_expo", rp.yaw.expo, 0, 100);
    put("roll_srate", rp.roll.srate, 0, 255), put("pitch_srate", rp.pitch.srate, 0, 255);
    put("yaw_srate", rp.yaw.srate, 0, 255);
    put("thr_mid", rp.thr_mid, 1, 99), put("thr_expo", rp.thr_expo, 0, 100), put("thr_hover", rp.thr_hover, 1, 99);
    put("throttle_limit_percent", rp.thr_limit, 25, 100);
    put("min_check", d.min_check, 885, 1200);
    if (name == "motor_idle" || name == "dshot_idle_value") d.motor_idle = std::clamp(*v / 100, 0., 20.);
    if (pid_profile == 0) {
      put("angle_limit", d.angle_limit, 10, 85);
      put("angle_p_gain", d.angle_p, 5, 200);
    }
  }
  if (lines_known < 3) return r.why = "There is nothing of a Betaflight backup in that file.", r;

  for (size_t i = 0; i < rates.size(); i++)
    if (!limited[i]) rates[i].thr_limit = 100;
  while (rates.size() > 1 && rates.back() == RateProfile{} && static_cast<int>(rates.size()) - 1 != chosen) rates.pop_back();
  for (size_t i = 0; i < rates.size(); i++)
    if (rates[i].name.empty()) rates[i].name = "profile " + std::to_string(i + 1);
  d.rates = rates;
  d.rate_profile = std::clamp(chosen, 0, static_cast<int>(rates.size()) - 1);
  for (size_t i = 0; i < rates.size(); i++)  // the one hovered on stays chosen: a backup is made on whichever is on
    if (rates[i].name == drone.profile().name) d.rate_profile = static_cast<int>(i);
  if (features || seen_defaults) d.telemetry = telemetry;
  d.osd.clear(), d.volts_x = d.volts_y = -1;
  for (const auto &[what, pos] : osd)
    if (pos & 0x3800) {  // shown in one of the OSD's profiles
      if (what == "vbat") {
        const OsdPart at_volts = osd_part(what, pos, d.craft, pilot);
        d.volts_x = at_volts.x, d.volts_y = at_volts.y;
      }
      if (d.osd.size() < 60) d.osd.push_back(osd_part(what, pos, d.craft, pilot));
    }

  // ---- what to say of it ----
  if (!d.firmware.empty()) r.notes.push_back("Betaflight " + d.firmware);
  std::string names;
  for (const RateProfile &p : d.rates) names += (names.empty() ? "" : ", ") + p.name;
  r.notes.push_back("Rates: " + names);
  if (d.arm.channel) r.notes.push_back("Arm: channel " + std::to_string(d.arm.channel));
  r.notes.push_back(d.angle.channel ? "ANGLE mode: channel " + std::to_string(d.angle.channel) + ", " +
                                          std::to_string(d.angle.from) + " and up"
                                    : "ANGLE mode has no switch: the autopilot needs one");
  if (d.rate_pick) r.notes.push_back("Channel " + std::to_string(d.rate_pick) + " picks the rate profile, while channel " +
                                     std::to_string(d.rate_switch.channel) + " is on");
  r.notes.push_back("Motor idle " + shown(d.motor_idle) + " %, lean limit " + shown(d.angle_limit) + "°");
  (void)limit_known;
  r.ok = true;
  drone = d;
  return r;
}

}  // namespace kp::pilot
