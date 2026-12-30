#include "store.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

namespace kp::pilot {

namespace {
// Each thing kept, once: write() and read() both go through this. V has a call operator for each kind.
template <class V>
void each_rate(V &v, const std::string &at, AxisRates &a) {
  v(at + ".rc_rate", a.rc_rate, 0., 255.), v(at + ".expo", a.expo, 0., 100.), v(at + ".srate", a.srate, 0., 255.);
}
template <class V>
void each_range(V &v, const std::string &at, ModeRange &m) {
  v(at + ".channel", m.channel, 0, 16), v(at + ".from", m.from, 800, 2200), v(at + ".to", m.to, 800, 2200);
}
template <class V>
void each_battery(V &v, const std::string &at, Battery &b) {
  v(at + ".name", b.name), v(at + ".mah", b.mah, 50., 5000.), v(at + ".grams", b.grams, 1., 200.), v(at + ".sag", b.sag, 0.3, 4.);
  v(at + ".full_v", b.full_v, 4., 4.6);
}
// at: "" for the one that is flown, else a place of its own
template <class V>
void each_drone(V &v, const std::string &at, Drone &d) {
  v(at + "drone.name", d.name), v(at + "drone.frame_g", d.frame_g, 5., 200.);
  each_battery(v, at + "battery", d.battery);
  v(at + "drone.motors", d.motors), v(at + "drone.power", d.power, 0.2, 5.);
  v(at + "drone.motor_kv", d.motor_kv, 3000., 40000.), v(at + "drone.prop_mm", d.prop_mm, 20., 90.);
  v(at + "drone.prop_pitch_in", d.prop_pitch_in, 0.3, 4.), v(at + "drone.blades", d.blades, 2, 8);
  v(at + "drone.camera_tilt", d.camera_tilt, 0., 60.), v(at + "drone.camera_fov", d.camera_fov, 80., 200.);
  v(at + "drone.angle_limit", d.angle_limit, 10., 85.), v(at + "drone.angle_p", d.angle_p, 5., 200.);
  v(at + "drone.motor_idle", d.motor_idle, 0., 20.), v(at + "drone.min_check", d.min_check, 885., 1200.);
  each_range(v, at + "arm", d.arm), each_range(v, at + "angle", d.angle), each_range(v, at + "prearm", d.prearm), each_range(v, at + "turtle", d.turtle);
  each_range(v, at + "rate_switch", d.rate_switch), v(at + "rate_pick", d.rate_pick, 0, 16), v(at + "rate_steps", d.rate_steps, 3, 6);
  v(at + "drone.firmware", d.firmware), v(at + "drone.craft", d.craft);
  int telemetry = d.telemetry ? *d.telemetry : -1;
  v(at + "drone.telemetry", telemetry, -1, 1);
  d.telemetry = telemetry < 0 ? std::nullopt : std::optional(telemetry == 1);
  int n = static_cast<int>(d.rates.size());
  v(at + "rates", n, 1, 6);
  d.rates.resize(static_cast<size_t>(n));
  for (int i = 0; i < n; i++) {
    RateProfile &r = d.rates[static_cast<size_t>(i)];
    const std::string one = at + "rates." + std::to_string(i);
    int type = static_cast<int>(r.type);
    v(one + ".name", r.name), v(one + ".type", type, 0, 4);
    r.type = static_cast<RatesType>(type);
    each_rate(v, one + ".roll", r.roll), each_rate(v, one + ".pitch", r.pitch), each_rate(v, one + ".yaw", r.yaw);
    v(one + ".thr_mid", r.thr_mid, 1., 99.), v(one + ".thr_expo", r.thr_expo, 0., 100.), v(one + ".thr_hover", r.thr_hover, 1., 99.);
    v(one + ".thr_limit", r.thr_limit, 25., 100.), v(one + ".thr_limit_scales", r.thr_limit_scales);
  }
  v(at + "rate_profile", d.rate_profile, 0, n - 1);
  v(at + "drone.volts_x", d.volts_x, -1, 60), v(at + "drone.volts_y", d.volts_y, -1, 30);
  int parts = static_cast<int>(d.osd.size());
  v(at + "osd", parts, 0, 60);
  d.osd.resize(static_cast<size_t>(parts));
  for (int i = 0; i < parts; i++) {
    OsdPart &p = d.osd[static_cast<size_t>(i)];
    const std::string one = at + "osd." + std::to_string(i);
    v(one + ".x", p.x, -10, 60), v(one + ".y", p.y, -10, 30), v(one + ".w", p.w, 1, 60), v(one + ".h", p.h, 1, 30);
  }
}

template <class V>
void each(V &v, PilotConfig &c) {
  int control = static_cast<int>(c.pilot.control);
  v("pilot.control", control, 0, 2);
  c.pilot.control = static_cast<Control>(control);
  v("pilot.ahead_m", c.pilot.ahead_m, 0.3, 6.), v("pilot.most_lean", c.pilot.most_lean, 2., 15.);
  // (what 100 % is changed on 2026-12-29. The name of before is still written for the version of before, where 50 % was good:
  // without it, it would go by its 100 %, at which his drone rocked)
  double before = 0.5;
  v("pilot.firmness", before, 0.3, 2.);
  v("pilot.firm", c.pilot.firmness, 0.3, 2.), v("pilot.descent", c.pilot.descent, 0.1, 1.);
  v("pilot.land_after_s", c.pilot.land_after_s, 0., 600.), v("pilot.land_below_v", c.pilot.land_below_v, 0., 4.);
  v("pilot.angles_late", c.pilot.angles_late, 0., 0.4);
  v("pilot.level_roll", c.pilot.level_roll, -6., 6.), v("pilot.level_lean", c.pilot.level_lean, -6., 6.);
  v("show_points", c.show_points), v("practice_pocket", c.practice_pocket);
  each_drone(v, "", c.drone);
  int own = static_cast<int>(c.drones.size());
  v("own_drones", own, 0, 40);
  c.drones.resize(static_cast<size_t>(own));
  for (int i = 0; i < own; i++) each_drone(v, "own_drone." + std::to_string(i) + ".", c.drones[static_cast<size_t>(i)]);
  int packs = static_cast<int>(c.batteries.size());
  v("own_batteries", packs, 0, 60);
  c.batteries.resize(static_cast<size_t>(packs));
  for (int i = 0; i < packs; i++) each_battery(v, "own_battery." + std::to_string(i), c.batteries[static_cast<size_t>(i)]);
}

struct Writer {
  std::ostringstream out;
  void operator()(const std::string &k, double v, double, double) { out << k << " = " << v << "\n"; }
  void operator()(const std::string &k, int v, int, int) { out << k << " = " << v << "\n"; }
  void operator()(const std::string &k, bool v) { out << k << " = " << (v ? 1 : 0) << "\n"; }
  void operator()(const std::string &k, const std::string &v) {
    std::string s;
    for (const char c : v)
      if (static_cast<unsigned char>(c) >= 32) s += c;
    out << k << " = " << s << "\n";
  }
};
struct Reader {
  std::map<std::string, std::string> in;
  std::optional<double> number(const std::string &k) const {
    const auto i = in.find(k);
    if (i == in.end()) return std::nullopt;
    char *end = nullptr;
    const double v = std::strtod(i->second.c_str(), &end);
    if (end == i->second.c_str() || !std::isfinite(v)) return std::nullopt;
    return v;
  }
  void operator()(const std::string &k, double &v, double lo, double hi) const {
    if (const auto n = number(k)) v = std::clamp(*n, lo, hi);
  }
  void operator()(const std::string &k, int &v, int lo, int hi) const {
    if (const auto n = number(k)) v = static_cast<int>(std::clamp(std::round(*n), static_cast<double>(lo), static_cast<double>(hi)));
    v = std::clamp(v, lo, hi);
  }
  void operator()(const std::string &k, bool &v) const {
    if (const auto n = number(k)) v = *n != 0;
  }
  void operator()(const std::string &k, std::string &v) const {
    if (const auto i = in.find(k); i != in.end()) v = i->second.substr(0, 80);
  }
};
double now_s() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
}  // namespace

std::string to_text(const PilotConfig &c) {
  Writer w;
  w.out.precision(10);
  PilotConfig copy = c;
  each(w, copy);
  return w.out.str();
}

PilotConfig config_from_text(const std::string &text) {
  Reader r;
  std::istringstream in(text);
  for (std::string line; std::getline(in, line);) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const size_t eq = line.find(" = ");
    if (eq != std::string::npos) r.in[line.substr(0, eq)] = line.substr(eq + 3);
  }
  PilotConfig c;
  each(r, c);
  return c;
}

PilotStore::PilotStore(std::string file) : _file(std::move(file)) {
  if (_file.empty()) return;
  const std::filesystem::path p(std::u8string(_file.begin(), _file.end()));
  std::ifstream in(p, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  if (in) _c = config_from_text(s.str());
}
PilotStore::~PilotStore() { save_if_due(true); }

PilotConfig PilotStore::get() const {
  const std::lock_guard l(_m);
  return _c;
}
void PilotStore::update(const std::function<void(PilotConfig &)> &change) {
  const std::lock_guard l(_m);
  const PilotConfig was = _c;
  change(_c);
  if (!(_c == was)) _revision++, _changed = now_s();
}
uint64_t PilotStore::revision() const {
  const std::lock_guard l(_m);
  return _revision;
}
void PilotStore::save_if_due(bool now) {
  std::string text;
  uint64_t revision = 0;
  {
    const std::lock_guard l(_m);
    if (_file.empty() || _saved == _revision || (!now && now_s() - _changed < 1)) return;
    text = to_text(_c), revision = _revision;
  }
  const std::filesystem::path p(std::u8string(_file.begin(), _file.end()));
  std::filesystem::path fresh = p;
  fresh += ".new";
  std::ofstream out(fresh, std::ios::binary | std::ios::trunc);
  out << text;
  out.close();
  std::error_code ec;
  if (out) std::filesystem::rename(fresh, p, ec);
  const std::lock_guard l(_m);
  if (out && !ec) _saved = revision;
}

}  // namespace kp::pilot
