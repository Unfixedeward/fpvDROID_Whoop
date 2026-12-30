#include "autopilot.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace kp::pilot {

namespace {
constexpr double kRadioS = 0.4, kPictureS = 0.25, kTrackS = 0.6, kAnglesS = 1.5, kSteadyS = 0.5;
constexpr double kNudge = 35;        // us from the middle: from here on a stick moves the place that is held ...
// The throttle has no middle that it springs back to: what counts is by how much it is moved, not where it is left. So long
// after taking over it is still being let go of; then each 100 us are so much higher or lower.
constexpr double kThrottleRest = 1, kThrottleStep = 15, kThrottleUp = 0.30 / 100, kThrottleSpeed = 0.5;
constexpr double kGrab = 330;        // ... and so far it is the pilot who wants it back (the radio's own script: hover.lua, HAND)
constexpr double kNudgeSpeed = 1.0;  // m/s, for a stick at kGrab
constexpr double kStray = 1.5;       // m from the place held
constexpr double kFast = 2.5;        // m/s: no taking over at more
#ifdef TUNE
const double kCommandWay = std::getenv("CW") ? std::atof(std::getenv("CW")) : 0.075;
#else
// s: a command from here goes through the cable, waits for the next run of the radio's script and holds for 50 ms until the
// one after. Found from his flights of 29 December, 21:15 to 21:24: 0.10 from a wish to its being seen, sticks_late in that
constexpr double kCommandWay = 0.075;
#endif
constexpr double kBlindS = 2.5;      // a landing goes on without the camera for so long at most
constexpr double kLandMostS = 16;
constexpr double kProbeS = 0.6, kProbeUs = 75;  // is it the ground? So much less throttle for so long: in the air it would fall

#ifdef TUNE
double ev(const char *n, double d) { const char *e = std::getenv(n); return e ? std::atof(e) : d; }
const double kFirm = ev("W", 2.4), kDamp = ev("Z", 0.9), kFirmUp = ev("WZ", 3), kDampUp = ev("ZZ", 0.8), kCare = ev("CARE", 1.5);
#else
constexpr double kFirm = 2.4, kDamp = 0.9, kFirmUp = 3, kDampUp = 0.8, kCare = 1.5;
#endif
constexpr const char *kHand = "You moved the right stick";

std::string fmt(const char *f, double v) {
  char b[96];
  std::snprintf(b, sizeof b, f, v);
  return b;
}
}  // namespace

const char *words_for(Check::What w) {
  switch (w) {
    case Check::What::Radio: return "Pocket";
    case Check::What::Drone: return "Drone";
    case Check::What::Switch: return "Hover switch";
    case Check::What::Armed: return "Armed";
    case Check::What::Angle: return "ANGLE mode";
    case Check::What::Picture: return "Picture";
    case Check::What::Tracking: return "Tracking";
    case Check::What::Tilt: return "Tilt data";
    case Check::What::Throttle: return "Throttle";
    case Check::What::Sticks: return "Sticks";
    case Check::What::Still: return "Hovering still";
    case Check::What::Battery: return "Battery";
  }
  return "";
}

Autopilot::Autopilot() { set_drone(stock_air75()); }

void Autopilot::set_drone(const Drone &d) {
  _drone = d;
  _est.set_drone(d);
}

void Autopilot::set_settings(const PilotSettings &s) {
  if (s.ahead_m != _set.ahead_m || s.angles_late != _set.angles_late) _est_begun = _est_begun && _phase != Phase::Manual;
  _set = s;
}

double Autopilot::angles_per_s() const {
  if (_angle_times.size() < 2) return 0;
  return static_cast<double>(_angle_times.size() - 1) / std::max(_angle_times.back() - _angle_times.front(), 0.05);
}

void Autopilot::picture(const Motion &m) {
  if (!_est_begun) {
    Estimator::Settings s;
    s.ahead_m = std::clamp(_set.ahead_m, 0.3, 10.);
    s.attitude_late = _set.angles_late;
    s.hover_us = _hover_seen > 0 ? _hover_seen : hover_throttle(_drone);
    s.throttle_gain = throttle_gain(_drone, s.hover_us);
    s.level_roll = rad(_set.level_roll), s.level_lean = rad(_set.level_lean);
    _est.restart(s);
    _est_begun = true;
  }
  if (_last_picture < 0 || m.t - _last_picture > kPictureS) _good_since = -1;
  _last_picture = m.t;
  if (m.ok) {
    if (_good_since < 0 || m.t - _last_good > 0.2) _good_since = m.t;
    _last_good = m.t;
  }
  _est.picture(m);
}

void Autopilot::angles(double arrived, const Attitude &a) {
  _angle_times.push_back(arrived);
  while (_angle_times.size() > 2 && _angle_times.front() < arrived - 3) _angle_times.pop_front();
  _est.attitude(arrived, a);
}

void Autopilot::hold() {
  if (_phase != Phase::Manual) return;
  _asked = true, _spent = false, _asked_at = _tick;
  _why.clear();
}
void Autopilot::land() { _land_asked = true; }
void Autopilot::release() {
  _asked = false;
  if (_phase != Phase::Manual) to(Phase::Manual, _tick, "You took it back in the app");
  _spent = _off_first = true;
}

std::optional<std::pair<double, double>> Autopilot::learned() const {
  if (_steered < 8 || !_now.ok) return std::nullopt;
  return std::pair(std::clamp(deg(_now.level_roll), -6., 6.), std::clamp(deg(_now.level_forward), -6., 6.));
}

void Autopilot::to(Phase p, double now, std::string why) {
  _phase = p, _since = now, _why = std::move(why);
  _land_asked = false, _down_since = _blind_since = _probe_since = -1;
  _ups.clear();
  _est.rough(p == Phase::Landing);
  if (p == Phase::Manual) _again_at = now + 0.7, _spent = _off_first || _asked, _asked = false;
}

double Autopilot::steady_throttle() const {
  double s = 0;
  for (const auto &[t, us] : _throttles) s += us;
  return _throttles.empty() ? 0 : s / static_cast<double>(_throttles.size());
}

void Autopilot::check(double now, const RadioState &r) {
  using W = Check::What;
  _checks.clear();
  const auto add = [&](W w, bool ok, std::string words) { _checks.push_back({w, ok, std::move(words)}); };
  const bool radio = r.t >= 0 && now - r.t < kRadioS;
  add(W::Radio, radio && r.hears, radio && !r.hears ? "It can't hear the PC" : radio ? (r.round_trip > 0 ? fmt("Answers in %.0f ms", r.round_trip * 1000) : "Connected")
                             : "Plug the Pocket in with a USB cable");
  add(W::Drone, radio && r.drone_heard, radio && r.drone_heard ? "Link quality " + std::to_string(r.link_quality)
                                                               : "Switch the drone on");
  if (r.has_switch || _asked) add(W::Switch, true, r.has_switch ? "Set up on the Pocket" : "Started from the app");
  else add(W::Switch, true, "None: start it from the app");
  const auto aux = [&](int ch) { return ch >= 5 && ch <= 12 ? r.aux[static_cast<size_t>(ch - 5)] : 0; };
  const bool armed = radio && _drone.arm.channel && _drone.arm.on(aux(_drone.arm.channel));
  add(W::Armed, armed, armed ? "Yes" : _drone.arm.channel ? "Arm and take off yourself" : "Import your Betaflight backup");
  const bool angle = radio && _drone.angle.on(aux(_drone.angle.channel)) && !_drone.turtle.on(aux(_drone.turtle.channel));
  add(W::Angle, angle, angle                        ? "On"
                       : _drone.angle.channel == 0 ? "Import your Betaflight backup"
                                                   : "Switch it on (channel " + std::to_string(_drone.angle.channel) + ")");
  const bool picture = _last_picture >= 0 && now - _last_picture < kPictureS;
  add(W::Picture, picture, picture ? "Live" : "No picture from the drone");
  const bool good = picture && _good_since >= 0 && now - _last_good < 0.15 && _last_good - _good_since >= kSteadyS;
  add(W::Tracking, good, good ? "Good" : "Point it at something with detail");
  const bool angles = !_angle_times.empty() && now - _angle_times.back() < kAnglesS && _angle_times.size() > 2;
  // (it does without: the sticks and the picture say how the drone leans)
  add(W::Tilt, true, angles ? fmt("%.0f a second", angles_per_s()) : "None: it does without");
  const bool flying = radio && r.sticks.throttle > _drone.min_check + 120 && r.sticks.throttle < 1850;
  add(W::Throttle, flying, flying ? fmt("%.0f %%", (r.sticks.throttle - 1000) / 10) : "Low: take off first");
  const double off = std::max(std::fabs(r.sticks.roll - 1500), std::fabs(r.sticks.pitch - 1500));
  add(W::Sticks, radio && off < kGrab - 30, off < kNudge ? "Let go" : off < kGrab - 30 ? "They move the place it holds" : "The right stick is too far out");
  const double v = std::max({std::fabs(_now.v_right), std::fabs(_now.v_forward), std::fabs(_now.v_up)});
  const bool still = good && _now.ok && v < kFast;
  add(W::Still, still, still ? fmt("%.1f m/s", v) : good ? "Too fast: slow down first" : "Not known yet");
  if (r.volts > 0) {
    const bool full = _set.land_below_v <= 0 || r.volts > _set.land_below_v + 0.05;
    add(W::Battery, full, fmt("%.2f V", r.volts));
  }
  _ready = std::all_of(_checks.begin(), _checks.end(), [](const Check &c) { return c.ok; });
}

// Why it has to give the drone back now
std::optional<std::string> Autopilot::trouble(double now, const RadioState &r) const {
  if (r.t < 0 || now - r.t > kRadioS) return "The Pocket stopped answering";
  if (!r.hears) return "The Pocket can't hear the PC";
  const auto aux = [&](int ch) { return ch >= 5 && ch <= 12 ? r.aux[static_cast<size_t>(ch - 5)] : 0; };
  if (!_drone.arm.on(aux(_drone.arm.channel))) return "Disarmed";
  // (on the ground only that counts: the pilot's throttle may still be up, and to have it back would lift it off again)
  if (_phase == Phase::Landed) return std::nullopt;
  const bool flown = _set.control == Control::Watch;  // (by the pilot, all the while: the sticks have to move)
  if (!flown && std::max(std::fabs(r.sticks.roll - 1500), std::fabs(r.sticks.pitch - 1500)) > kGrab) return kHand;
  if (r.has_switch && !_asked && r.hover_switch == 0) return "You switched it off";
  if (!_drone.angle.on(aux(_drone.angle.channel))) return "ANGLE mode went off";
  // (while it lands the pilot may pull the throttle down ahead of it)
  if (_set.control == Control::Full && _phase == Phase::Holding && r.sticks.throttle < _drone.min_check + 60) return "You pulled the throttle down";
  if (_phase == Phase::Landing) return std::nullopt;  // (it goes down without the camera if it must)
  if (now - _last_picture > kTrackS) return "The picture was lost";
  if (now - _last_good > kTrackS) return "It lost track of the room";
  if (!flown && std::max({std::fabs(_now.right - _ref_right), std::fabs(_now.forward - _ref_forward), std::fabs(_now.up - _ref_up)}) > kStray) return "It drifted too far";
  return std::nullopt;
}

void Autopilot::begin(double now, const RadioState &r) {
  to(Phase::Holding, now);
  _spent = false;
  _throttle_at = r.sticks.throttle, _up_to = 0;
  _est.hold_here();
  const double seen = steady_throttle();
  if (seen > 0) _est.believe(seen, 25);
  _heading = _est.now().lean.yaw;
  _ref_right = _ref_forward = _ref_up = 0;
  for (bool &n : _nudged) n = true;  // (it comes to rest first, and holds the place where it does)
  _low_since = -1;
}

Command Autopilot::steer(double now, const RadioState &r) {
  Command c;
  c.take = _set.control == Control::Full ? 2 : _set.control == Control::Place ? 1 : 0;
  if (_phase == Phase::Landed) {
    c.sticks = {1500, 1500, 988, 1500};
    c.take = std::max(c.take, 0);
    return c;
  }
  // where it will be when this reaches the motors
  const Estimate e = _est.ahead(now + kCommandWay + _est.settings().sticks_late);
  const double f = std::clamp(_set.firmness, 0.3, 2.), most = rad(_set.most_lean);
  const double w = kFirm * std::sqrt(f), z = kDamp;
  // How far off the wall is it only learns as it flies. Nearer than it thinks, each move looks bigger than it is, and all
  // of this would be done too hard: so it is the more careful the less it knows.
  const double care = std::exp(-kCare * e.ahead_spread);
  const bool seen = e.ok && now - _last_good < 0.3;
  // A stick a little out moves the place that is held: so fast. Let go, it stops, and holds where it then is.
  const auto speed_of = [&](double us, double dead, double most_speed) {
    const double over = std::max(std::fabs(us) - dead, 0.) / (kGrab - dead);
    return std::copysign(std::min(over, 1.) * most_speed, us);
  };
  const bool own = _phase == Phase::Holding && c.take > 0;
  const auto held = [&](int k, double want, double place, double speed, double &ref) {
    if (want != 0) _nudged[k] = true;
    if (_nudged[k]) {
      ref = place;
      if (want == 0 && std::fabs(speed) < 0.15) _nudged[k] = false;
    }
    return want;
  };
  const double go_right = held(0, own ? speed_of(r.sticks.roll - 1500, kNudge, kNudgeSpeed) : 0, e.right, e.v_right, _ref_right),
               go_forward = held(1, own ? speed_of(r.sticks.pitch - 1500, kNudge, kNudgeSpeed) : 0, e.forward, e.v_forward, _ref_forward);
  const auto lean = [&](double level, double off, double speed) {
    const double want = seen ? -care * (w * w * std::clamp(off, -0.5, 0.5) + 2 * z * w * speed) / kGravity : 0;
    return std::clamp(level, -rad(6), rad(6)) + std::clamp(want, -most, most);
  };
  c.sticks.roll = 1500 + stick_for_lean(_drone, false, deg(lean(e.level_roll, e.right - _ref_right, e.v_right - go_right)));
  c.sticks.pitch = 1500 + stick_for_lean(_drone, true, deg(lean(e.level_forward, e.forward - _ref_forward, e.v_forward - go_forward)));
  if (own && std::fabs(r.sticks.yaw - 1500) > kNudge) _nudged[2] = true;
  if (_nudged[2]) {
    _heading = e.lean.yaw;
    if (std::fabs(r.sticks.yaw - 1500) <= kNudge) _nudged[2] = false;
  }
  c.sticks.yaw = _nudged[2] && own ? r.sticks.yaw : 1500 + yaw_stick_for_rate(_drone, std::clamp(-deg(e.lean.yaw - _heading) * 0.9, -20., 20.));

  // height
  const double wz = kFirmUp * std::sqrt(f), gain = _est.settings().throttle_gain;
  double sink = 0;
  if (own && c.take == 2) {
    const bool rests = _nudged[3];
    held(3, 0, e.up, e.v_up, _ref_up);  // (until it has come to rest)
    if (rests) _up_to = _ref_up;
    if (now - _since < kThrottleRest) _throttle_at = r.sticks.throttle;
    if (const double by = r.sticks.throttle - _throttle_at; std::fabs(by) > kThrottleStep) _up_to += by * kThrottleUp, _throttle_at = r.sticks.throttle;
    const double go = std::clamp(_up_to - _ref_up, -kThrottleSpeed * 0.02, kThrottleSpeed * 0.02);
    _ref_up += go;
    if (std::fabs(_up_to - _ref_up) > 0.02) sink = -go / 0.02;
  }
  if (_phase == Phase::Landing) {
    sink = _set.descent;
    _ref_up = std::max(_ref_up - _set.descent * 0.02, e.up - 0.6 * _set.descent);  // (never far below it: it would fall after it)
  }
  double push = -care * (wz * wz * (e.up - _ref_up) + 2 * kDampUp * wz * (e.v_up + sink)) / gain;
  if (!seen) push = _phase == Phase::Landing ? -14 : 0;
  if (_probe_since > 0) push = -kProbeUs;
  push = std::clamp(push, -130., 130.);
  const double base = std::clamp(e.hover_us, _land_hover > 0 ? _land_hover - 160 : 1000., 1800.);
  c.sticks.throttle = c.take == 2 || c.take == 0 ? std::clamp(base + push, _drone.min_check + 20, 1850.) : r.sticks.throttle;
  return c;
}

Command Autopilot::tick(double now, const RadioState &r) {
  _tick = now;
  // What goes to the drone: the radio says it, after the fact; what is sent from here will get there in a moment
  if (_last.take > 0 && r.taken > 0)
    _est.sticks(now + kCommandWay, {_last.sticks.roll, _last.sticks.pitch, _last.take > 1 && r.taken > 1 ? _last.sticks.throttle : r.sticks.throttle, _last.sticks.yaw});
  else if (r.t >= 0) _est.sticks(r.t, r.out);
  // On the ground nothing it does says anything of how it flies: what is known begins anew with each take-off
  if (_phase == Phase::Manual) {
    const auto aux = [&](int ch) { return ch >= 5 && ch <= 12 ? r.aux[static_cast<size_t>(ch - 5)] : 0; };
    const bool down = r.t < 0 || r.sticks.throttle < _drone.min_check + 100 || !_drone.arm.on(aux(_drone.arm.channel));
    if (down) _down_t = now;
    if (now - _down_t < 0.7) _est_begun = false;
  }
  _now = _est.ahead(now);
  if (r.t >= 0 && _phase != Phase::Landed) {
    _throttles.emplace_back(now, r.out.throttle);
    while (now - _throttles.front().first > 1.5) _throttles.pop_front();
  }
  check(now, r);
  if (_ready && _phase != Phase::Landing) _hover_seen = _now.hover_us;

  const int wanted = r.has_switch && !_asked ? r.hover_switch : _asked ? 1 : 0;
  if (wanted == 0 && _phase == Phase::Manual) _spent = _off_first = false;

  if (_phase != Phase::Manual) {
    if (const auto why = trouble(now, r)) {
      _off_first = *why == kHand || r.sticks.throttle < _drone.min_check + 60;
      to(Phase::Manual, now, *why);
    }
  }
  if (_phase == Phase::Manual && wanted > 0 && !_spent) {
    if (_ready && now >= _again_at) begin(now, r);
    else if (_asked && now - _asked_at > 1.5) {  // (a moment, to let go of the sticks and come to rest)
      for (const Check &c : _checks)
        if (!c.ok) {
          to(Phase::Manual, now, std::string(words_for(c.what)) + ": " + c.words);
          break;
        }
    }
  }
  if (_phase == Phase::Holding) {
    if (r.volts > 0 && r.volts < _set.land_below_v) _low_since = _low_since < 0 ? now : _low_since;
    else _low_since = -1;
    const bool time = _set.land_after_s > 0 && now - _since > _set.land_after_s, low = _low_since > 0 && now - _low_since > 2;
    if ((_land_asked || wanted == 2 || time || low) && _set.control == Control::Full) {
      to(Phase::Landing, now, low ? "The battery is low" : time ? "Time is up" : "");
      _land_hover = _now.hover_us, _ref_up = _land_from = _now.up;
    }
  }
  _land_asked = false;
  if (_phase == Phase::Holding) {
    _land_hover = 0;
    if (r.taken > 0) _steered += 0.02;
    _refused = _last.take > 0 && r.taken == 0 ? _refused + 0.02 : 0;
    if (_refused > 0.8) {
      _refused = 0, _off_first = true;
      to(Phase::Manual, now, "The Pocket did not pass it on: run its HoverWhoop tool again");
    }
  }

  Command c;
  if (_phase == Phase::Manual) {
    // what it would do, for the one who watches
    _heading = _now.lean.yaw, _ref_right = _now.right, _ref_forward = _now.forward, _ref_up = _now.up, _land_hover = 0;
    for (bool &n : _nudged) n = false;
    _wish = steer(now, r);
    _wish.take = 0;
    c.sticks = r.sticks;
  } else {
    c = steer(now, r);
    _wish = c;
    if (_phase == Phase::Landing) {
      const bool blind = !_now.ok || now - _last_good > 0.3;
      _blind_since = blind ? (_blind_since < 0 ? now : _blind_since) : -1;
      // down: it does not sink any more though the motors are below what holds it
      const double sink = _set.descent;
      _ups.push_back({now, _now.up, c.sticks.throttle});
      while (now - _ups.front().t > 1.1) _ups.pop_front();
      // (over the last second as a whole: on the floor the motors blow it about, and what it thinks of one moment jumps)
      double n = 0, t = 0, u = 0, tt = 0, tu = 0, us = 0;
      for (const Sunk &k : _ups) n++, t += k.t - now, u += k.up, tt += (k.t - now) * (k.t - now), tu += (k.t - now) * k.up, us += k.us;
      const double climbs = n > 10 ? (n * tu - t * u) / std::max(n * tt - t * t, 1e-9) : -sink;
      // (swinging up and down in the air can look like standing still: first it has to have come down some way, or had the
      // time for it where it began low)
      const bool came_down = _land_from - u / n > 0.15 || now - _since > 4.5;
      const bool stopped = now - _since > 1.6 && came_down && climbs > -0.4 * sink && us / n < _now.hover_us - 12;
      _down_since = stopped ? (_down_since < 0 ? now : _down_since) : -1;
      if (_probe_since < 0 && _down_since > 0 && now - _down_since > 0.2) _probe_since = now, _probe_up = u / n;
      // in the air it would fall by much more than this
      const double fallen = _probe_since > 0 ? 0.5 * kProbeUs * _est.settings().throttle_gain * std::pow(std::max(now - _probe_since - kCommandWay - 0.05, 0.), 2) : 0;
      if (_probe_since > 0 && _probe_up - _now.up > std::max(0.12, 0.5 * fallen)) _probe_since = _down_since = -1, _ups.clear(), _ref_up = _now.up;
      if ((_probe_since > 0 && now - _probe_since > kProbeS) || (_blind_since > 0 && now - _blind_since > kBlindS) ||
          now - _since > kLandMostS) {
        to(Phase::Landed, now);
        c = steer(now, r);
      }
    }
    if (_phase == Phase::Landed && r.sticks.throttle < _drone.min_check + 10 && now - _since > 1) {
      // the pilot's own throttle is down too: nothing jumps when he has it again
      to(Phase::Manual, now, "Landed");
    }
  }
  _last = c;
  return c;
}

}  // namespace kp::pilot
