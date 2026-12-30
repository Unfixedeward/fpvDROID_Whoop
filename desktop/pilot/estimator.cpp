#include "estimator.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

namespace kp::pilot {

namespace {
constexpr double kLogS = 1.0;
// From 48 flights of a real Air75 II (2026-12-29): with these it knows best where it will be a second later
#ifdef TUNE
static double ev(const char *n, double d) { const char *e = std::getenv(n); return e ? std::atof(e) : d; }
#define FIGURE(name, key, value) static const double name = ev(key, value)
#else
#define FIGURE(name, key, value) constexpr double name = value
#endif
FIGURE(kDrag, "DRAG", 0.5);           // 1/s: a ducted whoop slows down by itself
FIGURE(kDragUp, "DRAGUP", 0.8);
FIGURE(kTurn, "TURN", 14);            // 1/s: ANGLE gets to the lean that the stick asks for
FIGURE(kMotorLate, "ML", 0.02);       // the motors take so long to follow (added to the sticks' way there)
FIGURE(kPushSide, "PS", 0.5);         // m/s2: draughts, and all that is not in here
FIGURE(kPushUp, "PU", 1.2);
FIGURE(kLevelCreep, "LC", 0.5);       // degrees
FIGURE(kHoverCreep, "HC", 12);        // us
FIGURE(kLeanNoise, "LN", 8);          // degrees
FIGURE(kCreep, "CR", 0.1);
// The anchor keeps it from creeping away. For the moment itself it is a poor witness: it takes the room for a box, and
// what that gets wrong looks like turning or sliding while the drone moves
FIGURE(kPlaceLoose, "PL", 60);
FIGURE(kPlaceCreep, "PC", 0.02);
FIGURE(kNearCreep, "NC", 0.04);
#undef FIGURE
constexpr double kNearLeast = 1 / 6., kNearMost = 1 / 0.35;
}  // namespace

void Estimator::restart(const Settings &s) {
  _set = s;
  _log.clear();
  _any = false;
  _yaw_any = false;
  _attitude_t = _last_ok = 0;
}

void Estimator::sticks(double t, const Sticks &s) {
  if (!_sent.empty() && t <= _sent.back().first) return;
  _sent.emplace_back(t, s);
  while (_sent.size() > 2 && _sent[1].first < t - 2) _sent.pop_front();
}

Sticks Estimator::at(double t) const {
  for (auto i = _sent.rbegin(); i != _sent.rend(); ++i)
    if (i->first <= t) return i->second;
  return _sent.empty() ? Sticks{1500, 1500, _set.hover_us, 1500} : _sent.front().second;
}

// From t0 on for dt. p: none, only the state is wanted.
void Estimator::predict(State &x, Cov *p, double t0, double dt, bool rough) const {
  const Sticks s = at(t0 - _set.sticks_late), late = at(t0 - _set.sticks_late - kMotorLate);
  const double want_roll = rad(lean_for_stick(_drone, false, s.roll - 1500)),
               want_lean = rad(lean_for_stick(_drone, true, s.pitch - 1500));
  const double k = kTurn;  // ANGLE closes in at this rate, its feedforward counted in
  const double follow = 1 - std::exp(-k * dt), near = x[kNear], pull = kGravity * near, push = _set.throttle_gain * near;
  const double roll0 = x[kRoll], lean0 = x[kLean];
  x[kRoll] += (want_roll - x[kRoll]) * follow;
  x[kLean] += (want_lean - x[kLean]) * follow;
  x[kYaw] += rad(yaw_rate_for_stick(_drone, s.yaw - 1500)) * dt;  // (its gyro sees to it)
  const double a_right = pull * ((roll0 + x[kRoll]) / 2 - x[kLevelRoll]) - kDrag * x[kVRight],
               a_fwd = pull * ((lean0 + x[kLean]) / 2 - x[kLevelLean]) - kDrag * x[kVFwd],
               a_up = push * (late.throttle - x[kHover]) - kDragUp * x[kVUp];
  x[kRight] += x[kVRight] * dt + a_right * dt * dt / 2, x[kVRight] += a_right * dt;
  x[kFwd] += x[kVFwd] * dt + a_fwd * dt * dt / 2, x[kVFwd] += a_fwd * dt;
  x[kUp] += x[kVUp] * dt + a_up * dt * dt / 2, x[kVUp] += a_up * dt;
  if (!p) return;
  // (what a little nearer or farther would make of those)
  const double n_right = kGravity * ((roll0 + x[kRoll]) / 2 - x[kLevelRoll]), n_fwd = kGravity * ((lean0 + x[kLean]) / 2 - x[kLevelLean]),
               n_up = _set.throttle_gain * (late.throttle - x[kHover]);

  // F has few entries but its diagonal: what each state takes from which other
  struct Part {
    int to, from;
    double by;
  };
  const Part parts[] = {
      {kRight, kVRight, dt},   {kRight, kRoll, pull * dt * dt / 2}, {kRight, kLevelRoll, -pull * dt * dt / 2},
      {kVRight, kRoll, pull * dt * (1 - follow / 2)}, {kVRight, kLevelRoll, -pull * dt},
      {kFwd, kVFwd, dt},       {kFwd, kLean, pull * dt * dt / 2},   {kFwd, kLevelLean, -pull * dt * dt / 2},
      {kVFwd, kLean, pull * dt * (1 - follow / 2)},   {kVFwd, kLevelLean, -pull * dt},
      {kUp, kVUp, dt},         {kUp, kHover, -push * dt * dt / 2},  {kVUp, kHover, -push * dt},
      {kVRight, kNear, n_right * dt}, {kVFwd, kNear, n_fwd * dt},   {kVUp, kNear, n_up * dt}};
  double same[kN];
  for (double &v : same) v = 1;
  same[kRoll] = same[kLean] = 1 - follow, same[kVRight] = same[kVFwd] = 1 - kDrag * dt, same[kVUp] = 1 - kDragUp * dt;
  Cov fp, n;
  for (int i = 0; i < kN; i++)
    for (int c = 0; c < kN; c++) fp[i][c] = same[i] * (*p)[i][c];
  for (const Part &q : parts)
    for (int c = 0; c < kN; c++) fp[q.to][c] += q.by * (*p)[q.from][c];
  for (int i = 0; i < kN; i++)
    for (int c = 0; c < kN; c++) n[c][i] = same[i] * fp[c][i];
  for (const Part &q : parts)
    for (int c = 0; c < kN; c++) n[c][q.to] += q.by * fp[c][q.from];
  const double a = kPushSide * near, au = kPushUp * near;  // m/s2, times that: draughts, and all that is not in here
  n[kRoll][kRoll] += rad(kLeanNoise) * rad(kLeanNoise) * dt, n[kLean][kLean] += rad(kLeanNoise) * rad(kLeanNoise) * dt, n[kYaw][kYaw] += rad(1.5) * rad(1.5) * dt;
  n[kVRight][kVRight] += a * a * dt, n[kVFwd][kVFwd] += a * a * dt, n[kVUp][kVUp] += au * au * dt * (rough ? 27 : 1);
  // (a steady draught shows as another level: it has to lean into it)
  n[kLevelRoll][kLevelRoll] += rad(kLevelCreep) * rad(kLevelCreep) * dt, n[kLevelLean][kLevelLean] += rad(kLevelCreep) * rad(kLevelCreep) * dt;
  n[kHover][kHover] += kHoverCreep * kHoverCreep * dt;
  n[kNear][kNear] += kNearCreep * kNearCreep * near * near * dt;
  // The room is not the box it is taken for: the further it goes, the less the camera's counts hold
  const double moved = std::hypot(std::hypot(x[kVRight], x[kVFwd]), x[kVUp]) * (rough ? 0.3 : kCreep);
  const double creep = (rad(0.15) * rad(0.15) + moved * moved) * dt;
  for (int k = 0; k < 4; k++) n[kZero + k][kZero + k] += creep;
  const double slip = (rad(0.05) * rad(0.05) + kPlaceCreep * kPlaceCreep * moved * moved / (kCreep * kCreep)) * dt;
  for (int k = 0; k < 6; k++) n[kPlace + k][kPlace + k] += slip;
  *p = n;
}

void Estimator::update(State &x, Cov &p, const std::array<double, kN> &h, double error, double var) {
  std::array<double, kN> ph{};
  double s = var;
  for (int i = 0; i < kN; i++) {
    for (int j = 0; j < kN; j++) ph[i] += p[i][j] * h[j];
    s += h[i] * ph[i];
  }
  // (one far off pulls no harder than one three sigmas off)
  const double most = 3 * std::sqrt(s), e = std::clamp(error, -most, most);
  for (int i = 0; i < kN; i++) x[i] += ph[i] * e / s;
  for (int i = 0; i < kN; i++)
    for (int j = 0; j < kN; j++) p[i][j] -= ph[i] * ph[j] / s;
  x[kNear] = std::clamp(x[kNear], kNearLeast, kNearMost);
}

// Works out the moments from `from` on again
void Estimator::work(size_t from) {
  constexpr int kWhat[4] = {kRoll, kLean, kYaw, kFwd};
  for (size_t i = std::max<size_t>(from, 1); i < _log.size(); i++) {
    const Moment &b = _log[i - 1];
    Moment &m = _log[i];
    m.x = b.x, m.p = b.p;
    predict(m.x, &m.p, b.t, m.dt, m.rough);
    if (m.placed) place(m, b.placed && b.anchor == m.anchor);
    if (m.see) {
      const auto expect = [&](size_t k) {
        return m.x[static_cast<size_t>(kWhat[k])] + m.slide[k][0] * m.x[kRight] + m.slide[k][1] * m.x[kUp];
      };
      for (size_t k = 0; k < 4; k++) {
        const size_t z = kZero + k;
        if (m.break_before) {  // a new count: where it begins is not known
          for (size_t j = 0; j < kN; j++) m.p[z][j] = m.p[j][z] = 0;
          m.p[z][z] = 1;
          m.x[z] = m.seen[k] - expect(k);
        }
        static constexpr double kSigma[4] = {0.004, 0.004, 0.004, 0.006};
        std::array<double, kN> h{};
        h[static_cast<size_t>(kWhat[k])] = 1, h[z] = 1;
        h[kRight] += m.slide[k][0], h[kUp] += m.slide[k][1];
        update(m.x, m.p, h, m.seen[k] - m.x[z] - expect(k), kSigma[k] * kSigma[k]);
      }
    }
    {  // a room is a room: a distance far from the usual is left again when nothing speaks for it
      std::array<double, kN> h{};
      h[kNear] = 1;
      const double usual = 1 / _set.ahead_m;
      update(m.x, m.p, h, usual - m.x[kNear], usual * usual * 0.5 * 0.5 / std::max(m.dt / 3, 1e-4));
    }
    if (m.angles) {
      const double sigma = rad(0.7), yaw_sigma = rad(1.2);
      std::array<double, kN> h{};
      h[kRoll] = 1, update(m.x, m.p, h, m.angle.roll - m.x[kRoll], sigma * sigma), h[kRoll] = 0;
      h[kLean] = 1, update(m.x, m.p, h, m.angle.forward - m.x[kLean], sigma * sigma), h[kLean] = 0;
      h[kYaw] = 1, update(m.x, m.p, h, m.angle.yaw - m.x[kYaw], yaw_sigma * yaw_sigma);
    }
  }
}

// The camera's place against its anchor: each number is what the state has, less where the anchor was
void Estimator::place(Moment &m, bool same) {
  static constexpr int kWhat[6] = {kRoll, kLean, kYaw, kFwd, kRight, kUp};
  if (!same)
    for (size_t k = 0; k < 6; k++) {
      const size_t z = kPlace + k;
      for (size_t j = 0; j < kN; j++) m.p[z][j] = m.p[j][z] = 0;
      m.p[z][z] = 1;
      m.x[z] = m.pose[k] - m.x[static_cast<size_t>(kWhat[k])];
    }
  // How sure it is goes across the six (turning against sliding): six numbers that have nothing to do with each other, by
  // the triangle L of sure = L L'
  double l[6][6] = {};
  for (int i = 0; i < 6; i++)
    for (int j = 0; j <= i; j++) {
      double s = m.sure[static_cast<size_t>(i)][static_cast<size_t>(j)];
      for (int k = 0; k < j; k++) s -= l[i][k] * l[j][k];
      if (i == j) l[i][i] = s > 1e-6 ? std::sqrt(s) : 0;
      else l[i][j] = l[j][j] > 0 ? s / l[j][j] : 0;
    }
  for (int c = 0; c < 6; c++) {
    if (!(l[c][c] > 0)) continue;
    std::array<double, kN> h{};
    double seen = 0, expected = 0;
    for (int i = c; i < 6; i++) {
      const size_t z = static_cast<size_t>(kPlace + i), w = static_cast<size_t>(kWhat[i]);
      h[w] += l[i][c], h[z] += l[i][c];
      seen += l[i][c] * m.pose[static_cast<size_t>(i)], expected += l[i][c] * (m.x[w] + m.x[z]);
    }
    update(m.x, m.p, h, seen - expected, kPlaceLoose);
  }
}

void Estimator::picture(const Motion &m) {
  if (!_any) {
    Moment f;
    f.t = m.t;
    f.x[kHover] = _set.hover_us, f.x[kNear] = 1 / _set.ahead_m;
    f.x[kLevelRoll] = _set.level_roll, f.x[kLevelLean] = _set.level_lean;
    const double start[kN] = {rad(15), rad(15), rad(3), 1e-3, 1, rad(2), 1e-3, 1, rad(2), 1e-3, 1, 60, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0.3 / _set.ahead_m};
    for (int i = 0; i < kN; i++) f.p[i][i] = start[i] * start[i];
    _log.push_back(f);
    _any = true;
    return;
  }
  const Moment &b = _log.back();
  if (m.t <= b.t) return;
  // a long gap: the filter goes on in steps small enough for it
  for (double t = b.t + 0.05; t < m.t - 0.05 && m.t - b.t < 5; t += 0.05) {
    Moment g;
    g.t = t, g.dt = t - _log.back().t, g.seen = _log.back().seen, g.rough = _rough;
    _log.push_back(g);
    work(_log.size() - 1);
  }
  Moment n;
  const Moment &c = _log.back();
  n.t = m.t, n.dt = std::min(m.t - c.t, 0.1), n.seen = c.seen;
  n.see = m.ok, n.break_before = !c.see, n.rough = _rough;
  n.placed = m.placed, n.anchor = m.anchor, n.pose = m.pose, n.sure = m.sure;
  if (m.ok) {
    // how a slide shows changes with what is in view; slowly, or the same place would be seen as another
    for (size_t k = 0; k < 4; k++) {
      n.seen[k] += c.see ? m.moved[k] : 0;
      for (size_t j = 0; j < 2; j++) n.slide[k][j] = c.see ? c.slide[k][j] + 0.03 * (m.slide[k][j] - c.slide[k][j]) : m.slide[k][j];
    }
    _last_ok = m.t;
  }
  _log.push_back(n);
  work(_log.size() - 1);
  while (_log.size() > 3 && _log[1].t < m.t - kLogS) _log.pop_front();
}

void Estimator::attitude(double arrived, const Attitude &a) {
  if (!_any) return;
  Attitude b = a;
  if (!_yaw_any) _yaw_any = true, _yaw_from = a.yaw - _log.back().x[kYaw];
  b.yaw = _log.back().x[kYaw] + wrap(a.yaw - _yaw_from - _log.back().x[kYaw]);
  _attitude_t = arrived;
  const double t = arrived - _set.attitude_late;
  size_t i = _log.size() - 1;
  while (i > 1 && std::fabs(_log[i - 1].t - t) < std::fabs(_log[i].t - t)) i--;
  if (i == 0 || std::fabs(_log[i].t - t) > 0.15) return;
  _log[i].angles = true, _log[i].angle = b;
  work(i);
}

void Estimator::hold_here() {
  if (!_any) return;
  // from here on: what came before is of the old place, and is not gone back to. The camera's counts take over what the
  // old place had in them.
  Moment m = _log.back();
  for (size_t k = 0; k < 4; k++) {
    const size_t z = kZero + k;
    const auto add = [&](int place, double by) {
      if (by == 0) return;
      m.x[z] += by * m.x[static_cast<size_t>(place)];
      for (size_t j = 0; j < kN; j++) m.p[z][j] += by * m.p[static_cast<size_t>(place)][j];
      for (size_t j = 0; j < kN; j++) m.p[j][z] += by * m.p[j][static_cast<size_t>(place)];
    };
    add(kRight, m.slide[k][0]), add(kUp, m.slide[k][1]), add(kFwd, k == 3 ? 1 : 0);
  }
  if (m.placed)
    for (const auto &[z, place] : {std::pair<size_t, size_t>{kPlace + 3, kFwd}, {kPlace + 4, kRight}, {kPlace + 5, kUp}}) {
      m.x[z] += m.x[place];
      for (size_t j = 0; j < kN; j++) m.p[z][j] += m.p[place][j];
      for (size_t j = 0; j < kN; j++) m.p[j][z] += m.p[j][place];
    }
  for (const size_t place : {static_cast<size_t>(kRight), static_cast<size_t>(kFwd), static_cast<size_t>(kUp)}) {
    m.x[place] = 0;
    for (size_t j = 0; j < kN; j++) m.p[place][j] = m.p[j][place] = 0;
    m.p[place][place] = 1e-8;
  }
  _log.clear();
  _log.push_back(m);
}

void Estimator::believe(double hover_us, double spread_us) {
  if (!_any) return;
  Moment &m = _log.back();
  m.x[kHover] = hover_us;
  for (int j = 0; j < kN; j++) m.p[kHover][j] = m.p[j][kHover] = 0;
  m.p[kHover][kHover] = spread_us * spread_us;
}

Estimate Estimator::as_estimate(const State &x, double t) const {
  Estimate e;
  e.t = t, e.ok = _any && t - _last_ok < 0.5;
  e.lean = {x[kRoll], x[kLean], x[kYaw]};
  const double m = 1 / x[kNear];
  e.right = x[kRight] * m, e.v_right = x[kVRight] * m, e.level_roll = x[kLevelRoll];
  e.forward = x[kFwd] * m, e.v_forward = x[kVFwd] * m, e.level_forward = x[kLevelLean];
  e.up = x[kUp] * m, e.v_up = x[kVUp] * m, e.hover_us = x[kHover];
  e.ahead_m = m, e.ahead_spread = std::sqrt(std::max(_log.back().p[kNear][kNear], 0.)) * m;
  return e;
}

Estimate Estimator::now() const { return _any ? as_estimate(_log.back().x, _log.back().t) : Estimate{}; }

Estimate Estimator::ahead(double t) const {
  if (!_any) return {};
  State x = _log.back().x;
  double from = _log.back().t;
  t = std::min(t, from + 1);
  while (from < t - 1e-6) {
    const double dt = std::min(0.01, t - from);
    predict(x, nullptr, from, dt, false);
    from += dt;
  }
  Estimate e = as_estimate(x, t);
  e.ok = _any && t - _last_ok < 0.6;
  return e;
}

}  // namespace kp::pilot
