#include "sim.h"

#include <algorithm>
#include <cmath>

namespace kp::pilot {

namespace {
constexpr double kStep = 0.002;
constexpr double kSideM = 2.2, kBackM = 3, kCeilingM = 2.4;
constexpr double kMetresPerTex = 4;
// From two flights through the loops on 2026-12-30, with the loops as the ruler: it turns at 0.92 of the rate its Betaflight
// curve asks for, and around a hover its thrust goes with what the motors are asked for to the power of 1.25.
constexpr double kBallM = 0.055;  // the drone, ducts and all, as a ball: half of about 11 cm
constexpr double kYawOfAsked = 0.92, kThrustPower = 1.25;
}  // namespace

SimDrone::SimDrone(const Drone &d, const Setup &s) : _drone(d), _set(s), _hover(hover_motor(d) * std::sqrt(s.heavier)), _dice(s.seed) {
  if (s.on_ground) _set.height_m = 0, _ground = true;
  _motor = s.on_ground ? 0 : _hover;
  _next_angles = std::uniform_real_distribution<double>(0, 0.1)(_dice);
  furnish();
}

double SimDrone::volts() const { return 4.05 - 0.35 * _motor / _hover * 0.6 - _t * 0.0016; }

void SimDrone::run_to(double t) {
  while (_t + kStep <= t + 1e-9) {
    _t += kStep;
    step(kStep);
  }
}

void SimDrone::step(double dt) {
  Sticks s;
  for (auto i = _sent.rbegin(); i != _sent.rend(); ++i)
    if (i->first <= _t) {
      s = i->second;
      while (_sent.begin()->first < i->first) _sent.pop_front();
      break;
    }
  // ANGLE mode: it leans towards what the stick says, by its own idea of level
  const double off_r = rad(_set.off_level_roll), off_l = rad(_set.off_level_lean);
  const double want_r = rad(lean_for_stick(_drone, false, s.roll - 1500)) + off_r,
               want_l = rad(lean_for_stick(_drone, true, s.pitch - 1500)) + off_l;
  const double k = _set.turn;
  if (_armed && !_ground) {
    _roll_rate += (k * (want_r - _roll) - _roll_rate) * dt / 0.03 + chance(rad(4)) * std::sqrt(dt);
    _lean_rate += (k * (want_l - _lean) - _lean_rate) * dt / 0.03 + chance(rad(4)) * std::sqrt(dt);
    _roll += _roll_rate * dt, _lean += _lean_rate * dt;
    _yaw += rad(_set.yaw_drift + kYawOfAsked * yaw_rate_for_stick(_drone, s.yaw - 1500)) * dt;
  } else {
    _roll_rate = _lean_rate = 0;
    _roll *= 1 - 5 * dt, _lean *= 1 - 5 * dt;
  }
  const double asked = _armed ? motor_for_throttle(_drone, s.throttle) : 0;
  _motor += (asked - _motor) * dt / 0.04;
  const double h = std::max(height(), 0.);
  double up = kGravity * std::pow(_motor / _hover, kThrustPower) * (1 - 0.0011 * _t) * (1 + 0.12 * std::exp(-h / 0.06));
  const double most = std::sqrt(dt) * _set.draught * 1.3;
  _wind = _wind * (1 - dt / 0.8) + Vec3{chance(most), chance(most), chance(most * _set.bob)};
  const Vec3 push = body_to_world(_roll, _lean, _yaw) * Vec3{0, 0, -up};
  const Vec3 a = push + Vec3{0, 0, kGravity} + _wind - Vec3{0.35 * _v.x, 0.35 * _v.y, 0.5 * _v.z};
  if (_ground) {
    _v = {};
    if (_armed && a.z < -0.2) _ground = false;
    else return;
  }
  _v = _v + a * dt;
  const Vec3 floor{0, 0, _set.height_m}, was = _x - floor;
  _x = _x + _v * dt;
  if (!_course.loops().empty() && _crashed < 0) {
    if (const auto loop = _course.hit(was, _x - floor, kBallM)) _crashed = *loop, _armed = false, _v = _v * -0.2;
    else if (const auto c = _course.through(was, _x - floor)) _passed.push_back(*c);
  }
  if (height() <= 0) {
    _x.z = _set.height_m, _v = {}, _ground = true;
  }
  // the walls are soft
  if (_x.x > _set.wall_m - 0.05) _x.x = _set.wall_m - 0.05, _v.x = std::min(_v.x, 0.);
  if (std::fabs(_x.y) > kSideM - 0.05) _x.y = std::copysign(kSideM - 0.05, _x.y), _v.y = 0;

  if (_t >= _next_angles) {
    _next_angles = _t + std::max(0.04, 1 / _set.angles_per_s + chance(0.02));
    const auto round = [](double v) { return std::round(v * 1000) / 1000; };
    _angles.emplace_back(_t + std::max(0.03, _set.angles_late + chance(0.015)),
                         Attitude{round(_roll - off_r + chance(rad(0.2))), round(_lean - off_l + chance(rad(0.2))),
                                  round(wrap(_yaw + 1 + chance(rad(0.2))))});
  }
}

bool SimDrone::angles(double now, Attitude &a) {
  if (_angles.empty() || _angles.front().first > now) return false;
  a = _angles.front().second;
  _angles.pop_front();
  return true;
}

// ------------------------------------------------------------------------------------------------ the room
void SimDrone::furnish() {
  std::mt19937 dice(_set.seed * 7919 + 13);
  const auto any = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(dice); };
  const float detail = static_cast<float>(1 - _set.plain);
  // ahead, behind, left, right, floor, ceiling
  const Rgb base[6] = {{168, 166, 160}, {150, 150, 148}, {160, 160, 158}, {165, 163, 158}, {128, 122, 114}, {190, 190, 188}};
  for (int w = 0; w < 6; w++) {
    std::vector<Rgb> &t = _walls[static_cast<size_t>(w)];
    t.assign(static_cast<size_t>(kTex) * kTex, base[w]);
    const auto rect = [&](double x, double y, double wide, double high, Rgb c) {
      const int x0 = static_cast<int>(x * kTex), y0 = static_cast<int>(y * kTex), x1 = static_cast<int>((x + wide) * kTex),
                y1 = static_cast<int>((y + high) * kTex);
      for (int j = std::max(y0, 0); j < std::min(y1, kTex); j++)
        for (int i = std::max(x0, 0); i < std::min(x1, kTex); i++) t[static_cast<size_t>(j) * kTex + static_cast<size_t>(i)] = c;
    };
    if (w < 4 && detail > 0.01f) {
      const int n = static_cast<int>(5 + 9 * detail);
      for (int i = 0; i < n; i++) {
        const double x = any(0, 0.95), y = any(0.02, 0.5), a = any(0.03, 0.12), b = any(0.03, 0.14);
        const float g = static_cast<float>(any(30, 230));
        rect(x, y, a, b, {40, 36, 32});
        rect(x + 0.006, y + 0.006, a - 0.012, b - 0.012, {g, g * static_cast<float>(any(0.7, 1.1)), g * static_cast<float>(any(0.6, 1.1))});
      }
      rect(any(0.1, 0.8), 0.1, 0.2, 0.5, {205, 204, 200});
    }
    if (w < 4) rect(0, 0.583, 1, 0.02, {215, 214, 210});
    // stains, grain and carpet
    std::vector<float> coarse(65 * 65);
    for (float &v : coarse) v = static_cast<float>(any(-1, 1));
    const float grain = w == 4 ? 13.f : 1.5f, stain = w == 4 ? 14.f : 3.f;
    for (int j = 0; j < kTex; j++)
      for (int i = 0; i < kTex; i++) {
        const float u = static_cast<float>(i) / 8, v = static_cast<float>(j) / 8;
        const int a = static_cast<int>(u), b = static_cast<int>(v);
        const float fu = u - static_cast<float>(a), fv = v - static_cast<float>(b);
        const auto at = [&](int x, int y) { return coarse[static_cast<size_t>(y * 65 + x)]; };
        const float s = (at(a, b) * (1 - fu) + at(a + 1, b) * fu) * (1 - fv) + (at(a, b + 1) * (1 - fu) + at(a + 1, b + 1) * fu) * fv;
        const float d = s * stain + static_cast<float>(any(-1, 1)) * grain;
        Rgb &p = t[static_cast<size_t>(j) * kTex + static_cast<size_t>(i)];
        p = {p.r + d, p.g + d, p.b + d};
      }
  }
  if (_set.plain < 0.5) {
    const double w = _set.wall_m, floor = _set.height_m;
    _boxes = {{{w - 0.45, -1.5, floor - 0.9}, {w, -0.7, floor}, {196, 194, 188}, 3},
              {{w - 0.8, 0.9, floor - 0.6}, {w - 0.3, 1.6, floor}, {60, 58, 70}, 2},
              {{0.2, -2.0, floor - 0.5}, {0.9, -1.4, floor}, {70, 110, 80}, 1}};
  }
}

SimDrone::Rgb SimDrone::seen(const Vec3 &from, const Vec3 &dir) const {
  const double lo[3] = {-kBackM, -kSideM, _set.height_m - kCeilingM}, hi[3] = {_set.wall_m, kSideM, _set.height_m};
  const double o[3] = {from.x, from.y, from.z}, d[3] = {dir.x, dir.y, dir.z};
  double best = 1e9;
  int axis = 0;
  for (int i = 0; i < 3; i++) {
    if (std::fabs(d[i]) < 1e-9) continue;
    const double t = ((d[i] > 0 ? hi[i] : lo[i]) - o[i]) / d[i];
    if (t < best) best = t, axis = i;
  }
  const std::vector<Rgb> *tex = &_walls[static_cast<size_t>(axis == 0 ? (d[0] > 0 ? 0 : 1) : axis == 1 ? (d[1] < 0 ? 2 : 3) : (d[2] > 0 ? 4 : 5))];
  Rgb tint{1, 1, 1};
  for (const Box &b : _boxes) {
    const double l[3] = {b.lo.x, b.lo.y, b.lo.z}, h[3] = {b.hi.x, b.hi.y, b.hi.z};
    double in = 0, out = 1e9;
    int at = -1;
    for (int i = 0; i < 3; i++) {
      double a = (l[i] - o[i]) / d[i], c = (h[i] - o[i]) / d[i];
      if (a > c) std::swap(a, c);
      if (a > in) in = a, at = i;
      out = std::min(out, c);
    }
    if (at >= 0 && in < out && in < best) {
      best = in, axis = at, tex = &_walls[static_cast<size_t>(b.texture)];
      const float shade = at == 2 ? 1.1f : at == 1 ? 0.8f : 1.f;
      tint = {b.colour.r / 160 * shade, b.colour.g / 160 * shade, b.colour.b / 160 * shade};
    }
  }
  const double px = o[0] + d[0] * best, py = o[1] + d[1] * best, pz = o[2] + d[2] * best - _set.height_m + kCeilingM;
  double u = axis == 0 ? py + kSideM : px + kBackM, v = axis == 2 ? py + kSideM : pz;
  u = u / kMetresPerTex * kTex - 0.5, v = v / kMetresPerTex * kTex - 0.5;
  const int a = static_cast<int>(std::floor(u)), b = static_cast<int>(std::floor(v));
  const float fu = static_cast<float>(u - a), fv = static_cast<float>(v - b);
  const auto at = [&](int x, int y) -> const Rgb & {
    return (*tex)[static_cast<size_t>(y & (kTex - 1)) * kTex + static_cast<size_t>(x & (kTex - 1))];
  };
  const Rgb &p = at(a, b), &q = at(a + 1, b), &r = at(a, b + 1), &s = at(a + 1, b + 1);
  const float w0 = (1 - fu) * (1 - fv), w1 = fu * (1 - fv), w2 = (1 - fu) * fv, w3 = fu * fv;
  const float dark = static_cast<float>(1.05 / (1 + 0.05 * best * best));
  return {(p.r * w0 + q.r * w1 + r.r * w2 + s.r * w3) * tint.r * dark, (p.g * w0 + q.g * w1 + r.g * w2 + s.g * w3) * tint.g * dark,
          (p.b * w0 + q.b * w1 + r.b * w2 + s.b * w3) * tint.b * dark};
}

void SimDrone::rays(int w, int h) {
  if (w == _ray_w && h == _ray_h) return;
  _ray_w = w, _ray_h = h;
  const Camera c(_drone.camera_fov, _drone.camera_tilt);
  _rays.resize(static_cast<size_t>(w) * static_cast<size_t>(h));
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) _rays[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] = c.ray({(x + 0.5) / w, (y + 0.5) / h});
}

void SimDrone::look(std::vector<uint8_t> &gray) {
  constexpr int w = Tracker::kWide, h = Tracker::kHigh;
  rays(w, h);
  gray.resize(static_cast<size_t>(w) * h);
  const Mat3 m = body_to_world(_roll, _lean, _yaw);
  Vec3 eye = _x;
  eye.z -= 0.02;
  uint32_t n = _dice();
  for (size_t i = 0; i < gray.size(); i++) {
    const Rgb c = seen(eye, m * _rays[i]);
    n = n * 1664525u + 1013904223u;
    const float noise = static_cast<float>(static_cast<int>(n >> 24) + static_cast<int>((n >> 16) & 255) - 255) * 0.03f;
    float v = 0.3f * c.r + 0.59f * c.g + 0.11f * c.b + noise;
    const int x = static_cast<int>(i) % w, y = static_cast<int>(i) / w;
    // the ducts, and words that stand still
    const double du = std::min(std::hypot((x - 40) / 95., (y - 262) / 48.), std::hypot((x - 320) / 95., (y - 262) / 48.));
    if (du < 1 && du > 0.86) v = 30;
    for (const OsdPart &p : _drone.osd) {
      const int px = x - 5 - p.x * 12, py = y - static_cast<int>(p.y * 18.2);
      if (px >= 0 && px < p.w * 12 && py >= 3 && py < 16 && p.h == 1 && ((px / 2 * 7 + py / 3 * 5 + px / 12 * 3) % 5) < 2) v = (px + py) % 3 ? 250 : 10;
    }
    gray[i] = static_cast<uint8_t>(std::clamp(v, 0.f, 255.f));
  }
}

void SimDrone::look(std::vector<uint8_t> &rgba, int width, int height) {
  const int w = width / 2, h = height / 2;
  rays(w, h);
  rgba.resize(static_cast<size_t>(width) * static_cast<size_t>(height) * 4);
  const Mat3 m = body_to_world(_roll, _lean, _yaw);
  Vec3 eye = _x;
  eye.z -= 0.02;
  uint32_t n = _dice();
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      Rgb c = seen(eye, m * _rays[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)]);
      const double u = (x + 0.5) / w * 360, v = (y + 0.5) / h * 242;
      const double du = std::min(std::hypot((u - 40) / 95., (v - 262) / 48.), std::hypot((u - 320) / 95., (v - 262) / 48.));
      if (du < 1 && du > 0.86) c = {24, 26, 28};
      n = n * 1664525u + 1013904223u;
      const float noise = static_cast<float>(static_cast<int>(n >> 24) - 128) * 0.05f;
      const uint8_t px[4] = {static_cast<uint8_t>(std::clamp(c.r + noise, 0.f, 255.f)), static_cast<uint8_t>(std::clamp(c.g + noise, 0.f, 255.f)),
                             static_cast<uint8_t>(std::clamp(c.b + noise, 0.f, 255.f)), 255};
      uint8_t *o = rgba.data() + (static_cast<size_t>(2 * y) * static_cast<size_t>(width) + static_cast<size_t>(2 * x)) * 4;
      for (int k = 0; k < 4; k++) o[k] = o[k + 4] = o[static_cast<size_t>(width) * 4 + static_cast<size_t>(k)] = o[static_cast<size_t>(width) * 4 + static_cast<size_t>(k) + 4] = px[k];
    }
}

}  // namespace kp::pilot
