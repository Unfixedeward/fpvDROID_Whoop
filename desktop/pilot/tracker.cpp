#include "tracker.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace kp::pilot {

namespace {
constexpr int kMaxAge = 24;          // pictures a patch is kept for before it is taken anew
constexpr float kLeastCorner = 60;   // of a patch, the smaller of its two gradients' strengths
constexpr double kAgreePx = 0.9;     // of kWide
constexpr int kLeastAgree = 10;

// How far away what is seen in that direction is taken to be, one over that: a room, as a box around the drone
double nearness(const Vec3 &b) { return std::max({std::fabs(b.x), std::fabs(b.y) / 1.3, std::fabs(b.z)}); }
}  // namespace

Tracker::Tracker() : _still(static_cast<size_t>(kCellsX * kCellsY)), _seen_still(static_cast<size_t>(kCellsX * kCellsY)) {
  _tracks.reserve(kMost);
  set_still_parts({}, 13);
}

void Tracker::set_camera(const Camera &c) { _camera = c; }

void Tracker::set_still_parts(const std::vector<OsdPart> &osd, int osd_rows) {
  std::fill(_still.begin(), _still.end(), uint8_t{0});
  const auto block = [&](double u0, double v0, double u1, double v1) {
    for (int y = 0; y < kCellsY; y++)
      for (int x = 0; x < kCellsX; x++) {
        const double cu = (x + 0.5) * kCell / kWide, cv = (y + 0.5) * kCell / kHigh, m = 0.4 * kCell / kWide;
        if (cu > u0 - m && cu < u1 + m && cv > v0 - m && cv < v1 + m) _still[static_cast<size_t>(y * kCellsX + x)] = 1;
      }
  };
  block(0, 0.88, 0.34, 1), block(0.66, 0.86, 1, 1), block(0, 0.95, 1, 1);  // the ducts
  const double cw = 1. / 30, ch = 0.978 / std::max(osd_rows, 10);
  for (const OsdPart &p : osd) block(0.013 + p.x * cw, p.y * ch, 0.013 + (p.x + p.w) * cw, (p.y + p.h) * ch);
}

void Tracker::restart() {
  _anchor_any = false;
  _tracks.clear();
  _shown.clear();
  _any = false;
}

void Tracker::to_gray(const uint8_t *rgba, int width, int height, std::vector<uint8_t> &gray) {
  gray.resize(static_cast<size_t>(kWide) * kHigh);
  if (width == 2 * kWide) {  // the decoder's pictures: two by two, and by lines where there are more of them (PAL)
    for (int y = 0; y < kHigh; y++) {
      const int a = std::min(y * height / kHigh, height - 1), b = std::min(a + 1, height - 1);
      const uint8_t *r0 = rgba + static_cast<size_t>(a) * static_cast<size_t>(width) * 4,
                    *r1 = rgba + static_cast<size_t>(b) * static_cast<size_t>(width) * 4;
      uint8_t *out = gray.data() + static_cast<size_t>(y) * kWide;
      for (int x = 0; x < kWide; x++) {
        const uint8_t *p = r0 + x * 8, *q = r1 + x * 8;
        const int r = p[0] + p[4] + q[0] + q[4], g = p[1] + p[5] + q[1] + q[5], bl = p[2] + p[6] + q[2] + q[6];
        out[x] = static_cast<uint8_t>((r * 77 + g * 150 + bl * 29) >> 10);
      }
    }
    return;
  }
  for (int y = 0; y < kHigh; y++)
    for (int x = 0; x < kWide; x++) {
      const uint8_t *p = rgba + (static_cast<size_t>(y * height / kHigh) * static_cast<size_t>(width) +
                                 static_cast<size_t>(x * width / kWide)) * 4;
      gray[static_cast<size_t>(y) * kWide + static_cast<size_t>(x)] = static_cast<uint8_t>((p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8);
    }
}

void Tracker::build(const std::vector<uint8_t> &gray, Pyramid &p) const {
  // the first size, a little softened: analog noise is one point wide
  Level &a = p[0];
  a.w = kWide, a.h = kHigh;
  a.px.resize(gray.size());
  std::vector<float> row(static_cast<size_t>(kWide) * kHigh);
  for (int y = 0; y < kHigh; y++) {
    const uint8_t *in = gray.data() + static_cast<size_t>(y) * kWide;
    float *out = row.data() + static_cast<size_t>(y) * kWide;
    out[0] = in[0], out[kWide - 1] = in[kWide - 1];
    for (int x = 1; x < kWide - 1; x++) out[x] = 0.25f * in[x - 1] + 0.5f * in[x] + 0.25f * in[x + 1];
  }
  for (int y = 0; y < kHigh; y++) {
    const float *m = row.data() + static_cast<size_t>(y) * kWide, *u = y ? m - kWide : m, *d = y < kHigh - 1 ? m + kWide : m;
    float *out = a.px.data() + static_cast<size_t>(y) * kWide;
    for (int x = 0; x < kWide; x++) out[x] = 0.25f * u[x] + 0.5f * m[x] + 0.25f * d[x];
  }
  for (int l = 1; l < kLevels; l++) {
    const Level &b = p[static_cast<size_t>(l - 1)];
    Level &s = p[static_cast<size_t>(l)];
    s.w = b.w / 2, s.h = b.h / 2;
    s.px.resize(static_cast<size_t>(s.w) * static_cast<size_t>(s.h));
    for (int y = 0; y < s.h; y++)
      for (int x = 0; x < s.w; x++) {
        const int x0 = 2 * x, y0 = 2 * y, xm = std::max(x0 - 1, 0), ym = std::max(y0 - 1, 0), xp = std::min(x0 + 1, b.w - 1),
                  yp = std::min(y0 + 1, b.h - 1);
        s.px[static_cast<size_t>(y) * static_cast<size_t>(s.w) + static_cast<size_t>(x)] =
            0.25f * b.at(x0, y0) + 0.125f * (b.at(xm, y0) + b.at(xp, y0) + b.at(x0, ym) + b.at(x0, yp)) +
            0.0625f * (b.at(xm, ym) + b.at(xp, ym) + b.at(xm, yp) + b.at(xp, yp));
      }
  }
}

namespace {
// size x size values around x, y, between the picture's points; false: they are not all in it
template <class L>
bool sample(const L &l, float x, float y, int half, float *out) {
  const int x0 = static_cast<int>(std::floor(x)) - half, y0 = static_cast<int>(std::floor(y)) - half, side = 2 * half + 1;
  if (x0 < 0 || y0 < 0 || x0 + side >= l.w || y0 + side >= l.h) return false;
  const float fx = x - std::floor(x), fy = y - std::floor(y);
  const float a = (1 - fx) * (1 - fy), b = fx * (1 - fy), c = (1 - fx) * fy, d = fx * fy;
  for (int j = 0; j < side; j++) {
    const float *p = l.px.data() + static_cast<size_t>(y0 + j) * static_cast<size_t>(l.w) + x0, *q = p + l.w;
    float *o = out + j * side;
    for (int i = 0; i < side; i++) o[i] = a * p[i] + b * p[i + 1] + c * q[i] + d * q[i + 1];
  }
  return true;
}
}  // namespace

bool Tracker::take(const Pyramid &p, Track &t) const {
  constexpr int wide = kSide + 2;
  float around[wide * wide];
  for (int l = 0; l < kLevels; l++) {
    const float k = 1.f / static_cast<float>(1 << l);
    if (!sample(p[static_cast<size_t>(l)], t.x * k, t.y * k, kHalf + 1, around)) return false;
    Patch &q = t.patch[static_cast<size_t>(l)];
    float sum = 0, hxx = 0, hxy = 0, hyy = 0;
    for (int j = 0; j < kSide; j++)
      for (int i = 0; i < kSide; i++) {
        const float *c = around + (j + 1) * wide + i + 1;
        const int n = j * kSide + i;
        q.val[n] = c[0], q.gx[n] = 0.5f * (c[1] - c[-1]), q.gy[n] = 0.5f * (c[wide] - c[-wide]);
        sum += c[0], hxx += q.gx[n] * q.gx[n], hxy += q.gx[n] * q.gy[n], hyy += q.gy[n] * q.gy[n];
      }
    q.mean = sum / kArea, q.hxx = hxx, q.hxy = hxy, q.hyy = hyy;
    float var = 0;
    for (int n = 0; n < kArea; n++) q.val[n] -= q.mean, var += q.val[n] * q.val[n];
    q.contrast = var;
  }
  t.age = 0;
  return true;
}

bool Tracker::follow(const Pyramid &p, Track &t) const {
  float x = t.x + t.vx, y = t.y + t.vy;
  float now[kArea];
  float score = 0;
  for (int l = kLevels - 1; l >= 0; l--) {
    const float k = 1.f / static_cast<float>(1 << l);
    const Patch &q = t.patch[static_cast<size_t>(l)];
    const float det = q.hxx * q.hyy - q.hxy * q.hxy;
    if (det < 1e-3f * q.hxx * q.hyy || det < 1) continue;
    float lx = x * k, ly = y * k;
    bool in = true;
    for (int it = 0; it < 10; it++) {
      if (!sample(p[static_cast<size_t>(l)], lx, ly, kHalf, now)) {
        in = false;
        break;
      }
      float mean = 0;
      for (int n = 0; n < kArea; n++) mean += now[n];
      mean /= kArea;
      float bx = 0, by = 0;
      for (int n = 0; n < kArea; n++) {
        const float e = now[n] - mean - q.val[n];
        bx += e * q.gx[n], by += e * q.gy[n];
      }
      const float dx = (q.hyy * bx - q.hxy * by) / det, dy = (q.hxx * by - q.hxy * bx) / det;
      lx -= dx, ly -= dy;
      if (!std::isfinite(lx) || !std::isfinite(ly)) return false;
      if (dx * dx + dy * dy < 4e-4f) break;
    }
    if (!in) {
      if (l == 0) return false;
      continue;
    }
    x = lx / k, y = ly / k;
  }
  if (std::hypot(x - t.x, y - t.y) > 60 || !sample(p[0], x, y, kHalf, now)) return false;
  const Patch &q = t.patch[0];
  float mean = 0, cross = 0, var = 0;
  for (int n = 0; n < kArea; n++) mean += now[n];
  mean /= kArea;
  for (int n = 0; n < kArea; n++) cross += (now[n] - mean) * q.val[n], var += (now[n] - mean) * (now[n] - mean);
  score = cross / std::sqrt(std::max(var * q.contrast, 1.f));
  if (score < 0.75f) return false;
  t.px = t.x, t.py = t.y;
  t.vx = x - t.x, t.vy = y - t.y;
  t.x = x, t.y = y;
  t.age++;
  return true;
}

bool Tracker::blocked(float x, float y) const {
  const size_t c = static_cast<size_t>(static_cast<int>(y) / kCell * kCellsX + static_cast<int>(x) / kCell);
  return _still[c] || _seen_still[c] > 3;
}

// New corners where there are none: the best of each tile of the picture
void Tracker::find(const Pyramid &p) {
  constexpr int kTile = 24, kEdge = kHalf + 4;
  const Level &l = p[0];
  static_assert(kWide / kTile * (kHigh / kTile) >= kMost);
  std::vector<char> taken(static_cast<size_t>((kWide / kTile + 1) * (kHigh / kTile + 1)));
  for (const Track &t : _tracks)
    taken[static_cast<size_t>(static_cast<int>(t.y) / kTile * (kWide / kTile + 1) + static_cast<int>(t.x) / kTile)] = 1;
  struct Corner {
    float strength, x, y;
  };
  std::vector<Corner> found;
  for (int ty = 0; ty * kTile < kHigh; ty++)
    for (int tx = 0; tx * kTile < kWide; tx++) {
      if (taken[static_cast<size_t>(ty * (kWide / kTile + 1) + tx)]) continue;
      Corner best{kLeastCorner, 0, 0};
      for (int y = std::max(ty * kTile, kEdge); y < std::min((ty + 1) * kTile, kHigh - kEdge); y += 2)
        for (int x = std::max(tx * kTile, kEdge); x < std::min((tx + 1) * kTile, kWide - kEdge); x += 2) {
          if (blocked(static_cast<float>(x), static_cast<float>(y))) continue;
          float xx = 0, xy = 0, yy = 0;
          for (int j = -4; j <= 4; j += 2)
            for (int i = -4; i <= 4; i += 2) {
              const float gx = 0.5f * (l.at(x + i + 1, y + j) - l.at(x + i - 1, y + j)),
                          gy = 0.5f * (l.at(x + i, y + j + 1) - l.at(x + i, y + j - 1));
              xx += gx * gx, xy += gx * gy, yy += gy * gy;
            }
          const float least = 0.5f * (xx + yy - std::sqrt((xx - yy) * (xx - yy) + 4 * xy * xy));
          if (least > best.strength) best = {least, static_cast<float>(x), static_cast<float>(y)};
        }
      if (best.strength > kLeastCorner) found.push_back(best);
    }
  std::sort(found.begin(), found.end(), [](const Corner &a, const Corner &b) { return a.strength > b.strength; });
  for (const Corner &c : found) {
    if (_tracks.size() >= static_cast<size_t>(kMost)) break;
    Track t;
    t.x = t.px = c.x, t.y = t.py = c.y;
    if (take(p, t)) _tracks.push_back(t);
  }
}

// What does not move while the rest does is on the lens or in the OSD, whatever the settings say
void Tracker::learn_still(const std::vector<char> &agree, double turned_px) {
  for (float &s : _seen_still) s = std::max(0.f, s - 0.002f);
  if (turned_px < 1.5) return;
  for (size_t i = 0; i < _tracks.size(); i++) {
    const Track &t = _tracks[i];
    if (t.fresh || agree[i] || std::hypot(t.x - t.px, t.y - t.py) > 0.25f) continue;
    const int cx = static_cast<int>(t.x) / kCell, cy = static_cast<int>(t.y) / kCell;
    for (int y = std::max(cy - 1, 0); y <= std::min(cy + 1, kCellsY - 1); y++)
      for (int x = std::max(cx - 1, 0); x <= std::min(cx + 1, kCellsX - 1); x++) {
        float &s = _seen_still[static_cast<size_t>(y * kCellsX + x)];
        s = std::min(s + (x == cx && y == cy ? 1.f : 0.5f), 12.f);
      }
  }
}

Motion Tracker::explain(double t) {
  Motion m;
  m.t = t;
  // How each patch would move for one unit of each: turning (roll, nose down, yaw), going forward, right, up
  struct Row {
    std::array<double, 6> x, y;
    double dx, dy;
    size_t track;
  };
  std::vector<Row> rows;
  rows.reserve(_tracks.size());
  constexpr double kStep = 1e-3;
  for (size_t i = 0; i < _tracks.size(); i++) {
    const Track &k = _tracks[i];
    if (k.fresh) continue;
    const Point at{(k.px + 0.5) / kWide, (k.py + 0.5) / kHigh};
    const Vec3 b = _camera.ray(at);
    const double near = nearness(b);
    // the drone turning by w: what stands still turns by -w; going by s: by -(s less what is along b) over its distance
    const auto turned = [&](const Vec3 &w) { return b - w.cross(b) * kStep; };
    const auto gone = [&](const Vec3 &s) { return b - (s - b * s.dot(b)) * (near * kStep); };
    const Vec3 to[6] = {turned({1, 0, 0}), turned({0, -1, 0}), turned({0, 0, 1}),
                        gone({1, 0, 0}),   gone({0, 1, 0}),    gone({0, 0, -1})};
    Row r;
    bool in = true;
    for (size_t j = 0; j < 6; j++) {
      Point q;
      in = in && _camera.point(to[j], q);
      r.x[j] = (q.u - at.u) * kWide / kStep, r.y[j] = (q.v - at.v) * kHigh / kStep;
    }
    if (!in) continue;
    r.dx = k.x - k.px, r.dy = k.y - k.py, r.track = i;
    rows.push_back(r);
  }
  m.followed = static_cast<int>(rows.size());
  std::vector<char> agree(_tracks.size());
  const auto show = [&] {
    _shown.clear();
    for (size_t i = 0; i < _tracks.size(); i++)
      _shown.push_back({{_tracks[i].x / kWide, _tracks[i].y / kHigh}, agree[i] != 0});
  };
  if (rows.size() < static_cast<size_t>(kLeastAgree)) return show(), m;

  using V4 = std::array<double, 4>;
  using M4 = std::array<V4, 4>;
  const auto off = [](const Row &r, const V4 &s) {
    double x = r.dx, y = r.dy;
    for (size_t j = 0; j < 4; j++) x -= r.x[j] * s[j], y -= r.y[j] * s[j];
    return std::hypot(x, y);
  };
  // Some guesses from three patches each, and none at all: the one most agree with
  V4 best{};
  double best_score = -1;
  const auto try_it = [&](const V4 &s) {
    double score = 0;
    for (const Row &r : rows) score += std::max(0., 1 - off(r, s) / (2 * kAgreePx));
    if (score > best_score) best_score = score, best = s;
  };
  for (int n = 0; n < 60; n++) {
    M4 a{};
    V4 b{}, s{};
    for (int k = 0; k < 3; k++) {
      const Row &r = rows[_dice() % rows.size()];
      for (size_t i = 0; i < 4; i++) {
        for (size_t j = 0; j < 4; j++) a[i][j] += r.x[i] * r.x[j] + r.y[i] * r.y[j];
        b[i] += r.x[i] * r.dx + r.y[i] * r.dy;
      }
    }
    if (solve<4>(a, b, s)) try_it(s);
  }
  if (best_score < 0) return show(), m;
  // Then all that agree, the nearer the more
  M4 a{};
  std::array<V4, 2> slide{};
  V4 now = best;
  for (int it = 0; it < 4; it++) {
    a = {}, slide = {};
    V4 b{};
    m.agree = 0;
    for (const Row &r : rows) {
      const double e = off(r, now) / kAgreePx, w = 1 / ((1 + e * e) * (1 + e * e));
      if (e < 1.5) m.agree++;
      agree[r.track] = e < 1.5;
      for (size_t i = 0; i < 4; i++) {
        for (size_t j = 0; j < 4; j++) a[i][j] += w * (r.x[i] * r.x[j] + r.y[i] * r.y[j]);
        b[i] += w * (r.x[i] * r.dx + r.y[i] * r.dy);
        for (size_t k = 0; k < 2; k++) slide[k][i] += w * (r.x[i] * r.x[4 + k] + r.y[i] * r.y[4 + k]);
      }
    }
    if (!solve<4>(a, b, now)) return show(), m;
  }
  V4 right{}, up{};
  if (!solve<4>(a, slide[0], right) || !solve<4>(a, slide[1], up)) return show(), m;
  for (size_t i = 0; i < 4; i++) m.slide[i] = {right[i], up[i]};
  m.moved = now;
  m.ok = m.agree >= kLeastAgree && m.agree * 10 >= m.followed * 4;

  double turned = 0;
  for (const Row &r : rows) turned += std::hypot(r.dx - off(r, now) * 0, r.dy) * (agree[r.track] ? 1 : 0);
  learn_still(agree, m.agree ? turned / m.agree : 0);
  for (const Row &r : rows) {
    Track &k = _tracks[r.track];
    k.strange = agree[r.track] ? 0 : k.strange + 1;
  }
  show();
  std::erase_if(_tracks, [](const Track &k) { return k.strange > 6; });
  return m;
}

// Where the camera is now sees what the anchor's picture had at ax, ay. False: not in the picture
bool Tracker::seen_from(float ax, float ay, const std::array<double, 6> &q, double &x, double &y) const {
  const Vec3 b = _camera.ray({(ax + 0.5) / kWide, (ay + 0.5) / kHigh});
  const Vec3 at = b * (1 / nearness(b)) - Vec3{q[3], q[4], -q[5]};
  Point p;
  if (!_camera.point(body_to_world(q[0], q[1], q[2]).transposed() * at, p)) return false;
  x = p.u * kWide - 0.5, y = p.v * kHigh - 0.5;
  return true;
}

void Tracker::place(Motion &m) {
  using V6 = std::array<double, 6>;
  using M6 = std::array<V6, 6>;
  if (!m.ok) return;
  for (size_t k = 0; k < 4; k++) _pose[k] += m.moved[k];
  const auto use = [](const Track &k) { return !k.fresh && k.anchored && k.strange == 0; };
  // How each patch would move for a little of each, from here
  const auto work = [&](V6 q, M6 &a, V6 &b, double &misfit, int &n) {
    a = {}, b = {}, misfit = 0, n = 0;
    double weights = 0;
    for (const Track &k : _tracks) {
      if (!use(k)) continue;
      double x0, y0;
      if (!seen_from(k.ax, k.ay, q, x0, y0)) continue;
      double jx[6], jy[6];
      bool in = true;
      for (size_t i = 0; i < 6; i++) {
        V6 d = q;
        d[i] += 1e-3;
        double x = x0, y = y0;
        in = in && seen_from(k.ax, k.ay, d, x, y);
        jx[i] = (x - x0) * 1e3, jy[i] = (y - y0) * 1e3;
      }
      if (!in) continue;
      const double ex = k.x - x0, ey = k.y - y0, e = std::hypot(ex, ey) / 1.2, w = 1 / ((1 + e * e) * (1 + e * e));
      if (e < 1.6) n++;
      weights += w, misfit += w * (ex * ex + ey * ey);
      for (size_t i = 0; i < 6; i++) {
        for (size_t j = 0; j < 6; j++) a[i][j] += w * (jx[i] * jx[j] + jy[i] * jy[j]);
        b[i] += w * (jx[i] * ex + jy[i] * ey);
      }
    }
    misfit = weights > 0 ? misfit / weights / 2 : 1;
  };
  M6 a;
  V6 b, step{};
  double misfit = 0;
  int n = 0;
  bool fits = false;
  if (_anchor_any) {
    V6 q = _pose;
    for (int it = 0; it < 3; it++) {
      work(q, a, b, misfit, n);
      if (n < kLeastAgree) break;
      M6 held = a;  // (what the picture does not tell stays as it was)
      for (size_t i = 0; i < 6; i++) held[i][i] += i < 3 ? 60 : 12;
      if (!solve<6>(held, b, step)) break;
      for (size_t i = 0; i < 6; i++) q[i] += step[i];
      fits = it > 0;
    }
    if (fits) {
      _pose = q;
      work(q, a, b, misfit, n);
      fits = n >= kLeastAgree;
    }
    const double gone = std::hypot(_pose[3], _pose[4], _pose[5]), turned = std::max({std::fabs(_pose[0]), std::fabs(_pose[1]), std::fabs(_pose[2])});
    if (gone > 0.5 || turned > 0.6) fits = false;
  }
  if (!fits) {  // a new anchor: this picture
    _anchor++, _anchor_any = true, _pose = {};
    _firsts.clear(), _next_first = 0;
    for (Track &k : _tracks) {
      k.anchored = !k.fresh, k.ax = k.x, k.ay = k.y, k.first = -1;
      if (!k.anchored || !take(_pictures[static_cast<size_t>(_now)], k)) continue;
      k.first = static_cast<int>(_firsts.size());
      _firsts.push_back({k.ax, k.ay, true, k.patch});
    }
    work(_pose, a, b, misfit, n);
    if (n < kLeastAgree) {
      _anchor_any = false, _firsts.clear();
      for (Track &k : _tracks) k.first = -1;
      return;
    }
    misfit = 0.1;
  } else {
    // patches found since: where the anchor's picture would have had them
    for (Track &k : _tracks) {
      if (k.fresh || k.anchored || k.strange > 0) continue;
      double x, y, ax = k.x, ay = k.y;
      bool in = true;
      for (int it = 0; in && it < 6; it++) {
        in = seen_from(static_cast<float>(ax), static_cast<float>(ay), _pose, x, y);
        ax += k.x - x, ay += k.y - y;
      }
      if (in && std::hypot(k.x - x, k.y - y) < 0.05) k.ax = static_cast<float>(ax), k.ay = static_cast<float>(ay), k.anchored = true;
    }
  }
  m.placed = true, m.anchor = _anchor, m.pose = _pose;
  // (what is wrong with one picture is mostly wrong with the next too: a dozen count as one)
  const double sigma2 = std::max(misfit, 0.03) * 12;
  for (size_t i = 0; i < 6; i++)
    for (size_t j = 0; j < 6; j++) m.sure[i][j] = a[i][j] / sigma2;
}

// Those of the anchor's patches that no track has any more, a few with each picture: they are looked for where they have to be
void Tracker::find_firsts(const Pyramid &p) {
  if (!_anchor_any || _firsts.empty()) return;
  for (First &f : _firsts) f.carried = false;
  for (const Track &k : _tracks)
    if (k.first >= 0) _firsts[static_cast<size_t>(k.first)].carried = true;
  int tried = 0;
  for (size_t i = 0; i < _firsts.size() && tried < 10; i++) {
    const size_t at = _next_first++ % _firsts.size();
    First &f = _firsts[at];
    double x, y;
    if (f.carried || !seen_from(f.ax, f.ay, _pose, x, y) || x < 0 || y < 0 || x >= kWide || y >= kHigh ||
        blocked(static_cast<float>(x), static_cast<float>(y)))
      continue;
    tried++;
    Track t;
    t.x = static_cast<float>(x), t.y = static_cast<float>(y), t.patch = f.patch;
    if (!follow(p, t) || std::hypot(t.x - x, t.y - y) > 3 || blocked(t.x, t.y)) continue;
    // (one that is there already, of later: this one is better)
    std::erase_if(_tracks, [&](const Track &k) { return k.first < 0 && std::hypot(k.x - t.x, k.y - t.y) < 9; });
    if (_tracks.size() >= static_cast<size_t>(kMost)) break;
    t.px = t.x, t.py = t.y, t.vx = t.vy = 0, t.fresh = true, t.age = 0;
    t.anchored = true, t.ax = f.ax, t.ay = f.ay, t.first = static_cast<int>(at);
    _tracks.push_back(t);
  }
}

Motion Tracker::next(const uint8_t *rgba, int width, int height, double t) {
  to_gray(rgba, width, height, _gray);
  return next_gray(_gray, t);
}

Motion Tracker::next_gray(const std::vector<uint8_t> &gray, double t) {
  if (_any && (t - _t > 0.25 || t <= _t)) restart();
  _now = 1 - _now;
  Pyramid &p = _pictures[static_cast<size_t>(_now)];
  build(gray, p);
  Motion m;
  m.t = t;
  if (_any) {
    std::erase_if(_tracks, [&](Track &k) {
      const bool was_fresh = k.fresh;
      if (!follow(p, k) || blocked(k.x, k.y)) return true;
      if (was_fresh) k.fresh = false;
      return false;
    });
    m = explain(t);
    place(m);
    // patches grow old as the view turns and nears; not all of them in the same picture
    int renewed = 0;
    std::erase_if(_tracks, [&](Track &k) {
      if (k.first >= 0 || k.age < kMaxAge || renewed > kMost / 8) return false;
      renewed++;
      return !take(p, k);
    });
    find_firsts(p);
  }
  if (_tracks.size() < static_cast<size_t>(kMost) * 4 / 5) find(p);
  _any = true;
  _t = t;
  return m;
}

}  // namespace kp::pilot
