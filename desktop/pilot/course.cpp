// HoverWhoop: course loops: text format, best-fit loop plane, exact moving-sphere vs tube-segment hits, and crossings.
#include "course.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <string_view>

namespace kp::pilot {

namespace {

bool is_space(char c) {
  return c == ' ' || c == '\t' || c == '\r' || c == '\v' || c == '\f';
}

bool parse_double(std::string_view sv, double &out, std::string &why) {
  if (sv.empty()) {
    why = "not a number";
    return false;
  }
  if (is_space(sv.front()) || is_space(sv.back())) {
    why = "not a number";
    return false;
  }
  // std::from_chars does not accept a leading '+'; allow a single '+' before a digit or '.'.
  if (sv.front() == '+') {
    if (sv.size() < 2 || sv[1] == '+' || sv[1] == '-' || is_space(sv[1])) {
      why = "not a number";
      return false;
    }
    sv.remove_prefix(1);
  }
  double val = 0.0;
  const char *first = sv.data();
  const char *last = sv.data() + sv.size();
  auto [ptr, ec] = std::from_chars(first, last, val);
  if (ec == std::errc::invalid_argument || ptr != last) {
    why = "not a number";
    return false;
  }
  if (ec == std::errc::result_out_of_range) {
    // Distinguish underflow (negative exponent -> 0) from overflow (not finite).
    const std::size_t exp_pos = sv.find_first_of("eE");
    if (exp_pos != std::string_view::npos && exp_pos + 1 < sv.size() && sv[exp_pos + 1] == '-') {
      out = 0.0;
      return true;
    }
    why = "not finite";
    return false;
  }
  if (ec != std::errc{}) {
    why = "not a number";
    return false;
  }
  if (!std::isfinite(val)) {
    why = "not finite";
    return false;
  }
  out = val;
  return true;
}

void append_double(std::string &out, double v) {
  if (v == 0.0) v = 0.0;  // avoid "-0"
  char buf[64];
  auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf), v);
  if (ec == std::errc{}) out.append(buf, static_cast<std::size_t>(ptr - buf));
}

bool parse_vec3(std::string_view sv, Vec3 &out, std::string &why) {
  const std::size_t c1 = sv.find(',');
  if (c1 == std::string_view::npos) {
    why = "must be x,y,z";
    return false;
  }
  const std::size_t c2 = sv.find(',', c1 + 1);
  if (c2 == std::string_view::npos || sv.find(',', c2 + 1) != std::string_view::npos) {
    why = "must be x,y,z";
    return false;
  }
  double x = 0, y = 0, z = 0;
  if (!parse_double(sv.substr(0, c1), x, why)) return false;
  if (!parse_double(sv.substr(c1 + 1, c2 - c1 - 1), y, why)) return false;
  if (!parse_double(sv.substr(c2 + 1), z, why)) return false;
  out = {x, y, z};
  return true;
}

double point_segment_dist_sq(const Vec3 &p, const Vec3 &s0, const Vec3 &s1) {
  const Vec3 e = s1 - s0;
  const Vec3 w = p - s0;
  const double ee = e.dot(e);
  if (ee <= 0.0) return w.dot(w);
  const double s = std::clamp(w.dot(e) / ee, 0.0, 1.0);
  const Vec3 diff = w - e * s;
  return diff.dot(diff);
}

// Earliest t in [0, 1] where P(t) = a + t * (b - a) is within distance R of segment [p0, p1].
std::optional<double> hit_segment_t(const Vec3 &a, const Vec3 &b, const Vec3 &p0, const Vec3 &p1, double R) {
  if (R < 0.0) return std::nullopt;
  const double R2 = R * R;
  if (point_segment_dist_sq(a, p0, p1) <= R2) return 0.0;

  const Vec3 d = b - a;
  const double dd = d.dot(d);
  if (dd <= 0.0) return std::nullopt;

  std::optional<double> best;
  auto consider = [&](double t) {
    if (t >= 0.0 && t <= 1.0 && (!best || t < *best)) best = t;
  };

  auto check_sphere = [&](const Vec3 &center) {
    const Vec3 w = a - center;
    const Vec3 c = w.cross(d);
    const double disc = dd * R2 - c.dot(c);
    if (disc < 0.0) return;
    const double b_dot = w.dot(d);
    const double s = std::sqrt(disc);
    const double t0 = std::max(0.0, (-b_dot - s) / dd);
    const double t1 = std::min(1.0, (-b_dot + s) / dd);
    if (t0 <= t1) consider(t0);
  };
  check_sphere(p0);
  check_sphere(p1);

  const Vec3 e = p1 - p0;
  const double L2 = e.dot(e);
  if (L2 > 0.0) {
    const double L = std::sqrt(L2);
    const Vec3 axis = e * (1.0 / L);
    const Vec3 w0 = a - p0;
    const double w_par = w0.dot(axis);
    const double d_par = d.dot(axis);

    double ta0 = 0.0, ta1 = 1.0;
    if (d_par == 0.0) {
      if (w_par < 0.0 || w_par > L) return best;
    } else if (d_par > 0.0) {
      ta0 = std::max(0.0, -w_par / d_par);
      ta1 = std::min(1.0, (L - w_par) / d_par);
    } else {
      ta0 = std::max(0.0, (L - w_par) / d_par);
      ta1 = std::min(1.0, -w_par / d_par);
    }
    if (ta0 > ta1) return best;

    const Vec3 w_perp = w0 - axis * w_par;
    const Vec3 d_perp = d - axis * d_par;
    const double a_perp = d_perp.dot(d_perp);
    if (a_perp <= 1e-30 * dd) {
      if (w_perp.dot(w_perp) <= R2) consider(ta0);
    } else {
      const Vec3 c = w_perp.cross(d_perp);
      const double disc = a_perp * R2 - c.dot(c);
      if (disc >= 0.0) {
        const double b_perp = w_perp.dot(d_perp);
        const double s = std::sqrt(disc);
        const double tr0 = (-b_perp - s) / a_perp;
        const double tr1 = (-b_perp + s) / a_perp;
        const double t_lo = std::max(ta0, tr0);
        const double t_hi = std::min(ta1, tr1);
        if (t_lo <= t_hi) consider(t_lo);
      }
    }
  }

  return best;
}

bool point_in_oct(const std::array<double, 8> &px, const std::array<double, 8> &py, double x, double y) {
  bool inside = false;
  for (int i = 0, j = 7; i < 8; j = i++) {
    if ((py[i] > y) != (py[j] > y)) {
      const double x_int = px[i] + (y - py[i]) * (px[j] - px[i]) / (py[j] - py[i]);
      if (x < x_int) inside = !inside;
    }
  }
  return inside;
}

// Best-fit plane by PCA (smallest eigenvector of the 3x3 scatter matrix via Jacobi rotations).
bool compute_best_plane(const std::array<Vec3, 8> &corner, Vec3 &center, Vec3 &normal, Vec3 &u, Vec3 &v) {
  center = {};
  for (const Vec3 &p : corner) center = center + p;
  center = center * (1.0 / 8.0);

  double a[3][3] = {};
  for (const Vec3 &p : corner) {
    const Vec3 d = p - center;
    a[0][0] += d.x * d.x;
    a[0][1] += d.x * d.y;
    a[0][2] += d.x * d.z;
    a[1][1] += d.y * d.y;
    a[1][2] += d.y * d.z;
    a[2][2] += d.z * d.z;
  }
  a[1][0] = a[0][1];
  a[2][0] = a[0][2];
  a[2][1] = a[1][2];

  const double scale = a[0][0] + a[1][1] + a[2][2];
  if (!(scale > 1e-12)) return false;

  double eig[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int iter = 0; iter < 50; iter++) {
    int p = 0, q = 1;
    double best = std::abs(a[0][1]);
    if (std::abs(a[0][2]) > best) {
      best = std::abs(a[0][2]);
      p = 0;
      q = 2;
    }
    if (std::abs(a[1][2]) > best) {
      best = std::abs(a[1][2]);
      p = 1;
      q = 2;
    }
    if (best <= 1e-15 * scale) break;

    const double apq = a[p][q];
    const double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
    const double t = (tau >= 0.0) ? (1.0 / (tau + std::hypot(1.0, tau))) : (-1.0 / (-tau + std::hypot(1.0, tau)));
    const double cs = 1.0 / std::hypot(1.0, t);
    const double sn = t * cs;

    const int r = 3 - p - q;
    const double app = a[p][p] - t * apq;
    const double aqq = a[q][q] + t * apq;
    const double arp = cs * a[r][p] - sn * a[r][q];
    const double arq = sn * a[r][p] + cs * a[r][q];
    a[p][p] = app;
    a[q][q] = aqq;
    a[p][q] = a[q][p] = 0.0;
    a[r][p] = a[p][r] = arp;
    a[r][q] = a[q][r] = arq;

    for (int i = 0; i < 3; i++) {
      const double vip = cs * eig[i][p] - sn * eig[i][q];
      const double viq = sn * eig[i][p] + cs * eig[i][q];
      eig[i][p] = vip;
      eig[i][q] = viq;
    }
  }

  int idx[3] = {0, 1, 2};
  if (a[idx[1]][idx[1]] < a[idx[0]][idx[0]]) std::swap(idx[0], idx[1]);
  if (a[idx[2]][idx[2]] < a[idx[1]][idx[1]]) std::swap(idx[1], idx[2]);
  if (a[idx[1]][idx[1]] < a[idx[0]][idx[0]]) std::swap(idx[0], idx[1]);

  // Require the loop to span 2 dimensions (not collinear).
  if (!(a[idx[1]][idx[1]] > 1e-12 * a[idx[2]][idx[2]])) return false;

  auto col = [&](int k) -> Vec3 { return {eig[0][k], eig[1][k], eig[2][k]}; };
  normal = col(idx[0]).unit();
  if (normal.x < 0.0 || (normal.x == 0.0 && (normal.y < 0.0 || (normal.y == 0.0 && normal.z < 0.0)))) {
    normal = normal * -1.0;
  }
  u = col(idx[1]).unit();
  v = normal.cross(u).unit();
  return true;
}

}  // namespace

std::optional<Course> Course::read(const std::string &text, std::string &why) {
  Course out;
  std::size_t pos = 0;
  int line_no = 0;

  while (pos <= text.size()) {
    line_no++;
    std::size_t nl = text.find('\n', pos);
    const bool at_end = (nl == std::string::npos);
    if (at_end) nl = text.size();

    std::string_view line(text.data() + pos, nl - pos);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);

    std::vector<std::string_view> tok;
    std::size_t i = 0;
    while (i < line.size()) {
      while (i < line.size() && is_space(line[i])) i++;
      const std::size_t start = i;
      while (i < line.size() && !is_space(line[i])) i++;
      if (i > start) tok.push_back(line.substr(start, i - start));
    }

    if (!tok.empty()) {
      if (tok.size() < 2) {
        why = "line " + std::to_string(line_no) + ": expected name, tube radius, and 8 corners";
        return std::nullopt;
      }
      if (tok.size() != 10) {
        why = "line " + std::to_string(line_no) + ": expected 8 corners, got " + std::to_string(tok.size() - 2);
        return std::nullopt;
      }

      Loop loop;
      loop.name = std::string(tok[0]);

      std::string err;
      if (!parse_double(tok[1], loop.tube_r, err)) {
        why = "line " + std::to_string(line_no) + ": tube radius " + err;
        return std::nullopt;
      }
      if (!(loop.tube_r > 0.0)) {
        why = "line " + std::to_string(line_no) + ": tube radius must be above 0";
        return std::nullopt;
      }

      for (int c = 0; c < 8; c++) {
        if (!parse_vec3(tok[static_cast<std::size_t>(2 + c)], loop.corner[static_cast<std::size_t>(c)], err)) {
          why = "line " + std::to_string(line_no) + ": corner " + std::to_string(c + 1) + " " + err;
          return std::nullopt;
        }
      }

      Plane pl;
      pl.valid = compute_best_plane(loop.corner, pl.center, pl.normal, pl.u, pl.v);
      if (pl.valid) {
        for (int c = 0; c < 8; c++) {
          const Vec3 rel = loop.corner[static_cast<std::size_t>(c)] - pl.center;
          pl.pu[static_cast<std::size_t>(c)] = rel.dot(pl.u);
          pl.pv[static_cast<std::size_t>(c)] = rel.dot(pl.v);
        }
      }

      out._loops.push_back(std::move(loop));
      out._planes.push_back(pl);
    }

    if (at_end) break;
    pos = nl + 1;
  }

  why.clear();
  return out;
}

std::string Course::text() const {
  std::string out;
  for (std::size_t i = 0; i < _loops.size(); i++) {
    const Loop &lp = _loops[i];
    if (i > 0) out.push_back('\n');
    out += lp.name;
    out.push_back(' ');
    append_double(out, lp.tube_r);
    for (int c = 0; c < 8; c++) {
      out.push_back(' ');
      const Vec3 &p = lp.corner[static_cast<std::size_t>(c)];
      append_double(out, p.x);
      out.push_back(',');
      append_double(out, p.y);
      out.push_back(',');
      append_double(out, p.z);
    }
  }
  return out;
}

const std::vector<Loop> &Course::loops() const { return _loops; }

std::optional<int> Course::hit(const Vec3 &a, const Vec3 &b, double r) const {
  std::optional<int> best_loop;
  double best_t = 2.0;

  for (int i = 0; i < static_cast<int>(_loops.size()); i++) {
    const Loop &lp = _loops[static_cast<std::size_t>(i)];
    const double combined_r = r + lp.tube_r;
    if (combined_r < 0.0) continue;

    for (int s = 0; s < 8; s++) {
      const Vec3 &p0 = lp.corner[static_cast<std::size_t>(s)];
      const Vec3 &p1 = lp.corner[static_cast<std::size_t>((s + 1) % 8)];
      const auto t = hit_segment_t(a, b, p0, p1, combined_r);
      if (t && *t < best_t) {
        best_t = *t;
        best_loop = i;
      }
    }
  }

  return best_loop;
}

std::optional<Crossing> Course::through(const Vec3 &a, const Vec3 &b) const {
  std::optional<Crossing> best;
  double best_t = 2.0;

  for (int i = 0; i < static_cast<int>(_planes.size()); i++) {
    const Plane &pl = _planes[static_cast<std::size_t>(i)];
    if (!pl.valid) continue;

    const double da = (a - pl.center).dot(pl.normal);
    const double db = (b - pl.center).dot(pl.normal);

    int way = 0;
    if (da < 0.0 && db >= 0.0) {
      way = 1;
    } else if (da >= 0.0 && db < 0.0) {
      way = -1;
    } else {
      continue;
    }

    const double t = std::clamp(-da / (db - da), 0.0, 1.0);
    if (best && !(t < best_t)) continue;

    const Vec3 p = (da == 0.0) ? a : ((db == 0.0) ? b : (a + (b - a) * t));
    const Vec3 rel = p - pl.center;
    if (point_in_oct(pl.pu, pl.pv, rel.dot(pl.u), rel.dot(pl.v))) {
      best = Crossing{i, way};
      best_t = t;
    }
  }

  return best;
}

}  // namespace kp::pilot
