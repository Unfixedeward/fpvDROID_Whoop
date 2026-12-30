#include "osd_reader.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace kp::pilot {

namespace {
constexpr int kWide = 12, kHigh = 18, kLetters = 5;  // "3.91v"
// The letters of his OSD, learned from his recording of 2026-12-29 21:27: rows of 12 points, the first in the highest bit
constexpr std::array<std::array<uint16_t, kHigh>, 12> kFont = {{
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x0f0, 0x090, 0x090, 0x090, 0x090, 0x090, 0x090, 0x0f0, 0x000, 0x000, 0x000, 0x000, 0x000},  // 0
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x040, 0x0c0, 0x040, 0x040, 0x040, 0x040, 0x040, 0x040, 0x000, 0x000, 0x000, 0x000, 0x000},  // 1
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x1f0, 0x110, 0x010, 0x030, 0x060, 0x0c0, 0x180, 0x1f0, 0x000, 0x000, 0x000, 0x000, 0x000},  // 2
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x0f0, 0x090, 0x010, 0x030, 0x010, 0x010, 0x090, 0x0f0, 0x000, 0x000, 0x000, 0x000, 0x000},  // 3
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x020, 0x060, 0x0a0, 0x120, 0x120, 0x1f0, 0x020, 0x020, 0x000, 0x000, 0x000, 0x000, 0x000},  // 4
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x0f0, 0x080, 0x080, 0x0f0, 0x010, 0x010, 0x090, 0x0f0, 0x000, 0x000, 0x000, 0x000, 0x000},  // 5
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x0f0, 0x090, 0x080, 0x0f0, 0x090, 0x090, 0x090, 0x0f0, 0x000, 0x000, 0x000, 0x000, 0x000},  // 6
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x0f8, 0x008, 0x010, 0x010, 0x020, 0x020, 0x040, 0x040, 0x000, 0x000, 0x000, 0x000, 0x000},  // 7
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x0f0, 0x090, 0x090, 0x0f0, 0x090, 0x090, 0x090, 0x0f0, 0x000, 0x000, 0x000, 0x000, 0x000},  // 8
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x0f0, 0x090, 0x090, 0x0f0, 0x010, 0x010, 0x090, 0x0f0, 0x000, 0x000, 0x000, 0x000, 0x000},  // 9
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x060, 0x060, 0x000, 0x000, 0x000, 0x000},  // .
    {0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x240, 0x240, 0x280, 0x280, 0x100, 0x000, 0x000, 0x000, 0x000, 0x000},  // v
}};
constexpr char kSigns[] = "0123456789.v";
// Where the letters are, in shares of the picture: an NTSC picture has 30 by 13 of them (measured on his)
constexpr double kLetterW = 21. / 640, kLetterH = 36. / 480, kLeft = 7.5 / 640, kTop = -4. / 480;

using Cells = std::array<std::array<float, kWide * kHigh>, kLetters>;

// How like: the two less their means, over their sizes. 1: the same
float likeness(const std::array<float, kWide * kHigh> &c, const std::array<uint16_t, kHigh> &g) {
  float mc = 0, mg = 0;
  for (const float v : c) mc += v;
  for (int y = 0; y < kHigh; y++)
    for (int x = 0; x < kWide; x++) mg += static_cast<float>(g[static_cast<size_t>(y)] >> (kWide - 1 - x) & 1);
  mc /= kWide * kHigh, mg /= kWide * kHigh;
  float ab = 0, aa = 0, bb = 0;
  for (int y = 0; y < kHigh; y++)
    for (int x = 0; x < kWide; x++) {
      const float a = c[static_cast<size_t>(y * kWide + x)] - mc, b = static_cast<float>(g[static_cast<size_t>(y)] >> (kWide - 1 - x) & 1) - mg;
      ab += a * b, aa += a * a, bb += b * b;
    }
  return aa > 1e-3f ? ab / std::sqrt(aa * bb) : 0;
}
}  // namespace

void OsdReader::set_place(int column, int row) {
  if (column == _column && row == _row) return;
  _column = column, _row = row, _found = false, _dx = _dy = 0;
  _looks.clear(), _volts = 0, _t = -1e9;
}

std::optional<double> OsdReader::look(const uint8_t *rgba, int width, int height) {
  if (_column < 0 || _row < 0 || width < 300 || height < 200) return std::nullopt;
  const auto luma = [&](double x, double y) {
    x = std::clamp(x, 0., width - 1.001), y = std::clamp(y, 0., height - 1.001);
    const int i = static_cast<int>(x), j = static_cast<int>(y);
    const double u = x - i, v = y - j;
    const auto at = [&](int a, int b) {
      const uint8_t *p = rgba + 4 * (static_cast<size_t>(b) * static_cast<size_t>(width) + static_cast<size_t>(a));
      return 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2];
    };
    return static_cast<float>((at(i, j) * (1 - u) + at(i + 1, j) * u) * (1 - v) + (at(i, j + 1) * (1 - u) + at(i + 1, j + 1) * u) * v);
  };
  const auto take = [&](double dx, double dy, Cells &c) {
    float most = 0;
    for (int k = 0; k < kLetters; k++)
      for (int y = 0; y < kHigh; y++)
        for (int x = 0; x < kWide; x++) {
          const double px = (kLeft + kLetterW * (_column + 1 + k + (x + 0.5 + dx) / kWide)) * width - 0.5,
                       py = (kTop + kLetterH * (_row + (y + 0.5 + dy) / kHigh)) * height - 0.5;
          float &v = c[static_cast<size_t>(k)][static_cast<size_t>(y * kWide + x)];
          v = luma(px, py), most = std::max(most, v);
        }
    if (most < 165) return false;  // (no writing: it is the brightest there is)
    for (auto &one : c)
      for (float &v : one) v = std::clamp((v - (most - 105)) / 70, 0.f, 1.f);
    return true;
  };
  const auto read = [&](const Cells &c, double &value, float &sure, float &clear) {
    static constexpr int kSort[kLetters] = {0, 1, 0, 0, 2};  // a digit, the point, the v
    static constexpr double kWorth[kLetters] = {1, 0, 0.1, 0.01, 0};
    value = 0, sure = 1, clear = 1;
    for (size_t k = 0; k < kLetters; k++) {
      if (kSort[k]) {
        sure = std::min(sure, likeness(c[k], kFont[kSort[k] == 1 ? 10 : 11]));
        continue;
      }
      float best = -1, next = -1;
      int is = 0;
      for (int g = 0; g < 10; g++) {
        const float s = likeness(c[k], kFont[static_cast<size_t>(g)]);
        if (s > best) next = best, best = s, is = g;
        else next = std::max(next, s);
      }
      value += is * kWorth[k], sure = std::min(sure, best), clear = std::min(clear, best - next);
    }
  };
  Cells c;
  double value = 0;
  float sure = 0, clear = 0;
  if (!take(_dx, _dy, c)) return std::nullopt;
  read(c, value, sure, clear);
  if (sure < 0.9f && !_found) {  // the picture may sit a little to the side of where his did
    double bx = 0, by = 0, bv = value;
    float bs = sure, bc = clear;
    for (double dy = -2; dy <= 2; dy += 0.5)
      for (double dx = -2; dx <= 2; dx += 0.5) {
        if (!take(dx, dy, c)) continue;
        read(c, value, sure, clear);
        if (sure > bs) bs = sure, bc = clear, bv = value, bx = dx, by = dy;
      }
    value = bv, sure = bs, clear = bc;
    if (sure > 0.8f) _dx = bx, _dy = by;
  }
  if (sure < 0.85f || clear < 0.008f || value < 2.5 || value > 4.6) return std::nullopt;
  _found = true;
  return value;
}

void OsdReader::picture(const uint8_t *rgba, int width, int height, double t) {
  if (_column < 0 || t < _next) return;
  _next = t + (_found ? 0.2 : 0.5);
  const auto v = look(rgba, width, height);
  if (!v) return;
  _looks.emplace_back(t, *v);
  while (_looks.size() > 7 || _looks.front().first < t - 4) _looks.pop_front();
  if (_looks.size() < 3) return;
  std::vector<double> all;
  for (const auto &[at, x] : _looks) all.push_back(x);
  std::sort(all.begin(), all.end());
  _volts = all[all.size() / 2], _t = t;
}

}  // namespace kp::pilot
