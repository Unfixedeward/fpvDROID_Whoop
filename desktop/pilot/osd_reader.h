// HoverWhoop: the battery's voltage, read off the picture: Betaflight writes it there, where the radio does not bring it.
#pragma once
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>

namespace kp::pilot {

class OsdReader {
public:
  // Where Betaflight has "osd_vbat" (its battery sign), in letters across and down; under 0: nowhere
  void set_place(int column, int row);
  // A picture, rgba. A look takes some 0.1 ms, so not each picture needs one. What stands there, if it can be read for sure
  std::optional<double> look(const uint8_t *rgba, int width, int height);
  // Looks, now and then, and keeps what several looks agree on
  void picture(const uint8_t *rgba, int width, int height, double t);
  double volts() const { return _volts; }  // 0: never read
  double read_at() const { return _t; }    // when it was last seen

private:
  int _column = -1, _row = -1;
  double _dx = 0, _dy = 0;  // how far the letters are from where they should be, in points of a letter
  bool _found = false;
  std::deque<std::pair<double, double>> _looks;
  double _volts = 0, _t = -1e9, _next = 0;
};

}  // namespace kp::pilot
