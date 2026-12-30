// HoverWhoop: what the Autopilot and the Drone tab set, kept across launches in a file of its own beside the app's settings.
#pragma once
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "autopilot.h"
#include "drone.h"

namespace kp::pilot {

struct PilotConfig {
  PilotSettings pilot;
  Drone drone = stock_air75();   // no switches: until a Betaflight backup is read in, nothing takes over
  bool show_points = true;       // what the tracker follows, over the picture
  bool practice_pocket = false;  // practice is flown with the Pocket's sticks
  std::vector<Drone> drones;     // his own, each with its switches and rates
  std::vector<Battery> batteries;
  bool operator==(const PilotConfig &) const = default;
};

std::string to_text(const PilotConfig &c);
PilotConfig config_from_text(const std::string &text);  // what it does not know or cannot read is as it comes

class PilotStore {
public:
  explicit PilotStore(std::string file);  // "": kept nowhere (tests)
  ~PilotStore();
  PilotConfig get() const;
  void update(const std::function<void(PilotConfig &)> &change);
  uint64_t revision() const;
  void save_if_due(bool now = false);  // from time to time: a slider dragged is not a write each step

private:
  std::string _file;
  mutable std::mutex _m;
  PilotConfig _c;
  uint64_t _revision = 1, _saved = 1;
  double _changed = 0;
};

}  // namespace kp::pilot
