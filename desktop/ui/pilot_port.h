// HoverWhoop: what the menu asks of the autopilot, and what it can ask for. shell/ fills it in; a test or
// tools/ui_shots.cpp puts made-up answers in.
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "pilot/service.h"
#include "pilot/store.h"

namespace kp::desk {

struct PilotPort {
  std::function<std::shared_ptr<const pilot::PilotState>()> state;  // never null
  std::function<pilot::PilotConfig()> get;
  std::function<void(const std::function<void(pilot::PilotConfig &)> &)> set;
  std::function<void()> hold, land, release, put_scripts, open_flights;
  std::function<void(bool)> practice;
  std::function<void()> import_backup;           // the system's dialog for a Betaflight backup
  std::vector<std::string> imported;             // what came of the last one, in words
  bool import_failed = false;
};

}  // namespace kp::desk
