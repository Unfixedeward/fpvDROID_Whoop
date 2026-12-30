// HoverWhoop: the autopilot at work: a thread that follows each picture as it is finished, one that talks with the Pocket and
// steers, and for Practice one that flies a drone that is not there. The window asks for its state and hands it wishes.
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "autopilot.h"
#include "radio_link.h"

namespace kp::pilot {

// How the Pocket stands
enum class PocketState {
  None,       // not plugged in
  Drive,      // plugged in as a drive: the scripts can go onto it
  NoDriver,   // plugged in, but Windows has no driver on its port
  Taken,      // another program has the port
  Silent,     // the port is open, and nothing comes: USB-VCP is not set to LUA, or the script is not there
  OldScript,  // another version of the script than this program's
  NoSensors,  // the script runs, but its sensors have not been discovered
  NoSetUp,    // the model has no hover switch and mixer lines yet
  Deaf,       // its lines come, but what is sent to it does not reach its script
  Ready,
};

struct PilotState {
  PocketState pocket = PocketState::None;
  std::string port, card;
  std::string firmware;          // the Pocket's EdgeTX
  int pocket_bytes = 0;          // what has reached its script from here
  std::string channels_wrong;
  RadioState radio;
  double radio_age = 1e9;
  Phase phase = Phase::Manual;
  std::string why;
  double phase_s = 0;            // how long it has been in it
  bool ready = false;
  std::vector<Check> checks;
  Estimate estimate;
  Command wish;
  double angles_per_s = 0, hover_us = 0;
  int followed = 0, agree = 0;
  std::vector<TrackedPoint> points;
  double track_ms = 0;           // the time following a picture takes
  bool practice = false, practice_pocket = false;
  int profile_by_switch = -1;    // the rate profile the drone's switches choose; -1: they say nothing
  double osd_volts = 0, osd_age = -1;  // the battery's voltage off the picture, and how long ago; 0: not read
  bool sim_ground = false;
  double sim_height = 0;
  std::string flight_file;       // the last one written, or being written
};

class PilotService {
public:
  struct Hooks {
    // Practice's pictures: rgba, width, height. From its own thread
    std::function<void(const uint8_t *, int, int)> show;
    std::function<void()> changed;             // the state is another; from a thread of the service's
    std::function<void(const std::string &)> log;
    // The folder flights are written down in, each in a file of its own; "": nowhere. Asked once, off the window's thread
    std::function<std::string()> flights;
    // After a flight it held: the leans at which the real drone stays where it is (degrees). From a thread of the service's
    std::function<void(double, double)> learned;
    // The firmware that came with this program for the Pocket; "": none
    std::function<std::string()> firmware;
  };
  explicit PilotService(Hooks hooks);
  ~PilotService();
  PilotService(const PilotService &) = delete;

  void set_drone(const Drone &d);
  void set_settings(const PilotSettings &s);
  // The autopilot is wanted at all: off, it leaves the ports alone and follows nothing
  void run(bool on);
  void practice(bool on, bool with_pocket);

  // A finished picture, from the thread that decodes: taken in (some 0.2 ms) and worked on elsewhere
  void picture(const uint8_t *rgba, int width, int height, double t);

  void hold();
  void land();
  void release();
  void put_scripts();                          // onto the Pocket's card; what came of it: PilotState and notice()
  std::string notice();                        // something to say once; "": nothing

  std::shared_ptr<const PilotState> state() const;
  static double now();                         // the clock of picture()

private:
  struct Impl;
  std::unique_ptr<Impl> _i;
};

}  // namespace kp::pilot
