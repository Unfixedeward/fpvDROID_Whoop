// HoverWhoop: the Pocket on its USB cable: what is said over it (pocket/SCRIPTS/FUNCTIONS/hover.lua is the other end), and
// the port. Lines of text, each with a sum over it; one that is not whole counts for nothing.
#pragma once
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "autopilot.h"

namespace kp::pilot {

// ---- the words ----
constexpr int kScriptVersion = 2;
// What the PC says, some 50 times a second: "H,seq,take,roll,pitch,throttle,yaw,sum"
std::string say(int seq, const Command &c);

struct Heard {
  int version = 0, seq = 0;
  RadioState radio;
  bool tilt = false;             // the drone's angles are among its sensors
  bool place_ready = false;      // the set-up's logical switches are in the model
  bool sensors = false;          // the script's own sensors are there
  double switch_value = -1;      // -1 up, 0 middle, 1 down
  Attitude lean;
};
// What the Pocket says, some 20 times a second. Nothing: not a line of its.
std::optional<Heard> hear(const std::string &line);

// Both ends' clocks and habits: when an answer belongs to which question, whether the angles are new ones, whether the
// switch has a middle, whether channels 1 to 4 are roll, pitch, throttle and yaw.
class RadioTalk {
public:
  std::string next(double now, const Command &c);          // the line to send
  // Bytes as they came. on_angles: with each new set of them, and when it arrived.
  void take_in(double now, const char *data, size_t n, const std::function<void(double, const Attitude &)> &on_angles);
  void forget();                                           // the port is another one
  const RadioState &state() const { return _state; }
  const std::optional<Heard> &last() const { return _last; }
  // The radio repeats the number of the last line it had from here: when that was last a fresh one. (Its own lines can come
  // though it hears nothing: EdgeTX loses its ear when Windows resets the USB port, edgetx pull 8232)
  double echo() const { return _echo_t; }
  struct Self {
    std::string firmware;     // "2.12.6"
    int bytes = 0, lines = 0; // that it had from here
  };
  const Self &self() const { return _self; }
  const std::string &channels_wrong() const { return _wrong; }  // what does not go where it should; "": nothing

private:
  void word(double now, const Heard &h, const std::function<void(double, const Attitude &)> &on_angles);
  int _seq = 0;
  double _asked[64] = {};
  std::string _buffer;
  std::optional<Heard> _last;
  RadioState _state;
  bool _middle = false;
  Attitude _lean;
  double _lean_t = -1, _echo_t = -1e9;
  bool _tilted = false;
  Self _self;
  std::string _wrong;
  int _off[4] = {};
};

// ---- the port ----
class SerialPort {
public:
  virtual ~SerialPort() = default;
  virtual int read(char *into, int most) = 0;              // what is there now, 0: nothing; -1: it is gone
  virtual bool write(const char *data, int n) = 0;         // false: it is gone. Never waits for longer than some 20 ms.
  virtual std::string account() const { return ""; }       // what the system says became of what was written
};
// Betaflight's flight controllers have the same USB numbers as EdgeTX's radios (0483:5740, ST's own for a serial port), and
// only one program can have a port: what is not the radio must not be opened, or its own program cannot have it.
enum class Whose {
  Radio,    // it says so
  Other,    // it says that it is something else
  Unknown,  // it says nothing: it may be tried, for a moment, once
};
// By what it calls itself on USB: the names of the device and of the port's part of it
Whose whose_port(const std::vector<std::string> &names);
struct PocketPort {
  std::string name;        // "COM5"; "": it is plugged in, but has no port: Windows has no driver on it
  Whose whose = Whose::Radio;
  std::string says;        // what it calls itself
};
std::vector<PocketPort> pocket_ports();                    // some ms: not on a thread that must not wait
std::unique_ptr<SerialPort> open_port(const std::string &name);

// ---- the Pocket's memory card, where it is plugged in as a drive ----
// Its root ("E:\"); "": it is not
std::string pocket_card();
// Puts the two scripts there. "" or why not.
std::string put_scripts(const std::string &card);
// The radio's settings, models and scripts, copied into a folder of their own under `folder`: before anything is changed.
// {where they are, ""}, or {"", what went wrong}
std::pair<std::string, std::string> back_up(const std::string &card, const std::string &folder);
// Whether the card is of the radio that this firmware is for: its RADIO/radio.yml has a `board: pocket`, the file is called
// pocket-2.12.6.bin. A card that does not say is of another.
bool firmware_fits(const std::string &card, const std::string &file);
// A firmware file that fits into the card's FIRMWARE folder, for the radio's own bootloader; "": done, else what went wrong
std::string put_firmware(const std::string &card, const std::string &file);

}  // namespace kp::pilot
