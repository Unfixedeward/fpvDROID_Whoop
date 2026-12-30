#include "service.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <random>
#include <thread>
#include <tuple>
#include <utility>

#include "osd_reader.h"
#include "sim.h"
#include "store.h"

namespace kp::pilot {

namespace {
constexpr int kSimW = 720, kSimH = 484;
constexpr double kTickS = 0.02, kLoopS = 0.005, kShowS = 0.1;

Camera camera_of(const Drone &d) { return Camera(d.camera_fov, d.camera_tilt); }

// A flight written down, from arming to disarming: all that the autopilot went by and all that it did, so that it can be
// gone through again afterwards. Lines of text, the first letter says which kind:
//   C the settings; M a picture's movement; A the drone's angles; R what the radio said; E what was made of it, and done
class FlightLog {
public:
  void begin(const std::string &folder, const PilotConfig &c) {
    const std::lock_guard l(_m);
    if (_out.is_open() || folder.empty()) return;
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#if defined(_WIN32)
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char name[64];
    std::strftime(name, sizeof name, "flight %Y-%m-%d %H.%M.%S.txt", &tm);
    std::error_code ec;
    const std::filesystem::path dir(std::u8string(folder.begin(), folder.end()));
    std::filesystem::create_directories(dir, ec);
    _out.open(dir / name, std::ios::binary | std::ios::trunc);
    if (!_out) return;
    _name = name, _lines = 0;
    std::string text = to_text(c);
    for (size_t at = 0; at < text.size();) {
      const size_t end = std::min(text.find('\n', at), text.size());
      _out << "C " << text.substr(at, end - at) << "\n";
      at = end + 1;
    }
  }
  void end() {
    const std::lock_guard l(_m);
    if (_out.is_open()) _out.close();
  }
  template <class... A>
  void line(const char *format, A... a) {
    const std::lock_guard l(_m);
    if (!_out.is_open() || _lines > 400000) return;  // (some half an hour)
    char b[420];
    const int n = std::snprintf(b, sizeof b, format, a...);
    if (n > 0) _out.write(b, std::min<int>(n, sizeof b - 1)), _out.put('\n'), _lines++;
  }
  std::string name() const {
    const std::lock_guard l(_m);
    return _name;
  }

private:
  mutable std::mutex _m;
  std::ofstream _out;
  std::string _name;
  int _lines = 0;
};

// The one who flies the practice drone when no Pocket does: takes off, comes to about a metre and stays about there
class PracticePilot {
public:
  Sticks fly(double t, const SimDrone &s, const Drone &d) {
    if (t < _next) return _now;
    _next = t + 0.08;
    const double hover = throttle_for_motor(d, hover_motor(d));
    const Vec3 x = s.place(), v = s.speed();
    const double want = std::clamp((t - 1) * 0.5, 0., 1.);
    _now.roll = 1500 + stick_for_lean(d, false, std::clamp(-(x.y * 3 + v.y * 6) + chance(0.7) - s.setup().off_level_roll, -8., 8.));
    _now.pitch = 1500 + stick_for_lean(d, true, std::clamp(-(x.x * 3 + v.x * 6) + chance(0.7) - s.setup().off_level_lean, -8., 8.));
    _now.yaw = 1500;
    _now.throttle = t < 1 ? 988 : std::clamp(hover + (want - s.height()) * 110 + v.z * 110 + chance(5), 1000., 1800.);
    if (_hands_off) _now.roll = _now.pitch = 1500;
    return _now;
  }
  void hands_off(bool on) { _hands_off = on; }
  Sticks now() const { return _now; }

private:
  double chance(double sigma) { return std::normal_distribution<double>(0, sigma)(_dice); }
  std::mt19937 _dice{std::random_device{}()};
  double _next = 0;
  bool _hands_off = false;
  Sticks _now{1500, 1500, 988, 1500};
};
}  // namespace

double PilotService::now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct PilotService::Impl {
  Hooks hooks;
  FlightLog flight;
  std::string flights_folder;
  double armed_t = -1e9;

  // the autopilot and what it goes by, under one lock: each call into it takes well under a millisecond
  mutable std::mutex m;
  Autopilot pilot;
  Drone drone = stock_air75();
  bool drone_new = true;
  int followed = 0, agree = 0;
  std::vector<TrackedPoint> points;
  double track_ms = 0;
  std::shared_ptr<const PilotState> shown = std::make_shared<PilotState>();
  std::string said;

  // the picture on its way to the tracker: the newest only
  std::mutex pic_m;
  std::condition_variable pic_cv;
  std::vector<uint8_t> pic_next;
  double pic_t = -1;
  bool pic_there = false;

  // the battery's voltage off the OSD, for a drone whose telemetry does not bring it. (under osd_m)
  std::mutex osd_m;
  OsdReader osd;

  std::atomic<int> flight_no{0};  // of practice
  std::atomic<bool> stop{false}, on{false}, practising{false}, with_pocket{false}, want_scripts{false};
  std::thread track_th, talk_th, look_th, sim_th;
  std::mutex sim_m;  // starting and ending it

  // what looking for the Pocket has found (look_th: it takes some milliseconds)
  std::mutex look_m;
  std::condition_variable look_cv;
  std::vector<PocketPort> ports;
  std::string card;

  // the practice drone's side of the radio
  std::mutex air_m;
  std::optional<Attitude> air_angles;
  double air_angles_t = 0;
  RadioState air;
  Sticks air_out;
  bool air_fresh = false;

  explicit Impl(Hooks h) : hooks(std::move(h)) {
    track_th = std::thread([this] { track(); });
    talk_th = std::thread([this] { talk(); });
    look_th = std::thread([this] { look(); });
  }
  ~Impl() {
    stop = true;
    pic_cv.notify_all(), look_cv.notify_all();
    end_practice();
    track_th.join(), talk_th.join(), look_th.join();
  }

  void say(const std::string &s) const {
    if (hooks.log) hooks.log(s);
  }

  // ---- following the pictures ----
  void track() {
    Tracker tracker;
    std::vector<uint8_t> gray;
    double t = 0;
    while (!stop) {
      {
        std::unique_lock l(pic_m);
        pic_cv.wait(l, [this] { return pic_there || stop; });
        if (stop) return;
        gray.swap(pic_next), t = pic_t, pic_there = false;
      }
      {
        const std::lock_guard l(m);
        if (std::exchange(drone_new, false)) {
          tracker.set_camera(camera_of(drone));
          tracker.set_still_parts(practising ? std::vector<OsdPart>{} : drone.osd, 13);
        }
      }
      const double begun = PilotService::now();
      const Motion motion = tracker.next_gray(gray, t);
      const double took = (PilotService::now() - begun) * 1000;
      flight.line("M %.4f %d %d %d %.6f %.6f %.6f %.6f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f", motion.t, motion.ok, motion.agree,
                  motion.followed, motion.moved[0], motion.moved[1], motion.moved[2], motion.moved[3], motion.slide[0][0],
                  motion.slide[1][0], motion.slide[2][0], motion.slide[3][0], motion.slide[0][1], motion.slide[1][1],
                  motion.slide[2][1], motion.slide[3][1]);
      if (motion.placed) {
        const auto &p = motion.pose;
        const auto &s = motion.sure;
        flight.line("N %.4f %d %.5f %.5f %.5f %.5f %.5f %.5f %.3g %.3g %.3g %.3g %.3g %.3g", motion.t, motion.anchor, p[0], p[1], p[2], p[3],
                    p[4], p[5], s[0][0], s[1][1], s[2][2], s[3][3], s[4][4], s[5][5]);
      }
      const std::lock_guard l(m);
      pilot.picture(motion);
      followed = motion.followed, agree = motion.agree, points = tracker.points();
      track_ms += 0.05 * (took - track_ms);
    }
  }

  // ---- looking for the Pocket ----
  void look() {
    std::string left_alone;
    while (!stop) {
      std::vector<PocketPort> p;
      std::string c;
      if (on || practising) {
        p = pocket_ports();
        // the drone's own port and the like: seen, said once, and never touched
        std::string others;
        for (const PocketPort &one : p)
          if (one.whose == Whose::Other) others += (others.empty() ? "" : "; ") + (one.name.empty() ? "a port" : one.name) + " is \"" + one.says + "\"";
        if (others != left_alone && !others.empty()) say("pilot: not the Pocket, left alone: " + others);
        left_alone = others;
        std::erase_if(p, [](const PocketPort &one) { return one.whose == Whose::Other; });
        c = pocket_card();
        if (!c.empty() && want_scripts.exchange(false)) {
          // first the backup: without one nothing on the card is touched
          std::string why, where, words;
          if (hooks.flights) std::tie(where, why) = back_up(c, hooks.flights());
          if (why.empty()) why = kp::pilot::put_scripts(c);
          std::string firmware = why.empty() && hooks.firmware ? hooks.firmware() : "";
          const bool other = !firmware.empty() && !firmware_fits(c, firmware);  // another radio: it gets the scripts alone
          if (other) firmware.clear();
          if (!firmware.empty()) why = put_firmware(c, firmware);
          words = !why.empty()       ? why
                  : other            ? "Done: your backup and the scripts. No firmware was copied, as this radio is not a Pocket. It needs EdgeTX 2.12.6 or later, made for that radio"
                  : firmware.empty() ? "Done. Your backup is in Downloads \\ HoverWhoop. Unplug the Pocket, then on the radio: SYS > Tools > HoverWhoop"
                                     : "Done. Your backup is in Downloads \\ HoverWhoop. The scripts and the update are on the Pocket. Unplug it: the guide goes on from here";
          say("pilot: copied to the Pocket's card " + c + (firmware.empty() ? "" : ", with " + firmware) + "; backup: " + where + (why.empty() ? "" : "; " + why));
          const std::lock_guard l(m);
          said = words;
        }
      }
      std::unique_lock l(look_m);
      ports = std::move(p), card = std::move(c);
      look_cv.wait_for(l, std::chrono::milliseconds(1000), [this] { return stop.load() || want_scripts.load(); });
    }
  }

  // ---- talking with it, and steering ----
  void talk() {
    RadioTalk talk;
    std::unique_ptr<SerialPort> port;
    std::string port_name;
    bool sure = false;                // that it is the Pocket's
    double said_self = -1e9, asked_cli = -1e9;
    std::string cli;
    int cli_lines = 0;
    std::vector<std::string> not_it;  // ports that said nothing
    PocketState pocket = PocketState::None;
    double opened = 0, tried = -10, next_tick = 0, next_show = 0;
    bool was_practice = false;
    int was_no = 0;
    while (!stop) {
      const double t = PilotService::now();
      const bool practice = practising;
      if (!on && !practice) {
        if (port) {  // the last word: let go
          const std::string line = talk.next(t, {});
          port->write(line.data(), static_cast<int>(line.size()));
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        port.reset(), talk.forget(), pocket = PocketState::None;
        {
          const std::lock_guard l(m);
          if (pilot.phase() != Phase::Manual) pilot.release();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        show(PocketState::None, "", talk, t, practice);
        continue;
      }
      if (practice != was_practice || was_no != flight_no) {
        was_practice = practice, was_no = flight_no;
        const std::lock_guard l(m);
        begin_again();
      }
      // the port
      if (!port && t - tried > 0.5) {
        tried = t;
        std::vector<PocketPort> p;
        std::string c;
        {
          const std::lock_guard l(look_m);
          p = ports, c = card;
        }
        // (one that said nothing is tried again once it has been away)
        std::erase_if(not_it, [&](const std::string &n) { return std::none_of(p.begin(), p.end(), [&](const PocketPort &one) { return one.name == n; }); });
        std::erase_if(p, [&](const PocketPort &one) { return std::find(not_it.begin(), not_it.end(), one.name) != not_it.end(); });
        pocket = !c.empty() ? PocketState::Drive : p.empty() ? PocketState::None : PocketState::NoDriver;
        for (const PocketPort &one : p) {
          if (one.name.empty()) continue;
          port = open_port(one.name);
          pocket = port ? PocketState::Silent : PocketState::Taken;
          if (port) {
            sure = one.whose == Whose::Radio;
            if (port_name != one.name || !sure) say("pilot: " + std::string(sure ? "the Pocket is at " : "this may be the Pocket: ") + one.name + (one.says.empty() ? "" : ", \"" + one.says + "\""));
            port_name = one.name, opened = t;
            talk.forget();
            break;
          }
        }
      }
      if (port) {
        char in[1024];
        int n = 0;
        while ((n = port->read(in, sizeof in)) > 0) {
          if (asked_cli > 0 && t - asked_cli < 3) {  // what its command line says, for the log
            for (int i = 0; i < n; i++) {
              if (in[i] == '\n' || cli.size() > 160) {
                if (cli.size() > 1 && cli.compare(0, 2, "P,") != 0 && cli.compare(0, 2, "V,") != 0 && cli_lines++ < 80) say("pilot: the Pocket's command line: " + cli);
                cli.clear();
              } else if (in[i] >= ' ' && in[i] <= '~') {
                cli += in[i];
              }
            }
          }
          talk.take_in(t, in, static_cast<size_t>(n), [&](double at, const Attitude &a) {
            if (practice) return;
            flight.line("A %.4f %.5f %.5f %.5f", at, a.roll, a.forward, a.yaw);
            const std::lock_guard l(m);
            pilot.angles(at, a);
          });
        }
        if (n < 0) {
          say("pilot: the Pocket is gone from " + port_name);
          asked_cli = -1e9;
          port.reset(), talk.forget(), pocket = PocketState::None, tried = t, port_name.clear();
        } else {
          const auto &h = talk.last();
          pocket = !h || t - talk.state().t > 1.5 ? PocketState::Silent
                   : h->version != kScriptVersion ? PocketState::OldScript
                   : !h->sensors                  ? PocketState::NoSensors
                   : t - opened > 2 && !talk.state().hears ? PocketState::Deaf
                   : !h->place_ready              ? PocketState::NoSetUp
                                                  : PocketState::Ready;
          const auto &self = talk.self();
          if (h && t - said_self > (pocket == PocketState::Deaf ? 5 : 60) && !self.firmware.empty()) {
            said_self = t;
            say("pilot: the Pocket runs EdgeTX " + self.firmware + " and has " + std::to_string(self.bytes) + " bytes, " +
                std::to_string(self.lines) + " lines from here" + (pocket == PocketState::Deaf ? ": it does not hear. " + port->account() : ""));
          }
          // No word from the script, though the radio is there: is USB-VCP set to CLI? It answers for itself then, which tells
          // a cable or a driver that takes nothing from a script that hears nothing.
          if (pocket == PocketState::Silent && sure && t - opened > 2 && t - asked_cli > 4) {
            static constexpr char kAsk[] = "\r\nhelp beep\r\n";
            asked_cli = t, cli.clear();
            port->write(kAsk, sizeof kAsk - 1);
            say("pilot: the Pocket's script is silent; asked its command line. " + port->account());
          }
          // (a port that says nothing may have been opened while the radio was starting)
          if (h) sure = true;
          if (pocket == PocketState::Silent && !sure && t - opened > 2.5) {  // (another program may be waiting for it)
            say("pilot: nothing from " + port_name + ": left alone until it is plugged in again");
            not_it.push_back(port_name), port.reset(), tried = t, port_name.clear(), pocket = PocketState::None;
          } else if (pocket == PocketState::Silent && t - opened > 6 && !h) {  // (once it was heard the port stays open: opening it can cost the radio its ear)
            port.reset(), tried = t;
          }
        }
      }
      if (t >= next_tick) {
        next_tick = std::max(next_tick + kTickS, t);
        Command c;
        RadioState r = talk.state();
        volts_age = -1;
        if (!practice && r.t >= 0 && r.volts <= 0) {
          const std::lock_guard l(osd_m);
          if (osd.volts() > 0) volts_age = PilotService::now() - osd.read_at(), volts_seen = osd.volts();
          if (volts_age >= 0 && volts_age < 15) r.volts = volts_seen;  // (longer ago it says too little)
        }
        bool asked = false;
        if (practice) r = practice_radio(t, talk);
        {
          const std::lock_guard l(m);
          by_switch = practice || r.t < 0 || t - r.t > 1 ? -1 : profile_by_switch(drone, r.aux);
          if (by_switch >= 0 && by_switch != drone.rate_profile && pilot.phase() == Phase::Manual)
            drone.rate_profile = by_switch, pilot.set_drone(drone);
          c = pilot.tick(t, r);
          asked = pilot.asked();
          if (!practice) write_down(t, r, c);
        }
        if (level_new) {
          char b[120];
          std::snprintf(b, sizeof b, "pilot: the drone stays in place at %+.1f deg of roll, %+.1f of pitch: kept", level_new->first, level_new->second);
          say(b);
          hooks.learned(level_new->first, level_new->second);
          level_new.reset();
        }
        if (practice) {
          const std::lock_guard l(air_m);
          air_command = c, air_asked = asked;
        }
        // (while it is only practised, or a channel goes where it should not, the real one is never asked for)
        if (practice || !talk.channels_wrong().empty()) c.take = 0;
        if (port && !(pocket == PocketState::Silent && t - opened > 2)) {
          const std::string line = talk.next(t, c);
          if (!port->write(line.data(), static_cast<int>(line.size()))) port.reset(), talk.forget(), pocket = PocketState::None;
        }
      }
      if (t >= next_show) {
        next_show = t + kShowS;
        show(pocket, port ? port_name : "", talk, t, practice);
      }
      std::this_thread::sleep_for(std::chrono::duration<double>(kLoopS));
    }
    // the last word: let go
    if (port) {
      const std::string line = talk.next(PilotService::now(), {});
      port->write(line.data(), static_cast<int>(line.size()));
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  // (under m)
  void write_down(double t, const RadioState &r, const Command &c) {
    const int ch = drone.arm.channel;
    const bool armed = r.t >= 0 && t - r.t < 1 && ch >= 5 && ch <= 12 && drone.arm.on(r.aux[static_cast<size_t>(ch - 5)]);
    if (armed) {
      if (t - armed_t > 2) {
        if (flights_folder.empty() && hooks.flights) flights_folder = hooks.flights();
        PilotConfig all;
        all.pilot = settings, all.drone = drone;
        flight.begin(flights_folder, all);
      }
      armed_t = t;
    } else if (t - armed_t > 2) {
      flight.end();
      // (the last seconds before he disarmed are the landing, or a crash)
      std::erase_if(level_seen, [&](const std::array<double, 3> &s) { return s[0] > armed_t - 2.5 || s[0] < armed_t - 30; });
      if (level_seen.size() >= 10 && hooks.learned) {
        std::vector<double> a, b;
        for (const auto &s : level_seen) a.push_back(s[1]), b.push_back(s[2]);
        std::sort(a.begin(), a.end()), std::sort(b.begin(), b.end());
        // (it is not the same each time: the air, and the drone's own idea of level after a knock)
        const bool first = settings.level_roll == 0 && settings.level_lean == 0;
        const auto with = [&](double was, double now) { return first ? now : (was + now) / 2; };
        level_new = std::pair(with(settings.level_roll, a[a.size() / 2]), with(settings.level_lean, b[b.size() / 2]));
      }
      level_seen.clear();
      return;
    }
    if (const auto level = pilot.learned(); level && pilot.phase() == Phase::Holding && (level_seen.empty() || t - level_seen.back()[0] > 0.5))
      level_seen.push_back({t, level->first, level->second});
    const Estimate &e = pilot.estimate();
    const Command &w = pilot.wish();
    flight.line("R %.4f %.4f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %d %d %.2f %d %.3f", t, r.t,
                r.sticks.roll, r.sticks.pitch, r.sticks.throttle, r.sticks.yaw, r.out.roll, r.out.pitch, r.out.throttle,
                r.out.yaw, r.aux[0], r.aux[1], r.aux[2], r.aux[3], r.aux[4], r.aux[5], r.hover_switch, r.taken, r.volts,
                r.link_quality, r.round_trip);
    flight.line("E %.4f %d %d %.4f %.4f %.4f %.3f %.3f %.3f %.3f %.3f %.3f %.4f %.4f %.1f %.2f %.2f | %.0f %.0f %.0f %.0f %s", t,
                static_cast<int>(pilot.phase()), c.take, e.lean.roll, e.lean.forward, e.lean.yaw, e.right, e.forward, e.up,
                e.v_right, e.v_forward, e.v_up, e.level_roll, e.level_forward, e.hover_us, e.ahead_m, e.ahead_spread,
                w.sticks.roll, w.sticks.pitch, w.sticks.throttle, w.sticks.yaw, pilot.why().c_str());
  }
  std::vector<std::array<double, 3>> level_seen;       // while it holds: when, and what it has learned of level
  std::optional<std::pair<double, double>> level_new;  // to be kept
  double volts_age = -1, volts_seen = 0;  // of the OSD's (its own thread's)
  Command air_command;
  int by_switch = -1;      // the rate profile the drone's own switches choose; -1: not known. (under m)
  bool air_asked = false;  // hold() was called: the practice pilot lets go
  PilotSettings settings;

  // (practice is of all of it, whatever is chosen for the real one)
  PilotSettings in_force() const {
    PilotSettings s = settings;
    if (practising) s.control = Control::Full, s.level_roll = s.level_lean = 0;  // (it is another drone)
    return s;
  }
  void begin_again() {  // (under m)
    pilot = Autopilot();
    pilot.set_drone(drone), pilot.set_settings(in_force());
    drone_new = true;
  }

  void show(PocketState pocket, const std::string &port, const RadioTalk &talk, double t, bool practice) {
    auto s = std::make_shared<PilotState>();
    s->firmware = talk.self().firmware, s->pocket_bytes = talk.self().bytes;
    s->pocket = pocket, s->port = port, s->channels_wrong = practice ? "" : talk.channels_wrong();
    {
      const std::lock_guard l(look_m);
      s->card = card;
    }
    s->radio = talk.state();
    s->osd_volts = volts_age >= 0 ? volts_seen : 0, s->osd_age = volts_age;
    s->practice = practice, s->practice_pocket = with_pocket;
    if (practice) {
      const std::lock_guard l(air_m);
      s->radio = air, s->sim_ground = sim_on_ground, s->sim_height = sim_height;
    }
    s->flight_file = flight.name();
    s->radio_age = s->radio.t < 0 ? 1e9 : t - s->radio.t;
    {
      const std::lock_guard l(m);
      s->profile_by_switch = by_switch;
      s->phase = pilot.phase(), s->why = pilot.why(), s->phase_s = t - pilot.since(), s->ready = pilot.ready();
      s->checks = pilot.checks(), s->estimate = pilot.estimate(), s->wish = pilot.wish();
      s->angles_per_s = pilot.angles_per_s(), s->hover_us = pilot.hover_throttle_us();
      s->followed = followed, s->agree = agree, s->points = points, s->track_ms = track_ms;
      shown = std::move(s);
    }
    if (hooks.changed) hooks.changed();
  }

  // ---- practice ----
  bool sim_on_ground = true;
  double sim_height = 0;
  std::atomic<bool> sim_stop{false};

  // What the radio would say if the practice drone were real: its own pilot's sticks, or the Pocket's
  RadioState practice_radio(double t, const RadioTalk &talk) {
    const std::lock_guard l(air_m);
    if (air_angles && air_angles_t <= t) {
      const Attitude a = *air_angles;
      air_angles.reset();
      const std::lock_guard g(m);
      pilot.angles(t, a);
    }
    if (with_pocket) {
      const RadioState &r = talk.state();
      const double volts = air.volts;
      air = r;
      air.volts = volts, air.drone_heard = r.t >= 0, air.link_quality = 100;
    } else {
      air.t = t, air.drone_heard = true, air.link_quality = 100, air.has_switch = false, air.hover_switch = 0;
      for (double &a : air.aux) a = 1000;
      const auto set = [&](const ModeRange &r) {
        if (r.channel >= 5 && r.channel <= 12) air.aux[static_cast<size_t>(r.channel - 5)] = (r.from + r.to) / 2.;
      };
      set(drone_now.arm), set(drone_now.angle);
    }
    air_fresh = true;
    return air;
  }
  Drone drone_now = stock_air75();  // (under air_m: what practice flies)

  void fly(Drone d) {
    SimDrone::Setup s;
    s.seed = std::random_device{}();
    s.height_m = 1.0, s.on_ground = true;
    // as the logs of real flights have it: this much air about it, level off by so much, and no tilt data
    s.draught = 0.4, s.bob = 2, s.off_level_roll = 1.5, s.off_level_lean = -1, s.angles_per_s = 1e-9;
    d.osd.clear();
    std::unique_ptr<SimDrone> sim = std::make_unique<SimDrone>(d, s);
    PracticePilot man;
    std::vector<uint8_t> rgba;
    const double begun = PilotService::now();
    double next = 0, next_run = 0;
    int taken = 0;
    Command held;
    while (!sim_stop) {
      const double t = PilotService::now() - begun;
      Command c;
      Sticks pilot_sticks;
      {
        const std::lock_guard l(air_m);
        // (the Pocket's script takes one each 50 ms; the picture is not late here, so what is sent out is, by as much)
        if (t >= next_run) next_run = std::max(next_run + 0.05, t), held = air_command;
        c = held;
        if (with_pocket) pilot_sticks = air.sticks;
        else {
          man.hands_off(c.take > 0 || air_asked);
          pilot_sticks = c.take == 0 ? man.fly(t, *sim, d) : man.now();
          if (c.take > 0) pilot_sticks.roll = pilot_sticks.pitch = 1500;
          air.sticks = pilot_sticks;
        }
        taken = !with_pocket || air.hover_switch > 0 || !air.has_switch ? c.take : 0;
        Sticks out = pilot_sticks;
        if (taken > 0) out.roll = c.sticks.roll, out.pitch = c.sticks.pitch, out.yaw = c.sticks.yaw;
        if (taken > 1) out.throttle = c.sticks.throttle;
        air.taken = taken, air.out = out, air.volts = sim->volts();
        sim->arm(!with_pocket || (d.arm.channel && d.arm.on(air.aux[static_cast<size_t>(std::clamp(d.arm.channel - 5, 0, 7))])));
        sim->sticks(t + 0.052, out);
        sim->run_to(t);
        Attitude a;
        while (sim->angles(t, a)) air_angles = a, air_angles_t = begun + t;
        sim_on_ground = sim->on_ground(), sim_height = sim->height();
      }
      if (t >= next) {
        next = std::max(next + 1 / 59.94, t - 0.02);
        sim->look(rgba, kSimW, kSimH);
        if (hooks.show) hooks.show(rgba.data(), kSimW, kSimH);
        give(rgba.data(), kSimW, kSimH, PilotService::now());
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  void begin_practice() {
    const std::lock_guard l(sim_m);
    if (sim_th.joinable()) return;
    Drone d;
    {
      const std::lock_guard g(m);
      d = drone;
    }
    // a drone without a backup read in has no switches: practice makes its own
    if (!d.arm.channel) d.arm = {5, 1700, 2100};
    if (!d.angle.channel) d.angle = {6, 1700, 2100};
    d.telemetry = true;  // (this one's is on, whatever the real one's backup says)
    {
      const std::lock_guard g(m);
      before = drone, drone = d, drone_new = true;
      pilot.set_drone(d);
    }
    {
      const std::lock_guard g(air_m);
      drone_now = d, air = {}, air_command = {}, air_angles.reset();
    }
    sim_stop = false, practising = true, flight_no++;
    sim_th = std::thread([this, d] { fly(d); });
  }
  void end_practice() {
    const std::lock_guard l(sim_m);
    if (!sim_th.joinable()) return;
    sim_stop = true;
    sim_th.join();
    practising = false;
    const std::lock_guard g(m);
    if (before) drone = *before, before.reset();
    drone_new = true;
    pilot.set_drone(drone);
  }
  std::optional<Drone> before;

  void give(const uint8_t *rgba, int width, int height, double t) {
    thread_local std::vector<uint8_t> gray;
    Tracker::to_gray(rgba, width, height, gray);
    {
      const std::lock_guard l(pic_m);
      pic_next.swap(gray);
      pic_t = t, pic_there = true;
    }
    pic_cv.notify_one();
  }
};

PilotService::PilotService(Hooks hooks) : _i(std::make_unique<Impl>(std::move(hooks))) { _i->say("pilot: built " __DATE__ " " __TIME__); }
PilotService::~PilotService() = default;

void PilotService::set_drone(const Drone &d) {
  const std::lock_guard l(_i->m);
  if (_i->before) {  // (practice goes on with the switches it has, and with all else of the new one)
    _i->before = d;
    Drone p = d;
    p.arm = _i->drone.arm, p.angle = _i->drone.angle, p.telemetry = _i->drone.telemetry;
    _i->drone = p;
  } else {
    if (d == _i->drone) return;
    _i->drone = d;
  }
  _i->drone_new = true;
  _i->pilot.set_drone(_i->drone);
  const std::lock_guard g(_i->osd_m);
  _i->osd.set_place(d.volts_x, d.volts_y);
}
void PilotService::set_settings(const PilotSettings &s) {
  const std::lock_guard l(_i->m);
  _i->settings = s;
  _i->pilot.set_settings(_i->in_force());
}
void PilotService::run(bool on) { _i->on = on; }
void PilotService::practice(bool on, bool with_pocket) {
  _i->with_pocket = with_pocket;
  on ? _i->begin_practice() : _i->end_practice();
}
void PilotService::picture(const uint8_t *rgba, int width, int height, double t) {
  if (!_i->on || _i->practising) return;
  _i->give(rgba, width, height, t);
  const std::lock_guard l(_i->osd_m);
  _i->osd.picture(rgba, width, height, t);
}
void PilotService::hold() {
  const std::lock_guard l(_i->m);
  _i->pilot.hold();
}
void PilotService::land() {
  const std::lock_guard l(_i->m);
  _i->pilot.land();
}
void PilotService::release() {
  const std::lock_guard l(_i->m);
  _i->pilot.release();
}
void PilotService::put_scripts() {
  _i->want_scripts = true;
  _i->look_cv.notify_all();
}
std::string PilotService::notice() {
  const std::lock_guard l(_i->m);
  return std::exchange(_i->said, {});
}
std::shared_ptr<const PilotState> PilotService::state() const {
  const std::lock_guard l(_i->m);
  return _i->shown;
}

}  // namespace kp::pilot
