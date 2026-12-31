// HoverWhoop: the autopilot's parts, and whole flights of a drone that is not there: held, landed, and given back in every
// way it has to be.
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <string>

#include "checks.h"
#include "pilot/osd_reader.h"
#include "pilot/radio_link.h"
#include "pilot/sim.h"
#include "pilot/store.h"

using namespace kp::pilot;

namespace {

// The drone the tests fly: an Air75 II with switches, rates and an OSD, as a Betaflight backup has them
Drone tested_air75() {
  static constexpr const char *kBackup = R"(# Betaflight / STM32G47X (G473) 2026.6.0-alpha May 15 2026 / 06:14:55 (e92c10887) MSP API: 1.48
defaults nosave
feature OSD
aux 0 0 3 1700 2100 0 0
aux 1 1 2 1700 2100 0 0
aux 2 13 1 1350 1650 0 0
aux 3 35 2 1300 1700 0 0
aux 4 36 1 1700 2100 0 0
adjrange 0 0 4 1850 2100 12 5 0 0
adjrange 1 0 0 1850 2100 0 5 0 0
set min_check = 1000
set motor_idle = 600
set osd_vbat_pos = 2372
set osd_link_quality_pos = 2167
set osd_rssi_dbm_pos = 2135
set osd_tim_2_pos = 2145
set osd_flymode_pos = 2424
set osd_g_force_pos = 2360
set osd_throttle_pos = 2392
set osd_vtx_channel_pos = 2081
set osd_crosshairs_pos = 2253
set osd_ah_pos = 2126
set osd_current_pos = 2403
set osd_craft_name_pos = 2443
set osd_pilot_name_pos = 2091
set osd_warnings_pos = 2411
set osd_core_temp_pos = 2113
set osd_rate_profile_name_pos = 2177
set osd_sys_lq_pos = 2103
set craft_name = Test whoop
profile 0
profile 1
profile 2
profile 3
profile 0
rateprofile 0
set rateprofile_name = outdoor
set thr_mid = 28
set thr_expo = 25
set thr_hover = 17
set roll_srate = 68
set pitch_srate = 68
set yaw_srate = 66
rateprofile 1
set rateprofile_name = indoor
set thr_mid = 28
set thr_expo = 25
set thr_hover = 17
set roll_rc_rate = 4
set pitch_rc_rate = 4
set yaw_rc_rate = 4
set roll_srate = 45
set pitch_srate = 45
set yaw_srate = 43
set throttle_limit_type = SCALE
set throttle_limit_percent = 75
rateprofile 2
rateprofile 3
rateprofile 0
)";
  Drone d = stock_air75();
  import_betaflight(kBackup, d);
  for (size_t i = 0; i < d.rates.size(); i++)
    if (d.rates[i].name == "indoor") d.rate_profile = static_cast<int>(i);
  return d;
}

// ---- a flight: the drone, its radio with the delays of the real one, and the autopilot ----
struct Flight {
  Drone d = tested_air75();
  SimDrone sim;
  Autopilot ap;
  Tracker tracker;
  RadioState r;
  Sticks pilot, out, was{0, 0, 0, 0};
  Command latest, held;
  double t = 0, next_pic = 0, next_tick = 0, next_pocket = 0, next_pilot = 0;
  double hover;
  bool camera = true, angles = true, radio = true;
  std::mt19937 dice{5};
  std::vector<uint8_t> gray;
  Vec3 from;

  explicit Flight(unsigned seed = 1, Control control = Control::Full) : sim(d, [&] { SimDrone::Setup s; s.seed = seed; return s; }()) {
    d.telemetry = true;
    ap.set_drone(d);
    PilotSettings p;
    p.control = control, p.land_below_v = 0;
    ap.set_settings(p);
    tracker.set_camera(Camera(d.camera_fov, d.camera_tilt));
    tracker.set_still_parts(d.osd, 13);
    hover = hover_throttle(d);
    pilot = out = {1500, 1500, hover, 1500};
    r.has_switch = true, r.drone_heard = true, r.link_quality = 100;
    r.aux.fill(1000), r.aux[3] = 2000, r.aux[2] = 2000;  // armed, ANGLE
    sim.sticks(0, out);
  }
  void flies_himself() {
    std::normal_distribution<double> n;
    const Vec3 x = sim.place(), v = sim.speed();
    pilot.roll = 1500 + stick_for_lean(d, false, std::clamp(-(x.y * 3 + v.y * 6) + n(dice) * 0.6 - 1, -7., 7.));
    pilot.pitch = 1500 + stick_for_lean(d, true, std::clamp(-(x.x * 3 + v.x * 6) + n(dice) * 0.6 + 0.8, -7., 7.));
    pilot.throttle = hover + x.z * 60 + v.z * 90;
  }
  // Goes on until `until` or for so long; true: it came to that
  bool run(double seconds, const std::function<bool()> &until = [] { return false; }, bool by_hand = false) {
    for (const double end = t + seconds; t < end; t += 0.002) {
      sim.run_to(t);
      if (t >= next_pic) {
        next_pic += 1 / 59.94;
        if (camera) sim.look(gray), ap.picture(tracker.next_gray(gray, t + 0.0001));  // (its lateness: in the way out, below)
      }
      if (by_hand && t >= next_pilot) next_pilot = t + 0.1, flies_himself();
      // A command waits for the script's next run and holds for 50 ms; what the radio says it sent is what went out before that
      // run. The pilot's own sticks go straight through. From there to the picture it is 52 ms: as measured on the real ones.
      if (t >= next_pocket) {
        next_pocket += 0.05;
        if (radio) {
          r.t = t, r.sticks = pilot, r.out = out, r.volts = sim.volts();
          held = latest, r.taken = r.hover_switch ? held.take : 0;
        } else {
          r.taken = 0;  // (the radio lets go by itself)
        }
      }
      out = pilot;
      if (r.taken > 0) out.roll = std::round(held.sticks.roll), out.pitch = std::round(held.sticks.pitch), out.yaw = std::round(held.sticks.yaw);
      if (r.taken > 1) out.throttle = std::round(held.sticks.throttle);
      if (out.roll != was.roll || out.pitch != was.pitch || out.throttle != was.throttle || out.yaw != was.yaw) was = out, sim.sticks(t + 0.057, out);
      Attitude a;
      if (sim.angles(t, a) && angles) ap.angles(t + 0.02, a);
      if (t >= next_tick) next_tick += 0.02, latest = ap.tick(t, r);
      if (until()) return true;
    }
    return false;
  }
  bool take_over() {
    run(3.5, [] { return false; }, true);
    pilot.roll = pilot.pitch = 1500, r.hover_switch = 1;
    const bool ok = run(3, [&] { return ap.phase() == Phase::Holding; });
    from = sim.place();
    return ok;
  }
  double off() const {
    const Vec3 e = sim.place() - from;
    return std::hypot(e.x, e.y);
  }
};

void holds_and_lands() {
  Flight f;
  CHECK(f.take_over());
  double worst = 0, high = 0;
  f.run(15, [&] {
    worst = std::max(worst, f.off()), high = std::max(high, std::fabs(f.sim.place().z - f.from.z));
    return f.ap.phase() != Phase::Holding;
  });
  CHECK(f.ap.phase() == Phase::Holding);
  CHECK(worst < 0.5);
  CHECK(high < 0.5);
  f.r.hover_switch = 2;
  CHECK(f.run(18, [&] { return f.ap.phase() == Phase::Landed; }));
  CHECK(f.sim.height() < 0.1);
  CHECK(f.off() < 0.6);
  f.run(0.5);
  SAME(f.latest.take, 2);
  CHECK(f.latest.sticks.throttle < 1000);  // and it is kept down while the pilot's own is still up
  f.r.hover_switch = 0;
  f.run(0.3);
  CHECK(f.ap.phase() == Phase::Landed);
  f.r.aux[3] = 1000;
  f.run(0.3);
  CHECK(f.ap.phase() == Phase::Manual);
  SAME(f.latest.take, 0);
}

// Each way it has to give the drone back; `again`: whether it may take over once more by itself when what was wrong is over
void gives_it_back() {
  const struct {
    const char *what, *why;
    bool again;
    std::function<void(Flight &)> does;
  } cases[] = {
      {"the switch", "You switched it off", true, [](Flight &f) { f.r.hover_switch = 0; }},
      {"the right stick", "You moved the right stick", false, [](Flight &f) { f.pilot.roll += 400; }},
      {"the throttle", "You pulled the throttle down", false, [](Flight &f) { f.pilot.throttle = 1000; }},
      {"ANGLE off", "ANGLE mode went off", true, [](Flight &f) { f.r.aux[2] = 1500; }},
      {"disarmed", "Disarmed", true, [](Flight &f) { f.r.aux[3] = 1000; }},
      {"no picture", "The picture was lost", true, [](Flight &f) { f.camera = false; }},
      {"no radio", "The Pocket stopped answering", true, [](Flight &f) { f.radio = false; }},
      {"a deaf radio", "The Pocket can't hear the PC", true, [](Flight &f) { f.r.hears = false; }},
  };
  for (const auto &c : cases) {
    Flight f(3);
    CHECK(f.take_over());
    f.run(1);
    const double throttle = f.pilot.throttle;
    c.does(f);
    const double t0 = f.t;
    const bool back = f.run(3, [&] { return f.ap.phase() == Phase::Manual; });
    if (!back || f.ap.why() != c.why) std::printf("%s: \"%s\" after %.2f s\n", c.what, f.ap.why().c_str(), f.t - t0);
    CHECK(back);
    CHECK(f.t - t0 < 0.8);
    SAME(f.ap.why(), std::string(c.why));
    SAME(f.latest.take, 0);
    // all is well again, with the switch on
    f.camera = f.radio = f.r.hears = true, f.pilot.roll = 1500, f.pilot.throttle = throttle, f.r.aux[2] = f.r.aux[3] = 2000, f.r.hover_switch = 1;
    const bool retook = f.run(4, [&] { return f.ap.phase() != Phase::Manual; }, true);
    if (retook != c.again) std::printf("%s: took over again: %d\n", c.what, retook);
    SAME(retook, c.again);
    if (c.again) continue;
    // the pilot wanted it himself: only the switch, off and on, brings it back
    f.r.hover_switch = 0, f.run(0.2, [] { return false; }, true);
    f.r.hover_switch = 1;
    CHECK(f.run(4, [&] { return f.ap.phase() == Phase::Holding; }, true));
  }
}

// It holds without the drone's tilt data, and a stick a little out moves the place it holds
void sticks_move_it() {
  Flight f(4);
  f.angles = false;
  CHECK(f.take_over());
  f.run(3);
  CHECK(f.ap.phase() == Phase::Holding);
  const Vec3 a = f.sim.place();
  f.pilot.roll = 1650;  // right
  f.run(1.5);
  f.pilot.roll = 1500;
  f.run(1.5);
  CHECK(f.ap.phase() == Phase::Holding);
  const Vec3 b = f.sim.place();
  CHECK(b.y - a.y > 0.25);
  CHECK(std::fabs(b.x - a.x) < 0.4);
  f.run(4);
  const Vec3 c = f.sim.place();
  CHECK(std::hypot(c.x - b.x, c.y - b.y) < 0.35);  // and it stays there
  // the throttle has no spring: moved up and left there, it goes up by so much and stays
  f.pilot.throttle += 100;
  f.run(3);
  CHECK(f.ap.phase() == Phase::Holding);
  const double up = c.z - f.sim.place().z;
  CHECK(up > 0.1 && up < 0.7);
  f.run(6);
  CHECK(f.ap.phase() == Phase::Holding);
  CHECK(std::fabs(c.z - f.sim.place().z - up) < 0.35);
}

// What it learns of level in one flight it begins the next with
void learns_level() {
  Flight f(1);
  CHECK(!f.ap.learned());
  CHECK(f.take_over());
  f.run(14);
  const auto l = f.ap.learned();
  CHECK(l.has_value());
  if (!l) return;
  const auto s = f.sim.setup();
  CHECK(std::fabs(l->first + s.off_level_roll) < 1 && std::fabs(l->second + s.off_level_lean) < 1);
}

void lands_blind() {  // the picture goes while it comes down: it goes on down, and stays down
  Flight f(2);
  CHECK(f.take_over());
  f.run(2);
  f.r.hover_switch = 2;
  f.run(1);
  CHECK(f.ap.phase() == Phase::Landing);
  f.camera = false;
  CHECK(f.run(6, [&] { return f.ap.phase() == Phase::Landed; }));
  f.run(1);
  CHECK(f.sim.on_ground());
  CHECK(f.off() < 1.5);
}

void only_when_all_is_well() {
  Flight f(1, Control::Watch);
  f.r.aux[2] = 1500;  // turtle mode's place on the same switch
  f.run(3.5, [] { return false; }, true);
  f.pilot.roll = f.pilot.pitch = 1500, f.r.hover_switch = 1;
  CHECK(!f.run(1, [&] { return f.ap.phase() != Phase::Manual; }));
  // a switch that was on while something was missing: it takes over as soon as all is there, but only watches
  f.r.aux[2] = 2000;
  f.run(1.5, [&] { return f.ap.phase() == Phase::Holding; });
  CHECK(f.ap.phase() == Phase::Holding);
  f.run(0.5);
  SAME(f.latest.take, 0);
  // the pilot flies on all the while: that ends nothing, and nothing is ever taken
  bool taken = false;
  f.run(8, [&] { return taken = taken || f.latest.take != 0 || f.r.taken != 0, false; }, true);
  f.pilot.roll = 1700;
  f.run(0.1, [] { return false; });
  CHECK(!taken);
  CHECK(f.ap.phase() == Phase::Holding);
  Flight g(1, Control::Place);
  CHECK(g.take_over());
  g.run(0.5);
  SAME(g.latest.take, 1);
}

// ---- the radio's words ----
void words() {
  Command c;
  c.take = 2, c.sticks = {1550, 1400, 1350, 1525};
  const std::string s = say(7, c);
  CHECK(s.starts_with("H,7,2,100,-200,-300,50,"));
  // a line as the Pocket's own firmware sent it (EdgeTX 2.12.6, hover.lua)
  const std::string line = "P,1,3103,-1024,-1024,-1024,-1024,100,-200,-300,50,0,0,0,-1024,0,0,0,0,0,2,15,10,-33,1499,0,0,1,153";
  const auto h = hear(line);
  CHECK(h.has_value());
  if (!h) return;
  SAME(h->seq, 3103);
  SAME(h->radio.taken, 2);
  CHECK(h->radio.has_switch && h->tilt && h->sensors && h->place_ready && h->radio.drone_heard);
  CHECK(std::fabs(h->radio.out.throttle - 1350) < 0.6 && std::fabs(h->radio.sticks.roll - 988) < 0.6);
  CHECK(std::fabs(h->lean.forward - 0.010) < 1e-9 && std::fabs(h->lean.roll + 0.033) < 1e-9);
  CHECK(!hear(line.substr(1)) && !hear(line + "1") && !hear("P,1,2,3,99") && !hear(""));
  // whatever comes, whole or not
  std::mt19937 dice(1);
  RadioTalk talk;
  for (int i = 0; i < 20000; i++) {
    std::string x = line + "\n";
    for (int k = 0; k < 3; k++) x[dice() % x.size()] = static_cast<char>(dice() % 256);
    talk.take_in(i * 0.01, x.data(), x.size(), [](double, const Attitude &) {});
  }
  talk.forget();
  talk.take_in(1, (line + "\r\n").data(), line.size() + 2, [](double, const Attitude &) {});
  CHECK(talk.last().has_value());
}

void a_switch_with_a_middle() {
  RadioTalk talk;
  const auto send = [&](double t, int sw, int roll, int ch1) {
    std::string b = "P,1,0," + std::to_string(roll) + ",0,0,0," + std::to_string(ch1) + ",0,0,0,0,0,0,0,0,0,0,0," + std::to_string(sw) + ",0,15,0,0,0,400,100,1";
    unsigned n = 0;
    for (const char c : b) n += static_cast<unsigned char>(c);
    b += "," + std::to_string(n % 256) + "\n";
    talk.take_in(t, b.data(), b.size(), [](double, const Attitude &) {});
  };
  send(1, -1024, 0, 0), SAME(talk.state().hover_switch, 0);
  send(2, 1024, 0, 0), SAME(talk.state().hover_switch, 1);  // one of two places: down is hover
  send(3, 0, 0, 0), SAME(talk.state().hover_switch, 1);     // it has a middle: that is hover ...
  send(4, 1024, 0, 0), SAME(talk.state().hover_switch, 2);  // ... and down is land
  CHECK(talk.channels_wrong().empty());
  for (int i = 0; i < 10; i++) send(5 + i, -1024, 800, -800);
  CHECK(!talk.channels_wrong().empty());
  for (int i = 0; i < 10; i++) send(20 + i, -1024, 800, 760);
  CHECK(talk.channels_wrong().empty());
}

// The drone's own port has the same USB numbers as the Pocket's: it must be left to Betaflight's configurator
void whose() {
  CHECK(whose_port({"Radiomaster Pocket Serial Port"}) == Whose::Radio);
  CHECK(whose_port({"", "Radiomaster Pocket Serial Port"}) == Whose::Radio);
  CHECK(whose_port({"VCP Interface", "RadioMaster TX15 Serial Port"}) == Whose::Radio);
  CHECK(whose_port({"Betaflight BETAFPVG473"}) == Whose::Other);
  CHECK(whose_port({"STM32 Virtual ComPort"}) == Whose::Other);
  CHECK(whose_port({"VCP Interface", "INAV"}) == Whose::Other);
  CHECK(whose_port({"", ""}) == Whose::Unknown);
  CHECK(whose_port({}) == Whose::Unknown);
}

// ---- the battery's voltage off the picture ----
void osd_volts() {
  constexpr int w = 646, h = 484;
  std::vector<uint8_t> px(static_cast<size_t>(w * h * 4), 90);
  std::mt19937 dice(3);
  // "3.74v" by the letters' own points, over a room that has some light and dark in it
  const std::array<std::array<uint16_t, 18>, 5> letters = {{
      {0, 0, 0, 0, 0, 0x0f0, 0x090, 0x010, 0x030, 0x010, 0x010, 0x090, 0x0f0, 0, 0, 0, 0, 0},
      {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x060, 0x060, 0, 0, 0, 0},
      {0, 0, 0, 0, 0, 0x0f8, 0x008, 0x010, 0x010, 0x020, 0x020, 0x040, 0x040, 0, 0, 0, 0, 0},
      {0, 0, 0, 0, 0, 0x020, 0x060, 0x0a0, 0x120, 0x120, 0x1f0, 0x020, 0x020, 0, 0, 0, 0, 0},
      {0, 0, 0, 0, 0, 0, 0, 0, 0x240, 0x240, 0x280, 0x280, 0x100, 0, 0, 0, 0, 0},
  }};
  const auto draw = [&](bool words) {
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++) {
        int v = 60 + (x / 40 + y / 30) % 3 * 40 + static_cast<int>(dice() % 12);
        const double cx = ((x + 0.5) / w - 7.5 / 640) / (21. / 640) - 5, cy = ((y + 0.5) / h + 4. / 480) / (36. / 480) - 10;
        if (words && cx >= 0 && cx < 5 && cy >= 0 && cy < 1 &&
            letters[static_cast<size_t>(cx)][static_cast<size_t>(cy * 18)] >> (11 - static_cast<int>((cx - std::floor(cx)) * 12)) & 1)
          v = 245;
        uint8_t *p = px.data() + 4 * (y * w + x);
        p[0] = p[1] = p[2] = static_cast<uint8_t>(v);
      }
  };
  OsdReader o;
  draw(true);
  CHECK(!o.look(px.data(), w, h));  // it has not been told where
  o.set_place(4, 10);
  const auto v = o.look(px.data(), w, h);
  CHECK(v && std::fabs(*v - 3.74) < 1e-6);
  for (int i = 0; i < 6; i++) o.picture(px.data(), w, h, 1 + i * 0.6);
  CHECK(std::fabs(o.volts() - 3.74) < 1e-6 && o.read_at() > 3);
  draw(false);
  CHECK(!o.look(px.data(), w, h));
  for (int i = 0; i < 6; i++) o.picture(px.data(), w, h, 5 + i * 0.6);
  CHECK(o.volts() > 3.7 && o.read_at() < 5);  // the last that was seen, and when
}

// ---- the drone ----
void drone() {
  const Drone d = tested_air75();
  SAME(d.arm.channel, 8);
  SAME(d.angle.channel, 7);
  CHECK(d.angle.on(2000) && !d.angle.on(1500) && d.turtle.on(1500));
  SAME(d.rates.size(), size_t{2});
  CHECK(d.telemetry == false);
  CHECK(std::fabs(d.weight_g() - 35) < 0.01);
  CHECK(std::fabs(hover_throttle(d) - 1483) < 5);  // about 48 %: what held it in his flights of 29 December
  for (double x = -9; x <= 9; x += 0.5) CHECK(std::fabs(lean_for_stick(d, true, stick_for_lean(d, true, x)) - x) < 0.01);
  for (double u = 1020; u < 2000; u += 20) CHECK(std::fabs(throttle_for_motor(d, motor_for_throttle(d, u)) - u) < 1.5);
  Drone e = d;
  CHECK(!import_betaflight("hello", e).ok);
  CHECK(e == d);
  CHECK(import_betaflight("# Betaflight / X 2026.12.2 Dec\ndefaults nosave\nfeature TELEMETRY\naux 0 0 0 1300 2100 0 0\naux 1 1 1 900 2100 0 0\n", e).ok);
  CHECK(e.telemetry == true && e.arm.channel == 5 && e.angle.channel == 6);
  SAME(e.rate_pick, 0);
  // the rate profile by the drone's own switches: channel 9 lets channel 10 choose it
  SAME(d.rate_switch.channel, 9);
  SAME(d.rate_pick, 10);
  std::array<double, 8> aux{};
  SAME(profile_by_switch(d, aux), -1);
  const auto by = [&](double on, double pick) { return aux[4] = on, aux[5] = pick, profile_by_switch(d, aux); };
  SAME(by(2000, 1000), 0);
  SAME(by(2000, 1500), 1);
  SAME(by(2000, 2000), -1);  // a third profile, that the backup has nothing of
  SAME(by(1500, 1500), -1);
  // a backup made on another profile leaves the one hovered on as it is
  Drone f = d;
  const std::string rates = "# Betaflight / X 2026.12.2 Dec\ndefaults nosave\nrateprofile 0\nset rateprofile_name = outdoor\n"
                            "rateprofile 1\nset rateprofile_name = indoor\nset thr_mid = 40\nrateprofile 0\n";
  CHECK(import_betaflight(rates, f).ok);
  SAME(f.rate_profile, 1);
}

// As it comes it knows no one's switches, and so takes over from no one, wherever the radio's switches stand
void needs_a_backup() {
  const Drone d = PilotConfig{}.drone;
  CHECK(!d.arm.channel && !d.angle.channel && d.firmware.empty() && d.craft.empty());
  Autopilot ap;
  ap.set_drone(d);
  PilotSettings p;
  p.control = Control::Full;
  ap.set_settings(p);
  for (double us : {1000., 1500., 2000.}) {
    RadioState r;
    r.t = 1, r.has_switch = true, r.hover_switch = 1, r.drone_heard = true, r.link_quality = 100;
    r.sticks.throttle = 1500;
    r.aux.fill(us);
    const Command c = ap.tick(1, r);
    SAME(c.take, 0);
    int asks = 0;
    for (const Check &k : ap.checks())
      if (k.what == Check::What::Armed || k.what == Check::What::Angle) asks += !k.ok && k.words == "Import your Betaflight backup";
    SAME(asks, 2);
  }
}

void models_and_batteries() {
  SAME(tested_air75().volts_x, 4);
  SAME(tested_air75().volts_y, 10);
  SAME(models().size(), size_t{10});
  for (const Model &m : models()) {
    Drone d = tested_air75();
    put_model(d, m);
    CHECK(d.battery.name == m.battery && d.arm == tested_air75().arm && d.rates == tested_air75().rates);
    const double hover = hover_throttle(d), minutes = hover_minutes(d);
    CHECK(hover > 1250 && hover < 1650);
    CHECK(d.power > 0.3 && d.power < 3 && minutes > 3 && minutes < 14);
    if (m.lifts > 0) {  // as its maker says
      d.battery.sag = 1;
      CHECK(std::fabs(full_thrust_g(d) / m.frame_g - m.lifts) < 0.05);
    }
  }
  Drone d = tested_air75(), e = d;  // the one it was made for is as it was
  put_model(e, models().front());
  CHECK(std::fabs(e.power - 1) < 0.03);
  CHECK(std::fabs(hover_throttle(e) - hover_throttle(d)) < 8);
  for (const Battery &b : battery_presets()) CHECK(b.grams / b.mah > 0.02 && b.grams / b.mah < 0.035);
}

void kept() {
  PilotConfig c;
  c.pilot.firmness = 0.85, c.pilot.control = Control::Place, c.drone.frame_g = 22.3, c.drone.telemetry = true, c.show_points = false;
  c.pilot.level_roll = 1.25, c.pilot.level_lean = -0.5;
  c.drone.battery = battery_presets()[1];
  c.drones = {tested_air75(), stock_air75()}, c.drones[1].name = "Mine = the second", c.drones[1].motor_kv = 27000, c.drones[1].power = 1.1;
  c.batteries = {{"GNB of mine", 660, 15.4, 0.85, 4.35}, {"", 300, 8, 1, 4.2}};
  CHECK(config_from_text(to_text(c)) == c);
  CHECK(config_from_text("") == PilotConfig{});
  CHECK(config_from_text("rates = 999\nosd = -4\npilot.control = 9\ndrone.frame_g = nan\nbattery.mah = x") .drone.frame_g == PilotConfig{}.drone.frame_g);
}

// The Pocket's card: saved first, then written to
void card() {
  namespace fs = std::filesystem;
  const fs::path base = fs::temp_directory_path() / ("hover_card_" + std::to_string(std::random_device{}()));
  const auto file = [&](const fs::path &p, const std::string &text) {
    fs::create_directories(p.parent_path());
    std::ofstream(p, std::ios::binary) << text;
  };
  const auto text_of = [](const fs::path &p) {
    std::ifstream in(p, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), {});
  };
  file(base / "card/RADIO/radio.yml", "semver: 2.12.6\nboard: pocket\n"), file(base / "card/MODELS/model01.yml", "b"), file(base / "card/SOUNDS/en/x.wav", "c");
  file(base / "card/SCRIPTS/FUNCTIONS/hover.luac", "old"), file(base / "fw/pocket.bin", std::string(5000, 'x'));
  const std::string c = (base / "card").string();
  const auto [where, why] = back_up(c, (base / "saved").string());
  SAME(why, std::string());
  SAME(text_of(fs::path(where) / "RADIO/radio.yml"), std::string("semver: 2.12.6\nboard: pocket\n"));
  SAME(text_of(fs::path(where) / "MODELS/model01.yml"), std::string("b"));
  CHECK(!fs::exists(fs::path(where) / "SOUNDS"));
  SAME(put_scripts(c), std::string());
  CHECK(!fs::exists(base / "card/SCRIPTS/FUNCTIONS/hover.luac") && fs::file_size(base / "card/SCRIPTS/FUNCTIONS/hover.lua") > 1000);
  SAME(put_firmware(c, (base / "fw/pocket.bin").string()), std::string());
  SAME(fs::file_size(base / "card/FIRMWARE/pocket.bin"), uintmax_t{5000});
  CHECK(!put_firmware(c, (base / "fw/none.bin").string()).empty());
  // another radio's card, or one that does not say whose it is, never gets the Pocket's firmware
  const std::string pocket = (base / "fw/pocket-2.12.6.bin").string();
  file(pocket, "firmware");
  SAME(put_firmware(c, pocket), std::string());
  for (const char *radio : {"board: boxer\n", "board: pocketmaster\n", "board: \"tx16s\"\r\n", "semver: 2.12.6\n", ""}) {
    file(base / "card/RADIO/radio.yml", radio);
    fs::remove_all(base / "card/FIRMWARE");
    CHECK(!firmware_fits(c, pocket));
    CHECK(!put_firmware(c, pocket).empty());
    CHECK(!fs::exists(base / "card/FIRMWARE"));
  }
  file(base / "card/RADIO/radio.yml", "board: \"pocket\"\r\n");
  CHECK(firmware_fits(c, pocket));
  fs::remove(base / "card/RADIO/radio.yml");
  CHECK(!firmware_fits(c, pocket));
  fs::create_directories(base / "empty");
  CHECK(!back_up((base / "empty").string(), (base / "saved").string()).second.empty());
  fs::remove_all(base);
}

// A loop half a metre ahead, its middle so far to the side of where the drone begins
int through_a_loop(double aside, std::vector<Crossing> &passed) {
  std::string line = "ring 0.015", why;
  for (int i = 0; i < 8; i++) {
    const double a = (i + 0.5) * kPi / 4;
    line += " 0.5," + std::to_string(aside + 0.33 * std::cos(a)) + "," + std::to_string(-1 + 0.33 * std::sin(a));
  }
  const auto course = Course::read(line, why);
  CHECK(course.has_value());
  const Drone d = tested_air75();
  SimDrone::Setup set;
  set.draught = 0, set.off_level_roll = set.off_level_lean = 0, set.yaw_drift = 0;
  SimDrone sim(d, set);
  sim.set_course(*course);
  Sticks s;
  s.throttle = hover_throttle(d), s.pitch = 1500 + stick_for_lean(d, true, 6);
  sim.sticks(0, s);
  sim.run_to(1.6);
  passed = sim.passed();
  return sim.crashed();
}
void loops() {
  std::vector<Crossing> passed;
  SAME(through_a_loop(0, passed), -1);
  CHECK(passed.size() == 1 && passed[0].loop == 0 && passed[0].way == 1);
  SAME(through_a_loop(0.3, passed), 0);
  CHECK(passed.empty());
  SAME(through_a_loop(0.6, passed), -1);
  CHECK(passed.empty());
}

}  // namespace

int main() {
  loops();
  drone(), needs_a_backup(), models_and_batteries(), whose(), kept(), card(), osd_volts(), words(), a_switch_with_a_middle();
  holds_and_lands(), gives_it_back(), sticks_move_it(), learns_level(), lands_blind(), only_when_all_is_well();
  return done("pilot");
}
