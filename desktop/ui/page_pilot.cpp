// HoverWhoop: the Autopilot tab: how it stands, its two buttons, what is still in its way, how much it is let do, the
// Pocket's set-up, and Practice.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

#include "pages.h"

namespace kp::desk::pages {

using namespace ui;
using pilot::Check;
using pilot::Control;
using pilot::Phase;
using pilot::PilotConfig;
using pilot::PilotState;
using pilot::PocketState;

namespace {
std::string fmt(const char *f, double v) {
  char b[96];
  std::snprintf(b, sizeof b, f, v);
  return b;
}

// What to do about the Pocket, where there is something to do
struct PocketWords {
  std::string title, detail, button;
};
PocketWords pocket_words(const PilotState &s) {
  switch (s.pocket) {
    case PocketState::None:
      return {"Plug in the Pocket", "Use a USB data cable. To fly, choose USB Serial (VCP). To copy the scripts and the update, choose USB Storage (SD).", ""};
    case PocketState::Drive:
      return {"The Pocket is a drive now",
              "First saves your radio's settings and models on this PC. Then copies HoverWhoop's scripts, and on a Pocket the EdgeTX update.",
              "Back up and copy"};
    case PocketState::NoDriver:
      return {"Windows has no driver on the Pocket",
              "Device Manager > Universal Serial Bus controllers > USB Composite Device (the one with a warning) > Update "
              "driver > Browse my computer > Let me pick > Have Disk. Type C:\\Windows\\INF\\usbser.inf and pick USB Serial Device.",
              ""};
    case PocketState::Taken:
      return {"Another program has the Pocket", "Close EdgeTX Companion, Buddy or whatever else talks to it.", ""};
    case PocketState::Silent:
      return {"The Pocket says nothing",
              "On the radio, once: SYS > Tools > HoverWhoop, press ENTER. Then SYS > Hardware > USB-VCP: LUA. No HoverWhoop in "
              "Tools? Plug it in as USB Storage (SD) and copy the scripts.",
              ""};
    case PocketState::OldScript:
      return {"The Pocket has another version", "Plug it in as USB Storage (SD) and copy the scripts again.", ""};
    case PocketState::NoSensors:
      return {"Let the Pocket find HoverWhoop's sensors",
              "On the radio: MDL > Telemetry > Discover new, wait 10 seconds, then stop.", ""};
    case PocketState::NoSetUp:
      return {"Choose your hover switch", "On the radio: SYS > Tools > HoverWhoop. Flip the switch you want, then press ENTER.", ""};
    case PocketState::Deaf:
      // The first builds that called themselves 2.10.0 (until February 2024, and so on many a Pocket as it was sold) give a
      // script nothing of what comes in: EdgeTX's change 4644. Later ones may lose their ear when the USB port starts anew.
      if (s.firmware == "2.10.0")
        return {"The Pocket needs an update",
                "Its EdgeTX 2.10.0 cannot pass anything from the PC to a script, so nothing here can fly it. The guide shows how to update.", ""};
      return {"The Pocket can't hear the PC",
              "Unplug it and plug it in again. If that is no help: SYS > Hardware > USB-VCP. Choose CLI, then LUA again.", ""};
    case PocketState::Ready: break;
  }
  return {};
}

void check_row(Page &p, const Check &c, bool next) {
  const Box at = p.take(24);
  const float r = dp(12);
  const Box mark_at{at.x, at.cy() - r / 2, r, r};
  if (c.ok) dot(mark_at.cx(), mark_at.cy(), 8, skin::kAccent);
  else ring(mark_at.cx(), mark_at.cy(), 9, next ? skin::kWarn : skin::kText3, 1.6f);
  const float split = dp(118);
  text({at.x + dp(20), at.y, split - dp(20), at.h}, words_for(c.what), kDetail, skin::kText);
  if (!text({at.x + split, at.y, at.w - split, at.h}, c.words, kDetail, next ? skin::kWarn : skin::kText3)) {
    touch(std::string("check ") + words_for(c.what), at, true, false);
    tooltip(c.words);
  }
}
}  // namespace

PilotWords pilot_words(const PilotState &s, const PilotConfig &c) {
  const std::string secs = fmt("%.0f s", std::max(s.phase_s, 0.));
  const bool watch = c.pilot.control == Control::Watch && !s.practice;
  switch (s.phase) {
    case Phase::Holding: {
      const double off = std::hypot(s.estimate.right, s.estimate.forward);
      return {watch ? Tone::Busy : Tone::Live, watch ? "Watching, " + secs : "Holding, " + secs,
              fmt("%.0f cm from where it began", off * 100) + fmt(", %+.0f cm in height", s.estimate.up * 100) +
                  (watch ? ". You are flying: it only shows what it would do." : ". Sticks move it.")};
    }
    case Phase::Landing: return {Tone::Live, "Landing", s.why.empty() ? "To take over: push the right stick far out." : s.why + "."};
    case Phase::Landed: return {Tone::Warn, "Landed. Disarm now", "Disarm first, then pull the throttle down. Its motors idle until you do."};
    case Phase::Manual: break;
  }
  if (!s.why.empty() && s.phase_s < 8) return {Tone::Warn, "You have it", s.why + "."};
  if (!s.channels_wrong.empty())
    return {Tone::Error, "The channels are mixed up", s.channels_wrong + ". Channels 1 to 4 have to be roll, pitch, throttle and yaw."};
  if (!s.practice && s.pocket != PocketState::Ready && s.pocket != PocketState::NoSetUp) return {Tone::Idle, "You fly", pocket_words(s).title + "."};
  if (s.ready) return {Tone::Live, "Ready", s.radio.has_switch ? "Flip your hover switch." : "Press Hover here."};
  for (const Check &k : s.checks)
    if (!k.ok) return {Tone::Idle, "You fly", std::string(words_for(k.what)) + ": " + k.words + "."};
  return {Tone::Idle, "You fly", ""};
}

void PilotPage::draw(Context &c, const Box &at) {
  Page p("pilot", at, page_pad(at));
  if (!c.pilot) return p.words("There is no autopilot here.");
  PilotPort &port = *c.pilot;
  const std::shared_ptr<const PilotState> s = port.state();
  PilotConfig cfg = port.get();
  const auto set = [&](const std::function<void(PilotConfig &)> &f) {
    port.set(f);
    cfg = port.get();
  };
  const bool flying = s->phase == Phase::Holding || s->phase == Phase::Landing;

  // ---- how it stands. Always as high, so that the buttons under it stay where they are ----
  const PilotWords w = pilot_words(*s, cfg);
  {
    const Box line = p.take(26);
    dot(line.x + dp(5), line.cy(), 10, tone_colour(w.tone));
    text(line.from(dp(20)), w.headline, Type{18, true}, skin::kText);
    const Box more = p.take(46);
    wrapped(more.x, more.y + dp(4), more.w, in_lines(w.detail, kDetail, more.w, 2), kDetail, skin::kText2);
  }
  {
    const Box row = p.take(48);
    const bool full = s->practice || cfg.pilot.control == Control::Full;
    const bool can_hold = s->phase == Phase::Manual && (s->practice ? !s->practice_pocket || !s->radio.has_switch : !s->radio.has_switch) &&
                          (s->practice || s->pocket == PocketState::Ready);
    if (s->phase == Phase::Holding) {
      if (pill("land", row.column(2, 0, dp(10)), "Land", full, Look::Strong)) port.land();
      tooltip(full ? "Comes down, then lets the motors idle\nSpace" : "Only with height control: you have the throttle");
    } else if (s->phase == Phase::Landed && s->practice) {
      if (pill("again", row.column(2, 0, dp(10)), "Fly again", true, Look::Strong)) port.practice(false), port.practice(true);
    } else if (pill("hold", row.column(2, 0, dp(10)), s->phase == Phase::Manual ? "Hover here" : "Land", can_hold, Look::Strong)) {
      port.hold();
    }
    if (s->phase == Phase::Manual)
      tooltip(s->radio.has_switch && !s->practice ? "Use the hover switch on your Pocket" : "Holds the place it is at\nSpace");
    if (pill("release", row.column(2, 1, dp(10)), "Give it back", flying)) port.release();
    tooltip("The sticks are yours again at once\nBackspace, your hover switch, or the right stick far out");
  }
  p.gap(8);

  // ---- the Pocket ----
  if (!s->practice && s->pocket != PocketState::Ready) {
    const PocketWords k = pocket_words(*s);
    p.line();
    if (k.button.empty()) {
      p.gap(8);
      p.words(k.title, kTitle, skin::kText);
      p.gap(3);
      p.words(k.detail);
      p.gap(10);
    } else if (button(p, k.title, k.detail, k.button)) {
      port.put_scripts();
    }
  }

  // ---- what is in its way ----
  int left = 0;
  for (const Check &k : s->checks) left += !k.ok;
  if (s->phase != Phase::Landed) p.line();  // (on the ground again: what it would need to take over is no matter)
  if (s->phase != Phase::Landed && p.section("Before it takes over", &_checks, left ? std::to_string(left) + " to go" : "All good")) {
    bool next = true;  // (the first that is missing stands out: they are in the order they come)
    for (const Check &k : s->checks) check_row(p, k, !k.ok && std::exchange(next, k.ok));
    p.gap(8);
  }

  // ---- how much it does ----
  p.line();
  int control = static_cast<int>(s->practice ? Control::Full : cfg.pilot.control);
  static constexpr const char *kWhat[] = {
      "Nothing. You fly, and it shows what it would do. Start here.",
      "Holds left, right, forward and back. The throttle stays yours.",
      "Holds the height too, and lands.",
  };
  if (p.choice("It controls", kWhat[std::clamp(control, 0, 2)], 250, {"Nothing", "Place", "Place + height"}, &control, !flying && !s->practice))
    set([&](PilotConfig &k) { k.pilot.control = static_cast<Control>(control); });
  p.line();
  bool practice = s->practice;
  if (p.toggle("Practice", "A simulated drone in a simulated room. Your real drone is never touched.", &practice)) port.practice(practice);
  if (p.shows("practice pocket", practice)) {
    bool pocket = cfg.practice_pocket;
    p.line();
    if (p.toggle("Fly it with the Pocket", "Your own sticks and switches. Off: the computer takes off for you.", &pocket)) {
      set([&](PilotConfig &k) { k.practice_pocket = pocket; });
      port.practice(true);
    }
  }
  p.line();
  bool points = cfg.show_points;
  if (p.toggle("Show what it follows", "Dots on the picture. Green ones agree with each other.", &points))
    set([&](PilotConfig &k) { k.show_points = points; });

  // ---- how it does it ----
  p.line();
  if (p.section("Tuning", &_tuning)) {
    const auto slide = [&](const char *title, const std::string &detail, const Slide &range, double pilot::PilotSettings::*what) {
      float v = static_cast<float>(cfg.pilot.*what);
      if (p.slider(title, detail, range, &v).changed) set([&](PilotConfig &k) { k.pilot.*what = v; });
      p.line();
    };
    const pilot::PilotSettings &q = cfg.pilot;
    slide("Firmness", fmt("%.0f %%. Lower it if the drone rocks back and forth.", q.firmness * 100), {0.3f, 1.8f, 1, true, 0.05f}, &pilot::PilotSettings::firmness);
    slide("Most lean", fmt("%.0f° from level", q.most_lean), {3, 15, 10, false, 1, 1}, &pilot::PilotSettings::most_lean);
    slide("Landing speed", fmt("%.2f m/s", q.descent), {0.15f, 0.7f, 0.35f, false, 0.05f}, &pilot::PilotSettings::descent);
    slide("Land by itself after", q.land_after_s < 1 ? "Never" : fmt("%.0f s", q.land_after_s), {0, 420, 0, false, 10, 5}, &pilot::PilotSettings::land_after_s);
    slide("Land when the battery is below", q.land_below_v < 2.9 ? "Never" : fmt("%.2f V", q.land_below_v) + (s->osd_volts > 0 ? fmt(". The OSD says %.2f V", s->osd_volts) + (s->osd_age > 15 ? fmt(", %.0f s ago", s->osd_age) : "")
                                                        : s->radio.volts > 0 ? fmt(". Now %.2f V", s->radio.volts)
                                                                             : ". Turn the OSD on: it reads the voltage there"), {2.85f, 3.8f, 3.4f, false, 0.05f}, &pilot::PilotSettings::land_below_v);
    slide("Distance to the wall ahead", fmt("About %.1f m to begin with. It works out the rest from how the drone moves", q.ahead_m) +
              (s->estimate.ahead_m > 0 && flying ? fmt(": %.1f m now.", s->estimate.ahead_m) : "."),
          {0.5f, 5, 1.8f, false, 0.1f}, &pilot::PilotSettings::ahead_m);
    if (s->angles_per_s > 0) slide("Tilt data comes late by", fmt("%.0f ms", q.angles_late * 1000), {0, 0.3f, 0.14f, false, 0.01f}, &pilot::PilotSettings::angles_late);
    p.words((s->angles_per_s > 0 ? "Tilt data " + fmt("%.1f a second", s->angles_per_s) : std::string("No tilt data")) + ", Pocket answers in " + fmt("%.0f ms", s->radio.round_trip * 1000) +
                ", tracking takes " + fmt("%.1f ms", s->track_ms) + " a picture, " + std::to_string(s->agree) + " of " +
                std::to_string(s->followed) + " dots agree",
            kSmall, skin::kText3);
    p.gap(8);
    p.line();
    if (button(p, "Flight logs", s->flight_file.empty() ? "Each real flight is written down, from arming to disarming." : "Last: " + s->flight_file, "Open folder"))
      port.open_flights();
  }
}

}  // namespace kp::desk::pages
