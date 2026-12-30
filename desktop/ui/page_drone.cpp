// HoverWhoop: the Drone tab: what the drone weighs and is made of, and how its Betaflight reads the sticks. Every number can
// be changed by hand; a Betaflight backup fills in the second half.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>

#include "dialogs.h"
#include "pages.h"

namespace kp::desk::pages {

using namespace ui;
using pilot::Drone;
using pilot::PilotConfig;

namespace {
std::string fmt(const char *f, double v) {
  char b[96];
  std::snprintf(b, sizeof b, f, v);
  return b;
}
std::string range_words(const pilot::ModeRange &m) {
  return m.channel ? "Channel " + std::to_string(m.channel) + ", " + std::to_string(m.from) + " to " + std::to_string(m.to) : "Not set";
}
}  // namespace

void DronePage::draw(Context &c, const Box &at) {
  Page p("drone", at, page_pad(at));
  if (!c.pilot) return p.words("There is no autopilot here.");
  PilotPort &port = *c.pilot;
  const auto s = port.state();
  const auto kept = [&] {  // (with the rate profile that is on, where the drone's switches say it)
    PilotConfig k = port.get();
    if (const int on = s->profile_by_switch; on >= 0 && on < static_cast<int>(k.drone.rates.size())) k.drone.rate_profile = on;
    return k;
  };
  PilotConfig cfg = kept();
  const Drone &d = cfg.drone;
  const auto set = [&](const std::function<void(Drone &)> &f) {
    port.set([&](PilotConfig &k) { f(k.drone); });
    cfg = kept();
  };

  // ---- what it comes to ----
  {
    const Box name = p.take(26);
    text(name, d.name, Type{18, true}, skin::kText);
    p.gap(6);
    const Box row = p.take(58);
    const double hover = pilot::hover_throttle(d);
    const struct {
      std::string figure, what, more;
    } figures[4] = {
        {fmt("%.1f g", d.weight_g()), "ready to fly", "Drone and battery together"},
        {fmt("%.0f %%", (hover - 1000) / 10), "to hover", "Where your stick should be in a hover, on the rate profile below"},
        {fmt("%.1f : 1", pilot::full_thrust_g(d) / d.weight_g()), "thrust", "About, on a fresh battery"},
        {fmt("%.0f min", pilot::hover_minutes(d)), "hovering", "About, on a full battery. Flying takes more"},
    };
    for (int i = 0; i < 4; i++) {
      const Box b = row.column(4, i, dp(6));
      fill(b, 12, skin::kFill);
      text({b.x, b.y + dp(9), b.w, dp(20)}, figures[i].figure, Type{15, true}, skin::kText, Align::Middle);
      text({b.x + dp(3), b.y + dp(32), b.w - dp(6), dp(16)}, figures[i].what, Type{10.5f}, skin::kText2, Align::Middle);
      touch(figures[i].what, b, true, false);
      tooltip(figures[i].more);
    }
    p.gap(6);
    if (s->hover_us > 0 && !s->practice)
      p.words("In the air it hovered at " + fmt("%.0f %%", (s->hover_us - 1000) / 10) + ". The autopilot goes by that.", kSmall, skin::kText3);
    p.gap(6);
  }

  // ---- which drone, and his own ----
  const auto &models = pilot::models();
  const int model = [&] {
    for (size_t i = 0; i < models.size(); i++)
      if (d.name == models[i].name) return static_cast<int>(i);
    return -1;
  }();
  Drone stock = d;  // what its sliders go back to
  if (model >= 0) pilot::put_model(stock, models[static_cast<size_t>(model)]);
  else pilot::put_model(stock, models[0]);
  const auto ask_name = [](std::string title, std::string was, std::function<void(std::string)> done) {
    NumberQuestion q;
    q.title = std::move(title), q.field = "Name", q.value = std::move(was), q.words = true;
    q.save = [done = std::move(done)](const std::string &typed) -> std::string {
      const size_t a = typed.find_first_not_of(' '), b = typed.find_last_not_of(' ');
      if (a == std::string::npos) return "Give it a name";
      done(typed.substr(a, b - a + 1));
      return "";
    };
    ask_number(std::move(q));
  };
  p.line();
  if (button(p, "Drone", d.name + (model >= 0 ? std::string(", ") + models[static_cast<size_t>(model)].props : ""), "Change")) {
    std::vector<std::string> names;
    int on = -1;
    for (size_t i = 0; i < cfg.drones.size(); i++) {
      if (cfg.drones[i].name == d.name) on = static_cast<int>(names.size());
      names.push_back(cfg.drones[i].name + "  (yours)");
    }
    if (on < 0 && model >= 0) on = static_cast<int>(names.size()) + model;
    for (const pilot::Model &m : models) names.push_back(m.name);
    ask_choice("Drone", names, on, [&port](int i) {
      port.set([&](PilotConfig &k) {
        const int own = static_cast<int>(k.drones.size());
        if (i < own) k.drone = k.drones[static_cast<size_t>(i)];
        else pilot::put_model(k.drone, pilot::models()[static_cast<size_t>(i - own)]);
        k.pilot.level_roll = k.pilot.level_lean = 0;  // (another drone: it learns that anew)
      });
    });
  }
  p.line();
  {
    int mine = -1;
    for (size_t i = 0; i < cfg.drones.size(); i++)
      if (cfg.drones[i].name == d.name) mine = static_cast<int>(i);
    const bool changed = mine >= 0 && !(cfg.drones[static_cast<size_t>(mine)] == d);
    if (button(p, mine < 0 ? "Keep as my own" : changed ? "Changed since you kept it" : "One of your own",
               mine < 0 ? "Saves all of this, with the switches and rates, under a name you choose." : "Switches and rates are kept with it.",
               mine < 0 ? "Save as" : changed ? "Save" : "Delete")) {
      if (mine >= 0 && changed) {
        port.set([mine](PilotConfig &k) { k.drones[static_cast<size_t>(mine)] = k.drone; });
      } else if (mine >= 0) {
        ask_confirm("Delete " + d.name + "?", "It goes from your list. What you fly with now stays as it is.", "Delete",
                    [&port, mine] { port.set([mine](PilotConfig &k) { if (mine < static_cast<int>(k.drones.size())) k.drones.erase(k.drones.begin() + mine); }); }, true);
      } else {
        ask_name("Keep as my own", model >= 0 ? "My " + d.name : d.name, [&port](const std::string &name) {
          port.set([&](PilotConfig &k) {
            k.drone.name = name;
            for (Drone &o : k.drones)
              if (o.name == name) return void(o = k.drone);
            k.drones.push_back(k.drone);
          });
        });
      }
    }
  }

  // ---- the battery ----
  p.line();
  {
    std::vector<pilot::Battery> all = cfg.batteries;
    const size_t own = all.size();
    all.insert(all.end(), pilot::battery_presets().begin(), pilot::battery_presets().end());
    std::vector<std::string> names;
    int chosen = -1;
    for (size_t i = 0; i < all.size(); i++) {
      names.push_back(all[i].name + fmt(", %.1f g", all[i].grams) + (i < own ? "  (yours)" : ""));
      if (chosen < 0 && all[i].name == d.battery.name) chosen = static_cast<int>(i);
    }
    names.push_back("Add a battery of your own");
    const bool yours = chosen >= 0 && chosen < static_cast<int>(own);
    if (button(p, "Battery", d.battery.name + fmt(", %.1f g", d.battery.grams), "Change"))
      ask_choice("Battery", names, chosen, [&port, all, ask_name](int i) {
        if (i < static_cast<int>(all.size())) return port.set([&](PilotConfig &k) { k.drone.battery = all[static_cast<size_t>(i)]; });
        ask_name("A battery of your own", "", [&port](const std::string &name) {
          port.set([&](PilotConfig &k) {
            pilot::Battery b = k.drone.battery;  // it begins as the one that is in
            b.name = name;
            std::erase_if(k.batteries, [&](const pilot::Battery &o) { return o.name == name; });
            k.batteries.insert(k.batteries.begin(), b), k.drone.battery = b;
          });
        });
      });
    if (yours) {
      const size_t at_own = static_cast<size_t>(chosen);
      const auto put = [&](const std::function<void(pilot::Battery &)> &f) {
        port.set([&](PilotConfig &k) {
          f(k.drone.battery);
          if (at_own < k.batteries.size()) k.batteries[at_own] = k.drone.battery;
        });
        cfg = kept();
      };
      const auto one = [&](const char *title, const std::string &detail, const Slide &range, double pilot::Battery::*what) {
        float v = static_cast<float>(d.battery.*what);
        p.line();
        if (p.slider(title, detail, range, &v).changed) put([&](pilot::Battery &b) { b.*what = v; });
      };
      one("Weight", fmt("%.1f g, with its plug", d.battery.grams), {4, 40, 14.1f, false, 0.1f, 0.1f}, &pilot::Battery::grams);
      one("Capacity", fmt("%.0f mAh", d.battery.mah), {200, 1200, 580, false, 10, 10}, &pilot::Battery::mah);
      one("Voltage when full", fmt("%.2f V", d.battery.full_v) + (d.battery.full_v > 4.27 ? ", LiHV" : ", LiPo"), {4.1f, 4.5f, 4.35f, false, 0.05f, 0.05f}, &pilot::Battery::full_v);
      one("Voltage drop under load", fmt("%.0f %% of a LAVA II 580's. Lower is a stronger battery.", d.battery.sag * 100), {0.5f, 2.5f, 1, true, 0.05f, 0.05f}, &pilot::Battery::sag);
      p.line();
      if (button(p, "This battery", "Yours. Changes are kept at once.", "Rename"))
        ask_name("Rename the battery", d.battery.name, [&port, at_own](const std::string &name) {
          port.set([&](PilotConfig &k) {
            if (at_own < k.batteries.size()) k.batteries[at_own].name = k.drone.battery.name = name;
          });
        });
      if (button(p, "", "", "Delete"))
        ask_confirm("Delete " + d.battery.name + "?", "It goes from your list.", "Delete", [&port, at_own] {
          port.set([&](PilotConfig &k) {
            if (at_own < k.batteries.size()) k.batteries.erase(k.batteries.begin() + static_cast<long>(at_own));
            k.drone.battery = pilot::battery_presets().front();
          });
        }, true);
    }
  }

  // ---- the parts ----
  p.line();
  if (p.section("Parts", &_parts)) {
    const auto slide = [&](const char *title, const std::string &detail, const Slide &range, const std::function<double(const Drone &)> &get,
                           const std::function<void(Drone &, double)> &put) {
      float v = static_cast<float>(get(d));
      if (p.slider(title, detail, range, &v).changed) set([&](Drone &k) { put(k, v); });
      p.line();
    };
    slide("Weight without a battery", fmt("%.1f g", d.frame_g) + fmt(". As sold: %.1f g", stock.frame_g), {10, 60, static_cast<float>(stock.frame_g), false, 0.1f, 0.1f},
          [](const Drone &k) { return k.frame_g; }, [](Drone &k, double v) { k.frame_g = v; });
    slide("Motors", d.motors + fmt(", %.0f KV", d.motor_kv) + fmt(". As sold: %.0f KV", stock.motor_kv), {12000, 40000, static_cast<float>(stock.motor_kv), false, 500, 500},
          [](const Drone &k) { return k.motor_kv; }, [](Drone &k, double v) { k.motor_kv = v; });
    slide("Prop size", fmt("%.0f mm across", d.prop_mm), {25, 65, static_cast<float>(stock.prop_mm), false, 1, 1}, [](const Drone &k) { return k.prop_mm; },
          [](Drone &k, double v) { k.prop_mm = v; });
    slide("Prop pitch", fmt("%.1f in", d.prop_pitch_in) + fmt(". As sold: %.1f in", stock.prop_pitch_in), {0.5f, 2.6f, static_cast<float>(stock.prop_pitch_in), false, 0.1f, 0.1f},
          [](const Drone &k) { return k.prop_pitch_in; }, [](Drone &k, double v) { k.prop_pitch_in = v; });
    int blades = std::clamp(d.blades - 2, 0, 2);
    if (p.choice("Prop blades", "", 150, {"2", "3", "4"}, &blades)) set([&](Drone &k) { k.blades = blades + 2; });
    p.line();
    slide("Camera tilt", fmt("%.0f° up from the nose", d.camera_tilt), {0, 50, static_cast<float>(stock.camera_tilt), false, 1, 1},
          [](const Drone &k) { return k.camera_tilt; }, [](Drone &k, double v) { k.camera_tilt = v; });
    slide("Camera lens", fmt("%.0f° corner to corner. Stock C03: 160°", d.camera_fov), {100, 190, static_cast<float>(stock.camera_fov), false, 5, 5},
          [](const Drone &k) { return k.camera_fov; }, [](Drone &k, double v) { k.camera_fov = v; });
    slide("Lift of motors and props", fmt("%.0f %%", d.power * 100) + fmt(" of the usual for these numbers. As sold: %.0f %%", stock.power * 100),
          {0.4f, 2.5f, static_cast<float>(stock.power), true, 0.05f, 0.05f}, [](const Drone &k) { return k.power; }, [](Drone &k, double v) { k.power = v; });
    if (button(p, "Back to stock", "Parts of a stock " + stock.name + " with its usual battery. Betaflight's part stays.", "Reset"))
      set([name = stock.name](Drone &k) {
        for (const pilot::Model &m : pilot::models())
          if (name == m.name) return pilot::put_model(k, m);
      });
  }

  // ---- Betaflight ----
  p.line();
  if (button(p, "Betaflight backup", d.firmware.empty() ? "Reads your switches, rates and throttle curve from a CLI backup file."
                                                        : "Read: Betaflight " + d.firmware + (d.craft.empty() ? "" : ", " + d.craft),
             "Open file"))
    port.import_backup();
  for (const std::string &n : port.imported) p.words(n, kSmall, port.import_failed ? skin::kError : skin::kText3);
  p.line();
  if (d.rates.size() > 1) {
    std::vector<std::string> names;
    for (const auto &r : d.rates) names.push_back(r.name);
    const bool follows = s->profile_by_switch >= 0 && s->profile_by_switch < static_cast<int>(names.size());
    int at_profile = d.rate_profile;
    if (names.size() <= 3) {
      if (p.choice("Rate profile you hover on",
                   follows ? "Read from your switches, channel " + std::to_string(d.rate_pick) + "."
                           : "Its throttle curve decides how strongly the throttle acts.",
                   190, names, &at_profile, !follows))
        set([&](Drone &k) { k.rate_profile = at_profile; });
    } else if (button(p, "Rate profile you hover on", names[static_cast<size_t>(std::clamp<size_t>(static_cast<size_t>(at_profile), 0, names.size() - 1))], "Change")) {
      ask_choice("Rate profile", names, at_profile, [&port](int i) { port.set([&](PilotConfig &k) { k.drone.rate_profile = i; }); });
    }
    p.line();
  }
  if (p.section("Switches and flight controller", &_betaflight)) {
    const auto say = [&](const char *what, const std::string &how) {
      const Box row = p.take(24);
      text(row.left_part(dp(130)), what, kDetail, skin::kText);
      text(row.from(dp(130)), how, kDetail, skin::kText3);
    };
    const pilot::RateProfile &r = d.profile();
    say("Arm", range_words(d.arm)), say("ANGLE mode", range_words(d.angle)), say("Prearm", range_words(d.prearm));
    say("Turtle mode", range_words(d.turtle));
    say("Lean at full stick", fmt("%.0f°", d.angle_limit)), say("Motor idle", fmt("%.1f %%", d.motor_idle));
    say("Throttle curve", fmt("mid %.0f", r.thr_mid) + fmt(", hover %.0f", r.thr_hover) + fmt(", expo %.0f", r.thr_expo));
    say("Throttle limit", r.thr_limit >= 100 ? "None" : fmt("%.0f %%", r.thr_limit) + (r.thr_limit_scales ? ", scaled" : ", cut off"));
    p.gap(8);
  }
}

}  // namespace kp::desk::pages
