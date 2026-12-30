#include "radio_link.h"

#include <cctype>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>
#include <utility>
#include <vector>

#include "scripts.h"

namespace kp::pilot {

namespace {
int sum_of(const std::string &s) {
  unsigned n = 0;
  for (const char c : s) n += static_cast<unsigned char>(c);
  return static_cast<int>(n % 256);
}
double us(double v) { return 1500 + v / 2; }                                    // the radio's -1024..1024
int units(double us) { return static_cast<int>(std::lround(std::clamp((us - 1500) * 2, -1024., 1024.))); }
}  // namespace

std::string say(int seq, const Command &c) {
  char b[96];
  std::snprintf(b, sizeof b, "H,%d,%d,%d,%d,%d,%d", seq, c.take, units(c.sticks.roll), units(c.sticks.pitch),
                units(c.sticks.throttle), units(c.sticks.yaw));
  const std::string s = b;
  return s + "," + std::to_string(sum_of(s)) + "\n";
}

std::optional<Heard> hear(const std::string &line) {
  constexpr size_t kNumbers = 28;
  const size_t cut = line.rfind(',');
  if (cut == std::string::npos || line.size() > 400 || line.compare(0, 2, "P,") != 0) return std::nullopt;
  const std::string body = line.substr(0, cut);
  if (std::atoi(line.c_str() + cut + 1) != sum_of(body)) return std::nullopt;
  double v[kNumbers] = {};
  size_t n = 0;
  for (size_t at = 2; at <= body.size() && n < kNumbers;) {
    char *end = nullptr;
    v[n] = std::strtod(body.c_str() + at, &end);
    const size_t to = static_cast<size_t>(end - body.c_str());
    if (to == at || !std::isfinite(v[n])) return std::nullopt;
    n++;
    if (to >= body.size()) break;
    if (body[to] != ',') return std::nullopt;
    at = to + 1;
  }
  if (n != kNumbers - 1) return std::nullopt;
  Heard h;
  h.version = static_cast<int>(v[0]), h.seq = static_cast<int>(v[1]);
  h.radio.sticks = {us(v[2]), us(v[3]), us(v[4]), us(v[5])};
  h.radio.out = {us(v[6]), us(v[7]), us(v[8]), us(v[9])};
  for (size_t i = 0; i < 8; i++) h.radio.aux[i] = us(v[10 + i]);
  h.switch_value = v[18] < -300 ? -1 : v[18] > 300 ? 1 : 0;
  h.radio.taken = std::clamp(static_cast<int>(v[19]), 0, 2);
  const int set = static_cast<int>(v[20]);
  h.place_ready = set & 1, h.radio.has_switch = (set & 3) == 3, h.tilt = set & 4, h.sensors = set & 8;
  h.lean = {v[22] / 1000, v[21] / 1000, v[23] / 1000};  // (the radio has pitch first)
  h.radio.volts = v[24] / 100, h.radio.link_quality = static_cast<int>(v[25]), h.radio.drone_heard = v[26] > 0;
  return h;
}

Whose whose_port(const std::vector<std::string> &names) {
  Whose w = Whose::Unknown;
  for (std::string n : names) {
    if (n.empty()) continue;
    for (char &c : n) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    // (EdgeTX's usbd_desc.c: the radio's name and " Serial Port", such as "Radiomaster Pocket Serial Port")
    for (const char *radio : {"radiomaster", "pocket", "edgetx", "opentx", " serial port"})
      if (n.find(radio) != std::string::npos) return Whose::Radio;
    w = Whose::Other;
  }
  return w;
}

std::string RadioTalk::next(double now, const Command &c) {
  _seq = _seq % 9999 + 1;
  _asked[_seq % 64] = now;
  return say(_seq, c);
}

void RadioTalk::forget() {
  _buffer.clear();
  _last.reset();
  _state = {};
  _middle = false;
  _lean_t = -1, _echo_t = -1e9, _tilted = false;
  _self = {};
  _wrong.clear();
  std::fill(std::begin(_off), std::end(_off), 0);
}

void RadioTalk::take_in(double now, const char *data, size_t n, const std::function<void(double, const Attitude &)> &on_angles) {
  _buffer.append(data, n);
  for (size_t at; (at = _buffer.find('\n')) != std::string::npos;) {
    std::string line = _buffer.substr(0, at);
    _buffer.erase(0, at + 1);
    while (!line.empty() && line.back() == '\r') line.pop_back();
    if (const auto h = hear(line)) word(now, *h, on_angles);
    else if (line.compare(0, 2, "V,") == 0 && line.size() < 80) {
      const size_t cut = line.rfind(',');
      if (std::atoi(line.c_str() + cut + 1) != sum_of(line.substr(0, cut))) continue;
      char name[24] = "";
      if (std::sscanf(line.c_str(), "V,%23[^,],%d,%d", name, &_self.bytes, &_self.lines) == 3) _self.firmware = name;
    }
  }
  if (_buffer.size() > 1000) _buffer.clear();
}

void RadioTalk::word(double now, const Heard &h, const std::function<void(double, const Attitude &)> &on_angles) {
  const double was = _state.round_trip;
  _last = h;
  _state = h.radio;
  _state.t = now;
  // an answer to a question of the last second
  const int back = (_seq - h.seq + 9999) % 9999;
  if (h.seq > 0 && back < 60) {
    const double took = now - _asked[h.seq % 64];
    _state.round_trip = was > 0 ? was + 0.1 * (took - was) : took;
    _echo_t = now;
  }
  _state.hears = now - _echo_t < 1;
  if (h.switch_value == 0) _middle = true;
  _state.hover_switch = !h.radio.has_switch || h.switch_value < 0 ? 0 : h.switch_value > 0 && _middle ? 2 : 1;

  // New angles, by their being other ones. A drone that stands dead still sends the same again and again: those count too,
  // now and then, as long as it is heard at all. Nothing but noughts, though, is a sensor that never had a word.
  const Attitude &a = h.lean;
  if (a.roll != 0 || a.forward != 0 || a.yaw != 0) _tilted = true;
  if (h.tilt && h.radio.drone_heard && _tilted) {
    const bool other = _lean_t < 0 || a.roll != _lean.roll || a.forward != _lean.forward || a.yaw != _lean.yaw;
    if (other || now - _lean_t > 0.35) {
      _lean = a, _lean_t = now;
      on_angles(now, a);
    }
  }

  // Channels 1 to 4: each has to follow its stick, seen while the pilot flies and moves it well away from the middle
  if (h.radio.taken == 0) {
    const double stick[4] = {h.radio.sticks.roll, h.radio.sticks.pitch, h.radio.sticks.throttle, h.radio.sticks.yaw};
    const double out[4] = {h.radio.out.roll, h.radio.out.pitch, h.radio.out.throttle, h.radio.out.yaw};
    static constexpr const char *kName[4] = {"roll", "pitch", "throttle", "yaw"};
    for (int i = 0; i < 4; i++) {
      if (std::fabs(stick[i] - 1500) < 200) continue;
      const bool follows = (stick[i] > 1500) == (out[i] > 1500) && std::fabs(stick[i] - out[i]) < 200;
      _off[i] = follows ? 0 : _off[i] + 1;
    }
    _wrong.clear();
    for (int i = 0; i < 4; i++)
      if (_off[i] > 6) _wrong = "Channel " + std::to_string(i + 1) + " does not follow your " + kName[i] + " stick";
  }
}

// ------------------------------------------------------------------------------------------------ the scripts
std::string put_scripts(const std::string &card) {
  namespace fs = std::filesystem;
  const fs::path root(std::u8string(card.begin(), card.end()));
  const auto put = [&](const char *folder, const char *name, const unsigned char *data, size_t n) -> std::string {
    std::error_code ec;
    const fs::path dir = root / "SCRIPTS" / folder;
    fs::create_directories(dir, ec);
    if (ec) return "The folder SCRIPTS could not be made on the card: " + ec.message();
    // (what the radio made of an older one goes with it: it would run that)
    fs::remove(dir / (std::string(name) + "c"), ec);
    std::ofstream out(dir / name, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char *>(data), static_cast<std::streamsize>(n));
    out.close();
    if (!out) return std::string("The card did not take ") + name;
    return "";
  };
  std::string why = put("FUNCTIONS", "hover.lua", desk::kHoverLua, desk::kHoverLuaBytes);
  if (why.empty()) why = put("TOOLS", "HoverWhoop.lua", desk::kHoverToolLua, desk::kHoverToolLuaBytes);
  return why;
}

std::pair<std::string, std::string> back_up(const std::string &card, const std::string &folder) {
  namespace fs = std::filesystem;
  const fs::path root(std::u8string(card.begin(), card.end())), under(std::u8string(folder.begin(), folder.end()));
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
#if defined(_WIN32)
  localtime_s(&tm, &now);
#else
  localtime_r(&now, &tm);
#endif
  char name[64];
  std::strftime(name, sizeof name, "Pocket backup %Y-%m-%d %H.%M.%S", &tm);
  const fs::path to = under / name;
  int files = 0;
  for (const char *what : {"RADIO", "MODELS", "SCRIPTS"}) {
    std::error_code ec;
    if (!fs::is_directory(root / what, ec)) continue;
    fs::create_directories(to / what, ec);
    if (!ec) fs::copy(root / what, to / what, fs::copy_options::recursive | fs::copy_options::overwrite_existing, ec);
    if (ec) return {"", "The backup did not work (" + std::string(what) + ": " + ec.message() + "). Nothing was changed"};
    // (each file is read again: a backup that is not whole is worse than none)
    for (auto it = fs::recursive_directory_iterator(root / what, ec); !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
      if (!it->is_regular_file(ec)) continue;
      std::error_code a, b;
      if (fs::file_size(it->path(), a) != fs::file_size(to / what / fs::relative(it->path(), root / what, b), b) || a || b)
        return {"", "The backup is not whole. Nothing was changed"};
      files++;
    }
    if (ec) return {"", "The card could not be read: " + ec.message()};
  }
  if (!files) return {"", "There is nothing of a radio on that card"};
  const std::u8string where = to.u8string();
  return {std::string(where.begin(), where.end()), ""};
}

bool firmware_fits(const std::string &card, const std::string &file) {
  namespace fs = std::filesystem;
  const std::string name = fs::path(std::u8string(file.begin(), file.end())).stem().string();
  std::ifstream in(fs::path(std::u8string(card.begin(), card.end())) / "RADIO" / "radio.yml");
  for (std::string line; std::getline(in, line);) {
    if (line.rfind("board:", 0) != 0) continue;
    line.erase(0, 6);
    std::erase_if(line, [](char c) { return c == ' ' || c == '"' || c == '\'' || c == '\r' || c == '\t'; });
    return !line.empty() && line == name.substr(0, name.find('-'));
  }
  return false;
}

std::string put_firmware(const std::string &card, const std::string &file) {
  namespace fs = std::filesystem;
  if (!firmware_fits(card, file)) return "This firmware is not for this radio. It was not copied";
  const fs::path root(std::u8string(card.begin(), card.end())), from(std::u8string(file.begin(), file.end()));
  std::error_code ec;
  fs::create_directories(root / "FIRMWARE", ec);
  const fs::path to = root / "FIRMWARE" / from.filename();
  if (!ec) fs::copy_file(from, to, fs::copy_options::overwrite_existing, ec);
  if (ec) return "The card did not take the firmware: " + ec.message();
  std::ifstream a(from, std::ios::binary), b(to, std::ios::binary);
  std::ostringstream x, y;
  x << a.rdbuf(), y << b.rdbuf();
  return a && b && x.str() == y.str() ? "" : "The firmware on the card is not what was copied: try again";
}

}  // namespace kp::pilot
