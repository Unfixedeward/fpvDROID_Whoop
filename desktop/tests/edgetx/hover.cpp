// HoverWhoop's two scripts on the Pocket's own firmware: set-up, steering, and every way it has to let go.
#include "gtests.h"
#include "edgetx.h"
#include "lua/lua_states.h"
#include "lua/lua_api.h"
#include "mixes.h"
#include <deque>
#include <string>
#include <vector>
#include <cstdlib>
void simuFatfsSetPaths(const char *, const char *);
extern bool allowNewSensors;
extern volatile tmr10ms_t g_tmr10ms;
static std::deque<uint8_t> to_radio; static std::string from_radio;
static int get_byte(void *, uint8_t *b) { if (to_radio.empty()) return 0; *b = to_radio.front(); to_radio.pop_front(); return 1; }
static void put_byte(void *, uint8_t b) { from_radio += (char)b; }
static ::testing::AssertionResult lua(const char *s) {
  extern lua_State *lsScripts; if (!lsScripts) { luaInitMainState(); luaInit(); }
  extern tmr10ms_t luaCycleStart; luaCycleStart = get_tmr10ms();
  if (luaL_dostring(lsScripts, s)) return ::testing::AssertionFailure() << lua_tostring(lsScripts, -1);
  return ::testing::AssertionSuccess(); }
static std::string line(int seq, int take, int r, int p, int t, int y) { char b[80]; snprintf(b, 80, "H,%d,%d,%d,%d,%d,%d", seq, take, r, p, t, y); unsigned n = 0; for (char *c = b; *c; c++) n += (unsigned char)*c; return std::string(b) + "," + std::to_string(n % 256) + "\n"; }
struct Hover : EdgeTxTest {
  int seq = 0; bool pc = false; int take = 0, r = 0, p = 0, t = 0, y = 0; bool scripts = true, tlm = true;
  void stick(int i, int v) { anaSetFiltered(i, 1024 + v); }  // -1024..1024, in the radio's own order
  // so many hundredths of a second, as the radio's tasks have them: the mixer each, the menus and scripts every fifth
  void go(int n) { for (int i = 0; i < n; i++) { g_tmr10ms = g_tmr10ms + 1; if (tlm) { telemetryStreaming = 100; } else telemetryStreaming = 0;
      if (pc && i % 2 == 0) for (char c : line(++seq, take, r, p, t, y)) if (to_radio.size() < 256) to_radio.push_back(c);
      if (g_tmr10ms % 10 == 0) logicalSwitchesTimerTick();
      evalMixes(1); if (scripts && g_tmr10ms % 5 == 0) luaTask(false); } }
  int ch(int i) { return channelOutputs[i]; }
  void SetUp() override { EdgeTxTest::SetUp(); TELEMETRY_RESET(); simuFatfsSetPaths(getenv("HOVER_SD"), nullptr); to_radio.clear(); from_radio.clear();
    luaSetGetSerialByte(nullptr, get_byte); luaSetSendCb(nullptr, put_byte);
    g_eeGeneral.switchSetType(0, SWITCH_2POS); g_eeGeneral.switchSetType(1, SWITCH_3POS); g_eeGeneral.switchSetType(2, SWITCH_3POS); g_eeGeneral.switchSetType(3, SWITCH_2POS); g_eeGeneral.switchSetType(4, SWITCH_TOGGLE);
    updateMixCount(); int at = getMixCount(); insertMix(at, 7); MixData *m = mixAddress(at); m->srcRaw = MIXSRC_FIRST_SWITCH; m->weight = 100;  // CH8 on SA
  }
  void TearDown() override { luaState = 0; }
  void tilt(int p, int r, int y) { int v[3] = {p, r, y}; for (int i = 0; i < 3; i++) setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, 0x1E, 0, i, v[i], UNIT_RADIANS, 3); }
  void set_up(char sw) {
    ASSERT_TRUE(lua("T = loadScript('/SCRIPTS/TOOLS/HoverWhoop.lua')()")); 
    ASSERT_TRUE(lua("T.run(0) T.run(EVT_VIRTUAL_ENTER) T.run(0)"));
    int at = -1; for (int i = 0; i < MAX_SPECIAL_FUNCTIONS; i++) if (g_model.customFn[i].func == FUNC_PLAY_SCRIPT) at = i; ASSERT_GE(at, 0); EXPECT_STRNEQ("hover", g_model.customFn[at].play.name);
    for (int k = 0; k < 4; k++) anaSetFiltered(k, 0);
    luaState = INTERPRETER_RELOAD_PERMANENT_SCRIPTS; allowNewSensors = true;
    go(100); tilt(12, -34, 1500); go(20); allowNewSensors = false;
    ASSERT_TRUE(lua("for _, n in ipairs({'HBt','HTk','HRo','HPi','HTh','HYa','Ptch','Roll','Yaw'}) do assert(getFieldInfo(n), n) end"));
    ASSERT_TRUE(lua("T = loadScript('/SCRIPTS/TOOLS/HoverWhoop.lua')() T.run(0) T.run(0)"));
    if (sw) { simuSetSwitch(sw - 'A', 1); ASSERT_TRUE(lua("T.run(0)")); simuSetSwitch(sw - 'A', -1); ASSERT_TRUE(lua("T.run(0)")); }
    ASSERT_TRUE(lua("T.run(EVT_VIRTUAL_ENTER) T.run(0)"));
    luaState = INTERPRETER_RELOAD_PERMANENT_SCRIPTS; go(400); }
};
TEST_F(Hover, SetUpAddsAndRemoves) {
  int mixes = getMixCount(); set_up('B'); EXPECT_EQ(getMixCount(), mixes + 4); 
  int ls = 0; for (int i = 0; i < MAX_LOGICAL_SWITCHES; i++) ls += g_model.logicalSw[i].func != 0; EXPECT_EQ(ls, 5);
  set_up('B'); EXPECT_EQ(getMixCount(), mixes + 4) << "twice is as once"; 
  ASSERT_TRUE(lua("T = loadScript('/SCRIPTS/TOOLS/HoverWhoop.lua')() T.run(0) T.run(0) T.run(EVT_VIRTUAL_MENU)"));
  EXPECT_EQ(getMixCount(), mixes); ls = 0; for (int i = 0; i < MAX_LOGICAL_SWITCHES; i++) ls += g_model.logicalSw[i].func != 0; EXPECT_EQ(ls, 0); int sf = 0; for (int i = 0; i < MAX_SPECIAL_FUNCTIONS; i++) sf += g_model.customFn[i].func == FUNC_PLAY_SCRIPT; EXPECT_EQ(sf, 0); }
TEST_F(Hover, Steers) {
  set_up('B'); int own[4]; for (int i = 0; i < 4; i++) own[i] = ch(i); from_radio.clear(); go(20); printf("%s", from_radio.substr(0, from_radio.find('\n') + 1).c_str());
  r = 100, p = -200, t = -300, y = 50, pc = true, take = 2; go(100); for (int i = 0; i < 4; i++) EXPECT_EQ(ch(i), own[i]) << "the switch is off: channel " << i + 1;
  take = 0; go(20); simuSetSwitch(1, 0); go(50); for (int i = 0; i < 4; i++) EXPECT_EQ(ch(i), own[i]) << "the PC does not ask";
  take = 2; go(30); EXPECT_EQ(ch(0), 100); EXPECT_EQ(ch(1), -200); EXPECT_EQ(ch(2), -300); EXPECT_EQ(ch(3), 50);
  int bad = 0; for (int i = 0; i < 3000; i++) { go(1); bad += ch(0) != 100 || ch(2) != -300; } EXPECT_EQ(bad, 0) << "it holds for 30 s without a gap";
  from_radio.clear(); go(10); printf("%s", from_radio.substr(0, from_radio.find('\n') + 1).c_str());
  take = 1; go(30); EXPECT_EQ(ch(0), 100); EXPECT_EQ(ch(2), own[2]) << "the throttle is the pilot's";
  int n = 0; r = 300; while (ch(0) != 300 && n < 50) go(1), n++; printf("a new value is out after %d0 ms\n", n); EXPECT_LE(n, 8);
}
#define TAKEN() set_up('B'); int own[4]; for (int i = 0; i < 4; i++) own[i] = ch(i); simuSetSwitch(1, 0); r = 100, p = -200, t = -300, y = 50, pc = true, take = 2; go(60); ASSERT_EQ(ch(0), 100); ASSERT_EQ(ch(2), -300);
#define LET_GO(within) { int n = 0; while ((ch(0) == 100 || ch(2) == -300) && n < 300) go(1), n++; printf("let go after %d0 ms\n", n); EXPECT_LE(n, within); go(300); for (int i = 0; i < 4; i++) EXPECT_NEAR(ch(i), own[i], 400) << i; EXPECT_NE(ch(0), 100); EXPECT_NE(ch(2), -300); }
TEST_F(Hover, SwitchOff) { TAKEN(); simuSetSwitch(1, -1); LET_GO(2); }
TEST_F(Hover, PcSilent) { TAKEN(); pc = false; LET_GO(60); }
TEST_F(Hover, ScriptDies) { TAKEN(); scripts = false; LET_GO(60); }
TEST_F(Hover, PcGarbage) { TAKEN(); pc = false; for (int k = 0; k < 40; k++) { for (const char *c = "H,1,2,9999,0,0,0,12\nH,3,2,5,5,5,5,1\nxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"; *c; c++) if (to_radio.size() < 256) to_radio.push_back(*c); go(2); } EXPECT_NE(ch(0), 5); LET_GO(60); }
TEST_F(Hover, TelemetryLost) { TAKEN(); tlm = false; LET_GO(60); }
TEST_F(Hover, StickMoved) { TAKEN(); const int k = inputMappingConvertMode(3);
  anaSetFiltered(k, 300); go(200); EXPECT_EQ(ch(0), 100) << "a little out moves the place: the PC keeps it";
  anaSetFiltered(k, 900); go(2); int n = 0; while (ch(2) == -300 && n < 100) go(1), n++; printf("stick: let go after %d0 ms\n", n); const auto his = [&] { return std::max({ch(0), ch(1), ch(2), ch(3)}); };  /* (which channel it is goes by the radio's channel order) */ while (his() < 700 && n < 100) go(1), n++; printf("stick: roll is his after %d0 ms\n", n); EXPECT_LE(n, 12); EXPECT_GT(his(), 700) << "and it is the pilot's own";
  anaSetFiltered(k, 0); go(200); EXPECT_NE(ch(0), 100) << "and it does not come back"; take = 0; go(20); take = 2; go(20); EXPECT_EQ(ch(0), 100) << "but when asked anew"; }
TEST_F(Hover, NoSwitch) { set_up(0); int own = ch(0); go(50); EXPECT_EQ(ch(0), own); r = 100, pc = true, take = 2; go(60); EXPECT_EQ(ch(0), 100); take = 0; go(12); EXPECT_EQ(ch(0), own); }
// In real time, on a pseudo terminal in place of the USB cable: the other end is the PC's own program. What the drone and
// the pilot do comes in on one pipe, and what the radio sends out goes on another.
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <chrono>
#include <thread>
static int pty = -1;
static int pty_get(void *, uint8_t *b) { static const char *deaf = getenv("DEAF"); static auto t0 = std::chrono::steady_clock::now(); if (deaf && std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < atof(deaf)) { char x[256]; (void)!read(pty, x, sizeof x); return 0; } return read(pty, b, 1) == 1 ? 1 : 0; }
static std::string pty_out; static void pty_put(void *, uint8_t b) { pty_out += (char)b; }
TEST_F(Hover, Live) {
  const char *dir = getenv("HOVER_LIVE"); if (!dir) return;
  { MixData *m; updateMixCount(); insertMix(getMixCount(), 6); m = mixAddress(getMixCount() - 1); m->srcRaw = MIXSRC_FIRST_SWITCH + 2; }  // CH7 on SC
  set_up('B');
  int at[4] = {0, 1, 2, 3}; for (int k = 0; k < 4; k++) anaSetFiltered(k, 0); go(30); { int rest[4]; for (int j = 0; j < 4; j++) rest[j] = ch(j); for (int k = 0; k < 4; k++) { anaSetFiltered(k, 400); go(10); for (int j = 0; j < 4; j++) if (abs(ch(j) - rest[j]) > 200) at[j] = k; anaSetFiltered(k, 0); go(10); } printf("inputs of ch1-4: %d %d %d %d, at rest %d %d %d %d\n", at[0], at[1], at[2], at[3], rest[0], rest[1], rest[2], rest[3]); }
  pty = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK); grantpt(pty); unlockpt(pty); { termios t; tcgetattr(pty, &t); cfmakeraw(&t); tcsetattr(pty, TCSANOW, &t); }
  std::string d = dir; { FILE *f = fopen((d + "/port").c_str(), "w"); fprintf(f, "%s", ptsname(pty)); fclose(f); }
  luaSetGetSerialByte(nullptr, pty_get); luaSetSendCb(nullptr, pty_put);
  int in = open((d + "/in").c_str(), O_RDONLY | O_NONBLOCK), out = open((d + "/out").c_str(), O_RDWR);
  std::string buf; auto next = std::chrono::steady_clock::now();
  for (long i = 0; i < 100 * 90; i++) {
    next += std::chrono::milliseconds(10); std::this_thread::sleep_until(next);
    char b[4096]; ssize_t n; while ((n = read(in, b, sizeof b)) > 0) buf.append(b, n);
    for (size_t e; (e = buf.find('\n')) != std::string::npos; buf.erase(0, e + 1)) { int v[7]; const char *l = buf.c_str();
      if (sscanf(l, "S %d %d %d %d %d %d %d", v, v + 1, v + 2, v + 3, v + 4, v + 5, v + 6) == 7) { for (int k = 0; k < 4; k++) anaSetFiltered(at[k], v[k]); simuSetSwitch(0, v[4]); simuSetSwitch(2, v[5]); simuSetSwitch(1, v[6]); }
      if (sscanf(l, "T %d %d %d", v, v + 1, v + 2) == 3) tilt(v[0], v[1], v[2]);
      if (l[0] == 'Q') return; }
    g_tmr10ms = g_tmr10ms + 1; telemetryStreaming = 100; if (g_tmr10ms % 10 == 0) logicalSwitchesTimerTick(); evalMixes(1);
    if (g_tmr10ms % 5 == 0) { luaTask(false); if (!pty_out.empty()) { (void)!write(pty, pty_out.data(), pty_out.size()); pty_out.clear(); } }
    int m = snprintf(b, sizeof b, "O %d %d %d %d %d %d\n", channelOutputs[0], channelOutputs[1], channelOutputs[2], channelOutputs[3], channelOutputs[6], channelOutputs[7]); (void)!write(out, b, m);
  }
}
