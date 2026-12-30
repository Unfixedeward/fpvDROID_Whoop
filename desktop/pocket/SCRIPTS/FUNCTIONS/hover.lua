-- HoverWhoop: the link between the Pocket and the PC, over the USB cable. Runs by itself, as the set-up tool
-- (SCRIPTS/TOOLS/HoverWhoop.lua) has it called by a special function.
-- To the PC, some 20 times a second: where the sticks and switches are, what goes to the drone, and what the drone says.
-- From the PC: where it would have the sticks. They go into sensors of this script's own, and mixer lines that the set-up
-- made put those in place of the sticks, only while: the hover switch is on, the PC asks for it, and this script hears from
-- the PC. A PC that says nothing for 0.3 s, a cable pulled, a script that stops or the right stick pushed far out ends it.
local VERSION = 2
local SILENT = 30      -- 1/100 s without a word from the PC
local HAND = 700       -- so far out the right stick is the pilot's own hand, of 1024 (less only moves the place that is held)
local ID = 0x5F10      -- this script's sensors: from here on

local names = {"ail", "ele", "thr", "rud", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6", "ch7", "ch8", "ch9", "ch10", "ch11", "ch12"}
local tele = {"Ptch", "Roll", "Yaw", "RxBt", "RQly"}
local src, tsrc = {}, {}
local place, throttle, switch   -- the set-up's logical switches, and the switch chosen for it
local look, beat = 0, 0
local buf = ""
local heard, seq, take = -1000, 0, 0
local want = {0, 0, -1024, 0}
local blocked, was = false, false
local bytes, lines, told = 0, 0, 0   -- what has come from the PC, and whether that was said lately
local edge = getVersion()

local mrad = {1000, 1000, 1000}   -- of one of what each angle is in
local function field(n)
  local f = getFieldInfo(n)
  return f and f.id or false
end

-- What the set-up made, and which sensors there are: looked for again now and then, as they may come later
local function find()
  for i, n in ipairs(names) do src[i] = field(n) end
  for i, n in ipairs(tele) do
    local f = getFieldInfo(n)
    tsrc[i] = f and f.id or false
    if f and i < 4 then mrad[i] = f.unit == UNIT_DEGREE and 17.4533 or 1000 end
  end
  place, throttle, switch = nil, nil, nil
  local flag = field("HTk")
  if not flag then return end
  local asked
  for i = 0, 63 do
    local l = model.getLogicalSwitch(i)
    if l and l.func == LS_FUNC_VPOS and l.v1 == flag then
      if l.v2 == 0 then asked = getSwitchIndex("L" .. (i + 1)) else throttle = i end
    end
  end
  for i = 0, 63 do
    local l = model.getLogicalSwitch(i)
    if asked and l and l.func == LS_FUNC_AND and l.v1 == asked then
      place = i
      if l.v2 ~= asked then switch = math.abs(l.v2) end
    end
  end
  if switch then  -- the switch itself, of the position the mixer goes by: "sa" .. "se"
    switch = field("s" .. string.char(97 + math.floor((switch - 1) / 3)))
  end
end

local function check(s)
  local n = 0
  for i = 1, #s do n = (n + string.byte(s, i)) % 256 end
  return n
end

local function take_in(line)
  local body, sum = string.match(line, "^(H,.*),(%d+)$")
  if not body or tonumber(sum) ~= check(body) then return end
  local v = {}
  for x in string.gmatch(body, "(-?%d+)") do v[#v + 1] = tonumber(x) end
  if #v ~= 6 then return end
  for i = 3, 6 do
    if v[i] < -1024 or v[i] > 1024 then return end
  end
  heard, seq, take = getTime(), v[1], v[2]
  lines = (lines + 1) % 100000
  want[1], want[2], want[3], want[4] = v[3], v[4], v[5], v[6]
end

local function get(id) return id and getValue(id) or 0 end
-- The angles, in degrees and tenths: found by the radio itself they would be in steps of 0.6 degrees. Only where there are
-- none yet, and only while it discovers sensors, does this add any.
local ATTITUDE = 0x1E
local function finer()
  if getFieldInfo("Ptch") or getFieldInfo("Roll") or getFieldInfo("Yaw") then return end
  for i, n in ipairs({"Ptch", "Roll", "Yaw"}) do setTelemetryValue(ATTITUDE, 0, i - 1, 0, UNIT_DEGREE, 1, n) end
end

local function whole(v) return math.floor((type(v) == "number" and v or 0) + 0.5) end

local function run()
  local now = getTime()
  if look <= now then
    look = now + 300
    find()
  end
  if not tsrc[1] then finer() end
  -- all that has come in: the last whole line counts
  for _ = 1, 4 do
    local s = serialRead(64)
    if not s or #s == 0 then break end
    bytes = (bytes + #s) % 100000
    buf = buf .. s
  end
  while true do
    local at = string.find(buf, "\n", 1, true)
    if not at then break end
    take_in(string.sub(buf, 1, at - 1))
    buf = string.sub(buf, at + 1)
  end
  if #buf > 90 then buf = "" end

  local alive = now - heard < SILENT
  local asks = alive and take or 0
  local a, e = get(src[1]), get(src[2])
  -- the pilot's own hand on a stick, without asking the PC
  if asks == 0 then
    blocked = false
  elseif math.abs(a) > HAND or math.abs(e) > HAND then
    blocked = true
  end
  if blocked then asks = 0 end

  -- the mixer goes by this count: when it stands still, the sticks are the pilot's
  if alive then beat = 1 - beat end
  setTelemetryValue(ID, 0, 1, beat, 0, 0, "HBt")
  setTelemetryValue(ID + 1, 0, 1, asks, 0, 0, "HTk")
  setTelemetryValue(ID + 2, 0, 1, want[1], 0, 0, "HRo")
  setTelemetryValue(ID + 3, 0, 1, want[2], 0, 0, "HPi")
  setTelemetryValue(ID + 4, 0, 1, want[3], 0, 0, "HTh")
  setTelemetryValue(ID + 5, 0, 1, want[4], 0, 0, "HYa")

  local has = 0
  if place and getLogicalSwitchValue(place) then has = 1 end
  if has == 1 and throttle and getLogicalSwitchValue(throttle) then has = 2 end
  local on = has > 0
  if on ~= was then
    was = on
    playTone(on and 1200 or 600, on and 120 or 400, 0, PLAY_NOW)
    if not on then playHaptic(20, 0) end
  end

  -- (there is no table library on the Pocket)
  local s = "P," .. VERSION .. "," .. seq
  for i = 1, #names do s = s .. "," .. whole(get(src[i])) end
  local set = (place and 1 or 0) + (switch and 2 or 0) + (tsrc[1] and tsrc[2] and 4 or 0) + (field("HBt") and 8 or 0)
  s = s .. "," .. (switch and whole(get(switch)) or -1024) .. "," .. has .. "," .. set
  for i = 1, 3 do s = s .. "," .. whole(get(tsrc[i]) * mrad[i]) end
  s = s .. "," .. whole(get(tsrc[4]) * 100) .. "," .. whole(get(tsrc[5])) .. "," .. (getRSSI() > 0 and 1 or 0)
  serialWrite(s .. "," .. check(s) .. "\n")
  -- now and then: which EdgeTX this is, and whether the PC is heard at all
  told = told + 1
  if told >= 10 then
    told = 0
    s = "V," .. string.gsub(tostring(edge), "[^%w%.%-]", "") .. "," .. bytes .. "," .. lines
    serialWrite(s .. "," .. check(s) .. "\n")
  end
end

return {run = run, background = run}
