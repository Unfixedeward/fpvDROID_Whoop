-- TNS|HoverWhoop|TNE
-- HoverWhoop: sets this model up for hovering by the PC, and takes that out again. It adds five logical switches, a line at
-- the end of channels 1 to 4 and one special function, all of which can be seen in the model, and changes nothing else.
local ID = {"HBt", "HTk", "HRo", "HPi", "HTh", "HYa"}
local page, note = "look", ""
local chosen, was = nil, {}
local letters = {"sa", "sb", "sc", "sd", "se", "sf", "sg", "sh"}

local function field(n)
  local f = getFieldInfo(n)
  return f and f.id or nil
end

local function ours(source)
  for _, n in ipairs(ID) do
    if source ~= 0 and field(n) == source then return true end
  end
  return false
end

local function sf_at()
  local free
  for i = 0, 63 do
    local f = model.getCustomFunction(i)
    if not f then break end
    if f.func == FUNC_PLAY_SCRIPT and f.name == "hover" then return i, true end
    if not free and f.switch == 0 and f.func == 0 then free = i end
  end
  return free, false
end

local function add_script()
  local at, there = sf_at()
  if there then return true end
  if not at then return false end
  model.setCustomFunction(at, {switch = getSwitchIndex("ON") or 1, func = FUNC_PLAY_SCRIPT, name = "hover", active = 1})
  return true
end

local function clear()
  for ch = 0, 3 do
    for i = model.getMixesCount(ch) - 1, 0, -1 do
      local m = model.getMix(ch, i)
      if m and (ours(m.source) or m.name == "HoverPC") then model.deleteMix(ch, i) end
    end
  end
  -- those that look at the sensors, and those that look at them
  local gone = {}
  for i = 0, 63 do
    local l = model.getLogicalSwitch(i)
    if l and l.func ~= 0 and (l.func == LS_FUNC_VPOS or l.func == LS_FUNC_ADIFFEGREATER) and ours(l.v1) then
      gone[getSwitchIndex("L" .. (i + 1))] = true
      model.setLogicalSwitch(i, {func = 0})
    end
  end
  for i = 0, 63 do
    local l = model.getLogicalSwitch(i)
    if l and l.func == LS_FUNC_AND and gone[math.abs(l.v1)] then model.setLogicalSwitch(i, {func = 0}) end
  end
end

local function free_switches(n)
  local t = {}
  for i = 63, 0, -1 do
    local l = model.getLogicalSwitch(i)
    if l and l.func == 0 then t[#t + 1] = i end
    if #t == n then return t end
  end
  return nil
end

-- used: what else that switch does already
local function used(letter)
  local id = field(letter)
  for ch = 0, 15 do
    for i = 0, model.getMixesCount(ch) - 1 do
      local m = model.getMix(ch, i)
      if m and m.source == id then return "CH" .. (ch + 1) end
    end
  end
  return nil
end

local function add_mixes()
  clear()
  local l = free_switches(5)
  if not l then return "No 5 free logical sw." end
  local function idx(k) return getSwitchIndex("L" .. (l[k] + 1)) end
  local on
  if chosen then
    local up = getSwitchIndex(string.upper(chosen) .. CHAR_UP)
    if not up then return "Unknown switch" end
    on = -up
  end
  model.setLogicalSwitch(l[1], {func = LS_FUNC_ADIFFEGREATER, v1 = field("HBt"), v2 = 1})
  -- (that has stood still for 0.2 s: nobody is there)
  model.setLogicalSwitch(l[2], {func = LS_FUNC_AND, v1 = -idx(1), v2 = -idx(1), delay = 2})
  model.setLogicalSwitch(l[3], {func = LS_FUNC_VPOS, v1 = field("HTk"), v2 = 0, ["and"] = -idx(2)})
  model.setLogicalSwitch(l[4], {func = LS_FUNC_AND, v1 = idx(3), v2 = on or idx(3)})
  model.setLogicalSwitch(l[5], {func = LS_FUNC_VPOS, v1 = field("HTk"), v2 = 1, ["and"] = idx(4)})
  local function line(ch, sensor, sw)
    model.insertMix(ch, model.getMixesCount(ch),
      {name = "HoverPC", source = field(sensor), weight = 100, switch = sw, multiplex = 2})
  end
  line(0, "HRo", idx(4))
  line(1, "HPi", idx(4))
  line(2, "HTh", idx(5))
  line(3, "HYa", idx(4))
  return nil
end

local function missing()
  local tilt = field("Ptch") and field("Roll") and field("Yaw")
  local link = true
  for _, n in ipairs(ID) do link = link and field(n) end
  return tilt, link
end

local function text(row, s, flags) lcd.drawText(1, row * 8 + 2, s, (flags or 0) + SMLSIZE) end

local function run(event)
  lcd.clear()
  lcd.drawText(1, 0, "HoverWhoop set-up", INVERS + SMLSIZE)
  local enter = event == EVT_VIRTUAL_ENTER
  if event == EVT_VIRTUAL_EXIT then return 1 end
  if page == "look" then
    local _, there = sf_at()
    local tilt, link = missing()
    if there and tilt and link then
      page = "switch"
    elseif there then
      text(1, "Now, with the drone on:")
      text(2, "1 Leave this (RTN)")
      text(3, "2 Model > Telemetry")
      text(4, "3 Discover new, wait 10 s")
      text(5, "4 Come back here")
      text(6, (tilt and "" or "No tilt yet. ") .. (link and "" or "No HBt yet."))
    else
      text(1, "Lets the PC hover this")
      text(2, "model over USB. You arm")
      text(3, "and take off; one switch")
      text(4, "or a stick gives it back.")
      text(6, "ENTER: add the script")
      if enter and not add_script() then page, note = "end", "No free special function" end
    end
  elseif page == "switch" then
    text(1, "Flip the switch that is")
    text(2, "to start the hover.")
    text(3, "Up = you fly.")
    for _, s in ipairs(letters) do
      local id = field(s)
      if id then
        local v = getValue(id)
        if was[s] ~= nil and was[s] ~= v then chosen = s end
        was[s] = v
      end
    end
    if chosen then
      local by = used(chosen)
      text(4, "Switch: " .. string.upper(chosen) .. (by and ("  used by " .. by .. "!") or "  free"), BOLD)
    else
      text(4, "Switch: none")
    end
    text(5, "ENTER: set up")
    text(6, "MDL: take it all out")
    if enter then
      page, note = "end", add_mixes() or "Done. Plug in the PC."
    elseif event == EVT_VIRTUAL_MENU then
      clear()
      local at, there = sf_at()
      if there then model.setCustomFunction(at, {switch = 0, func = 0}) end
      page, note = "end", "Taken out."
    end
  else
    text(2, note, BOLD)
    text(5, "RTN: leave")
  end
  return 0
end

return {run = run}
