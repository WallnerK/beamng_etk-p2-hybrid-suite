-- ETK 854 ActiveHybrid - radial menu (quick access) entries for gamepad and wheel users
--
-- One folder "ETK 854" in the stock category Vehicle Features
-- (/root/playerVehicle/vehicleFeatures/), next to the stock DSC entry (driveModes) and the
-- AWD / 2WD switch (etk854hybrid_awdMode). Inside, at fixed ring positions (1 = left,
-- 3 = up, 5 = right, 7 = down, even numbers = diagonals):
--   3 up          Driving Experience   -> ECO PRO (1) / COMFORT (3) / SPORT (5)
--   2 upper left  EV Mode              -> MAX EV (1) / AUTO EV (3) / BATTERY CONTROL (5)
--   4 upper right Recuperation Level   -> OFF (1) / LOW (2) / MED (3) / HIGH (4)
--   1 left        Trailer Mode         toggle, only with a trailer-mode provider
--   5 right       Rear-Axle Steering   -> OFF (1) / ON + DSC (3) / ON NO DSC (5), only with the part
--   8 lower left  Offroad Level        toggle, only with the offroad level
--   6 lower right Hill Descent Control toggle, only with the HDC
-- Three-way and four-way selections are sub-menus with a direct choice, never a cycle: a
-- cycle from ECO PRO to COMFORT would pass through SPORT (ICE start, DTC, recuperation level).
-- The selected option is highlighted (stock colour of esc.lua / 4wd.lua), every folder and
-- toggle shows the current value as its description ("Current: ...").
--
-- Setters (read-only use of the other controllers' public API, as the key bindings and the
-- Actions app call them):
--   hybridControl.setDeMode / setEdriveMode / setRegenLevel
--   etk854hybrid_adaptiveSusp.toggleTrailerMode, else etk854hybrid_selfLeveling.toggleTrailerMode
--   etk854hybrid_selfLeveling.toggleOffroad
--   etk854hybrid_rearSteer.setMode("OFF" | "DSC" | "NODSC")
--   etk854hybrid_hdc.toggle()                                   (contract, see below)
-- State: the synchronous getters (hybridControl.getCtx / getRegenLevel, getTrailerMode,
-- getOffroad, rearSteer.getMode), because the menu reloads two vehicle frames after a
-- selection and the VCU's HUD channels run at 20 Hz; the channels are the fallback.
--
-- "Fitted" (an entry is shown only then; a missing channel = not fitted, as the Actions app):
--   trailer   etk854hybrid_trailerMode ~= nil and a provider with toggleTrailerMode
--   offroad   etk854hybrid_offroad is a string and selfLeveling.toggleOffroad exists
--   ras       etk854hybrid_rasSel is a string and rearSteer.setMode exists
--   hdc       etk854hybrid_hdc ~= nil and controller etk854hybrid_hdc has toggle()
--
-- HILL DESCENT CONTROL CONTRACT (the HDC controller is built separately):
--   controller name "etk854hybrid_hdc", public function M.toggle() (no argument): standby on
--   / off as the driver's HDC button; it should publish etk854hybrid_hdc at once (else the
--   reloaded menu shows the old state until the next reload).
--   etk854hybrid_hdc: 0 = off / not available, 1 = armed (standby), 2 = controlling
--   etk854hybrid_hdcSetKmh: set speed [km/h] only while it controls (2), else 0 (shown when > 0)
--
-- Per frame: nothing. This controller has no update hook and writes no electrics. The
-- generators run only when the radial menu opens, navigates or reloads (vehicle
-- core_quickAccess.requestItems), and only read.
--
-- Registration: once per vehicle load in initSecondStage (every controller is loaded by then).
-- The vehicle core_quickAccess keeps its menu tree over a vehicle reset; a reset re-runs init
-- and initSecondStage on the same module (no M.reset), so the module flag skips a second
-- registration, and each registration carries a uniqueID so addEntry would replace, not
-- append, in any case.
--
-- Software fault (a Lua error in this file's generator / selection code): latched by
-- etk854hybrid_util.faultGuard, one "ETK854 FAULT:" line; safe state = the ETK 854 entries
-- disappear from the radial menu (the stock entries stay: an error inside a generator would
-- otherwise abort the vehicle's whole requestItems). Keys, Actions app and centre-screen
-- panel are unaffected. A vehicle reset re-arms it (initSecondStage). An error inside another
-- controller's setter is caught separately (warning, the menu stays).

local M = {}

M.type = "auxiliary"
M.defaultOrder = 95 -- no per-frame hook: the order is irrelevant

local U = require("controller/etk854hybrid/etk854hybrid_util")

local FEATURES = "/root/playerVehicle/vehicleFeatures/"
local ROOT = FEATURES .. "etk854hybrid/"
local ACTIVE = "#ff6600" -- stock highlight of a selected / active entry (esc.lua, 4wd.lua)
local CURRENT = "ui.radialmenu2.currentValueColon" -- stock "Current: {{value}}"
local GEN_ID = "etk854hybrid_radialGen" -- uniqueID of every generator registration

local VCU = "hybridControl"
local LEV = "etk854hybrid_selfLeveling"
local SUSP = "etk854hybrid_adaptiveSusp"
local RAS = "etk854hybrid_rearSteer"
local HDC = "etk854hybrid_hdc"

local KMH_PER_MPH = 1.609344
local WARN_MAX = 5 -- warnings from other controllers' setters / getters per vehicle load

-- options: {key passed to the setter, label (Actions app / key binding names), icon, ring slot}
local GROUPS = {
  {id = "de", title = "Driving Experience", icon = "powerGauge03", slot = 3, ctl = VCU, fn = "setDeMode",
   opts = {{"ECO_PRO", "ECO PRO", "powerGauge01", 1}, {"COMFORT", "COMFORT", "powerGauge03", 3},
           {"SPORT", "SPORT", "powerGauge05", 5}}},
  {id = "ev", title = "EV Mode", icon = "charge", slot = 2, ctl = VCU, fn = "setEdriveMode",
   opts = {{"MAX_EDRIVE", "MAX EV", "charge", 1}, {"AUTO_EDRIVE", "AUTO EV", "charge", 3},
           {"BATTERY_CONTROL", "BATTERY CONTROL", "DCBattery", 5}}},
  {id = "rg", title = "Recuperation Level", icon = "charging", slot = 4, ctl = VCU, fn = "setRegenLevel",
   opts = {{"OFF", "OFF", "charging", 1}, {"LOW", "LOW", "charging", 2}, {"MED", "MED", "charging", 3},
           {"HIGH", "HIGH", "charging", 4}}},
  {id = "ras", title = "Rear-Axle Steering", icon = "axleRear", slot = 5, ctl = RAS, fn = "setMode",
   opts = {{"OFF", "OFF", "axleRear", 1}, {"DSC", "ON + DSC", "axleRear", 3}, {"NODSC", "ON NO DSC", "axleRear", 5}}}
}
local GROUP = {} -- id -> group

local TOGGLES = {
  {id = "trl", title = "Trailer Mode", icon = "smallTrailer", slot = 1, uid = "etk854hybrid_trailerMode"},
  {id = "ofr", title = "Offroad Level", icon = "carOffroadSide", slot = 8, uid = "etk854hybrid_offroad"},
  {id = "hdc", title = "Hill Descent Control", icon = "terrain", slot = 6, uid = "etk854hybrid_hdc"}
}
local OFR_TEXT = {OFF = "OFF", RAISING = "ON - RAISING", ON = "ON", SPEED = "ON - LOWERED FOR SPEED",
                  LOWERING = "OFF - LOWERING"}
local HDC_TEXT = {[0] = "OFF", [1] = "ON - STANDBY", [2] = "ON - ACTIVE"}

local st = {registered = false, warnN = 0}

local str, finNum = U.str, U.finNum

local function warn(msg)
  st.warnN = st.warnN + 1
  if st.warnN <= WARN_MAX then
    log("W", "etk854hybrid_radialMenu", msg)
  end
end

local function ctl(name)
  local c = controller.getController(name)
  if type(c) == "table" then
    return c
  end
  return nil
end

-- c[fn](arg) under pcall; ok, result (nil, nil when the function is missing)
local function try(c, fn, arg)
  local f = c and c[fn]
  if type(f) ~= "function" then
    return nil, nil
  end
  local ok, res = pcall(f, arg)
  if not ok then
    warn(string.format("%s.%s failed: %s", tostring(c.name), fn, tostring(res)))
    return false, nil
  end
  return true, res
end

local function desc(value)
  return {txt = CURRENT, context = {value = value}}
end

-- ------------------------------------------------------------------ state
-- trailer-mode provider as the key binding: the adaptive struts, else the self-leveling
local function trailerProvider()
  local c = ctl(SUSP)
  if c and type(c.toggleTrailerMode) == "function" then
    return c
  end
  c = ctl(LEV)
  if c and type(c.toggleTrailerMode) == "function" then
    return c
  end
  return nil
end

local function vcuCtx()
  local ok, ctx = try(ctl(VCU), "getCtx")
  if ok and type(ctx) == "table" then
    return ctx
  end
  return nil
end

-- current option key of a group
local function current(id)
  local ev = electrics.values
  if id == "de" then
    local ctx = vcuCtx()
    return str(ctx and ctx.deMode) or str(ev.etk854hybrid_deMode)
  elseif id == "ev" then
    local ctx = vcuCtx()
    return str(ctx and ctx.edriveMode) or str(ev.etk854hybrid_edriveMode)
  elseif id == "rg" then
    local ok, lvl = try(ctl(VCU), "getRegenLevel")
    return (ok and str(lvl)) or str(ev.etk854hybrid_regenLevel)
  elseif id == "ras" then
    local ok, sel = try(ctl(RAS), "getMode")
    return (ok and str(sel)) or str(ev.etk854hybrid_rasSel)
  end
  return nil
end

local function label(g, key)
  for i = 1, #g.opts do
    if g.opts[i][1] == key then
      return g.opts[i][2]
    end
  end
  return key or "--"
end

-- value shown on a group folder
local function groupValue(g)
  local key = current(g.id)
  if g.id == "de" and key == "SPORT" then
    local ctx = vcuCtx()
    if ctx and ctx.sportDrift then
      return "SPORT DRIFT"
    end
  elseif g.id == "ras" then
    -- DSC OFF disables the rear-axle steering; the selection is kept
    local dsc = str(electrics.values.etk854hybrid_dscMode)
    if dsc and dsc:upper() == "OFF" then
      return label(g, key) .. " (inactive, DSC OFF)"
    end
  end
  return label(g, key)
end

local function fitted(id)
  local ev = electrics.values
  if id == "de" or id == "ev" or id == "rg" then
    return ctl(VCU) ~= nil
  elseif id == "ras" then
    local c = ctl(RAS)
    return type(ev.etk854hybrid_rasSel) == "string" and c ~= nil and type(c.setMode) == "function"
  elseif id == "trl" then
    return ev.etk854hybrid_trailerMode ~= nil and trailerProvider() ~= nil
  elseif id == "ofr" then
    local c = ctl(LEV)
    return type(ev.etk854hybrid_offroad) == "string" and c ~= nil and type(c.toggleOffroad) == "function"
  elseif id == "hdc" then
    local c = ctl(HDC)
    return ev.etk854hybrid_hdc ~= nil and c ~= nil and type(c.toggle) == "function"
  end
  return false
end

-- toggles: on (highlight), value text
local function toggleState(id)
  local ev = electrics.values
  if id == "trl" then
    local ok, on = try(trailerProvider(), "getTrailerMode")
    if not ok then
      on = U.flag(ev.etk854hybrid_trailerMode)
    end
    on = on and true or false
    return on, on and "ON" or "OFF"
  elseif id == "ofr" then
    local s = (str(ev.etk854hybrid_offroad) or "OFF"):upper()
    local ok, armed = try(ctl(LEV), "getOffroad")
    if ok then
      armed = armed and true or false
    else
      armed = s == "ON" or s == "RAISING" or s == "SPEED"
    end
    return armed, OFR_TEXT[s] or s
  elseif id == "hdc" then
    local n = math.floor(finNum(ev.etk854hybrid_hdc, 0) + 0.5)
    local txt = HDC_TEXT[n] or tostring(n)
    local kmh = finNum(ev.etk854hybrid_hdcSetKmh, 0)
    if n >= 1 and kmh > 0 then
      local okU, unit = pcall(settings.getValue, "uiUnitLength")
      if okU and unit == "imperial" then
        txt = string.format("%s, %d mph", txt, math.floor(kmh / KMH_PER_MPH + 0.5))
      else
        txt = string.format("%s, %d km/h", txt, math.floor(kmh + 0.5))
      end
    end
    return n >= 1, txt
  end
  return false, "--"
end

-- ------------------------------------------------------------------ actions
local function choose(id, key)
  local g = GROUP[id]
  if not g then
    return
  end
  local ok = try(ctl(g.ctl), g.fn, key)
  if ok == nil then
    warn(string.format("%s.%s not available", g.ctl, g.fn))
  end
end

local function toggle(id)
  local ok
  if id == "trl" then
    ok = try(trailerProvider(), "toggleTrailerMode")
  elseif id == "ofr" then
    ok = try(ctl(LEV), "toggleOffroad")
  elseif id == "hdc" then
    ok = try(ctl(HDC), "toggle")
  end
  if ok == nil then
    warn("toggle " .. tostring(id) .. ": function not available")
  end
end

-- ------------------------------------------------------------------ generators
-- vehicle features: the folder
local function genFeatures(entries)
  if not ctl(VCU) then
    return
  end
  local de = groupValue(GROUP.de)
  local ev = groupValue(GROUP.ev)
  entries[#entries + 1] = {title = "ETK 854", icon = "drivetrainGeneric", ["goto"] = ROOT,
                           uniqueID = "etk854hybrid_radial", desc = desc(de .. " / " .. ev)}
end

-- the folder: group folders and toggles at fixed ring positions
local function genRoot(entries)
  for i = 1, #GROUPS do
    local g = GROUPS[i]
    if fitted(g.id) then
      entries[#entries + 1] = {title = g.title, icon = g.icon, startSlot = g.slot, ["goto"] = g.level,
                               uniqueID = g.uid, desc = desc(groupValue(g))}
    end
  end
  for i = 1, #TOGGLES do
    local t = TOGGLES[i]
    if fitted(t.id) then
      local on, txt = toggleState(t.id)
      local e = {title = t.title, icon = t.icon, startSlot = t.slot, uniqueID = t.uid, desc = desc(txt),
                 onSelect = t.onSelect}
      if on then
        e.color = ACTIVE
      end
      entries[#entries + 1] = e
    end
  end
end

-- one group's sub-menu: its options, the current one highlighted
local function genGroup(g, entries)
  if not fitted(g.id) then
    return
  end
  local cur = current(g.id)
  local value = groupValue(g)
  for i = 1, #g.opts do
    local o = g.opts[i]
    local e = {title = o[2], icon = o[3], startSlot = o[4], uniqueID = g.uid .. "_" .. o[1],
               originalActionInfo = g.origin, desc = desc(value), onSelect = g.onSelect[i]}
    if cur == o[1] then
      e.color = ACTIVE
    end
    entries[#entries + 1] = e
  end
end

local function faultSafeState()
  -- nothing to undo: the wrapped generators return at once while latched, the entries vanish
end

local FG = U.faultGuard("etk854hybrid_radialMenu", faultSafeState)

local SELECT = FG.wrap("onSelect", choose)
local TOGGLE = FG.wrap("onSelect", toggle)

-- built once at file load: no closure is created per menu opening
for i = 1, #GROUPS do
  local g = GROUPS[i]
  GROUP[g.id] = g
  g.level = ROOT .. g.id .. "/"
  g.uid = "etk854hybrid_" .. g.id
  -- recent actions record the group folder (as the stock headlight sub-menu)
  g.origin = {level = ROOT, uniqueID = g.uid}
  g.onSelect = {}
  for k = 1, #g.opts do
    local id, key = g.id, g.opts[k][1]
    g.onSelect[k] = function()
      SELECT(id, key)
      return {"reload"}
    end
  end
  g.gen = FG.wrap("generator", function(entries)
    genGroup(g, entries)
  end)
end
for i = 1, #TOGGLES do
  local id = TOGGLES[i].id
  TOGGLES[i].onSelect = function()
    TOGGLE(id)
    return {"reload"}
  end
end
local GEN_FEATURES = FG.wrap("generator", genFeatures)
local GEN_ROOT = FG.wrap("generator", genRoot)

local function register()
  if st.registered then
    return
  end
  local qa = core_quickAccess
  if type(qa) ~= "table" or type(qa.addEntry) ~= "function" then
    return
  end
  if not ctl(VCU) then
    return -- nothing to offer (the VCU part declares this controller, so not expected)
  end
  st.registered = true
  qa.addEntry({level = FEATURES, uniqueID = GEN_ID, generator = GEN_FEATURES})
  qa.addEntry({level = ROOT, uniqueID = GEN_ID, generator = GEN_ROOT})
  for i = 1, #GROUPS do
    local g = GROUPS[i]
    -- the rear-axle steering sub-menu only with the part (no empty level in the tree)
    if g.ctl == VCU or ctl(g.ctl) then
      qa.addEntry({level = g.level, uniqueID = GEN_ID, generator = g.gen})
    end
  end
end

local function init(jbeamData)
end

local function initSecondStage(jbeamData)
  register()
end

-- offline harness / QA: the entries this controller adds to one menu level (a fresh list)
local function buildEntries(level)
  local out = {}
  if level == FEATURES then
    GEN_FEATURES(out)
  elseif level == ROOT then
    GEN_ROOT(out)
  else
    for i = 1, #GROUPS do
      if GROUPS[i].level == level then
        GROUPS[i].gen(out)
      end
    end
  end
  return out
end

local function getState()
  return {registered = st.registered, fault = FG.fault, faultHook = FG.hook, faultErr = FG.err,
          warnings = st.warnN, root = ROOT}
end

M.init = init
M.initSecondStage = FG.wrapReset("initSecondStage", initSecondStage)

M.buildEntries = buildEntries
M.getState = getState

return M
