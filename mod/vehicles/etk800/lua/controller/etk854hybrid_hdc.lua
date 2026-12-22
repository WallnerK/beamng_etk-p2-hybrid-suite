-- ETK 854 ActiveHybrid - hill descent control button (controller "etk854hybrid_hdc")
--
-- The driver's HDC switch. The control itself runs in the VCU module
-- controller/etk854hybrid/etk854hybrid_hillDescent.lua (hybridControl), which reads this switch
-- every frame through M.poll(levelOn, levelFault). The HDC exists only with the offroad level
-- (etk854hybrid_offroad is a string, etk854hybrid_selfLeveling with offroadLift > 0); on every
-- other car this controller does nothing and publishes nothing.
--
-- Switch: ON by default; the driver may switch it off (action etk854hybrid_toggleHdc, key Alt+I;
-- Actions app cell HDC; radial menu "Hill Descent Control"). A driver's OFF holds until the driver
-- switches the HDC on again or switches the offroad level off and on (rising edge of the level).
-- No such edge: the automatic lowering above 140 km/h and raising below 120 km/h (the level stays
-- armed: SPEED -> RAISING -> ON), a missing channel, wheels off the ground, ignition off, a vehicle
-- reset (this module is not re-required, init does not touch it). When the level went off without
-- the driver (suspension fault; a reload, after which it starts OFF), the next switch-on of the
-- level keeps the OFF too (S.keep). Reload: serialize / deserialize as the VCU's mode memory, only
-- into the same partConfigFilename.
--
-- Public API (radial menu contract, etk854hybrid_radialMenu.lua):
--   M.toggle()        standby on / off as the HDC button; publishes etk854hybrid_hdc (0 / 1; the
--                     VCU module sets 2 while it controls) and etk854hybrid_hdcOff at once. With
--                     the offroad level off: a hint, no change.
--   M.setEnabled(b)   switch on / off (QA, scripts); returns the switch
--   M.isEnabled()     the switch
--   M.poll(levelOn, levelFault)   VCU module, every frame: rising edge of the offroad level arms
--                     the switch (see above); returns the switch (no allocation)
-- Per frame: nothing (no update hook). Engine-called hooks under the shared fault guard
-- (etk854hybrid_util.faultGuard): a fault in (de)serialize logs one "ETK854 FAULT:" line and
-- keeps the switch ON (safe state: the default).

local M = {}

M.type = "auxiliary"
M.defaultOrder = 95 -- no per-frame hook: the order is irrelevant

local U = require("controller/etk854hybrid/etk854hybrid_util")

local MSG = "vehicle.etk854hybrid.hdc"

-- survives a vehicle reset (the module table is kept, init leaves it alone)
-- keep: the level went off without the driver while the HDC was switched off
local S = { sw = true, prevOn = false, keep = false }

local function offroadState()
  local o = electrics.values.etk854hybrid_offroad
  return type(o) == "string" and o or nil
end

local function levelIsOn(o)
  return o == "ON" or o == "RAISING" or o == "SPEED"
end

local function vcuFault()
  local h = controller.getController("hybridControl")
  local c = h and h.getCtx and h.getCtx()
  return c ~= nil and type(c.moduleFault) == "table" and c.moduleFault.hdc == true
end

local function cfgName()
  return v and v.config and v.config.partConfigFilename or nil
end

function M.poll(levelOn, levelFault)
  if levelOn then
    if not S.prevOn and not S.keep then S.sw = true end
    S.keep = false
  elseif S.prevOn and levelFault then
    S.keep = not S.sw
  end
  S.prevOn = levelOn and true or false
  return S.sw
end

-- the state the VCU module will publish next frame, as far as the switch decides it
local function publishNow()
  local ev = electrics.values
  if ev.etk854hybrid_hdc == nil then return end
  local lvl = levelIsOn(offroadState())
  if S.sw and lvl and not vcuFault() then
    if ev.etk854hybrid_hdc == 0 then ev.etk854hybrid_hdc = 1 end
  else
    ev.etk854hybrid_hdc, ev.etk854hybrid_hdcSetKmh = 0, 0
  end
  ev.etk854hybrid_hdcOff = (lvl and not S.sw) and 1 or 0
end

function M.setEnabled(b)
  S.sw = b and true or false
  publishNow()
  return S.sw
end

function M.toggle()
  local o = offroadState()
  if not o then
    guihooks.message("Hill Descent Control needs the offroad level", 4, MSG)
    return false
  end
  if vcuFault() then
    guihooks.message("Hill Descent Control unavailable - system fault", 4, MSG)
    return false
  end
  if not levelIsOn(o) then
    guihooks.message("Hill Descent Control: switch the offroad level on first", 4, MSG)
    return S.sw
  end
  M.setEnabled(not S.sw)
  guihooks.message(S.sw and "Hill Descent Control ON" or "Hill Descent Control OFF", 3, MSG)
  return S.sw
end

function M.isEnabled()
  return S.sw
end

function M.getState()
  return {enabled = S.sw, levelWasOn = S.prevOn, keepOff = S.keep}
end

local function init(jbeamData)
  -- nothing: the switch survives the re-init on a vehicle reset
end

local function serializeData()
  return {v = 1, sw = S.sw, prevOn = S.prevOn, keep = S.keep, cfg = cfgName()}
end

local function deserializeData(d)
  if type(d) ~= "table" or d.v ~= 1 or type(d.sw) ~= "boolean" then return end
  if d.cfg ~= cfgName() then return end
  S.sw = d.sw
  -- the level starts OFF after a reload: an OFF chosen with the level on holds over its next
  -- switch-on (a level that comes back on by itself is no driver's edge either)
  S.prevOn = false
  S.keep = not d.sw and (d.prevOn == true or d.keep == true)
end

local FG = U.faultGuard("etk854hybrid_hdc", function()
  S.sw, S.prevOn, S.keep = true, false, false
end)
local out = {}
local ser = FG.wrap("serialize", function() out.d = serializeData() end)

M.init = init
-- a vehicle reset re-arms the guard (nothing else to do there)
M.initSecondStage = FG.wrapReset("initSecondStage", function() end)
M.serialize = function()
  out.d = nil
  ser()
  return out.d
end
M.deserialize = FG.wrap("deserialize", deserializeData)

return M
