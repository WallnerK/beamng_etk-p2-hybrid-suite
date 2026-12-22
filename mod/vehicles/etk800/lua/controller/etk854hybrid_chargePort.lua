-- ETK 854 ActiveHybrid - external charging at a charging station (charge port part)
-- Controller of the part etk854hybrid_chargeport_fender_L (slot etk854hybrid_chargeport of both
-- fuel tank / battery parts). Publishes a charging session for the cluster and the centre screen.
--
-- How the base game charges (0.40, read in the installed files):
--   freeroam  lua/ge/extensions/freeroam/gasStations.lua refuelCar(): every storage of a matching
--             energy type is set FULL in one step through the vehicle action
--             'setEnergyStorageEnergy' (storage.storedEnergy = maxEnergy,
--             lua/vehicle/extensions/gameplayInterfaceModules/interactEnergyStorage.lua).
--   career    lua/ge/extensions/career/modules/fuel.lua: ignition 0 at the start of the transaction,
--             the energy is integrated on the GE side and written to the vehicle in ONE step when the
--             tank is full or fueling stops (applyFuelData); the transaction is saved right after.
--   Nothing ever trickles into the vehicle, and no electrics flag says "charging". What vehicle Lua
--   can observe is a single-frame rise of mainBattery.storedEnergy far above anything the
--   powertrain can do (STEP_KJ / STEP_KW).
--
-- What this controller makes of it (only outside career, see below):
--   a rise while the car stands (ground speed < V_STILL) and is switched off (ignitionLevel < 2,
--   READY off) is a plug-in. The station's level becomes the session target, the battery is set back
--   to its level before the step and the difference (pending) is fed in at the car's own charge
--   power (on-board charger P_MAX_KW, constant-voltage taper above TAPER_SOC, HANDSHAKE_S of
--   connecting, first-order ramp RAMP_TAU_S). The energy is never more than the station added:
--     - ignition to READY (>= 2), rolling (>= V_FLUSH) or, with the arcade gearbox behaviour, a pedal
--       pressed (the base game switches READY on later in that frame, arcadeWake): the whole pending
--       energy is credited at once (flush), so the car always drives with exactly the energy the stock
--       game would give it
--       (the VCU never sees the held-back level with READY on: this controller runs early,
--       defaultOrder 5, and flushes in the same frame the ignition comes on)
--     - a new rise during the session (station again): the new station level is the target
--     - a fall far below the level (empty-tank action, a restored snapshot): that level wins, the
--       session ends without a flush (the absolute value set from outside is the truth)
--     - vehicle reset: the base game restores the spawn charge, the session is dropped
--     - a fault in this controller credits the pending energy (safe state)
--   Career: the transaction is saved right after the station writes the energy, so a held-back level
--   could end up in the save. The controller asks GE once per init / reset whether career is active
--   (career_career.isActive(), lua/ge/extensions/career/career.lua) and paces nothing until GE
--   answered "not career"; in career every rise is accepted unchanged (the stock refuel UI shows
--   the transaction there). No energy is created anywhere, there is no charge-by-key.
--
-- Channels (electrics.values, all numbers, written every frame while the part is fitted; a missing
-- channel = part not fitted):
--   etk854hybrid_extCharging      0 / 1   external charging in progress (connecting or charging)
--   etk854hybrid_extChargeKw      kW      power into the battery (the ramp-filtered model power)
--   etk854hybrid_extChargeEtaMin  min     time to the session target at the model power, 0 if none
--   etk854hybrid_extChargeState   0 idle | 1 connecting | 2 charging | 3 complete (until READY,
--                                 rolling, reset or a new session)
--   etk854hybrid_extChargeSoc     %       battery state of charge read from the storage (also with
--                                 the car off)
--   etk854hybrid_extChargeTgtPct  %       session target (station level), 0 when idle
-- jbeam options: storage ("mainBattery"), chargeKw (P_MAX_KW).

local M = {}
M.type = "auxiliary"
M.defaultOrder = 5 -- before the VCU: a flush on READY lands before anything reads the SOC

local U = require("controller/etk854hybrid/etk854hybrid_util")
local min, max, log, exp = math.min, math.max, math.log, math.exp

-- constants (reasons in plans/PLAN_LADEBUCHSE.md section 4)
local K = {
  P_MAX_KW = 7.2,      -- kW into the battery: 7.4 kW AC (230 V, 32 A, one phase) less charger losses
  TAPER_SOC = 0.90,    -- constant-voltage phase from here
  TAPER_FLOOR = 0.35,  -- power at 100 % as a share of P_MAX
  HANDSHAKE_S = 3.0,   -- connecting (pilot signal, contactors) before current flows
  RAMP_TAU_S = 2.0,    -- current ramp of the on-board charger
  STEP_KJ = 50,        -- a single-frame rise of at least this much energy ...
  STEP_KW = 600,       -- ... and of more than this power x dt is external (the e-machine peaks at
                       -- 200 kW, regen and charging stay far below; 50 kJ = 0.1 % SOC)
  V_STILL = 1.0,       -- m/s: career only starts fueling below 1 m/s (fuel.lua startFuelingTank)
  V_FLUSH = 1.0,       -- m/s: rolling ends the session
  DONE_J = 500,        -- J pending below which the session is complete
}

local CH = {
  on = "etk854hybrid_extCharging", kw = "etk854hybrid_extChargeKw", eta = "etk854hybrid_extChargeEtaMin",
  st = "etk854hybrid_extChargeState", soc = "etk854hybrid_extChargeSoc", tgt = "etk854hybrid_extChargeTgtPct"
}

local S = {
  name = "etk854hybrid_chargePort",
  storageName = "mainBattery",
  pMaxW = K.P_MAX_KW * 1000,
  bat = nil,          -- electricBattery storage
  armed = false,      -- E_last valid
  eLast = 0,          -- stored energy after this controller's last look / write [J]
  state = 0,          -- 0 idle, 1 connecting, 2 charging, 3 complete
  pending = 0,        -- J still owed from the station
  target = 0,         -- J session target (station level)
  tState = 0,         -- s in the current state
  pAct = 0,           -- W delivered (ramp)
  career = nil,       -- nil unknown (no pacing) | true | false (GE answer)
  queried = false,
  sessions = 0, flushes = 0, steps = 0, -- counters for getState / harness
}

local function readBattery()
  local st = energyStorage and energyStorage.getStorage and energyStorage.getStorage(S.storageName)
  if st and st.type == "electricBattery" and type(st.storedEnergy) == "number" and (st.energyCapacity or 0) > 0
    and st.setStoredEnergy then
    S.bat = st
  else
    S.bat = nil
  end
end

-- model charge power [W] at a state of charge (constant power, then a linear taper)
local function modelPower(soc)
  if soc < K.TAPER_SOC then
    return S.pMaxW
  end
  local f = (soc - K.TAPER_SOC) / (1 - K.TAPER_SOC)
  if f > 1 then f = 1 end
  return S.pMaxW * (1 - (1 - K.TAPER_FLOOR) * f)
end

-- seconds from soc0 to soc1 at the model power (closed form of the taper integral)
local function modelSeconds(soc0, soc1, capJ)
  if soc1 <= soc0 then return 0 end
  local t = 0
  local a = min(soc1, K.TAPER_SOC)
  if a > soc0 then
    t = t + (a - soc0) * capJ / S.pMaxW
  end
  local b = max(soc0, K.TAPER_SOC)
  if soc1 > b then
    local slope = S.pMaxW * (1 - K.TAPER_FLOOR) / (1 - K.TAPER_SOC) -- W per unit soc
    t = t + capJ / slope * log(modelPower(b) / modelPower(soc1))
  end
  return t
end

local function setState(s)
  if S.state ~= s then
    S.state = s
    S.tState = 0
  end
end

local function publish(soc)
  local ev = electrics.values
  local st = S.state
  local charging = (st == 1 or st == 2)
  ev[CH.on] = charging and 1 or 0
  ev[CH.kw] = charging and S.pAct * 0.001 or 0
  ev[CH.st] = st
  ev[CH.soc] = soc * 100
  if charging and S.bat then
    local capJ = S.bat.energyCapacity
    local socT = min(1, S.target / capJ)
    local sec = modelSeconds(soc, socT, capJ)
    if st == 1 then sec = sec + max(0, K.HANDSHAKE_S - S.tState) end
    ev[CH.eta] = sec / 60
    ev[CH.tgt] = socT * 100
  else
    ev[CH.eta] = 0
    ev[CH.tgt] = (st == 3 and S.bat) and min(100, S.target / S.bat.energyCapacity * 100) or 0
  end
end

-- credit everything still owed (READY, rolling, fault): the stock level, as if never paced
local function flush()
  local bat = S.bat
  if bat and S.pending > 0 then
    bat:setStoredEnergy(min(bat.energyCapacity, bat.storedEnergy + S.pending))
    S.flushes = S.flushes + 1
  end
  S.pending, S.pAct = 0, 0
  if bat then S.eLast = bat.storedEnergy end
  setState(0)
end

local function endSession()
  S.pending, S.pAct = 0, 0
  setState(0)
end

local function askCareer()
  S.queried = true
  if not (obj and obj.queueGameEngineLua and obj.getId) then return end
  -- GE: lua/ge/ge_utils.lua getObjectByID, vehicle :queueLuaCommand (core/vehicleBridge.lua);
  -- rawget: no extension is loaded by asking (common/extensions.lua lazy-loads only via extensions.x)
  local back = string.format("local c = controller.getController(%q) if c and c.setCareerActive then c.setCareerActive(", S.name)
  obj:queueGameEngineLua(string.format(
    "local v = getObjectByID(%d) if v then local cc = rawget(_G, 'career_career') "
      .. "local a = cc ~= nil and type(cc.isActive) == 'function' and cc.isActive() == true "
      .. "v:queueLuaCommand(%q .. tostring(a) .. ') end') end", obj:getId(), back))
end

-- Arcade gearbox behaviour: a pedal pressed with the ignition below 2 sets it to 2 later in THIS
-- frame (vehicleController handleArcadeIgniton, defaultOrder 500, after this controller), so the VCU
-- would see the held-back level with READY on for one frame. Treated as READY here.
-- (lua/vehicle/controller/vehicleController/vehicleController.lua:291-298, 459-460, M.gearboxBehavior)
local function arcadeWake(ev)
  local mc = controller and controller.mainController
  if not (mc and mc.gearboxBehavior == "arcade") then return false end
  local thr = ev.throttleOverride or (input and input.throttle) or 0
  local brk = ev.brakeOverride or (input and input.brake) or 0
  return (tonumber(thr) or 0) > 0 or (tonumber(brk) or 0) > 0
end

local function updateGFX(dt)
  if not S.bat then
    readBattery()
    if not S.bat then return end
  end
  if not S.queried then askCareer() end
  local bat = S.bat
  local capJ = bat.energyCapacity
  local e = bat.storedEnergy
  if not S.armed then
    S.armed, S.eLast = true, e
  end
  if dt <= 0 then
    publish(e / capJ)
    return
  end
  S.tState = S.tState + dt
  local ev = electrics.values
  local ign = ev.ignitionLevel or 0
  local v = max(math.abs(ev.airspeed or 0), math.abs(ev.wheelspeed or 0))
  local d = e - S.eLast
  local stepJ = max(K.STEP_KJ * 1000, K.STEP_KW * 1000 * dt)

  if d > stepJ then
    -- energy from outside: a charging station (or another external setter)
    S.steps = S.steps + 1
    if S.career == false and ign < 2 and v < K.V_STILL and not arcadeWake(ev) then
      if S.state ~= 1 and S.state ~= 2 then
        S.sessions = S.sessions + 1
        setState(1)
        S.pAct = 0
      end
      S.target = min(capJ, e)
      S.pending = S.target - S.eLast
      bat:setStoredEnergy(S.eLast) -- held back, fed in below at the car's charge power
      e = S.eLast
    else
      -- not a plug-in (career, READY on, rolling): accepted as the base game set it; the level set
      -- from outside is absolute, so anything still owed from a session is superseded by it
      if S.state ~= 0 then endSession() end
    end
  elseif d < -stepJ and (S.state == 1 or S.state == 2) then
    -- set far lower from outside: that level wins, nothing is credited
    endSession()
  end

  if S.state == 1 or S.state == 2 then
    if ign >= 2 or v >= K.V_FLUSH or S.career ~= false or arcadeWake(ev) then
      flush()
      e = bat.storedEnergy
    else
      local soc = e / capJ
      local pCmd = 0
      if S.state == 1 then
        if S.tState >= K.HANDSHAKE_S then setState(2) end
      end
      if S.state == 2 then pCmd = modelPower(soc) end
      S.pAct = S.pAct + (pCmd - S.pAct) * (1 - exp(-dt / K.RAMP_TAU_S))
      local inc = min(S.pending, S.pAct * dt, capJ - e)
      if inc > 0 then
        e = e + inc
        bat:setStoredEnergy(e)
        S.pending = S.pending - inc
      end
      if S.state == 2 and (S.pending <= K.DONE_J or e >= capJ) then
        -- rest below DONE_J (or capacity reached): credited, session complete
        if S.pending > 0 and e < capJ then
          e = min(capJ, e + S.pending)
          bat:setStoredEnergy(e)
        end
        S.pending, S.pAct = 0, 0
        setState(3)
      end
    end
  elseif S.state == 3 then
    if ign >= 2 or v >= K.V_FLUSH then setState(0) end
  end

  S.eLast = e
  publish(e / capJ)
end

local function zeroChannels()
  local ev = electrics.values
  ev[CH.on], ev[CH.kw], ev[CH.eta], ev[CH.st], ev[CH.tgt] = 0, 0, 0, 0, 0
end

-- fault: credit what is owed, publish idle
local function faultSafeState()
  if S.bat and S.pending > 0 then
    S.bat:setStoredEnergy(min(S.bat.energyCapacity, S.bat.storedEnergy + S.pending))
  end
  S.pending, S.pAct, S.state = 0, 0, 0
  zeroChannels()
end

local FG = U.faultGuard("etk854hybrid_chargePort", faultSafeState)

local function init(jbeamData)
  jbeamData = jbeamData or {}
  S.name = jbeamData.name or S.name
  S.storageName = jbeamData.storage or "mainBattery"
  local kw = tonumber(jbeamData.chargeKw)
  S.pMaxW = (kw and kw > 0.5 and kw < 400 and kw or K.P_MAX_KW) * 1000
  S.bat, S.armed, S.state, S.pending, S.target, S.tState, S.pAct = nil, false, 0, 0, 0, 0, 0
  S.career, S.queried = nil, false
  S.sessions, S.flushes, S.steps = 0, 0, 0
  FG.fault = false
  zeroChannels()
  electrics.values[CH.soc] = 0
end

-- energyStorage.reset() runs before controller.reset() (vehicle main.lua): the spawn charge is back
local function reset()
  S.pending, S.target, S.pAct, S.tState, S.state = 0, 0, 0, 0, 0
  S.armed = false
  S.bat = nil
  S.queried = false -- ask again (cheap; career state is only known per spawn)
  zeroChannels()
end

-- GE answer to askCareer()
local function setCareerActive(active)
  S.career = active == true
  if S.career and S.pending > 0 then flush() end
end

local function getState()
  return {
    state = S.state, pendingJ = S.pending, targetJ = S.target, pActW = S.pAct, career = S.career,
    sessions = S.sessions, flushes = S.flushes, steps = S.steps, fault = FG.fault, err = FG.err
  }
end

M.init = init
M.reset = FG.wrapReset("reset", reset)
M.updateGFX = FG.wrap("updateGFX", updateGFX)
M.setCareerActive = FG.wrap("setCareerActive", setCareerActive)
M.getState = getState
M.K = K -- read-only use (harness / plan)

return M
