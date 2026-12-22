-- ETK 854 ActiveHybrid - centre screen data feed (energy flow + trailer page + offroad page +
-- charging card)
-- Controller of the part etk854hybrid_navi_energyflow. The web view belongs to the
-- stock beamNavigator "etk800_navi"; the part only re-targets its options to our
-- page (top-level jbeam section merged over the controller row; the page stubs
-- map.updateData / map.setData). This controller streams the state while a player
-- is seated: queueWebViewStreamJS(tag, "etk854hybridFlow", "etk854hybridUpdate(<json>)").
-- Range, consumption and on-board computer come from the cluster module's
-- getEnergyInfo() so both screens agree; without the cluster part the module is
-- required and driven from here (resolved on the first update, once every
-- controller is initialised).
-- jbeam options: screenTag (default "@etk800_screen"), rateHz (15, 1..60).
--
-- Payload (short keys, all optional on the page):
--   hybrid   soc tgt ph de dr ed ev ice k0 ies on sail awd awdNm trl lvl
--            boost evAv rl op dsc amb spd ign fuel
--   energy   rng cons iceMax
--   obc      fl fi fh fm ("l100" | "lh" | "ev") fa tk (-1 = unknown)
--   trailer  tsa (nil without the hitch controller: page stays on the energy flow)
--            tsSt tsK tsL tsSw tsFx (N, + = pull)
--            tsTg (kg, signed) tsTs tsM (-1 = learning) tsMq tsLp tsVr tsRs trA
--            rsSel rsMd rsSt lvlMm
--   offroad  only while etk854hybrid_offroad exists (offroad level fitted; on every other
--            car this block is one electrics lookup per payload and the keys are absent):
--            orf (level state) orfMm (body lift mm) pit rol (pitch / roll deg, + = nose up /
--            right side down, low-pass OR.tauTilt) sfa (front road-wheel angle deg, + = right,
--            nil without the DSC sensor set) sra (rear-axle steering angle deg, nil without the
--            part) tqF tqR (transfer-case output torque front / rear Nm, low-pass OR.tauTq) cl
--            (centre-coupling minimum lock 0..1, awdMode) dlP dl dh (rear lock preset / lock /
--            slip hold) hdc hdcK (hill descent state 0|1|2 + set speed km/h while it
--            controls, else 0; when published).
--            A Lua error in this block latches (one "ETK854 FAULT:" line, keys removed, the page
--            falls back to the energy / trailer page) until the next vehicle reset.
--   charge   only while etk854hybrid_extChargeState is 1..3 (charge port part, controller
--            etk854hybrid_chargePort: connecting / charging / complete): xc (state) xKw (kW into
--            the battery) xEta (minutes to the target) xSoc (battery %, read from the storage, also
--            with the car off) xTgt (session target %); 0.1 resolution, xEta rounded up and xSoc
--            rounded down (upTenth / downTenth), so that the page's whole minutes / percent are
--            the cluster's, which reads the raw channels. Absent otherwise (one electrics
--            lookup per payload), so the page is exactly the one without the part.
--   units    uL uT uC uV uW: game UI units, re-read every UNIT_REFRESH_S and on the frame
--            after settingsChanged, as the cluster module does
--            (tongue load / mass follow uW; distance, speed, force follow uL)

local M = {}
M.type = "auxiliary"

local GAUGE_MODULE = "gauges/customModules/etk854hybrid_gaugeData"

local st = {
  tag = "@etk800_screen",
  interval = 1 / 15,
  timer = 0,
  energy = nil, -- module providing getEnergyInfo()
  ownEnergy = false, -- driven from here
  resolved = false,
  payload = {},
  unitTimer = 0,
  unitLength = "metric",
  unitTemp = "c",
  unitCons = "metric",
  unitVol = "l",
  unitWeight = "kg"
}

local UNIT_REFRESH_S = 2

local function readUnits()
  if settings and settings.getValue then
    st.unitLength = settings.getValue("uiUnitLength") or "metric"
    st.unitTemp = settings.getValue("uiUnitTemperature") or "c"
    st.unitCons = settings.getValue("uiUnitConsumptionRate") or "metric"
    st.unitVol = settings.getValue("uiUnitVolume") or "l"
    st.unitWeight = settings.getValue("uiUnitWeight") or "kg"
  end
end

local function resolveEnergySource()
  st.resolved = true
  local c = controller.getController(GAUGE_MODULE)
  if c and c.getEnergyInfo then
    st.energy, st.ownEnergy = c, false
    return
  end
  local ok, mod = pcall(require, "controller/" .. GAUGE_MODULE)
  if ok and type(mod) == "table" and mod.getEnergyInfo and mod.init then
    mod.init({})
    st.energy, st.ownEnergy = mod, true
  else
    st.energy, st.ownEnergy = nil, false
  end
end

local U = require("controller/etk854hybrid/etk854hybrid_util")
local str = U.str -- non-empty string, else nil

-- ------------------------------------------------------------ offroad page
-- Base game (0.40): obj:getDirectionVectorXYZ / getDirectionVectorUpXYZ (world unit vectors,
-- z up; controller/drivingDynamics/sensors/virtualSensors.lua), CMU.vehicleData.frontWheelAngle
-- (rad, steering-input sign; sensors/vehicleData.lua), splitShaft primary / secondary output
-- torque (powertrain/splitShaft.lua; the front is the secondary output, as in awdMode).
local OR = {
  tauTilt = 0.5, -- s: inclinometer damping, keeps the body's 1-2 Hz pitch / roll on bumps out
  tauSteer = 0.15, -- s: front wheel angle (node-geometry jitter only)
  tauTq = 0.25, -- s: torque split (driveline shuffle)
  gapS = 0.5, -- s without a payload (not seated, hitch): restart from the raw values
  inPayload = false, live = false, resolved = false,
  cmu = nil, ss = nil,
  pit = 0, rol = 0, sfa = 0, tqF = 0, tqR = 0
}
local DEG = 180 / math.pi

local function fin0(x)
  x = tonumber(x)
  if x == nil or x ~= x or x == math.huge or x == -math.huge then
    return 0
  end
  return x
end

-- 0.1 resolution, no string formatting (fewer JSON bytes, no allocation)
local function r1(x)
  return math.floor(x * 10 + 0.5) / 10
end

-- charging card: 0.1 steps that keep what the page makes of the raw value (the cluster uses the raw
-- channels): minutes rounded up, below 1 min stays below 1; percent rounded down (+1e-6 as both pages)
local function upTenth(x)
  local y = math.ceil(x * 10) / 10
  return (x < 1 and y >= 1) and 0.9 or y
end

local function downTenth(x)
  return math.floor((x + 1e-6) * 10) / 10
end

local function clearOffroad(p)
  OR.inPayload, OR.live = false, false
  p.orf, p.orfMm, p.pit, p.rol, p.sfa, p.sra, p.tqF, p.tqR = nil, nil, nil, nil, nil, nil, nil, nil
  p.cl, p.dlP, p.dl, p.dh, p.hdc, p.hdcK = nil, nil, nil, nil, nil, nil
end

-- resolved on the first payload with the level (every controller and device initialised)
local function resolveOffroad()
  OR.resolved = true
  local list = controller.getControllersByType("drivingDynamics/CMU")
  OR.cmu = type(list) == "table" and list[1] or nil
  local ss = powertrain.getDevice("transfercase")
  if not ss then
    local ds = powertrain.getDevicesByType("splitShaft")
    ss = type(ds) == "table" and ds[1] or nil
  end
  OR.ss = ss
end

local function offroadPayload(p, ev, dt)
  if not OR.resolved then
    resolveOffroad()
  end
  OR.inPayload = true
  -- orientation: pitch from the forward vector, roll = right vector (forward x up) vs up
  local fx, fy, fz = obj:getDirectionVectorXYZ()
  local ux, uy, uz = obj:getDirectionVectorUpXYZ()
  local pit = fin0(math.atan2(fz, math.sqrt(fx * fx + fy * fy)) * DEG)
  local rol = fin0(math.atan2(-(fx * uy - fy * ux), uz) * DEG)
  local vd = OR.cmu and OR.cmu.vehicleData
  local hasSf = type(vd) == "table" and vd.isActive == true
  local sfa = hasSf and fin0(vd.frontWheelAngle) * DEG or 0
  local ss = OR.ss
  local tF = ss and fin0(ss[ss.secondaryOutputTorqueName or "outputTorque2"]) or 0
  local tR = ss and fin0(ss[ss.primaryOutputTorqueName or "outputTorque1"]) or 0
  if not OR.live or dt > OR.gapS then
    OR.pit, OR.rol, OR.sfa, OR.tqF, OR.tqR = pit, rol, sfa, tF, tR
    OR.live = true
  else
    OR.pit = OR.pit + (pit - OR.pit) * dt / (OR.tauTilt + dt)
    OR.rol = OR.rol + (rol - OR.rol) * dt / (OR.tauTilt + dt)
    OR.sfa = OR.sfa + (sfa - OR.sfa) * dt / (OR.tauSteer + dt)
    OR.tqF = OR.tqF + (tF - OR.tqF) * dt / (OR.tauTq + dt)
    OR.tqR = OR.tqR + (tR - OR.tqR) * dt / (OR.tauTq + dt)
  end
  p.orf = str(ev.etk854hybrid_offroad)
  p.orfMm = ev.etk854hybrid_offroadLiftMm
  p.pit, p.rol = r1(OR.pit), r1(OR.rol)
  p.sfa = hasSf and r1(OR.sfa) or nil
  p.sra = ev.etk854hybrid_rasAngleDeg
  p.tqF = ss and math.floor(OR.tqF + 0.5) or nil
  p.tqR = ss and math.floor(OR.tqR + 0.5) or nil
  p.cl = ev.etk854hybrid_awdCentreLock
  p.dlP = str(ev.etk854hybrid_diffPreset)
  p.dl = ev.etk854hybrid_diffLock
  p.dh = ev.etk854hybrid_diffHold
  p.hdc = ev.etk854hybrid_hdc
  p.hdcK = ev.etk854hybrid_hdcSetKmh
end

-- fault: the page gets no offroad keys (falls back to the energy / trailer page)
local OFG = U.faultGuard("etk854hybrid_screenData", function()
  clearOffroad(st.payload)
end)
local offroadGuarded = OFG.wrap("offroadPayload", offroadPayload)

local function buildPayload(dt)
  local ev = electrics.values
  local p = st.payload
  p.soc = ev.etk854hybrid_batterySoc
  p.tgt = ev.etk854hybrid_targetSoc
  p.ph = str(ev.etk854hybrid_phase)
  p.de = str(ev.etk854hybrid_deMode)
  p.dr = ev.etk854hybrid_sportDrift
  p.ed = str(ev.etk854hybrid_edriveMode)
  p.ev = ev.etk854hybrid_evPower
  p.ice = ev.etk854hybrid_icePower
  p.k0 = ev.etk854hybrid_k0ClutchRatio
  p.ies = str(ev.etk854hybrid_iceEngageState)
  p.on = ev.etk854hybrid_iceState
  p.sail = ev.etk854hybrid_sailActive
  p.awd = str(ev.etk854hybrid_awdMode)
  p.awdNm = ev.etk854hybrid_awdFrontTqNm
  p.trl = ev.etk854hybrid_trailerMode
  p.lvl = str(ev.etk854hybrid_levelState)
  p.boost = ev.etk854hybrid_boostStage
  p.evAv = ev.etk854hybrid_evAvailable
  p.rl = str(ev.etk854hybrid_regenLevel)
  p.op = ev.etk854hybrid_onePedalHold
  p.dsc = str(ev.etk854hybrid_dscMode)
  p.amb = ev.etk854hybrid_ambientC
  p.spd = (ev.wheelspeed or 0) * 3.6
  p.ign = ev.ignitionLevel
  p.fuel = ev.fuel
  p.uL = st.unitLength
  p.uT = st.unitTemp
  p.uC = st.unitCons
  p.uV = st.unitVol
  p.uW = st.unitWeight
  -- trailer page
  p.tsa = str(ev.etk854hybrid_tsaState)
  p.tsSt = ev.etk854hybrid_tsaStage
  p.tsK = ev.etk854hybrid_tsaCorner
  p.tsL = ev.etk854hybrid_tsaLamp
  p.tsSw = ev.etk854hybrid_tsaSwayIdx
  p.tsFx = ev.etk854hybrid_tsaDrawbarN
  p.tsTg = ev.etk854hybrid_tsaTongueKg
  p.tsTs = str(ev.etk854hybrid_tsaTongueState)
  p.tsM = ev.etk854hybrid_tsaMassKg
  p.tsMq = ev.etk854hybrid_tsaMassQ
  p.tsLp = str(ev.etk854hybrid_tsaLoadPin)
  p.tsVr = ev.etk854hybrid_tsaVRecKmh
  p.tsRs = ev.etk854hybrid_tsaReduceSpeed
  local ta, tf = ev.etk854hybrid_trailerAttached, ev.etk854hybrid_tsaFlags
  p.trA = (ta == 1 or ta == true or (type(tf) == "number" and tf % 2 == 1)) and 1 or 0
  p.rsSel = str(ev.etk854hybrid_rasSel)
  p.rsMd = str(ev.etk854hybrid_rasMode)
  p.rsSt = str(ev.etk854hybrid_rasState)
  p.lvlMm = ev.etk854hybrid_levelOffsetMm
  -- offroad page: one lookup on cars without the offroad level
  if ev.etk854hybrid_offroad ~= nil and not OFG.fault then
    offroadGuarded(p, ev, dt)
  elseif OR.inPayload then
    clearOffroad(p)
  end
  -- charging card: only while a charging session runs or is complete (charge port part fitted);
  -- otherwise one electrics lookup and the keys are absent
  local xc = ev.etk854hybrid_extChargeState
  if xc ~= nil and xc ~= 0 then
    p.xc = xc
    p.xKw = r1(fin0(ev.etk854hybrid_extChargeKw))
    p.xEta = upTenth(fin0(ev.etk854hybrid_extChargeEtaMin))
    p.xSoc = downTenth(fin0(ev.etk854hybrid_extChargeSoc))
    p.xTgt = r1(fin0(ev.etk854hybrid_extChargeTgtPct))
  elseif p.xc ~= nil then
    p.xc, p.xKw, p.xEta, p.xSoc, p.xTgt = nil, nil, nil, nil, nil
  end
  local e = st.energy and st.energy.getEnergyInfo and st.energy.getEnergyInfo()
  if e then
    p.rng = e.rangeKm
    p.cons = e.consKwh
    p.iceMax = e.iceKw
    p.fl = e.fuelL
    p.fi = e.instL100
    p.fh = e.instLh
    p.fm = e.instMode
    p.fa = e.avgL100
    p.tk = e.tripKm
  end
  return p
end

local function init(jbeamData)
  jbeamData = jbeamData or {}
  st.tag = jbeamData.screenTag or st.tag
  local hz = tonumber(jbeamData.rateHz) or 15
  if hz < 1 then
    hz = 1
  elseif hz > 60 then
    hz = 60
  end
  st.interval = 1 / hz
  st.timer = 0
  st.resolved = false
  st.unitTimer = 0
  OFG.fault = false
  OR.resolved, OR.live = false, false
  readUnits()
end

local function reset()
  st.timer = 0
  -- offroad block: re-armed after a fault, devices / sensors looked up again, filters restart
  OFG.fault = false
  OR.resolved, OR.live = false, false
  if st.ownEnergy and st.energy and st.energy.reset then
    st.energy.reset()
  end
end

local function updateGFX(dt)
  if not st.resolved then
    resolveEnergySource()
  end
  if st.ownEnergy and st.energy then
    st.energy.updateGFX(dt)
  end
  st.unitTimer = st.unitTimer + dt
  if st.unitTimer >= UNIT_REFRESH_S then
    st.unitTimer = 0
    readUnits()
  end
  st.timer = st.timer + dt
  if st.timer < st.interval or not playerInfo.anyPlayerSeated then
    return
  end
  local dtp = st.timer -- time since the last payload (offroad filters)
  st.timer = 0
  obj:queueWebViewStreamJS(st.tag, "etk854hybridFlow", "etk854hybridUpdate(" .. jsonEncode(buildPayload(dtp)) .. ")")
end

-- vehicle main.lua onSettingsChanged -> controller.settingsChanged(): re-read on the next frame
local function settingsChanged()
  st.unitTimer = UNIT_REFRESH_S
end

M.init = init
M.reset = reset
M.updateGFX = updateGFX
M.settingsChanged = settingsChanged

return M
