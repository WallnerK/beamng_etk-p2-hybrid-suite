-- etk854hybrid_hillDescent.lua - ETK 854 ActiveHybrid - hill descent control (HDC)
--
-- Offroad level on (etk854hybrid_offroad ON / RAISING / SPEED, etk854hybrid_selfLeveling) and the
-- HDC switch on (controller etk854hybrid_hdc, the driver's button: armed automatically when the
-- offroad level is switched on, the driver may switch it off, key Alt+I): on a descent below 35 km/h with
-- both pedals released the car holds a crawl speed - recuperation first (the VCU's lift-off
-- target is replaced, crossfaded by w), the wheel brakes for the rest (raise-only addition to
-- desiredBrakingTorque at physics rate, own slip limiter per wheel).
--   set speed  = the speed at which the driver released the pedals (an entry within REL_MEM_S of
--                the release takes that speed if it is lower, else the speed at the entry),
--                clamped to 4..30 km/h
--                (R: 4..10 km/h); accelerator: the HDC releases (OVERRIDE), the speed at the
--                release is taken; brake pedal: the HDC keeps holding, the set speed follows the
--                lower speed (never below 4 km/h; braked to a stop -> STANDBY, no standstill hold)
--   STANDBY    ignition not on (READY), accelerator released above 35 km/h, entry only at or below 35 km/h (with the
--              pedals released); while controlling a gravity overshoot above 35 stays under
--              control (no run-away into standby); on the flat / uphill,
--              in N / P, with cruise control active, rolling against the gear, launch control,
--              the one-pedal standstill hold of recuperation HIGH latched (released by the
--              accelerator, as without HDC)
--   OFF        above 60 km/h (switch kept, armed again below 57 km/h), offroad level off,
--              switch off
--   yields     ABS (raw flag or the VCU's qualified cut), DSC / TC acting (escActive /
--              tcsActive), trailer stability requests: the wheel brakes drop at once, the HDC's
--              recuperation request is withdrawn (w = 0: the lift-off target of the driver's
--              recuperation level is back, through the VCU's torque limiter; a qualified ABS
--              event and the trailer stability cut the recuperation itself in the VCU), the
--              speed loop is paused; resumes YIELD_HOLD_S after the last flag with the jerk limit
-- Descent: the travel grade of etk854hybrid_creep (creep.getState().grade = direction z x gear
-- sign, + = uphill along the travel direction), low-passed, with hysteresis and dwell (in at
-- <= -4 % for 0.3 s, out at >= -2 % for 1.0 s): no chatter at a crest.
-- Speed loop: a = g * (-grade) - RR + KP * (v - vSet) + I, 0..A_MAX, jerk limited
-- (JERK_UP / JERK_DN). Recuperation request = a (the VCU caps it: envelope, stage power, SOC,
-- slip, ICE guard, R = none); wheel brakes = a * m * r - the measured recuperation at the
-- wheels (VCU, last frame), dead band FRIC_MIN_NM, rate limited.
--
-- Called by the VCU (guarded, after EV creep, before the recuperation); wheelsIntermediate by
-- the VCU's updateWheelsIntermediate (same guard latch).
-- Inputs: ctx.hdc.mr (m x r, VCU), ctx.hdc.regenNm (recuperation at the wheels, VCU, last
--   frame, 0 in R), ctx.throttleRaw / brakeRaw / gearSign, ctx.launch* / tsaFreeze /
--   tsaTorqueMode, ctx.modules.creep.getState() { grade, body }, electrics etk854hybrid_offroad,
--   absActive, etk854hybrid_absQualified, escActive, tcsActive, cruiseControlActive,
--   etk854hybrid_tsaBrakeCmd, etk854hybrid_tsaWheelNm, etk854hybrid_regenDecelMs2.
-- Outputs: ctx.hdc = { w (0..1 recuperation crossfade, 0 = HEAD behaviour), dec [m/s^2],
--   own (controlling: creep floor off, no sail entry / a sail ends), fric [Nm total] }.
-- Electrics (only while fitted = offroad channel is a string and the button controller exists;
--   missing otherwise, as the cross-lane contract wants): etk854hybrid_hdc 0 off | 1 armed |
--   2 controlling, etk854hybrid_hdcSetKmh (set speed only while controlling, else 0),
--   etk854hybrid_hdcOff 1 = offroad level on, HDC switched off by the driver (displays), diagnostics
--   etk854hybrid_hdcBrakeNm, _hdcDecMs2, _hdcGradePct, _hdcReason.
-- Optional hybridControl args (not in the shipped jbeam): hdc (0 = off), hdcKp, hdcKi.
-- No table is allocated per frame.
local M = { name = "hillDescent", isReal = true }

local min, max, abs = math.min, math.max, math.abs

local U = require("controller/etk854hybrid/etk854hybrid_util")
local flag, num = U.flag, U.num

local G = 9.81

-- Defaults (reasons in plans/PLAN_BERGABFAHRHILFE.md)
local HD = {
  ENABLE        = 1,
  SET_MIN_KMH   = 4.0,    -- walking pace: slowest controllable crawl
  SET_MAX_KMH   = 30.0,   -- highest set speed forward
  SET_MAX_R_KMH = 10.0,   -- reverse: own lower cap
  STANDBY_KMH   = 35.0,   -- entry only at or below this; an accelerator released above it ->
                          -- STANDBY (a gravity overshoot while controlling stays under control)
  OFF_KMH       = 60.0,   -- above: OFF (switch kept)
  ON_KMH        = 57.0,   -- armed again below
  GRADE_IN      = -0.04,  -- descent: travel grade at or below this ...
  GRADE_IN_S    = 0.3,    -- ... for this long
  GRADE_OUT     = -0.02,  -- end of the descent: at or above this ...
  GRADE_OUT_S   = 1.0,    -- ... for this long (crest)
  GRADE_TAU_S   = 0.4,    -- grade low-pass
  THR_OVR       = 0.05,   -- accelerator override (= lift-off gate end RGN.THR_OFF)
  THR_REL       = 0.02,   -- released again (= RGN.THR_FULL)
  BRK_ON        = 0.02,   -- brake pedal pressed
  STOP_KMH      = 1.0,    -- braked below this: STANDBY (no standstill hold)
  REL_MEM_S     = 1.5,    -- [s] an entry this soon after the pedals were released takes the
                          -- speed of that moment (if lower): a brake released at a standstill
                          -- on a steep slope gives 4 km/h, not the speed after the detection
  WRONG_KMH     = 0.5,    -- rolling against the gear beyond this: STANDBY
  KP            = 1.2,    -- [m/s^2 per m/s]
  KI            = 0.6,    -- [m/s^2 per m]
  I_MAX         = 1.5,    -- [m/s^2] integrator clamp
  RR            = 0.10,   -- [m/s^2] rolling resistance in the feed-forward (under-estimate)
  A_MAX         = 4.5,    -- [m/s^2] demand ceiling (-30 % needs ~2.7)
  JERK_UP       = 3.0,    -- [m/s^3] demand rise
  JERK_DN       = 6.0,    -- [m/s^3] demand fall (accelerator press, end of descent)
  HANDOVER_S    = 0.5,    -- [s] recuperation crossfade lift-off level <-> HDC, each way
  FRIC_MIN_NM   = 30,     -- [Nm total] wheel-brake dead band, faded in up to 2x
  FRIC_MAX_FRAC = 0.5,    -- of the summed wheel brake torque
  FRIC_UP_NM_S  = 4000,   -- [Nm/s total] wheel-brake request rise
  FRIC_DN_NM_S  = 8000,   -- [Nm/s total] fall
  LAM0          = 0.12,   -- wheel slip: HDC share fades out from here ...
  LAM1          = 0.30,   -- ... to zero (beyond: cut at once)
  WHEEL_UP_NM_S = 3000,   -- [Nm/s per wheel] re-apply after a slip release
  YIELD_HOLD_S  = 0.5,    -- [s] after the last ABS / DSC / TSA flag
  LIGHT_NM      = 40,     -- [Nm total] brake lights on above this wheel-brake request
  MR_DEFAULT    = 627,    -- [kg m] 1900 kg x 0.33 m until the VCU has its references
}
local ARG = { ENABLE = "hdc", KP = "hdcKp", KI = "hdcKi" }
-- pristine defaults: a second init() in the same VM must not inherit overrides
local HD_DEF = {}
for k, v in pairs(HD) do HD_DEF[k] = v end

-- mode codes
local OFF, STBY, CTRL, OVR = 0, 1, 2, 3

local st = {
  mode = OFF, setKmh = 0, aCmd = 0, I = 0, w = 0, fric = 0,
  gradeF = 0, desc = false, gradeT = 0, over60 = false, yieldT = 0, gs = 0,
  pub = false, reason = "init", btn = nil, ctx = nil, lastToast = nil,
  wasRel = false, relKmh = 0, relT = 0,
  -- physics rate
  whl = {}, share = {}, cur = {}, nW = 0, sumBT = 0, vRef = 0, act = false, cut = false, anyCur = false,
}

local function levelIsOn(o)
  return o == "ON" or o == "RAISING" or o == "SPEED"
end

local function toast(msg)
  if st.lastToast == msg then return end
  st.lastToast = msg
  guihooks.message(msg, 4, "vehicle.etk854hybrid.hdc")
end

-- speed in the game's length unit (read when a message is shown, not per frame)
local function speedText(kmh)
  local ok, unit = pcall(function() return settings.getValue("uiUnitLength") end)
  if ok and unit == "imperial" then return string.format("%.0f mph", kmh / 1.609344) end
  return string.format("%.0f km/h", kmh)
end

local function neutral(ctx)
  st.mode, st.setKmh, st.aCmd, st.I, st.w, st.fric = OFF, 0, 0, 0, 0, 0
  st.desc, st.gradeT, st.yieldT, st.act, st.cut, st.anyCur = false, 0, 0, false, false, false
  local cur = st.cur
  for i = 1, st.nW do cur[i] = 0 end
  local hd = ctx and ctx.hdc
  if hd then hd.w, hd.dec, hd.own, hd.fric = 0, 0, false, 0 end
end

function M.reset(ctx)
  neutral(ctx)
  st.gradeF, st.over60, st.gs, st.reason, st.lastToast = 0, false, 0, "init", nil
  st.wasRel, st.relKmh, st.relT = false, 0, 0
  -- channels stay as they are: a reset re-publishes them in the first frame while fitted
end

function M.init(ctx)
  st.ctx = ctx
  local jb = (ctx and ctx.jbeamData) or {}
  for k, v in pairs(HD_DEF) do HD[k] = v end
  for k, a in pairs(ARG) do HD[k] = num(jb[a], HD[k]) end
  if not (HD.KP >= 0 and HD.KP < 20) then HD.KP = HD_DEF.KP end
  if not (HD.KI >= 0 and HD.KI < 20) then HD.KI = HD_DEF.KI end
  M.reset(ctx)
  if ctx and ctx.dbg then
    ctx.dbg(1, "hdc", string.format(
      "hill descent control %s | set %.0f..%.0f km/h (R %.0f), standby > %.0f, off > %.0f km/h, grade in %.0f %%",
      (HD.ENABLE ~= 0) and "ON" or "OFF", HD.SET_MIN_KMH, HD.SET_MAX_KMH, HD.SET_MAX_R_KMH,
      HD.STANDBY_KMH, HD.OFF_KMH, HD.GRADE_IN * 100))
  end
end

function M.initStage2(ctx)
  local c = controller and controller.getController and controller.getController("etk854hybrid_hdc")
  st.btn = (c and type(c.poll) == "function") and c or nil
  -- wheels as the launch control lists them (wheels.wheels, 0-based)
  local whl, share, cur = st.whl, st.share, st.cur
  for i = #whl, 1, -1 do whl[i], share[i], cur[i] = nil, nil, nil end
  local sum = 0
  if wheels and wheels.wheels then
    for i = 0, (wheels.wheelCount or 4) - 1 do
      local wd = wheels.wheels[i]
      if wd and (wd.brakeTorque or 0) > 0 then
        whl[#whl + 1] = wd
        sum = sum + wd.brakeTorque
      end
    end
  end
  st.nW = #whl
  for i = 1, st.nW do
    share[i] = (sum > 0) and whl[i].brakeTorque / sum or 0
    cur[i] = 0
  end
  st.sumBT = sum
end

local function setMaxKmh(gs)
  return (gs < 0) and HD.SET_MAX_R_KMH or HD.SET_MAX_KMH
end

local function clampSet(kmh, gs)
  return min(setMaxKmh(gs), max(HD.SET_MIN_KMH, kmh))
end

-- entering CTRL: the demand starts from the recuperation that acts now and moves to the speed
-- loop's value at the jerk limit (no step); the integrator starts empty (a lift-off level higher
-- than the hold needs would otherwise brake the car well below the set speed first)
local function engage(ctx, kmh, gs)
  local ev = electrics.values
  st.mode = CTRL
  local k = kmh
  if st.relT <= HD.REL_MEM_S and st.relKmh < k then k = st.relKmh end
  st.setKmh = clampSet(k, gs)
  local a0 = tonumber(ev.etk854hybrid_regenDecelMs2) or 0
  if not (a0 >= 0) then a0 = 0 end
  st.aCmd = min(a0, HD.A_MAX)
  st.I = 0
end

function M.updateGFX(ctx, dt)
  local ev = electrics.values
  local hd = ctx.hdc
  if not hd then return end
  dt = (dt and dt > 0) and dt or 0
  local ofr = ev.etk854hybrid_offroad
  local btn = st.btn
  local cm = ctx.modules and ctx.modules.creep
  local cs = cm and cm.getState and cm.getState()
  local grade = cs and cs.grade
  -- not fitted: no offroad level, no button, no grade source -> nothing published
  if type(ofr) ~= "string" or not btn or type(grade) ~= "number" then
    if st.pub then
      neutral(ctx)
      ev.etk854hybrid_hdc, ev.etk854hybrid_hdcSetKmh, ev.etk854hybrid_hdcOff = 0, 0, 0
      ev.etk854hybrid_hdcBrakeNm, ev.etk854hybrid_hdcDecMs2 = 0, 0
      ev.etk854hybrid_hdcReason = "unavailable"
    end
    return
  end
  st.pub = true

  local levelOn = levelIsOn(ofr)
  local sw = btn.poll(levelOn, ofr == "FAULT") == true
  local body = tonumber(cs.body) or 0
  local kmh = abs(body)
  local gs = ctx.gearSign or 0
  local thr = ctx.throttleRaw or 0
  local brk = ctx.brakeRaw or 0

  -- speed gates
  if st.over60 then
    if kmh < HD.ON_KMH then st.over60 = false end
  elseif kmh > HD.OFF_KMH then
    st.over60 = true
    if levelOn and sw and HD.ENABLE ~= 0 then toast("Hill Descent Control off above " .. speedText(HD.OFF_KMH)) end
  end
  local armed = HD.ENABLE ~= 0 and levelOn and sw and not st.over60

  -- descent detection (grade along the travel direction, + = uphill)
  local gF = st.gradeF + (grade - st.gradeF) * min(1, dt / HD.GRADE_TAU_S)
  if not (gF == gF) then gF = 0 end
  st.gradeF = gF
  if st.desc then
    if gF >= HD.GRADE_OUT then
      st.gradeT = st.gradeT + dt
      if st.gradeT >= HD.GRADE_OUT_S then st.desc, st.gradeT = false, 0 end
    else
      st.gradeT = 0
    end
  elseif gF <= HD.GRADE_IN then
    st.gradeT = st.gradeT + dt
    if st.gradeT >= HD.GRADE_IN_S then st.desc, st.gradeT = true, 0 end
  else
    st.gradeT = 0
  end

  -- standby causes (first one names the reason)
  local launch = ctx.launchArmed or ctx.launchReady or ctx.launchActive or ctx.launchHold
  local cruise = flag(ev.cruiseControlActive)
  local reason = "ok"
  if HD.ENABLE == 0 then reason = "disabled"
  elseif not levelOn then reason = "level"
  elseif not sw then reason = "switch"
  elseif st.over60 then reason = "fast"
  elseif (ev.ignitionLevel or 2) < 2 then reason = "ignition"
  elseif gs == 0 then reason = "PN"
  elseif launch then reason = "launch"
  elseif cruise then reason = "cruise"
  elseif (ev.etk854hybrid_onePedalHold or 0) > 0.5 then reason = "hold"   -- HIGH: held until the accelerator
  elseif body * gs < -HD.WRONG_KMH then reason = "rollback"
  elseif not st.desc then reason = "flat"
  end
  local canCtrl = reason == "ok"
  if gs ~= st.gs then
    -- D <-> R (or N): a new set speed with the new cap on the next entry
    if st.mode == CTRL or st.mode == OVR then st.mode = STBY end
    st.gs = gs
  end

  -- yield: ABS / DSC / TC / trailer stability acting
  local tsaB = tonumber(ev.etk854hybrid_tsaBrakeCmd) or 0
  local tsaW = tonumber(ev.etk854hybrid_tsaWheelNm) or 0
  local yieldNow = flag(ev.absActive) or (ev.etk854hybrid_absQualified or 0) > 0.5
    or flag(ev.escActive) or flag(ev.tcsActive)
    or ctx.tsaFreeze == true or (ctx.tsaTorqueMode or 0) ~= 0 or tsaB > 0.01 or abs(tsaW) > 1
  if yieldNow then st.yieldT = HD.YIELD_HOLD_S else st.yieldT = max(0, st.yieldT - dt) end
  local yielding = st.yieldT > 0

  local aFF = G * (-gF) - HD.RR

  -- speed at the moment both pedals were released (set speed of an entry right after it)
  local released = thr <= HD.THR_REL and brk <= HD.BRK_ON
  if released then
    if st.wasRel then st.relT = st.relT + dt else st.relKmh, st.relT = kmh, 0 end
  end
  st.wasRel = released

  -- mode machine
  local mode = st.mode
  if not armed then
    mode = OFF
  elseif mode == OFF then
    mode = STBY
  end
  if mode == CTRL then
    if not canCtrl then
      mode = STBY
    elseif thr > HD.THR_OVR then
      mode = OVR
    elseif brk > HD.BRK_ON then
      -- brake pedal: the lower speed is taken; braked to a stop -> STANDBY
      if kmh < HD.STOP_KMH then
        mode = STBY
      else
        st.setKmh = max(HD.SET_MIN_KMH, min(st.setKmh, kmh))
      end
    end
  elseif mode == OVR then
    -- accelerator: on its release the speed reached is taken (35 km/h and below)
    if not canCtrl then
      mode = STBY
    elseif thr <= HD.THR_REL then
      if kmh <= HD.STANDBY_KMH then
        engage(ctx, kmh, gs)
        mode = CTRL
      else
        mode = STBY
      end
    end
  elseif mode == STBY then
    if canCtrl and kmh <= HD.STANDBY_KMH and thr <= HD.THR_REL and brk <= HD.BRK_ON then
      engage(ctx, kmh, gs)
      mode = CTRL
    end
  end
  st.mode = mode
  -- published reason: the standby cause, else what keeps a ready HDC from controlling
  if mode == CTRL then
    reason = yielding and "yield" or "ok"
  elseif reason == "ok" then
    if mode == OVR or thr > HD.THR_REL then reason = "throttle"
    elseif kmh > HD.STANDBY_KMH then reason = "speed"
    elseif brk > HD.BRK_ON then reason = "brake" end
  end

  -- speed loop
  local aDem = 0
  if mode == CTRL and not yielding then
    local e = (kmh - st.setKmh) / 3.6
    local p = HD.KP * e + aFF
    local I = st.I
    local raw = p + I
    -- integrate only while the demand is not saturated in the direction of the error
    if not ((raw >= HD.A_MAX and e > 0) or (raw <= 0 and e < 0)) then
      I = I + HD.KI * e * dt
      if I > HD.I_MAX then I = HD.I_MAX elseif I < -HD.I_MAX then I = -HD.I_MAX end
      st.I = I
    end
    aDem = p + I
    if not (aDem > 0) then aDem = 0 elseif aDem > HD.A_MAX then aDem = HD.A_MAX end
  end
  if mode == CTRL and yielding then
    st.aCmd = 0                       -- resume from 0 with the jerk limit
  else
    local d = aDem - st.aCmd
    local r = ((d > 0) and HD.JERK_UP or HD.JERK_DN) * dt
    if d > r then d = r elseif d < -r then d = -r end
    st.aCmd = st.aCmd + d
    if st.aCmd < 1e-6 then st.aCmd = 0 end
  end

  -- recuperation crossfade (to 0 at once while yielding: the VCU limiter ramps the torque)
  local own = mode == CTRL
  local wStep = dt / HD.HANDOVER_S
  if own and not yielding then st.w = min(1, st.w + wStep) else st.w = max(0, st.w - wStep) end
  if own and yielding then st.w = 0 end

  -- wheel brakes: the demand the recuperation does not deliver
  local mr = tonumber(hd.mr) or HD.MR_DEFAULT
  if not (mr > 100 and mr < 5000) then mr = HD.MR_DEFAULT end
  local regenNm = tonumber(hd.regenNm) or 0
  if not (regenNm > 0) or gs <= 0 then regenNm = 0 end
  local need = st.aCmd * mr - regenNm
  local want = 0
  if need > HD.FRIC_MIN_NM then
    want = need * min(1, (need - HD.FRIC_MIN_NM) / HD.FRIC_MIN_NM)
  end
  local cap = HD.FRIC_MAX_FRAC * (st.sumBT or 0)
  if want > cap then want = cap end
  if yielding then
    st.fric = 0                       -- ABS / DSC / TSA: out at once, no ramp
  else
    local d = want - st.fric
    local r = ((d > 0) and HD.FRIC_UP_NM_S or HD.FRIC_DN_NM_S) * dt
    if d > r then d = r elseif d < -r then d = -r end
    st.fric = max(0, st.fric + d)
  end
  st.cut = yielding
  st.act = st.fric > 0 or st.anyCur
  st.vRef = kmh / 3.6
  if st.fric > HD.LIGHT_NM then ev.brakelights = 1 end

  -- requests to the VCU
  hd.w, hd.dec, hd.own, hd.fric = st.w, st.aCmd, own, st.fric
  st.reason = reason

  -- channels
  ev.etk854hybrid_hdc = own and 2 or (armed and 1 or 0)
  ev.etk854hybrid_hdcSetKmh = own and st.setKmh or 0
  ev.etk854hybrid_hdcOff = (HD.ENABLE ~= 0 and levelOn and not sw) and 1 or 0
  ev.etk854hybrid_hdcBrakeNm = st.fric
  ev.etk854hybrid_hdcDecMs2 = st.aCmd
  ev.etk854hybrid_hdcGradePct = gF * 100
  ev.etk854hybrid_hdcReason = reason
  if armed then st.lastToast = nil end
end

-- Physics rate (VCU updateWheelsIntermediate, after wheels.updateWheelVelocities set
-- desiredBrakingTorque, before updateWheelTorques): raise-only, per wheel share of the
-- request, slip limiter on the body speed, nothing on a wheel the stock ABS works on.
function M.wheelsIntermediate(dt)
  if not st.act then return end
  local whl, share, cur = st.whl, st.share, st.cur
  local tot = st.cut and 0 or st.fric
  local vRef = st.vRef
  local inv = 1 / max(vRef, 1.5)
  local l0, l1 = HD.LAM0, HD.LAM1
  local up = HD.WHEEL_UP_NM_S * dt
  local any = false
  for i = 1, st.nW do
    local wd = whl[i]
    local tgt = tot * share[i]
    local c = cur[i]
    if wd.isBroken or wd.absActive then
      c = 0
    else
      local ws = wd.wheelSpeed or 0
      if ws < 0 then ws = -ws end
      local lam = (vRef - ws) * inv
      if not (lam <= l1) then
        c = 0                                   -- beyond LAM1 (or NaN): cut at once
      else
        if lam > l0 then tgt = tgt * (1 - (lam - l0) / (l1 - l0)) end
        if tgt > c then c = min(tgt, c + up) else c = tgt end
      end
      if c > 0 then
        local d = wd.desiredBrakingTorque or 0
        local bt = wd.brakeTorque or 0
        local nd = min(bt, c)
        if nd > d then wd.desiredBrakingTorque = nd end
      end
    end
    cur[i] = c
    if c > 0 then any = true end
  end
  st.anyCur = any
  if not any and (st.cut or st.fric <= 0) then st.act = false end
end

function M.getState() return st end
function M.getConfig() return HD end

return M
