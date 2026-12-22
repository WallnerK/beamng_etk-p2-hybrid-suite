-- etk854hybrid_cruiseRegen.lua - ETK 854 ActiveHybrid - cruise control speed hold by recuperation
--
-- The stock cruise control (lua/vehicle/extensions/cruiseControl.lua) only commands
-- the throttle (electrics.values.throttleOverride, PI clamped to 0..1) and never
-- brakes. Above the set speed its output is 0, so the VCU saw a released pedal and
-- applied the selected lift-off recuperation level (OFF: sailing), which let the car
-- run away downhill (OFF) or sawed against the cruise PI (MED / HIGH).
--
-- While the cruise control is active (cruiseControlActive) in a forward gear this
-- module owns the lift-off target of the VCU recuperation: a hold request
--     decel = GAIN * (v - vSet - DB_KMH)   [m/s^2], 0 .. MAX_DECEL
-- (v, vSet in km/h; cruiseControlTarget is the final set speed, not the stock ramp),
-- rate limited (RISE / FALL), replaces the level's lift-off deceleration through a
-- crossfade weight w (HANDOVER_S each way: activation, cancel, resume). Everything
-- downstream stays the VCU's: lift-off gate on the (cruise) pedal, drive torque
-- crossover, envelope, stage regen power, SOC / temperature acceptance, ICE overrun
-- drag, rear slip limiter, K0 + ICE idle guard, ABS cut, TSA freeze, sailing cut,
-- the DSE throttleFactor in the motor device. No friction brake: the one-pedal
-- assist of HIGH is off while w > 0, and a hold beyond the regen cap simply lets
-- the speed rise above the set speed. While DSC / TC acts (escActive / tcsActive)
-- or the ABS cut is qualified, no new hold builds up (the request runs out at FALL).
-- Sailing: no entry while the cruise control is active and the car is above the
-- set speed, nor while a hold still fades out after a cancel; a running sail ends
-- (reason CRUISE) once the hold would act.
--
-- Called by the VCU every frame (guarded, before sailing and the recuperation).
-- Inputs: electrics cruiseControlActive / cruiseControlTarget [m/s] (written by the
--   stock extension in requestState), ctx.speedKmh (|wheelspeed|), ctx.gearSign,
--   electrics escActive / tcsActive / etk854hybrid_absQualified (last frame).
-- Outputs: ctx.cr = { w (0..1, 0 = HEAD behaviour), dec [m/s^2], sailBlock,
--   sailExit } (one table, created once; no new ctx scalars).
-- Electrics: etk854hybrid_cruiseSetKmh (set speed while active, else 0; cross-lane
--   contract), etk854hybrid_cruiseHoldMs2 (w x request), etk854hybrid_cruiseState
--   0 OFF | 1 STANDBY (active, no hold) | 2 HOLD | 3 HANDOVER (0 < w < 1).
-- Optional hybridControl args (not in the shipped jbeam): cruiseRegen (0 = off),
--   cruiseRegenGain, cruiseRegenDeadbandKmh, cruiseRegenMaxDecel.
-- No table is allocated per frame.
local M = { name = "cruiseRegen", isReal = true }

local min, max = math.min, math.max

local U = require("controller/etk854hybrid/etk854hybrid_util")
local flag, num, finNum = U.flag, U.num, U.finNum

-- Defaults (reasons in plans/PLAN_CRUISE_REKUPERATION.md):
local CR = {
  ENABLE     = 1,
  DB_KMH     = 1.0,   -- [km/h] above the set speed: no hold (the cruise PI owns the
                      -- speed below; its throttle reaches the lift-off gate 0.05 at
                      -- ~0.6 km/h under the set speed -> a ~1.6 km/h gap, no overlap)
  GAIN       = 0.40,  -- [m/s^2 per km/h] -> 1.44 1/s speed loop; -10 % at 50 km/h
                      -- (~0.86 m/s^2 net) holds at ~ +3.2 km/h
  MAX_DECEL  = 1.20,  -- [m/s^2] = MED lift-off; covers -10 % with margin, under the
                      -- 1.3 m/s^2 brake-light threshold, gentle on a set-speed cut
  RISE       = 1.0,   -- [m/s^3] request rise (set-speed steps, crest of a hill)
  FALL       = 2.0,   -- [m/s^3] request fall
  HANDOVER_S = 1.0,   -- [s] crossfade lift-off level <-> hold, each way
}
local ARG = { ENABLE = "cruiseRegen", GAIN = "cruiseRegenGain", DB_KMH = "cruiseRegenDeadbandKmh",
              MAX_DECEL = "cruiseRegenMaxDecel" }
-- pristine defaults: a second init() in the same VM must not inherit overrides
local CR_DEF = {}
for k, v in pairs(CR) do CR_DEF[k] = v end

local st = { w = 0, dec = 0, setKmh = 0, state = 0 }

local function publish(ctx, ev, on, setKmh, own, kmh)
  local cr = ctx.cr
  cr.w, cr.dec = st.w, st.dec
  -- no sail entry above the set speed, nor while a hold still fades out (a sail cut
  -- would end the crossfade with a step in the regen target)
  cr.sailBlock = CR.ENABLE ~= 0 and ((on and kmh > setKmh) or st.w * st.dec > 0)
  cr.sailExit = own and kmh > setKmh + CR.DB_KMH
  local code = 0
  if st.w > 0 and st.w < 1 then code = 3
  elseif st.w >= 1 then code = (st.dec > 0.01) and 2 or 1 end
  st.state, st.setKmh = code, setKmh
  ev.etk854hybrid_cruiseSetKmh = on and setKmh or 0
  ev.etk854hybrid_cruiseHoldMs2 = st.w * st.dec
  ev.etk854hybrid_cruiseState = code
end

function M.reset(ctx)
  st.w, st.dec, st.setKmh, st.state = 0, 0, 0, 0
  if ctx then
    local cr = ctx.cr or {}
    ctx.cr = cr
    cr.w, cr.dec, cr.sailBlock, cr.sailExit = 0, 0, false, false
  end
  local ev = electrics.values
  ev.etk854hybrid_cruiseSetKmh, ev.etk854hybrid_cruiseHoldMs2, ev.etk854hybrid_cruiseState = 0, 0, 0
end

function M.init(ctx)
  local jb = (ctx and ctx.jbeamData) or {}
  for k, v in pairs(CR_DEF) do CR[k] = v end
  -- an undefined jbeam $variable arrives as the literal "$name" -> default
  for k, a in pairs(ARG) do CR[k] = num(jb[a], CR[k]) end
  if not (CR.GAIN > 0 and CR.GAIN < 10) then CR.GAIN = CR_DEF.GAIN end
  if not (CR.DB_KMH >= 0 and CR.DB_KMH < 20) then CR.DB_KMH = CR_DEF.DB_KMH end
  if not (CR.MAX_DECEL >= 0 and CR.MAX_DECEL <= 3) then CR.MAX_DECEL = CR_DEF.MAX_DECEL end
  M.reset(ctx)
  if ctx and ctx.dbg then
    ctx.dbg(1, "cruise", string.format(
      "cruise hold by recuperation %s | gain %.2f m/s2 per km/h, dead band %.1f km/h, max %.2f m/s2",
      (CR.ENABLE ~= 0) and "ON" or "OFF", CR.GAIN, CR.DB_KMH, CR.MAX_DECEL))
  end
end

function M.updateGFX(ctx, dt)
  local ev = electrics.values
  local on = flag(ev.cruiseControlActive)
  local setMs = on and finNum(ev.cruiseControlTarget, 0) or 0
  if not (setMs > 0) then on, setMs = false, 0 end
  local setKmh = setMs * 3.6
  local kmh = ctx.speedKmh or 0
  local own = on and CR.ENABLE ~= 0 and (ctx.gearSign or 0) > 0
  dt = (dt and dt > 0) and dt or 0

  local wStep = dt / CR.HANDOVER_S
  if own then st.w = min(1, st.w + wStep) else st.w = max(0, st.w - wStep) end

  if own then
    local want = CR.GAIN * (kmh - setKmh - CR.DB_KMH)
    if not (want > 0) then want = 0 elseif want > CR.MAX_DECEL then want = CR.MAX_DECEL end
    -- DSC / TC acting or a qualified ABS cut: no new hold on the driven axle
    if flag(ev.escActive) or flag(ev.tcsActive) or (ev.etk854hybrid_absQualified or 0) > 0.5 then
      want = 0
    end
    local d = want - st.dec
    local r = ((d > 0) and CR.RISE or CR.FALL) * dt
    if d > r then d = r elseif d < -r then d = -r end
    st.dec = st.dec + d
  elseif st.w <= 0 then
    st.dec = 0
  end
  -- not owning with w > 0: the request is frozen -> a linear crossfade back to the
  -- lift-off level (cancel), continued from there on a resume

  publish(ctx, ev, on, setKmh, own, kmh)
end

function M.getState() return st end
function M.getConfig() return CR end

return M
