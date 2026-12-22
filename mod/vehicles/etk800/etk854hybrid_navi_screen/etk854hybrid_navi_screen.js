// ETK 854 ActiveHybrid - centre screen energy-flow page logic
// Target: BeamNG.drive 0.39.4, web view "@etk800_screen" (512 x 256)
//
// Input: etk854hybridUpdate(d) at ~15 Hz from etk854hybrid_screenData.lua (short keys, all optional):
//   soc tgt ph de dr ed ev ice evNm iceNm k0 ies on sail chg awd awdNm trl lvl
//   fan boost evAv evFr rl op dsc prog spd gear gi ign rng cons cap use
//   iceMax fuel amb wt uL uT uC uV uW fl fcap frng fi fh fm fa tk
// Units follow the game settings: uL length (imperial -> mi, kWh/100 mi, mph, lbf), uT
//   temperature, uW weight "kg"|"lb" (tongue load, mass), uC consumption ("metric" -> L/100 km,
//   else US mpg), uV volume ("gal" -> US gallons).
// On-board computer (gaugeData, same numbers as the cluster): fl tank litres, fi / fh / fm
//   instantaneous consumption (ENGINE row), fa trip average, tk trip distance.
// map.updateData(g) from beamNavigator supplies ignitionLevel (chained to the MAP view of
//   etk854hybrid_cockpit_panel.js); window.etk854hybridCdView = "TRAILER" pins the trailer page.
// window.etk854hybridCdCovered = true (cockpit panel: MAP view or MENU on top, both opaque):
//   nothing is drawn or animated, only the history integral and the drawbar hysteresis keep
//   running; the panel calls etk854hybridCdRedraw() when the layer goes, which paints the
//   latest payload at once (no stale frame, no second history step).
//
// Trailer page (trailer stability of the tow hitch; replaces the left schematic while trl or
//   trA, only when tsa is present): tsa state, tsSt sway stage 0..3, tsK corner 0..2, tsL lamp,
//   tsSw sway index (1.0 = stage-2 threshold), tsFx drawbar N (+ pull), tsTg tongue kg (signed),
//   tsTs NONE|OK|LOW|TAIL_HEAVY, tsM mass kg (-1 learning), tsMq, tsLp load pin state, tsVr
//   recommended km/h, tsRs reduce speed, trA trailer coupled, rsSel rsMd rsSt rear steer, lvlMm.
//   Blinking parts (REDUCE SPEED banner, sway meter) are inner groups that stay blinkEls members;
//   visibility is set on their wrapper groups only (animate() rewrites every member's opacity).
//
// Offroad page (offroad level fitted, i.e. orf present; replaces the left schematic): orf level
//   state OFF|RAISING|ON|LOWERING|SPEED|FAULT, orfMm body lift, pit / rol filtered pitch / roll
//   [deg] (+ = nose up / right side down), sfa front wheel angle, sra rear wheel angle (rear-axle
//   steering only) [deg, + = right], tqF / tqR transfer-case output torque front / rear [Nm],
//   cl centre-coupling minimum lock 0..1 (0 = stock coupling), dlP dl dh rear lock preset /
//   lock 0..1 / slip hold 0..1, hdc 0|1|2 + hdcK set speed [km/h], 0 unless controlling
//   (hill descent, row only with hdc; ACTIVE green, STANDBY neutral, OFF grey as in the cluster).
// Left-area page (pageOf): a selected TRAILER view pins the trailer page, a selected OFFROAD view
//   pins the offroad page; with the ENERGY view the offroad page shows while the level is armed
//   (RAISING / ON / SPEED) and wins over the automatic trailer page (the TRAILER and TSA chips
//   stay); otherwise trailer mode / a coupled trailer bring the trailer page. Without orf the
//   rules are exactly the trailer page's. While the offroad page shows, the hidden energy-flow
//   schematic is neither written nor animated; its memoised setters repaint it on return.
//
// Charging card (charge port part, controller etk854hybrid_chargePort; keys only while a session runs
//   or is complete): xc 1 connecting | 2 charging | 3 complete, xKw kW into the battery, xEta minutes to
//   the session target (0.1, rounded up), xSoc battery % (0.1, rounded down), xTgt target %. It covers the whole page (car switched off:
//   it replaces the standby card) and is the only thing written while it shows; without xc nothing of
//   it is ever written (memo = the HTML state). The charging tip of its bar blinks from apply().
//
// History: electric / engine / recovered energy integrated from power, 30 buckets x 30 s =
// the last 15 min of driving (time only runs while updates arrive). The bars are a fixed pool
// of rects (one slot per bucket, right-aligned), written through attr() only where they change.
(function () {
  "use strict";

  var C = {
    text: "#e6ebf2",
    muted: "#8b95a5",
    faint: "#5d6778",
    dim: "#394150",
    dark: "#0b0e13",
    blue: "#2b8bff",
    blueLt: "#8cc8ff",
    amber: "#ffab3d",
    orange: "#ff6b2c",
    green: "#2ad99c",
    red: "#ff4f5e",
    eco: "#35d0b5",
    sport: "#ff5a3c"
  };

  var STAGE_EV_KW = [83, 110, 150, 200];
  var STAGE_REGEN_KW = [55, 65, 80, 95];
  var DE_LABEL = { COMFORT: "COMFORT", ECO_PRO: "ECO PRO", SPORT: "SPORT" };
  var ED_LABEL = { AUTO_EDRIVE: "AUTO EV", MAX_EDRIVE: "MAX EV", BATTERY_CONTROL: "BATTERY CONTROL" };
  var PHASE = {
    READY: ["READY", C.blueLt],
    EDRIVE: ["ELECTRIC", C.blue],
    HYBRID: ["HYBRID", C.amber],
    BOOST: ["eBOOST", C.orange],
    ENGINE: ["ENGINE", C.amber],
    SAIL: ["SAILING", C.blueLt],
    REGEN: ["RECUPERATION", C.green],
    CHARGE: ["CHARGING", C.green]
  };
  var ICE_STARTING = { CRANK: 1, SYNC: 1, ENGAGE: 1 };
  // trailer page: stability state -> [text, colour]
  var TSA_STATE = {
    READY: ["READY", C.green],
    STANDBY: ["STANDBY", C.muted],
    ACTIVE: ["ACTIVE", C.amber],
    DSC_OFF: ["DSC OFF", C.amber],
    SUSPENDED: ["SUSPENDED", C.amber],
    UNAVAILABLE: ["UNAVAILABLE", C.muted],
    FAULT: ["FAULT", C.red],
    OFF: ["OFF", C.muted],
    DISABLED: ["OFF", C.muted]
  };
  var RS_SEL = { OFF: "OFF", DSC: "ON + DSC", NODSC: "ON NO DSC" };
  // left-area pages + header [title, subtitle, underline width, subtitle x]
  var PG_FLOW = 0, PG_TRL = 1, PG_ORF = 2;
  var HDR = [["ENERGY FLOW", "HYBRID SYSTEM", "78", "106"], ["TRAILER", "STABILITY ASSIST", "52", "80"],
    ["OFFROAD", "VEHICLE STATUS", "56", "84"]];
  // offroad page: armed level states (as the Actions app), level row text / colour
  var ORF_ARMED = { RAISING: 1, ON: 1, SPEED: 1 };
  var ORF_LV = {
    ON: ["ON", C.green],
    RAISING: ["RAISING", C.blueLt],
    LOWERING: ["LOWERING", C.muted],
    OFF: ["OFF", C.muted],
    FAULT: ["FAULT", C.red]
  };
  var ORF_HI_KMH = 140;            // selfLeveling offroadOffSpeed: lowered above (state SPEED)
  var TILT_WARN_PITCH = 25;        // deg, amber from here (hint only, nothing is limited)
  var TILT_WARN_ROLL = 20;
  var TILT_ICON_MAX = 60;          // deg, icon turn clamp
  var TQ_MIN_NM = 30;              // below: no meaningful split (coasting, braking, standstill)
  // charging card: state -> [title, status, colour, hint, title underline width]
  var CHG_ST = {
    1: ["CHARGING", "CONNECTING", C.blueLt, "Connecting to the charging station", "64"],
    2: ["CHARGING", "CHARGING", C.green, "Switching the car on ends charging", "64"],
    3: ["CHARGING", "COMPLETE", C.green, "Charging complete", "64"]
  };
  var CHG_BAR_X = 148, CHG_BAR_W = 356, CHG_TIP_W = 8;
  var CHG_BLINK_MS = 1000;
  var BAR_W = 176;
  var ARR_PULL = "96,132.5 115,132.5 115,129 124,134 115,139 115,135.5 96,135.5";
  var ARR_PUSH = "124,132.5 105,132.5 105,129 96,134 105,139 105,135.5 124,135.5";
  var N_TO_LBF = 0.224809;
  var KG_TO_LB = 2.20462;
  // drawbar row live from ~5 km/h (hysteresis): at standstill the load pin
  // only reads the coupling preload (about 1 kN PUSH)
  var FX_ON_KMH = 6, FX_OFF_KMH = 4;

  var BUCKETS = 30;
  var BUCKET_S = 30;
  var HX0 = 60, HX1 = 338, HBASE = 232, HUP = 24, HDOWN = 14;

  var $ = {};
  var ready = false;
  var ignNav = null;
  var lastT = 0;
  var hist = [];
  var cur = { ev: 0, ice: 0, rec: 0, t: 0 };
  var histGen = 0;                        // changes with the closed buckets (close / seed / reset)
  var bars = null;                        // rect pool: BUCKETS x [electric, engine, recovered]
  var drawn = { gen: -1, up: 0, dn: 0 };  // closed buckets + scale the pool shows
  var lastD = null;                       // latest payload, for etk854hybridCdRedraw()
  var chipSig = "";
  var demo = null;
  var fxLive = false;

  function now() {
    return (window.performance && performance.now) ? performance.now() : Date.now();
  }
  function num(v) {
    if (typeof v === "number") { return isFinite(v) ? v : null; }
    if (typeof v === "boolean") { return v ? 1 : 0; }
    if (typeof v === "string" && v !== "" && isFinite(+v)) { return +v; }
    return null;
  }
  function str(v) {
    return (typeof v === "string" && v !== "") ? v : null;
  }
  function clamp01(v) {
    return v < 0 ? 0 : (v > 1 ? 1 : v);
  }
  function txt(el, v) {
    if (el && el.__t !== v) { el.__t = v; el.textContent = v; }
  }
  function attr(el, k, v) {
    if (!el) { return; }
    var c = el.__a || (el.__a = {});
    if (c[k] !== v) { c[k] = v; el.setAttribute(k, v); }
  }
  function fitText(el, maxW) {
    el.removeAttribute("textLength");
    el.removeAttribute("lengthAdjust");
    var w = 0;
    try { w = el.getComputedTextLength(); } catch (e) { w = 0; }
    if (w > maxW) {
      el.setAttribute("textLength", maxW);
      el.setAttribute("lengthAdjust", "spacingAndGlyphs");
    }
    return Math.min(w, maxW);
  }
  function flow(el, mode, color) {
    attr(el, "class", "flow " + mode);
    if (!el.__isFlow) { el.__isFlow = true; flowEls.push(el); }
    el.__mode = mode;
    if (mode !== "idle") { attr(el, "stroke", color); }
  }

  // Script-driven animation, called once per data frame: in 0.39.4 an infinite CSS animation
  // stops a vehicle HTML texture from showing DOM updates.
  var flowEls = [];
  var blinkEls = [];
  var FLOW_PERIOD_MS = 600;   // one dash period (11 px) per 0.6 s
  var BLINK_PERIOD_MS = 500;
  // noFlow: the energy-flow schematic is hidden by the offroad page (dashes not advanced)
  function animate(noFlow) {
    var t = now();
    var ph = (t % FLOW_PERIOD_MS) / FLOW_PERIOD_MS;
    for (var i = 0; i < (noFlow ? 0 : flowEls.length); i++) {
      var el = flowEls[i];
      var m = el.__mode;
      var off = m === "fwd" ? 11 * (1 - ph) : (m === "rev" ? 11 * ph : 0);
      attr(el, "stroke-dashoffset", off.toFixed(1));
    }
    var lit = (t % BLINK_PERIOD_MS) < BLINK_PERIOD_MS / 2;
    for (var j = 0; j < blinkEls.length; j++) {
      var g = blinkEls[j];
      attr(g, "opacity", g.__blink && !lit ? "0.3" : "1");
    }
  }
  function lit(el, color, on) {
    attr(el, "stroke", color);
    attr(el, "fill", on ? "#101722" : C.dark);
  }
  function kw(v) {
    return Math.round(v) + " kW";
  }
  var KM_TO_MI = 0.621371;
  var L_PER_GAL = 3.785411784;
  var MPG_L100 = 235.214583;
  function mpgOf(l100) {
    return l100 < 0.5 ? "99+" : String(Math.min(99, Math.round(MPG_L100 / l100)));
  }
  function fmtTemp(c, unit) {
    var u = (typeof unit === "string") ? unit.toLowerCase() : "c";
    if (u === "f") { return (c * 9 / 5 + 32).toFixed(1) + "\u00b0F"; }
    if (u === "k") { return (c + 273.15).toFixed(1) + " K"; }
    return c.toFixed(1) + "\u00b0C";
  }

  // ---------------------------------------------------------------- history
  function histPush(ev, ice, dtS) {
    var h = dtS / 3600; // kW * h = kWh
    if (ev > 0) { cur.ev += ev * h; } else { cur.rec += -ev * h; }
    if (ice > 0) { cur.ice += ice * h; }
    cur.t += dtS;
    if (cur.t >= BUCKET_S) {
      hist.push({ ev: cur.ev, ice: cur.ice, rec: cur.rec });
      if (hist.length > BUCKETS - 1) { hist.shift(); }
      cur = { ev: 0, ice: 0, rec: 0, t: 0 };
      histGen++;
    }
  }

  // Bar pool, created once: slot s (0 = oldest, BUCKETS - 1 = the running bucket) owns three
  // rects in paint order electric / engine / recovered; x, width, fill and opacity never change.
  function makeBars() {
    var g = $.hist;
    var ns = "http://www.w3.org/2000/svg";
    var slot = (HX1 - HX0) / BUCKETS;
    var bw = Math.max(2, slot - 2.2).toFixed(1);
    var cols = [C.blue, C.amber, C.green];
    var list = [];
    while (g.firstChild) { g.removeChild(g.firstChild); }
    for (var s = 0; s < BUCKETS; s++) {
      var x = (HX0 + s * slot + 1.1).toFixed(1);
      for (var c = 0; c < 3; c++) {
        var r = document.createElementNS(ns, "rect");
        attr(r, "x", x);
        attr(r, "width", bw);
        attr(r, "height", "0");
        attr(r, "fill", cols[c]);
        attr(r, "opacity", "0.85");
        g.appendChild(r);
        list.push(r);
      }
    }
    return list;
  }
  // a bar of 0.3 px or less is not drawn (height 0 renders nothing)
  function histBar(r, y, h) {
    if (h > 0.3) {
      attr(r, "y", y.toFixed(1));
      attr(r, "height", h.toFixed(1));
    } else {
      attr(r, "height", "0");
    }
  }

  function drawHist() {
    var n = hist.length; // closed buckets; the running one (cur) follows them
    var maxUp = 0.02, maxDn = 0.02; // kWh per bucket, floor for the scale
    var sumEv = 0, sumIce = 0;
    var b;
    for (var i = 0; i <= n; i++) {
      b = i < n ? hist[i] : cur;
      maxUp = Math.max(maxUp, b.ev + b.ice);
      maxDn = Math.max(maxDn, b.rec);
      sumEv += b.ev;
      sumIce += b.ice;
    }
    if (!bars) { bars = makeBars(); }
    // closed buckets change only when one closes or the scale moves; else just the running one
    var full = drawn.gen !== histGen || drawn.up !== maxUp || drawn.dn !== maxDn;
    drawn.gen = histGen;
    drawn.up = maxUp;
    drawn.dn = maxDn;
    var off = BUCKETS - 1 - n; // slot of hist[0]
    for (var s = full ? 0 : BUCKETS - 1; s < BUCKETS; s++) {
      var j = s - off;
      var hEv = 0, hIce = 0, hRec = 0;
      if (j >= 0) {
        b = j < n ? hist[j] : cur;
        hEv = HUP * b.ev / maxUp;
        hIce = HUP * b.ice / maxUp;
        hRec = HDOWN * b.rec / maxDn;
      }
      histBar(bars[3 * s], HBASE - hEv, hEv);
      histBar(bars[3 * s + 1], HBASE - hEv - hIce, hIce);
      histBar(bars[3 * s + 2], HBASE + 1, hRec);
    }
    var tot = sumEv + sumIce;
    txt($.share, tot > 0.005 ? Math.round(100 * sumEv / tot) + " %" : "--");
  }

  // ------------------------------------------------------------------ chips
  function drawChips(list) {
    var sig = list.map(function (c) { return c[0] + c[1] + (c[2] ? "!" : ""); }).join("|");
    if (sig === chipSig) { return; }
    chipSig = sig;
    var g = $.chips;
    var ns = "http://www.w3.org/2000/svg";
    while (g.firstChild) { g.removeChild(g.firstChild); }
    blinkEls = $.ice ? [$.ice] : [];
    var x = 352;
    for (var i = 0; i < list.length && i < 4; i++) {
      var c = list[i];
      var grp = document.createElementNS(ns, "g");
      grp.__blink = !!c[2];
      var r = document.createElementNS(ns, "rect");
      var t = document.createElementNS(ns, "text");
      t.setAttribute("y", "189.4");
      t.setAttribute("font-size", "9");
      t.setAttribute("font-weight", "700");
      t.setAttribute("letter-spacing", "0.6");
      t.setAttribute("text-anchor", "middle");
      t.setAttribute("fill", c[1] === C.muted ? C.muted : C.text);
      t.textContent = c[0];
      grp.appendChild(r);
      grp.appendChild(t);
      g.appendChild(grp);
      blinkEls.push(grp);
      var w = fitText(t, 60) + 11;
      if (x + w > 505) { g.removeChild(grp); break; }
      r.setAttribute("x", x);
      r.setAttribute("y", "180");
      r.setAttribute("width", w.toFixed(1));
      r.setAttribute("height", "13");
      r.setAttribute("rx", "6.5");
      r.setAttribute("fill", C.dark);
      r.setAttribute("stroke", c[1]);
      r.setAttribute("stroke-width", "1.2");
      t.setAttribute("x", (x + w / 2).toFixed(1));
      x += w + 4;
    }
  }

  // ----------------------------------------------------------- trailer page
  function isTrlPage(d, trlOn, trA) {
    return (trlOn || trA || window.etk854hybridCdView === "TRAILER") && str(d.tsa) !== null;
  }
  // page of the left area; without orf exactly isTrlPage()
  function pageOf(d, trlOn, trA) {
    var orf = str(d.orf);
    if (orf !== null) {
      var v = window.etk854hybridCdView;
      if (v === "OFFROAD" || (v !== "TRAILER" && ORF_ARMED[orf] === 1)) { return PG_ORF; }
    }
    return isTrlPage(d, trlOn, trA) ? PG_TRL : PG_FLOW;
  }
  // drawbar row live / parked (hysteresis on speed; no spd key -> live)
  function fxTrack(d) {
    var v = num(d.spd);
    if (v === null || Math.abs(v) >= FX_ON_KMH) { fxLive = true; }
    else if (Math.abs(v) < FX_OFF_KMH) { fxLive = false; }
  }
  // row value text + colour; with lbl, squeezed into the space right of that label
  function rowVal(el, v, col, lbl) {
    if (!el) { return; }
    if (el.__t !== v) {
      txt(el, v);
      if (lbl) {
        var lw = 0;
        try { lw = lbl.getComputedTextLength(); } catch (e) { lw = 0; }
        fitText(el, Math.max(40, 338 - 196 - lw - 8));
      }
    }
    attr(el, "fill", col);
  }

  function applyTrailer(d, trlOn, trA, imperial, stg, k, lamp) {
    // stability state; a coupled trailer with trailer mode off does not arm it
    var tsa = str(d.tsa) || "OFF";
    var S = TSA_STATE[tsa] || [tsa.replace(/_/g, " "), C.muted];
    var stTxt = S[0], stCol = S[1];
    if (tsa === "ACTIVE" && lamp) { stCol = C.red; }
    if (tsa === "OFF" && trA && !trlOn) { stTxt = "OFF (TRAILER MODE)"; stCol = C.amber; }
    rowVal($.tvSt, stTxt, stCol, $.tlSt);

    // sway meter 0..1.5 (1.0 = stage-2 threshold)
    var sw = num(d.tsSw) || 0;
    attr($.tvSwBar, "width", (92 * clamp01(sw / 1.5)).toFixed(1));
    attr($.tvSwBar, "fill", sw < 0.5 ? C.blue : (sw < 1 ? C.amber : C.red));

    // drawbar force: coupled trailer, usable pin, moving
    var lp = str(d.tsLp), fx = num(d.tsFx);
    fxTrack(d);
    var fxTxt = "--", fxCol = C.muted, dir = 0;
    if (trA && fxLive && fx !== null && (lp === "OK" || lp === "UNTARED")) {
      var fa = Math.abs(fx);
      var mag = imperial ? Math.round(fa * N_TO_LBF) + " lbf" : (fa / 1000).toFixed(1) + " kN";
      if (fa < 50) { fxTxt = imperial ? "0 lbf" : "0.0 kN"; fxCol = C.text; }
      else if (fx > 0) { fxTxt = "PULL " + mag; fxCol = C.text; dir = 1; }
      else { fxTxt = "PUSH " + mag; fxCol = C.amber; dir = -1; }
    }
    rowVal($.tvFx, fxTxt, fxCol);
    attr($.tArr, "opacity", dir !== 0 ? "1" : "0");
    if (dir !== 0) {
      attr($.tArr, "points", dir > 0 ? ARR_PULL : ARR_PUSH);
      attr($.tArr, "fill", dir > 0 ? C.blueLt : C.amber);
    }

    // tongue load (signed estimate + state); masses by the weight unit uW
    var lb = d.uW === "lb";
    var ts = trA ? str(d.tsTs) : null, tg = num(d.tsTg);
    var tgVal = tg === null ? "--" : (lb ? Math.round(tg * KG_TO_LB) + " lb" : Math.round(tg) + " kg");
    var tgTxt = "--", tgCol = C.muted;
    if (ts === "OK") { tgTxt = tgVal; tgCol = C.text; }
    else if (ts === "LOW") { tgTxt = "LOW " + tgVal; tgCol = C.red; }
    else if (ts === "TAIL_HEAVY") { tgTxt = "TAIL-HEAVY"; tgCol = C.red; }
    rowVal($.tvTg, tgTxt, tgCol);

    // mass estimate (-1 = learning); "EST." because the condensed "~" reads as a minus in game
    var m = num(d.tsM), mTxt = "--", mCol = C.muted;
    if (trA && m !== null) {
      if (m >= 0) {
        mTxt = "EST. " + (lb ? 10 * Math.round(m * KG_TO_LB / 10) + " lb" : 10 * Math.round(m / 10) + " kg");
        mCol = C.text;
      } else { mTxt = "LEARNING"; }
    }
    rowVal($.tvM, mTxt, mCol, $.tlM);

    // rear-axle steering selector (row "NOT FITTED" without the part)
    var sel = str(d.rsSel), rsTxt, rsCol = C.text;
    if (sel === null) { rsTxt = "NOT FITTED"; rsCol = C.muted; }
    else if (str(d.rsSt) === "FAULT") { rsTxt = "FAULT"; rsCol = C.red; }
    else {
      rsTxt = RS_SEL[sel] || sel;
      if (sel === "OFF") { rsCol = C.muted; }
      else if (str(d.rsMd) === "TRAILER") { rsTxt += " \u00b7 TRAILER"; }
    }
    rowVal($.tvRs, rsTxt, rsCol, $.tlRs);

    // leveling state + applied lift
    var lvl = str(d.lvl), mm = num(d.lvlMm), lvTxt = "--", lvCol = C.muted;
    if (lvl !== null) {
      var r = mm === null ? null : Math.round(mm);
      lvTxt = lvl + (r === null ? "" : " " + (r > 0 ? "+" : "") + r + " mm");
      lvCol = lvl === "FAULT" ? C.red : (lvl === "MAX" ? C.amber : C.text);
    }
    rowVal($.tvLv, lvTxt, lvCol);

    // recommended maximum speed (sign); banner visibility is set in apply()
    var vr = num(d.tsVr);
    txt($.tVr, (vr === null || vr <= 0) ? "--" : String(imperial ? 5 * Math.round(vr * KM_TO_MI / 5) : Math.round(vr)));
    txt($.tVrU, imperial ? "mph" : "km/h");

    // schematic: dashed trailer while nothing is coupled (pinned trailer mode)
    attr($.tBox, "stroke-dasharray", trA ? "none" : "4 3");
    attr($.tBox, "stroke", !trA ? C.dim : (lamp ? C.red : (stg >= 1 || k >= 1 ? C.amber : C.dim)));
    attr($.tBar, "stroke", trA ? C.muted : C.dim);
  }

  // ----------------------------------------------------------- offroad page
  // unsigned whole degrees, with L / R for steering angles
  function angTxt(v, lr) {
    if (v === null) { return "--"; }
    var a = Math.round(Math.abs(v));
    return a + "\u00b0" + (lr && a > 0 ? (v > 0 ? " R" : " L") : "");
  }
  // inclinometer: icon turned in 0.5 deg steps (written on change only), amber from warn
  function tilt(car, val, v, warn, cx) {
    var q = v === null ? 0 : Math.max(-TILT_ICON_MAX, Math.min(TILT_ICON_MAX, Math.round(v * 2) / 2));
    if (car.__q !== q) { car.__q = q; attr(car, "transform", "rotate(" + q + " " + cx + " 104)"); }
    var hot = v !== null && Math.abs(v) >= warn;
    attr(car, "stroke", hot ? C.amber : C.blueLt);
    txt(val, angTxt(v, false));
    attr(val, "fill", v === null ? C.muted : (hot ? C.amber : C.text));
  }
  function speedTxt(kmh, imperial) {
    return imperial ? Math.round(kmh * KM_TO_MI) + " mph" : Math.round(kmh) + " km/h";
  }

  function applyOffroad(d, imperial) {
    tilt($.oPCar, $.oPV, num(d.pit), TILT_WARN_PITCH, 48);
    tilt($.oRCar, $.oRV, num(d.rol), TILT_WARN_ROLL, 134);

    // level state; lowered for speed names the threshold
    var orf = str(d.orf) || "OFF";
    var lv = orf === "SPEED" ? null : (ORF_LV[orf] || [orf.replace(/_/g, " "), C.muted]);
    rowVal($.ovLv, lv ? lv[0] : "LOWERED >" + speedTxt(ORF_HI_KMH, imperial), lv ? lv[1] : C.amber, $.olLv);

    // body lift of the offroad level (mm, inches with imperial lengths)
    var mm = num(d.orfMm), mmTxt = "--";
    if (mm !== null) {
      var lift = imperial ? Math.round(mm / 2.54) / 10 : Math.round(mm);
      mmTxt = (lift > 0 ? "+" : "") + (imperial ? lift.toFixed(1) + " in" : lift + " mm");
    }
    rowVal($.ovMm, mmTxt, (mm !== null && mm >= 0.5) ? C.text : C.muted, $.olMm);

    // rear differential lock in 5 % steps (as the HUD), HOLD = slip hold engaged
    var dlTxt = "--", dlCol = C.muted;
    if (str(d.dlP) !== null) {
      var pct = Math.round(20 * clamp01(num(d.dl) || 0)) * 5;
      var hold = (num(d.dh) || 0) > 0.5;
      dlTxt = pct + " %" + (hold ? " HOLD" : "");
      dlCol = hold ? C.green : (pct > 0 ? C.text : C.muted);
    }
    rowVal($.ovDl, dlTxt, dlCol, $.olDl);

    // centre coupling: offroad minimum lock, stock coupling, front disconnected
    var awd = str(d.awd), clTxt = "--", clCol = C.muted;
    if (awd === "2WD") { clTxt = "OPEN (2WD)"; }
    else if (awd !== null) {
      var cl = num(d.cl) || 0;
      if (cl > 0.005) { clTxt = "PRELOAD " + Math.round(cl * 100) + " %"; clCol = C.blueLt; }
      else { clTxt = "AUTO"; clCol = C.text; }
    }
    rowVal($.ovCl, clTxt, clCol, $.olCl);

    // steering: front road-wheel angle, rear-axle steering angle when fitted
    var sf = num(d.sfa);
    rowVal($.ovSf, angTxt(sf, true), sf === null ? C.muted : C.text, $.olSf);
    var sel = str(d.rsSel), srTxt, srCol = C.text;
    if (sel === null) { srTxt = "NOT FITTED"; srCol = C.muted; }
    else if (str(d.rsSt) === "FAULT") { srTxt = "FAULT"; srCol = C.red; }
    else if (sel === "OFF" || str(d.rsSt) === "OFF") { srTxt = "OFF"; srCol = C.muted; }
    else { srTxt = angTxt(num(d.sra), true); }
    rowVal($.ovSr, srTxt, srCol, $.olSr);

    // hill descent control: row only with the channel
    var hdc = num(d.hdc);
    attr($.olHd, "opacity", hdc === null ? "0" : "1");
    attr($.ovHd, "opacity", hdc === null ? "0" : "1");
    if (hdc !== null) {
      var hk = num(d.hdcK), hs = (hk !== null && hk > 0) ? " " + speedTxt(hk, imperial) : "";
      var hdTxt = "OFF", hdCol = C.muted;
      if (hdc >= 1.5) { hdTxt = "ACTIVE" + hs; hdCol = C.green; }
      else if (hdc >= 0.5) { hdTxt = "STANDBY" + hs; hdCol = C.text; }
      rowVal($.ovHd, hdTxt, hdCol, $.olHd);
    }

    // drive torque split at the transfer case (5 % steps); "--" without drive
    var tf = num(d.tqF), tr = num(d.tqR);
    var tot = (tf || 0) + (tr || 0), fp = -1;
    if ((tf !== null || tr !== null) && tot > TQ_MIN_NM) { fp = Math.round(20 * clamp01((tf || 0) / tot)) * 5; }
    var wF = fp < 0 ? 0 : BAR_W * fp / 100, wR = fp < 0 ? 0 : BAR_W - wF;
    attr($.oTqF, "width", wF.toFixed(1));
    attr($.oTqR, "width", wR.toFixed(1));
    attr($.oTqR, "x", (10 + BAR_W - wR).toFixed(1));
    txt($.oTqFV, fp < 0 ? "FRONT --" : "FRONT " + fp + " %");
    txt($.oTqRV, fp < 0 ? "REAR --" : "REAR " + (100 - fp) + " %");
    attr($.oTqFV, "fill", fp < 0 ? C.muted : C.text);
    attr($.oTqRV, "fill", fp < 0 ? C.muted : C.text);
  }

  // --------------------------------------------------------- charging card
  function hhmm(dt) {
    return ("0" + dt.getHours()).slice(-2) + ":" + ("0" + dt.getMinutes()).slice(-2);
  }
  // minutes -> "1 h 32 min" / "45 min" / "< 1 min" (rounded up: the car is not done before)
  function fmtEta(m) {
    if (m === null || !(m > 0)) { return "--"; }
    if (m < 1) { return "< 1 min"; }
    var c = Math.ceil(m);
    if (c < 60) { return c + " min"; }
    var h = Math.floor(c / 60), r = c - 60 * h;
    return h + " h " + (r < 10 ? "0" : "") + r + " min";
  }
  function applyCharge(d, show) {
    attr($.chgCard, "opacity", show ? "1" : "0");
    if (!show) { return; }
    var xc = Math.round(num(d.xc));
    var S = CHG_ST[xc] || CHG_ST[2];
    txt($.cTitle, S[0]);
    attr($.cUnder, "width", S[4]);
    attr($.cUnder, "fill", S[2]);
    attr($.cPlug, "stroke", S[2]);
    attr($.cBolt, "fill", S[2]);
    txt($.cState, S[1]);
    attr($.cState, "fill", S[2]);
    txt($.cClock, hhmm(new Date()));
    var soc = num(d.xSoc);
    if (soc !== null) { soc = Math.max(0, Math.min(100, soc)); }
    // floor: 99.6 % must not read 100 % while the car still charges
    txt($.cSoc, soc === null ? "--" : String(Math.floor(soc + 1e-6)));
    var tgt = num(d.xTgt);
    var hasTgt = tgt !== null && tgt > 0;
    txt($.cTgtV, hasTgt ? Math.round(tgt) + " %" : "--");
    var w = soc === null ? 0 : CHG_BAR_W * soc / 100;
    attr($.cBar, "width", w.toFixed(1));
    var showTgt = hasTgt && tgt < 99.5;
    attr($.cTgt, "opacity", showTgt ? "1" : "0");
    if (showTgt) { attr($.cTgt, "x", (CHG_BAR_X + CHG_BAR_W * tgt / 100 - 1).toFixed(1)); }
    // charging: the end of the bar blinks (script-driven, no CSS animation)
    var tip = xc === 2 && w > 0.5;
    if (tip) {
      var tw = Math.min(CHG_TIP_W, w);
      attr($.cTip, "x", (CHG_BAR_X + w - tw).toFixed(1));
      attr($.cTip, "width", tw.toFixed(1));
    }
    attr($.cTip, "opacity", tip ? ((now() % CHG_BLINK_MS) < CHG_BLINK_MS / 2 ? "0.95" : "0.25") : "0");
    var kwv = num(d.xKw);
    txt($.cKw, xc === 2 && kwv !== null && kwv >= 0.05 ? kwv.toFixed(1) + " kW" : "--");
    var eta = xc === 3 ? null : num(d.xEta);
    txt($.cEta, fmtEta(eta));
    txt($.cEnd, eta !== null && eta > 0 ? hhmm(new Date(Date.now() + Math.ceil(eta) * 60000)) : "--");
    txt($.cHint, S[3] + (xc === 3 && hasTgt ? " (" + Math.round(tgt) + " %)" : ""));
  }

  // ------------------------------------------------------------------ apply
  // Page hidden under the MAP view or the MENU panel: only what depends on every frame.
  function applyCovered(d, dtS) {
    var trlOn = (num(d.trl) || 0) > 0.5;
    var trA = (num(d.trA) || 0) > 0.5;
    if (isTrlPage(d, trlOn, trA)) { fxTrack(d); }
    if (dtS > 0) { histPush(num(d.ev) || 0, num(d.ice) || 0, dtS); }
  }

  // redraw = paint a payload that was already applied (no time step, no history)
  function apply(d, redraw) {
    if (!ready || !d) { return; }
    var dtS = 0;
    if (!redraw) {
      var t = now();
      dtS = lastT ? Math.min(0.25, Math.max(0, (t - lastT) / 1000)) : 0;
      lastT = t;
      lastD = d;
    }

    var ph = str(d.ph);
    var hasVcu = ph !== null;
    var ign = num(d.ign);
    if (ign === null) { ign = ignNav === null ? 2 : ignNav; }
    var on = hasVcu && ign >= 2;
    if (window.etk854hybridCdCovered === true) {
      if (on) { applyCovered(d, dtS); }
      return;
    }

    // charging card: covers everything while a session runs / is complete; then it is the only thing
    // written (the page underneath repaints through its memoised setters when the card goes)
    var xc = num(d.xc);
    var chgOn = xc !== null && xc >= 1 && xc <= 3;
    if (chgOn || $.chgCard.__a.opacity === "1") { applyCharge(d, chgOn); }
    if (chgOn) { return; }

    // header
    var dt = new Date();
    txt($.hClock, ("0" + dt.getHours()).slice(-2) + ":" + ("0" + dt.getMinutes()).slice(-2));
    var amb = num(d.amb);
    txt($.hTemp, amb === null ? "" : fmtTemp(amb, d.uT));
    var imperial = typeof d.uL === "string" && d.uL !== "metric";
    txt($.rngUnit, imperial ? "mi" : "km");
    txt($.consUnit, imperial ? "kWh/100 mi" : "kWh/100 km");

    // standby
    attr($.standby, "opacity", on ? "0" : "1");
    txt($.sbTitle, hasVcu ? "HYBRID SYSTEM" : "ENERGY FLOW");
    txt($.sbSub, hasVcu ? "STANDBY" : "NO HYBRID DATA");
    if (!on) { return; }

    // left area: trailer page (trailer mode on, trailer coupled or pinned by the cockpit panel;
    // needs tsa) or offroad page (level armed or pinned; needs orf), rules in pageOf()
    var trlOn = (num(d.trl) || 0) > 0.5;
    var trA = (num(d.trA) || 0) > 0.5;
    var page = pageOf(d, trlOn, trA);
    var trlPage = page === PG_TRL;
    var tsSt = Math.round(num(d.tsSt) || 0), tsK = Math.round(num(d.tsK) || 0);
    var tsL = (num(d.tsL) || 0) > 0.5;
    attr($.flowPage, "opacity", page === PG_FLOW ? "1" : "0");
    attr($.trlPage, "opacity", trlPage ? "1" : "0");
    attr($.orfPage, "opacity", page === PG_ORF ? "1" : "0");
    var hdr = HDR[page];
    txt($.hTitle, hdr[0]);
    txt($.hSub, hdr[1]);
    attr($.hUnder, "width", hdr[2]);
    attr($.hSub, "x", hdr[3]);
    if (trlPage) { applyTrailer(d, trlOn, trA, imperial, tsSt, tsK, tsL); }
    else if (page === PG_ORF) {
      applyOffroad(d, imperial);
      // trailer page underneath: keep the drawbar hysteresis current (as while covered)
      if (isTrlPage(d, trlOn, trA)) { fxTrack(d); }
    }

    var ev = num(d.ev) || 0;
    var ice = num(d.ice) || 0;
    var total = ev + ice;
    var iceOn = (num(d.on) || 0) > 0.5;
    var sail = (num(d.sail) || 0) > 0.5 || ph === "SAIL";
    var k0 = num(d.k0);
    if (k0 === null) { k0 = iceOn ? 1 : 0; }
    k0 = clamp01(k0);
    var soc = num(d.soc);
    var tgt = num(d.tgt);
    if (tgt !== null && tgt > 1.5) { tgt /= 100; }
    var de = str(d.de), ed = str(d.ed);
    var boost = Math.max(0, Math.min(3, Math.round(num(d.boost) || 0)));
    var evPeak = STAGE_EV_KW[boost], regenPeak = STAGE_REGEN_KW[boost];
    var iceMax = num(d.iceMax);
    if (!(iceMax > 1)) { iceMax = 250; }
    var spd = Math.abs(num(d.spd) || 0);
    var ies = str(d.ies);
    var starting = !!(ies && ICE_STARTING[ies]);
    var awd = str(d.awd);

    // phase badge
    var pk;
    if (sail) { pk = "SAIL"; }
    else if (ph === "CHARGE") { pk = "CHARGE"; }
    else if (ph === "REGEN") { pk = "REGEN"; }
    else if (ph === "HYBRID") { pk = (ice > 10 && ev > Math.max(10, 0.25 * evPeak)) ? "BOOST" : "HYBRID"; }
    else if (ph === "ICE") { pk = "ENGINE"; }
    else if (ph === "EV") { pk = (Math.abs(total) < 1 && spd < 2) ? "READY" : "EDRIVE"; }
    else { pk = iceOn ? "ENGINE" : "READY"; }
    var P = PHASE[pk];
    txt($.phTxt, P[0]);
    attr($.phTxt, "fill", P[1]);
    attr($.phBox, "stroke", P[1]);
    // dr: SPORT + DSC OFF, rear-driven
    var deTxt = (num(d.dr) || 0) > 0.5 ? "SPORT DRIFT" : (DE_LABEL[de] || de || "");
    txt($.modeTxt, deTxt + (ed ? " \u00b7 " + (ED_LABEL[ed] || ed) : ""));

    // flows
    var batOut = !sail && ev > 1, batIn = !sail && ev < -1;
    var drvOut = !sail && total > 1, drvIn = !sail && total < -1;
    var iceFlow = ice > 1 && k0 > 0.5;
    var driveCol = drvIn ? C.green : (ice > 1 ? (ev > 1 ? C.text : C.amber) : C.blue);
    var dMode = drvOut ? "fwd" : (drvIn ? "rev" : "idle");

    // energy-flow schematic: not written while the offroad page hides it (memoised setters
    // repaint it on return); the engine block must not keep blinking underneath
    if (page !== PG_ORF) {
      flow($.hvLn, batOut ? "fwd" : (batIn ? "rev" : "idle"), batIn ? C.green : C.blue);
      flow($.fuelLn, iceOn ? "fwd" : "idle", C.amber);
      flow($.iceLn1, iceFlow ? "fwd" : "idle", C.amber);
      flow($.iceLn2, iceFlow ? "fwd" : "idle", C.amber);
      flow($.emLn, dMode, driveCol);
      flow($.rProp, dMode, driveCol);
      flow($.rA1, dMode, driveCol);
      flow($.rA2, dMode, driveCol);

      // front axle: only drawn with the AWD transfer case, lit while it carries torque
      attr($.frontDrive, "opacity", awd ? "1" : "0");
      var frontOn = awd === "AWD" && Math.abs(num(d.awdNm) || 0) > 5 && (drvOut || drvIn);
      var fMode = frontOn ? dMode : "idle";
      flow($.fProp, fMode, driveCol);
      flow($.fA1, fMode, driveCol);
      flow($.fA2, fMode, driveCol);
      attr($.fDiff, "stroke", frontOn ? driveCol : C.dim);
      attr($.wF, "stroke", frontOn ? driveCol : (awd === "AWD" ? C.faint : C.dim));

      // components
      lit($.ice, starting ? C.blueLt : (iceOn ? C.amber : C.dim), iceOn || starting);
      $.ice.__blink = starting;
      if (blinkEls.indexOf($.ice) < 0) { blinkEls.push($.ice); }
      var emCol = batIn ? C.green : (Math.abs(ev) > 0.5 && !sail ? C.blue : C.dim);
      attr($.emCircle, "stroke", emCol);
      attr($.emBolt, "fill", emCol);
      attr($.gbBox, "stroke", (drvOut || drvIn) ? driveCol : C.dim);
      attr($.rDiff, "stroke", (drvOut || drvIn) ? driveCol : C.dim);
      attr($.wR, "stroke", (drvOut || drvIn) ? driveCol : (sail && spd > 2 ? C.blueLt : C.dim));
      attr($.tankBody, "stroke", iceOn ? C.amber : C.dim);
      var fuel = num(d.fuel);
      attr($.tankFill, "width", fuel === null ? "0" : (44 * clamp01(fuel)).toFixed(1));

      var gap = 1.5 + (1 - k0) * 3;
      var k0Col = k0 > 0.9 ? (iceFlow ? C.amber : C.muted) : (k0 > 0.1 ? C.amber : C.dim);
      attr($.k0A, "x1", (116 - gap).toFixed(2)); attr($.k0A, "x2", (116 - gap).toFixed(2));
      attr($.k0B, "x1", (116 + gap).toFixed(2)); attr($.k0B, "x2", (116 + gap).toFixed(2));
      attr($.k0A, "stroke", k0Col);
      attr($.k0B, "stroke", k0Col);
      attr($.iceLn1, "d", "M108 116 H" + (116 - gap - 1.5).toFixed(2));
      attr($.iceLn2, "d", "M" + (116 + gap + 1.5).toFixed(2) + " 116 H127");
      attr($.k0Lbl, "fill", k0 > 0.1 ? C.muted : C.faint);
    } else {
      $.ice.__blink = false;
    }

    // battery
    var socPct = soc === null ? null : Math.max(0, Math.min(100, soc));
    var low = socPct !== null && socPct < 12;
    txt($.socVal, socPct === null ? "--" : String(Math.round(socPct)));
    txt($.battTxt, socPct === null ? "--%" : Math.round(socPct) + "%");
    attr($.soc, "fill", low ? C.red : C.text);
    attr($.socBar, "width", socPct === null ? "0" : (152 * socPct / 100).toFixed(1));
    attr($.socBar, "fill", low ? C.red : "url(#nSoc)");
    attr($.battFill, "width", socPct === null ? "0" : (44 * socPct / 100).toFixed(1));
    attr($.battFill, "fill", low ? C.red : (batIn ? C.green : C.blue));
    attr($.battBody, "stroke", batIn ? C.green : (batOut ? C.blue : C.dim));
    var showTgt = ed === "BATTERY_CONTROL" && tgt !== null;
    attr($.socTgt, "opacity", showTgt ? "1" : "0");
    if (showTgt) { attr($.socTgt, "x", (352 + 152 * clamp01(tgt) - 1).toFixed(1)); }

    var rng = num(d.rng);
    txt($.rngVal, (rng === null || rng < 0) ? "--" : String(Math.round(imperial ? rng * KM_TO_MI : rng)));
    var evAv = num(d.evAv);
    attr($.rngLbl, "fill", evAv === 0 ? C.dim : C.blue);

    // power readouts
    txt($.iceKw, kw(ice));
    attr($.iceKw, "fill", ice > 0.5 ? C.amber : C.muted);
    attr($.iceBar, "width", (152 * clamp01(ice / iceMax)).toFixed(1));
    txt($.evKw, kw(ev));
    attr($.evKw, "fill", ev < -0.5 ? C.green : (ev > 0.5 ? C.blue : C.muted));
    attr($.evBar, "width", (152 * clamp01(ev >= 0 ? ev / evPeak : -ev / regenPeak)).toFixed(1));
    attr($.evBar, "fill", ev < 0 ? C.green : C.blue);
    txt($.sysKw, kw(total));
    attr($.sysKw, "fill", total < -0.5 ? C.green : C.text);

    // chips
    var list = [];
    if (starting) { list.push(["ENGINE START", C.blueLt, true]); }
    // trailer stability intervening (stage or corner); blinks with the DSC lamp
    if (tsSt >= 1 || tsK >= 1) { list.push(["TSA", tsL ? C.red : C.amber, tsL]); }
    var dsc = str(d.dsc);
    if (dsc === "DTC") { list.push(["DTC", C.amber, false]); }
    else if (dsc === "OFF") { list.push(["DSC OFF", C.amber, false]); }
    if (awd) { list.push([awd, awd === "AWD" ? C.blue : C.muted, false]); }
    // the trailer page itself says TRAILER
    if (trlOn && !trlPage) { list.push(["TRAILER", C.amber, false]); }
    // offroad level armed while another page shows (only possible with TRAILER pinned)
    if (page !== PG_ORF && ORF_ARMED[str(d.orf)] === 1) { list.push(["OFFROAD", C.green, false]); }
    var rl = str(d.rl);
    if ((num(d.op) || 0) > 0.5) { list.push(["ONE PEDAL", C.green, false]); }
    // MED is the default level: not shown (as the cluster)
    else if (rl && rl !== "MED") { list.push(["REGEN " + rl, rl === "OFF" ? C.muted : C.green, false]); }
    if (boost > 0) { list.push(["BOOST " + boost, C.orange, false]); }
    drawChips(list);

    // trailer page blink members: after drawChips (it rebuilds blinkEls); visibility via tRs / tRec / tvSw
    var tsRs = (num(d.tsRs) || 0) > 0.5;
    attr($.tRs, "opacity", tsRs ? "1" : "0");
    attr($.tRec, "opacity", tsRs ? "0" : "1");
    if ($.tRsBlink) {
      $.tRsBlink.__blink = tsRs && (tsSt === 3 || tsK === 2);
      if (blinkEls.indexOf($.tRsBlink) < 0) { blinkEls.push($.tRsBlink); }
    }
    if ($.tvSwBlink) {
      $.tvSwBlink.__blink = tsSt >= 2;
      if (blinkEls.indexOf($.tvSwBlink) < 0) { blinkEls.push($.tvSwBlink); }
    }

    // consumption + history
    var cons = num(d.cons);
    txt($.consVal, cons === null ? "--" : (imperial ? cons / KM_TO_MI : cons).toFixed(1));

    // on-board computer: tank litres, instantaneous in the ENGINE row, trip
    var mpg = typeof d.uC === "string" && d.uC !== "metric";
    var gal = d.uV === "gal";
    var fl = num(d.fl);
    txt($.tankTxt, (fl === null || fl < 0) ? "FUEL" : (gal ? (fl / L_PER_GAL).toFixed(1) + " gal" : Math.round(fl) + " L"));
    attr($.tankTxt, "fill", (fl !== null && fl >= 0 && iceOn) ? C.text : C.muted);
    var fm = str(d.fm);
    var ic = "";
    if (fm === "l100") {
      var fi = num(d.fi);
      if (fi !== null && fi >= 0) { ic = mpg ? mpgOf(fi) + " mpg" : fi.toFixed(1) + " L/100 km"; }
    } else if (fm === "lh") {
      var fh = num(d.fh);
      if (fh !== null) { ic = (gal ? fh / L_PER_GAL : fh).toFixed(1) + (gal ? " gal/h" : " L/h"); }
    }
    if ($.iceCons.__t !== ic) { txt($.iceCons, ic); fitText($.iceCons, 58); }
    var fa = num(d.fa);
    txt($.fuelAvgVal, (fa === null || fa < 0) ? "--" : (mpg ? mpgOf(fa) : fa.toFixed(1)));
    txt($.fuelAvgUnit, mpg ? "mpg" : "L/100 km");
    var tk = num(d.tk);
    txt($.tripVal, tk === null ? "--" : (imperial ? tk * KM_TO_MI : tk).toFixed(1));
    txt($.tripUnit, imperial ? "mi" : "km");
    if (dtS > 0) { histPush(ev, ice, dtS); }
    drawHist();
    animate(page === PG_ORF);
  }

  // ------------------------------------------------------------------- init
  function init() {
    var ids = ["hTemp", "hClock", "phBox", "phTxt", "modeTxt", "wF", "wR", "frontDrive", "fProp", "fA1", "fA2", "fDiff",
      "fuelLn", "hvLn", "iceLn1", "iceLn2", "emLn", "rProp", "rA1", "rA2", "ice", "k0A", "k0B", "k0Lbl", "emBolt",
      "rDiff", "tankFill", "battBody", "battFill", "battTxt", "soc", "socVal", "rngLbl",
      "rngVal", "rngUnit", "consUnit", "socBar", "socTgt", "iceKw", "iceBar", "evKw", "evBar", "sysKw", "chips", "hist", "consVal", "share",
      "tankTxt", "iceCons", "fuelAvgVal", "fuelAvgUnit", "tripVal", "tripUnit",
      "standby", "sbTitle", "sbSub",
      // header + trailer page
      "hTitle", "hUnder", "hSub", "flowPage", "trlPage", "tBar", "tBox", "tArr",
      "tVr", "tVrU", "tRec", "tRs", "tRsBlink", "tlSt", "tlM", "tlRs", "tvSt",
      "tvSwBlink", "tvSwBar", "tvFx", "tvTg", "tvM", "tvRs", "tvLv",
      // offroad page
      "orfPage", "oPCar", "oRCar", "oPV", "oRV", "oTqF", "oTqR", "oTqFV", "oTqRV",
      "olLv", "olMm", "olDl", "olCl", "olSf", "olSr", "olHd", "ovLv", "ovMm", "ovDl", "ovCl", "ovSf", "ovSr", "ovHd",
      // charging card
      "chgCard", "cTitle", "cUnder", "cClock", "cPlug", "cBolt", "cState", "cSoc", "cTgtV", "cBar", "cTip", "cTgt",
      "cKw", "cEta", "cEnd", "cHint"];
    for (var i = 0; i < ids.length; i++) { $[ids[i]] = document.getElementById(ids[i]); }
    $.emCircle = document.querySelector("#em circle");
    $.gbBox = document.querySelector("#gb rect");
    $.tankBody = document.querySelector("#tank rect");
    // memo = the HTML state, so a car without the offroad level never writes these
    $.orfPage.__a = { opacity: "0" };
    $.olHd.__a = { opacity: "0" };
    $.ovHd.__a = { opacity: "0" };
    $.chgCard.__a = { opacity: "0" };
    ready = true;

    var q = window.__etk854nq || {};
    ignNav = typeof q.ign === "number" ? q.ign : null;
    window.etk854hybridUpdate = function (d) { stopDemo(); apply(d); };
    // cockpit panel: its MAP / MENU layer went away
    window.etk854hybridCdRedraw = function () { if (lastD) { apply(lastD, true); } };
    var mapUpd = window.map.updateData; // chain the cockpit panel's MAP view
    window.map.updateData = function (g) {
      if (g && typeof g.ignitionLevel === "number") { ignNav = g.ignitionLevel; }
      if (mapUpd) { mapUpd(g); }
    };
    if (q.data) { apply(q.data); }
    window.__etk854nq = null;

    // demo only in a desktop browser (in game: local:// and `beamng`); real data stops it
    var inGame = /^local:/i.test(String(window.location.href)) || typeof beamng !== "undefined";
    var hash = String(window.location.hash || "");
    if ((!inGame || hash.indexOf("demo") >= 0) && !q.data) { startDemo(hash); }
  }

  // =================================================================== DEMO
  function demoFrame(state, t) {
    var D = {
      soc: 78, tgt: 0.9, ph: "EV", de: "COMFORT", ed: "AUTO_EDRIVE", ev: 0, ice: 0, k0: 0, ies: "OFF", on: 0,
      sail: 0, chg: "OFF", trl: 0, lvl: "LEVEL", fan: 0, boost: 0, evAv: 1, evFr: 1, rl: "MED", op: 0, dsc: "DSC",
      prog: "COMFORT", spd: 50, gear: "D", gi: 4, ign: 2, rng: 41, cons: 19.6, cap: 13.5, use: 9.2, iceMax: 250,
      fuel: 0.72, amb: 17.5, wt: 88,
      fl: 38.4, fcap: 50, frng: 480, fm: "ev", fi: 0, fh: 0, fa: 6.8, tk: 128.4
    };
    var s = state, w = Math.sin(t * 1.3) * 0.5 + 0.5;
    if (s === "anim") {
      var c = t % 36;
      s = c < 4 ? "ready" : c < 10 ? "ev" : c < 14 ? "sail" : c < 18 ? "regen" : c < 24 ? "boost" : c < 30 ? "charge" : "awd";
    }
    switch (s) {
      case "ready": D.spd = 0; D.gear = "P"; D.gi = 0; break;
      case "ev": D.ev = 38 + 25 * w; break;
      case "sail": D.ph = "SAIL"; D.sail = 1; D.spd = 92; break;
      case "regen": D.ph = "REGEN"; D.ev = -30 - 15 * w; D.spd = 70; break;
      case "boost":
        D.ph = "HYBRID"; D.on = 1; D.ies = "ON"; D.k0 = 1; D.ice = 190 + 30 * w; D.ev = 76; D.de = "SPORT";
        D.prog = "SPORT+"; D.dsc = "DTC"; D.spd = 118; D.fm = "l100"; D.fi = 24.8 + 3 * w; break;
      case "hybrid":
        D.ph = "HYBRID"; D.on = 1; D.ies = "ON"; D.k0 = 1; D.ice = 80 + 10 * w; D.ev = 12; D.spd = 95;
        D.fm = "l100"; D.fi = 8.6 + 1.2 * w; break;
      case "ice":
        D.ph = "ICE"; D.on = 1; D.ies = "ON"; D.k0 = 1; D.ice = 48 + 8 * w; D.soc = 16; D.spd = 130;
        D.fm = "l100"; D.fi = 7.1 + 0.6 * w; break;
      case "charge":
        D.ph = "CHARGE"; D.on = 1; D.ies = "ON"; D.k0 = 1; D.ice = 72 + 6 * w; D.ev = -26; D.ed = "BATTERY_CONTROL";
        D.soc = 55; D.tgt = 0.8; D.chg = "CRUISE"; D.spd = 100; D.fm = "l100"; D.fi = 10.2 + 0.5 * w; break;
      case "start": D.ies = "SYNC"; D.on = 1; D.k0 = 0.4; D.ev = 64; D.spd = 60; break;
      case "awd":
        D.awd = "AWD"; D.awdNm = 140; D.ph = "HYBRID"; D.on = 1; D.ies = "ON"; D.k0 = 1; D.ice = 120 + 20 * w;
        D.ev = 45; D.trl = 1; D.spd = 80; D.fm = "l100"; D.fi = 11.4 + 1.5 * w; break;
      case "imperial":
        D.ev = 30 + 20 * w; D.uL = "imperial"; D.uT = "f"; D.uC = "imperial"; D.uV = "gal"; D.uW = "lb";
        D.rl = "HIGH"; break;
      case "drift":
        D.de = "SPORT"; D.dr = 1; D.dsc = "OFF"; D.rl = "OFF"; D.ph = "ICE"; D.on = 1; D.ies = "ON"; D.k0 = 1;
        D.ice = 150 + 40 * w; D.spd = 60; D.fm = "l100"; D.fi = 21 + 4 * w; break;
      case "off": D.ign = 1; break;
      case "nodata": D = { ign: 2, spd: 0 }; break;
      case "trailer": case "trailersway": case "trailerpush": case "trailertail": case "trailerpark":
        trailerDemo(D, s, w); break;
      case "offroad": case "offroadclimb": case "offroadspeed": case "offroadhdc": case "offroadtrl":
        offroadDemo(D, s, w); break;
      case "charging": case "chargingstart": case "chargingdone":
        chargeDemo(D, s); break;
      default: break;
    }
    return D;
  }

  // trailer page states, only via the hash (#demo=trailer ...), not in "anim"
  function trailerDemo(D, s, w) {
    D.ph = "HYBRID"; D.on = 1; D.ies = "ON"; D.k0 = 1; D.ice = 95 + 15 * w; D.ev = 18; D.awd = "AWD"; D.awdNm = 160;
    D.fm = "l100"; D.fi = 14.2 + 1.5 * w; D.trl = 1; D.trA = 1; D.lvl = "LEVEL"; D.lvlMm = 9; D.spd = 88;
    D.tsa = "READY"; D.tsSt = 0; D.tsK = 0; D.tsL = 0; D.tsSw = 0.12 + 0.08 * w; D.tsFx = 1200; D.tsTg = 200;
    D.tsTs = "OK"; D.tsM = 1450; D.tsMq = 1; D.tsLp = "OK"; D.tsVr = 100; D.tsRs = 0;
    D.rsSel = "DSC"; D.rsMd = "TRAILER"; D.rsSt = "ACTIVE";
    if (s === "trailersway" || s === "trailerpush") {
      // wheel torque held at zero during the braking stages
      D.ph = "ICE"; D.ice = 4; D.ev = 0; D.fi = 1.8; D.tsa = "ACTIVE"; D.tsL = 1;
    }
    if (s === "trailersway") { D.tsSt = 2; D.tsRs = 0; D.tsSw = 1.1; D.tsFx = -300; D.spd = 112; }
    else if (s === "trailerpush") { D.tsSt = 3; D.tsRs = 1; D.tsVr = 95; D.tsSw = 1.3; D.tsFx = -650; D.spd = 104; }
    else if (s === "trailertail") { D.tsTs = "TAIL_HEAVY"; D.tsTg = -170; D.tsVr = 80; D.tsRs = 1; D.spd = 92; }
    else if (s === "trailerpark") {
      // parked: the pin preload reads PUSH ~1 kN, the drawbar shows "--"
      D.ph = "READY"; D.on = 0; D.ies = "OFF"; D.k0 = 0; D.ice = 0; D.ev = 0; D.fm = "ev"; D.fi = 0;
      D.spd = 0; D.gear = "P"; D.gi = 0; D.tsa = "STANDBY"; D.tsSw = 0; D.tsFx = -1000; D.tsTg = 180; D.tsM = 1020;
    }
  }

  // offroad page states, only via the hash (#demo=offroad ...): offroad level ON on flat ground
  // (HDC switched off), climbing 20 deg with 10 deg roll and the rear lock closed (HDC armed),
  // lowered for speed, hill descent controlling, ON with a trailer coupled (offroad page wins, TRAILER chip)
  function offroadDemo(D, s, w) {
    D.ph = "HYBRID"; D.on = 1; D.ies = "ON"; D.k0 = 1; D.ice = 22 + 4 * w; D.ev = 9; D.awd = "AWD"; D.awdNm = 140;
    D.fm = "l100"; D.fi = 16.5; D.spd = 12; D.gi = 1; D.lvl = "LEVEL";
    D.orf = "ON"; D.orfMm = 75; D.pit = 0.3; D.rol = -0.4; D.sfa = 4.2; D.tqF = 168; D.tqR = 252; D.cl = 0.6;
    D.dlP = "OFFROAD"; D.dl = 0.8; D.dh = 0; D.rsSel = "DSC"; D.rsSt = "ACTIVE"; D.rsMd = "NORMAL"; D.sra = -1.6;
    D.hdc = 0; D.hdcK = 0;
    if (s === "offroadclimb") {
      D.pit = 20.2; D.rol = 10.1; D.spd = 6; D.ice = 64 + 6 * w; D.ev = 12; D.tqF = 540; D.tqR = 560;
      D.dl = 1; D.dh = 1; D.sfa = -12.6; D.sra = 3.1; D.fi = 31; D.hdc = 1;
    } else if (s === "offroadspeed") {
      D.orf = "SPEED"; D.orfMm = 31; D.spd = 143; D.ph = "ICE"; D.ice = 92 + 6 * w; D.ev = 0; D.cl = 0; D.dlP = "OPEN"; D.dl = 0;
      D.tqF = 60; D.tqR = 340; D.sfa = 0.2; D.sra = 0.3; D.rsSt = "READY"; D.fi = 9.4; D.gi = 7;
    } else if (s === "offroadhdc") {
      D.pit = -17.6; D.rol = 2.4; D.spd = 8; D.ph = "REGEN"; D.ice = 0; D.on = 0; D.ies = "OFF"; D.k0 = 0; D.ev = -6;
      D.fm = "ev"; D.fi = 0; D.hdc = 2; D.hdcK = 8; D.tqF = -40; D.tqR = -60; D.dl = 0.3; D.cl = 0.6; D.sfa = 1.4;
    } else if (s === "offroadtrl") {
      D.trl = 1; D.trA = 1; D.tsa = "READY"; D.tsSt = 0; D.tsK = 0; D.tsL = 0; D.tsSw = 0.05; D.tsFx = 2400; D.tsTg = 160;
      D.tsTs = "OK"; D.tsM = 1200; D.tsMq = 1; D.tsLp = "OK"; D.tsVr = 80; D.tsRs = 0; D.rsMd = "TRAILER"; D.pit = 8.4;
    }
  }

  // charging card states, only via the hash (#demo=charging ...): car off at a charging station,
  // charging at 7.2 kW from 64 %, connecting at 22 %, complete at 100 % (times = the controller model)
  function chargeDemo(D, s) {
    D.ign = 0; D.spd = 0; D.ph = "READY"; D.ev = 0; D.ice = 0; D.gear = "P"; D.gi = 0;
    D.xc = 2; D.xKw = 7.2; D.xSoc = 64.3; D.xEta = 47.1; D.xTgt = 100;
    if (s === "chargingstart") { D.xc = 1; D.xKw = 0; D.xSoc = 22.0; D.xEta = 94.7; }
    else if (s === "chargingdone") { D.xc = 3; D.xKw = 0; D.xSoc = 100; D.xEta = 0; }
  }

  function seedHistory() {
    // plausible 15 min so the chart is not empty in the preview
    for (var i = 0; i < BUCKETS - 1; i++) {
      var ph = i % 10;
      hist.push({
        ev: ph < 5 ? 0.12 + 0.05 * Math.sin(i) : 0.02,
        ice: ph >= 5 && ph < 8 ? 0.35 + 0.1 * Math.cos(i) : 0,
        rec: ph === 4 || ph === 8 ? 0.08 : 0.02 + 0.015 * Math.sin(i * 2)
      });
    }
    histGen++;
  }

  function startDemo(hash) {
    var m = /demo=([a-z]+)/.exec(hash);
    var state = m ? m[1] : "anim";
    seedHistory();
    var t0 = now();
    demo = setInterval(function () { apply(demoFrame(state, (now() - t0) / 1000)); }, 66);
    apply(demoFrame(state, 0));
  }
  function stopDemo() {
    if (demo) {
      clearInterval(demo);
      demo = null;
      hist = [];
      cur = { ev: 0, ice: 0, rec: 0, t: 0 };
      histGen++;
    }
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
