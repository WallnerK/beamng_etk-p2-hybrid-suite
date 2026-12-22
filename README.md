# ETK 854 ActiveHybrid: P2 plug-in hybrid wagon with 8-speed automatic and xAllrad

**P2 hybrid with K0 clutch and 8-speed, now with Performance Plus and Offroad models**

Version 1.2.0 · 15 configurations · tested with BeamNG.drive 0.41 · [download](https://github.com/WallnerK/beamng_etk-p2-hybrid-suite/releases/latest) · [BeamNG repository](https://www.beamng.com/resources/etk-854-activehybrid-p2-plug-in-hybrid-wagon-with-8-speed-automatic-and-xallrad.39713/) · [wiki](https://github.com/WallnerK/beamng_etk-p2-hybrid-suite/wiki)

![Collage of the Performance Plus, the Offroad model, the OFFROAD page on the centre screen and the Actions app](docs/images/hero-collage.jpg)

*ETK 854 ActiveHybrid at a glance: a Performance Plus, an Offroad model with the raised level, the OFFROAD page and the Actions app*

## Quick start

1. **Get the mod:** download `etk_p2_hybrid_suite.zip` from the [latest release](https://github.com/WallnerK/beamng_etk-p2-hybrid-suite/releases/latest) and move it into your mods folder (`%LOCALAPPDATA%\BeamNG\BeamNG.drive\current\mods`) without unpacking it, or subscribe to it in the in-game repository.
2. **Activate it** in the mod manager.
3. **Optional, but recommended:** add the two UI apps **ETK 854 ActiveHybrid Cockpit** and **ETK 854 ActiveHybrid Actions** to your UI.
4. **Spawn** one of the fifteen configurations from the **ETK ActiveHybrid** tile in the vehicle selector (Ctrl+E) and enjoy.

**New in 1.2.0:** five new models. The **Performance Plus** flagships (40e with 834 PS, 35d with 772 PS) carry the strongest e-machine stage, the **Offroad** models stand about 65 mm higher at the push of a button, and the **Hauling** model now also comes as a 40e. The car no longer holds its power back when you pull out of a slow corner, and when you lift off, the power is really gone. **Hill descent control**, a **cruise control that recuperates downhill**, a **charge port**, a **radial menu** folder and driving modes that stay after a reset round it off.

**The ETK 800 wagon as a plug-in hybrid with the control logic of a real one.** Between the engine and the 8-speed automatic sit a K0 disconnect clutch and an e-machine on the gearbox input shaft, the P2 layout of production plug-in hybrids. A dedicated hybrid control unit decides every frame whether the car drives electrically, sails, boosts or charges; it starts the engine on the move without a jolt and caps the combined torque so the car pulls like a real one. Fifteen configurations, three engine lines.

I drive a six-cylinder diesel wagon myself, and many technical details of this mod are inspired by it: the twin-turbo diesel, the chassis tune, the self-leveling rear and the fuel figures I compare against. The drivetrain and its operating logic are modelled on production plug-in hybrids: the two mode selectors, the engine start through the slipping K0, sailing, the recuperation levels and the torque cap follow how those cars work.

I built this mod with the help of Claude, but countless hours of my own time went into it, with two goals. First, a genuinely realistic P2 hybrid experience: engine, disconnect clutch and e-machine working together the way they do in a real car. That is the main difference to every other EV or hybrid mod I have seen. Second, to change that realistic P2 car the way I would have wished for from the factory: a six-cylinder whose e-machine is not there primarily to save fuel, but to reshape the engine's power curve for more driving fun.

This is a fan project; it is not affiliated with, endorsed by or connected to any car or transmission manufacturer. Mode names only describe what the simulation is modelled on; everything else in game is fictional or BeamNG's own.

## Highlights

- **Performance Plus (new):** 40e with 834 PS / 1190 Nm and 35d with 772 PS / 1320 Nm, 0-100 km/h in 3.0 s and 3.1 s without launch control
- **Offroad models (new):** offroad level, fully locking rear differential, steel underbody guard, OFFROAD page on the centre screen
- **Hill descent control (new)** and **cruise control with recuperation (new)**
- **Charge port (new):** the parked car charges at freeroam stations with a charging display
- **Radial menu (new)** for gamepad and wheel; driving modes stay after a vehicle reset
- **Active rear-axle steering:** counter-phase below about 60 km/h, in-phase above, DSC with a corrected yaw reference, selector OFF / ON + DSC / ON NO DSC
- **Trailer stability:** sway damping in three stages and corner pre-braking, with the tow hitches; two **Hauling** models
- **Cockpit control panel:** centre-screen views ENERGY / MAP / TRAILER / OFFROAD, four cluster views plus AUTO, a MENU panel you click or turn like a rotary controller
- **Real P2 hybrid:** engine → K0 clutch → e-machine → converter → 8-speed, the e-machine a true powertrain device
- **Two selectors:** Driving Experience (COMFORT / ECO PRO / SPORT) × EV mode (AUTO EV / MAX EV / BATTERY CONTROL)
- **Jolt-free engine starts** on the move, **sailing**, **four recuperation levels** up to **one-pedal driving**, **EV creep**
- **Launch control** with the e-machine as generator load: 0-100 km/h in 3.1 s (40e Performance xAllrad) to 4.6 s (30e)
- **8-speed shift program** that plans with the hybrid, **DSC / DTC** on both power sources, **limited-slip rear differential**, **xAllrad** with 2WD mode
- **Adaptive dampers, self-leveling, trailer mode**, tow hitches and **trailer air supply**, **cooling package** with PWM fan
- **Hybrid cockpit:** HUD with live energy flow, Actions app, hybrid instrument cluster and centre screen
- **E-boost stages** up to 500 Nm / 200 kW, fitted to the Performance Plus models

## The line-up

![Grid of fifteen in-game shots, three rows of five: 30e, 40e, 40e Performance, 40e Performance AWD, 40e Performance Rear Steer; 40e Performance Hauling, 40e Performance Offroad, 40e Performance Plus, 35d, 35d Performance; 35d Performance AWD with tow hitch, 35d Performance Rear Steer, 35d Performance Hauling, 35d Performance Offroad, 35d Performance Plus. System power on the labels: 368, 412, 678 and 834 PS for the petrol models, 426, 615 and 772 PS for the diesels.](docs/images/lineup-thumbnails.png)

*The fifteen models as their vehicle-selector thumbnails: the eight petrol models first (30e, 40e and the 40e Performance line up to the Plus), then the seven diesel models. Each shows its tier, engine and system power and feature badges (AWD, REAR STEER, TOW HITCH, HAULING, OFFROAD, E-BOOST 3).*

![Dark comparison card. Upper table, petrol: 30e (2.0 four-cylinder, 188 kW / 255 PS / 362 Nm; system 271 kW / 368 PS / 627 Nm, below its 680 Nm cap), 40e (3.0 six-cylinder, 220 kW / 299 PS / 447 Nm; system 303 kW / 412 PS / 680 Nm), 40e Performance (uprated turbo, 415 kW / 565 PS / 704 Nm; system 498 kW / 678 PS / 820 Nm), 40e Performance Plus (same engine; system 613 kW / 834 PS / 1190 Nm). Diesel: 35d (230 kW / 313 PS / 637 Nm; system 313 kW / 426 PS / 680 Nm), 35d Performance (uprated turbo, 369 kW / 502 PS / 888 Nm; system 452 kW / 615 PS / 950 Nm), 35d Performance Plus (same engine; system 568 kW / 772 PS / 1320 Nm). The e-machine has 83 kW / 265 Nm (e-boost stage 0), on the Plus models 200 kW / 500 Nm (stage 3). Two horizontal bars per row show engine in orange and e-machine in blue; where the torque sum exceeds the cap, a red tick marks the cap and the trimmed electric part is hatched. Lower table with fifteen rows; five carry a NEW badge (40e Hauling, 40e Offroad, 40e Plus, 35d Offroad, 35d Plus). Drive: RWD on 30e, 40e, 35d and the two plain Performance models, AWD / 2WD on all others. Axle ratio 3.15 on the 30e and the Offroad models, 2.81 on the rest. Rear steering on the Rear Steer, Hauling, Offroad and Plus models. Offroad level on the Offroad models (with underbody guard) and the Plus models. 3.5 t tow hitch: ball on the 35d Performance xAllrad and the Plus models, ball + pintle hook on the Hauling models, which also have the air compressor. Tyres 245/40 R18, on the Offroad models 235/60 R17, on the Plus models 245/35 R19. Carbon-ceramic brakes on the Performance and Plus models except Offroad, otherwise steel. Weight 1765 to 1995 kg, value 63,500 to 107,610. 0-100 km/h with launch control: 30e 4.6 s, 40e 4.5 s, 40e Performance 4.2 s, 40e Performance xAllrad 3.1 s, 35d 4.5 s, 35d Performance 4.3 s, 35d Performance xAllrad 3.6 s; without launch control 40e Plus 3.0 s, 35d Plus 3.1 s; the other models are not measured. A footer panel lists what every model shares: the P2 module, 13.5 kWh battery with charge port, 50 l tank, limited-slip rear differential, DSC/DTC, adaptive dampers with rear self-leveling, hybrid cluster, centre screen and control panel.](docs/images/schematic-lineup.png)

*The fifteen ETK 854 ActiveHybrid models in two parts. Top: the seven power levels from the 30e to the two Performance Plus flagships, with engine, e-machine and system output; the bars show system power and the torque at the gearbox input against each system torque cap. Bottom: what each model carries, from drive and axle ratio to rear steering, offroad level, tow hitch, compressor, tyres and brakes, plus weight, value and 0-100 km/h.*

All fifteen share the P2 module, the 13.5 kWh battery with a charge port, the 50 l tank, the limited-slip rear differential, DSC / DTC, the adaptive chassis and the hybrid cockpit. The e-machine has 83 kW / 265 Nm (e-boost stage 0); the two Plus models have 200 kW / 500 Nm (stage 3).

| Configuration | Engine | Engine kW / PS / Nm | System kW / PS / Nm | Drive, axle | Weight | Value | Notes |
|---|---|---|---|---|---|---|---|
| **30e** | 2.0 l I4 turbo | 188 / 255 / 362 | 271 / 368 / 627 | RWD, 3.15 | 1765 kg | 63,500 | entry-level model, Pearl White |
| **40e** | 3.0 l I6 turbo | 220 / 299 / 447 | 303 / 412 / 680 | RWD, 2.81 | 1805 kg | 68,500 | default model |
| **40e Performance** | 3.0 l I6, uprated turbo | 415 / 565 / 704 | 498 / 678 / 820 | RWD, 2.81 | 1805 kg | 85,500 | carbon-ceramic brakes, Performance cooling |
| **40e Performance xAllrad** | as above | as above | as above | AWD / 2WD, 2.81 | 1850 kg | 89,400 | + xAllrad |
| **40e Perf. xAllrad Rear Steer** | as above | as above | as above | AWD / 2WD, 2.81 | 1850 kg | 92,200 | + xAllrad, rear-axle steering |
| **40e Perf. xAllrad Hauling** | as above | as above | as above | AWD / 2WD, 2.81 | 1959 kg | 95,260 | + xAllrad, rear-axle steering, 3.5 t heavy-duty hitch with ball and pintle hook, trunk air compressor, trailer stability (new) |
| **40e Perf. xAllrad Offroad** | as above | as above | as above | AWD / 2WD, 3.15 | 1899 kg | 94,800 | + xAllrad, rear-axle steering, offroad level with hill descent control, 17-inch tyres, steel brakes, steel underbody guard, no tow hitch (new) |
| **40e Perf. Plus** | as above | as above | 613 / 834 / 1190 | AWD / 2WD, 2.81 | 1900 kg | 107,610 | e-boost stage 3, xAllrad, rear-axle steering, offroad level with hill descent control, heavy-duty tow hitch, trailer stability, 19-inch wheels, sport bumpers and seats (new) |
| **35d** | 3.0 l I6 twin-turbo diesel | 230 / 313 / 637 | 313 / 426 / 680 | RWD, 2.81 | 1835 kg | 72,200 | diesel instrument cluster |
| **35d Performance** | 3.0 l I6 diesel, uprated turbo | 369 / 502 / 888 | 452 / 615 / 950 | RWD, 2.81 | 1835 kg | 84,250 | carbon-ceramic brakes, Performance cooling |
| **35d Performance xAllrad** | as above | as above | as above | AWD / 2WD, 2.81 | 1930 kg | 88,150 | + xAllrad, heavy-duty tow hitch, trailer stability |
| **35d Perf. xAllrad Rear Steer** | as above | as above | as above | AWD / 2WD, 2.81 | 1886 kg | 88,900 | + xAllrad, rear-axle steering, no tow hitch |
| **35d Perf. xAllrad Hauling** | as above | as above | as above | AWD / 2WD, 2.81 | 1995 kg | 91,960 | + xAllrad, rear-axle steering, 3.5 t heavy-duty hitch with ball and pintle hook, trunk air compressor, trailer stability |
| **35d Perf. xAllrad Offroad** | as above | as above | as above | AWD / 2WD, 3.15 | 1935 kg | 91,500 | + xAllrad, rear-axle steering, offroad level with hill descent control, 17-inch tyres, steel brakes, steel underbody guard, no tow hitch (new) |
| **35d Perf. Plus** | as above | as above | 568 / 772 / 1320 | AWD / 2WD, 2.81 | 1936 kg | 104,310 | e-boost stage 3, xAllrad, rear-axle steering, offroad level with hill descent control, heavy-duty tow hitch, trailer stability, 19-inch wheels, sport bumpers and seats (new) |

The Plus models leave out three things on purpose: the trunk compressor, the steel underbody guard and the offroad tyres.

System power is a nominal figure: engine peak + 83 kW, on the Plus models the combined peak with the 200 kW e-machine. System torque = the system torque cap, or engine + 265 Nm where that is lower.

**0-100 km/h with launch control** (SPORT + DTC, measured on smallgrid): 30e 4.6 s · 40e 4.5 s · 40e Performance 4.2 s · 40e Performance xAllrad 3.1 s · 35d 4.5 s · 35d Performance 4.3 s · 35d Performance xAllrad 3.6 s. The rear-wheel-drive models are limited by traction, which is why xAllrad is so much quicker. Without launch control, in SPORT and with full throttle from rest, the **40e Perf. Plus** needs 3.0 s and the **35d Perf. Plus** 3.1 s; 0-200 km/h takes about 8.1 s and 8.7 s. The Rear Steer, Hauling and Offroad models are not measured yet.

![Torque and power curves of the five ETK 854 ActiveHybrid calibrations](docs/images/chart-power-lineup.png)

*System torque and power of the five calibrations (engine + e-machine at e-boost stage 0, limited by the electronic system torque cap): 30e 627 Nm / 271 kW, 40e 680 Nm / 302 kW, 40e Performance 820 Nm / 498 kW, 35d 680 Nm / 313 kW, 35d Performance 950 Nm / 450 kW. The two Performance Plus models (e-boost stage 3) are not in the chart: 1190 Nm / 613 kW as 40e and 1320 Nm / 568 kW as 35d.*

## Rear-axle steering

The optional part replaces the stock rear suspension 1:1 and turns its two toe links into actuators. Below about 60 km/h the rear wheels steer opposite to the front wheels, up to 3°, so the turning circle shrinks by about 0.6 m. Above it they steer with the front wheels, up to 1.5° (SPORT 1.0°), so lane changes feel calmer. In trailer mode or with a trailer coupled the change-over moves down to 40 km/h and the counter-steer is limited to 1°.

The DSC knows the rear angle and corrects its yaw reference, so it does not mistake the tighter line for oversteer. With **ON + DSC** (default) a stability assist lets the rear wheels counter beginning oversteer before the DSC trims torque or brakes. **ON NO DSC** keeps the steering but no assist: the rear wheels return to straight while the DSC intervenes. **OFF** keeps the rear wheels straight, as without the system, and DSC OFF always switches the rear-axle steering off. The selector is the **R-STEER** row of the Actions app and the CHASSIS tab of the centre-screen panel.

The Rear Steer, Hauling, Offroad and Plus models carry it from the factory. On any other ActiveHybrid you can fit it in the rear suspension slot; I have only driven it on the xAllrad models so far.

## Offroad level and hill descent control

![Offroad model with raised body in a quarry](docs/images/offroad-level.jpg)

*35d Performance xAllrad Offroad with the level raised by 65 mm and the steel underride guard*

The **Offroad** models are for gravel, field tracks and steep ramps, not for rock crawling. The **OFFROAD** button in the Actions app or the radial menu raises the body by about 65 mm; above 140 km/h the level lowers itself and comes back below 120 km/h. While it is on, the rear differential locks up to 100 % when a wheel slips, and the xAllrad clutch keeps a minimum lock at low speed. A steel guard protects the underbody from the front bumper to just ahead of the rear axle, with a ramp in front that slides over rocks; the rear silencer stays unprotected. The Plus models have the same level, but not the guard and the offroad tyres.

**Hill descent control** arms itself with the offroad level. On a descent of 4 % or more and below 35 km/h, the car holds the speed at which you release the pedals, between 4 and 30 km/h. The e-machine brakes first, the wheel brakes add what is missing. In my tests it held 6-7 km/h on slopes from 13 to 33 %. Throttle and brake set a new speed, and **Alt+I** switches it off. It then stays off until you switch it on again, or switch the offroad level off and on.

## Pulling out, lifting off, rolling downhill

The first two points bothered me on my own drives, so I measured them and rebuilt them for 1.2.0. The third is new:

- **Out of a slow corner:** in COMFORT the gearbox shifted down and up again while the engine started, and the DSC stepped in too early. Now the start stays in one gear unless a real downshift is needed, and in a steady slow circle the DSC hardly intervenes. Rolling at 22-27 km/h, the car reaches 48-50 km/h two seconds after the pedal; before it was 35-44 (measured with the 35d Offroad).
- **Lifting off:** the drive torque is gone within about 0.2 s. During the upshift that follows, the e-machine absorbs the engine's inertia and charges the battery with it. The 35d Offroad used to gain 2.5 km/h there, now it gains nothing.
- **Cruise control downhill:** the car recuperates to hold the set speed, whatever recuperation level you selected. On a 13 % descent it stays within about 3-4 km/h. It never uses the friction brakes. The set speed is shown in the cluster.

## Charge port, radial menu and start-up modes

![Charge port flap and charging display](docs/images/charging-view.jpg)

*The charge port on the left front wing and the charging display at 7.2 kW*

Every model has a **charge port** flap in body colour on the left front wing. Park at a charging station in freeroam, switch the car off and start charging: the battery fills at 7.2 kW, and the centre screen shows power, charge and time left. The cluster shows the same with the ignition in accessory position. If you switch the car on or drive away earlier, you get the full charge at once, as in the base game. With the car switched on, the station fills the battery immediately.

The **radial menu** (Vehicle Features) has a folder **ETK 854** with Driving Experience, EV mode, recuperation, trailer mode, rear-axle steering, offroad level and hill descent control. It shows only what is fitted.

Driving Experience, EV mode, recuperation level and target charge now **stay after a vehicle reset**. In the tuning menu, under Hybrid System, you choose the modes the car starts in.

## Trailer stability and the Hauling models

![Ball and pintle hook with trailers and the trunk air compressor](docs/images/hitch-compressor.jpg)

*My own 3D models: the ball and pintle hook, solo and with a caravan or dolly, and the trunk compressor*

Both tow hitches bring a trailer stability function of the DSC. It arms with trailer mode on and DSC or DTC; with a trailer coupled but trailer mode off, a hint tells you so. The hitch carrier works as a force sensor, and from it the car estimates the trailer mass and tongue load; with a low or negative tongue load the recommended speed drops from 100 to 80 km/h.

- **Sway:** stage 1 acts silently (rear-steer share, torque hold, no engine start or stop), stage 2 lights the lamp, takes the wheel torque away and brakes a single front wheel, stage 3 brakes the whole combination down and shows "Reduce speed". DTC keeps the sway damping.
- **Corners:** with DSC, the car predicts the lateral acceleration of a corner and, in two steps, holds the torque and then brakes before the combination runs out of grip.
- **Display:** a TRAILER page on the centre screen (drawbar load, estimated trailer mass) and a TSA chip in the HUD.

I retuned the trailer-mode DSC after my own drive with a 2.9 t cargo trailer: it held on too long and was a bit too sensitive. The low-friction memory now needs real traction control or ABS action, a corner step ends once the car is back below the limit, shorter lamp after an intervention, torque back after a corner step, "Reduce speed" only for a clear intervention, and a better trailer mass estimate.

The **40e Perf. xAllrad Hauling** and **35d Perf. xAllrad Hauling** are the tow cars of the range: rear-axle steering, the 3.5 t heavy-duty hitch with ball and pintle hook, the trunk air compressor for air-braked trailers, and trailer stability. The hook and the compressor have my own 3D models since 1.2.0.

## Cockpit views and control panel

The centre screen switches between **ENERGY** (energy flow, changes to the trailer page by itself), **MAP** (the game's navigation map), **TRAILER** and **OFFROAD** (pitch, roll, torque split, level, differential lock and steering angles; it appears by itself with the offroad level). The cluster has the views **HYBRID**, **EFFICIENCY**, **SPORT** and **MINIMAL**; **AUTO** follows the Driving Experience. **MENU** opens a control panel on the centre screen with the tabs DRIVE, EV, CHASSIS, TRAILER and DISPLAY: nearly everything the Actions app offers (the offroad level and hill descent control stay in the Actions app and the radial menu), plus shift program AUTO, trailer mode AUTO and a trip computer reset. Click a button on the screen with the mouse cursor, or use the keys like a rotary controller. A watchdog reloads a cockpit page that stops updating after a vehicle swap.

## What it changes on the ETK 800

![Cutaway side view of a generic estate car on a dark background, front to the left, with numbered callouts. 1 P2 hybrid module behind the engine (K0 clutch 1150 Nm, e-machine 265-500 Nm / 83-200 kW, torque converter lock-up 1520 Nm, 8-speed). 2 HV battery 13.5 kWh (150 kg) plus 50 l fuel tank under the rear seat. 3 engine ECUs with system torque cap 680 / 820 / 950 Nm. 4 cooling package at the front (radiator 5400 W/K, 850 W PWM fan, 101-105 °C at standstill). 5 multi-plate LSD rear differential. 6 dashed xAllrad transfer case with front propshaft (all xAllrad and Plus models). 7 adaptive dampers and rear self-leveling (up to 55 mm). 8 sport steering (450° instead of 510°). 9 sway bars 29 / 16 mm. 10 tow hitches (2.0 t EU, 3.5 t heavy duty, own ball + pintle hook, trailer stability), fitted on five models. 11 workshop cargo with an own 1.5 kW air compressor and 40 l reservoir. 12 DSC / DTC parts. 13 instrument cluster and centre screen with views and control panel. 14 HUD and Actions apps, shown as a small inset. 15 rear-axle steering (up to 3° opposite below about 60 km/h, up to 1.5° the same way above). 16 offroad level, body about 65 mm higher, with hill descent control (Alt+I), on the Offroad and Plus models. 17 steel underbody guard with front underride guard, Offroad models only. 18 charge port flap on the left front wing, 7.2 kW at freeroam stations. Eighteen cards below explain each callout and name the stock part it replaces. A bottom strip lists stock parts chosen differently (final drive 2.81 on the six-cylinders, 3.15 on the 30e and Offroad models; tyres 245/40 R18, Offroad 235/60 R17, Plus 245/35 R19; paddles, speed limiter delete, adaptive power steering, ttSport / Stage 3 turbo and carbon-ceramic brakes on the Performance models, steel on the Offroad models) and the mod's own 3D models: ball + pintle hook, compressor, charge flap, front guard and tailgate letterings. Body and interior are otherwise stock, and no base-game file is overridden.](docs/images/schematic-vs-stock.png)

*What the ActiveHybrid changes on the ETK 800: eighteen groups of new parts, from the P2 hybrid module and HV battery with charge port to rear-axle steering, offroad level, underbody guard, towing kit and cockpit displays. Every change is a part in an ETK 800 slot or in a sub-slot of the mod's own parts, and no base-game file is overridden.*

- **Transmission:** the P2 module (K0, e-machine, converter, 8-speed, hybrid control) with an E-Boost Stage sub-slot
- **Fuel tank:** 50 l tank plus 13.5 kWh HV battery with a charge port sub-slot
- **Engine and driveline:** dedicated engine computers (ECUs) on the six-cylinders, no speed limiter, 2.81 axle on the six-cylinders (3.15 on the Offroad models), limited-slip rear differential, xAllrad transfer case
- **Chassis, DSC, cooling, cockpit:** adaptive dampers, self-leveling, sport steering, optional rear-axle steering, optional offroad level and underbody guard, dedicated DSC parts, uprated radiator, hybrid cluster and centre screen with control panel
- **Towing:** EU or heavy-duty hitch, both with trailer stability, workshop cargo with an electric air compressor

Every change is a part in an existing ETK 800 slot or in a sub-slot of one of the mod's own parts (E-Boost Stage, charge port, front guard, tow balls, workshop cargo modules); no base-game file is touched; the rear-axle steering uses the stock rear suspension slot.

## Inside the mod

Twelve deep-dive chapters explain every system. In short:

**1. P2 hybrid drivetrain.** The e-machine sits on the gearbox input as a real powertrain device with its own inertia and energy accounting, so it uses all eight gears for pulling away and for recuperation. A system torque cap per engine computer keeps the power delivery realistic.

![Block diagram on a dark background. Top row: driver inputs (Driving Experience COMFORT / ECO PRO / SPORT, EV modes AUTO EV / MAX EV / BATTERY CONTROL, recuperation OFF to HIGH, DSC / DTC, launch control) feed the VCU. The VCU handles strategy, the engine start sequence CRANK-SYNC-ENGAGE-BLEND, the sportiness index, SOC bands, EV creep, hill descent control, launch control with a 290 Nm generator load, torque coordination and the system torque cap of 680 / 820 / 950 Nm plus 0 / 100 / 220 / 370 Nm per e-boost stage. Next to it sit the other controllers. Dashed control lines run to the drivetrain row: combustion engine table (30e 2.0 four-cylinder 188 kW / 362 Nm, 40e 3.0 six-cylinder 220 kW / 447 Nm, 40e Performance 415 kW / 704 Nm, 35d 3.0 six-cylinder 230 kW / 637 Nm, 35d Performance 369 kW / 888 Nm; the Performance engines are also in the Rear Steer, Hauling, Offroad and Plus models), K0 disconnect clutch 1150 Nm (open = EV), P2 e-machine with stages 0-3 (265 to 500 Nm, 83 to 200 kW; Plus models stage 3, all others 0), torque converter (stall 1.7, lock-up 1520 Nm), 8-speed automatic (4.714 to 0.667, own shift programs), transfer case (RWD pass-through or xAllrad 3000 Nm clutch, AWD / 2WD), front axle 2.81 (Offroad 3.15, xAllrad only) and rear axle 2.81 (30e and Offroad 3.15) with a multi-plate LSD (OPEN, SPORT, TRACK, DRIFT, OFFROAD). Coloured arrows show engine, electric, recuperation and crank flows. Bottom row: 50 l fuel tank, 850 W PWM electric fan fed from the battery, HV battery 13.5 kWh with a 7.2 kW charge port and discharge / charge limits of 95/55 to 225/95 kW per stage, an optional 1.5 kW air compressor, and a legend of the energy-flow states ELECTRIC, HYBRID / BOOST, SAILING, RECUPERATION and CHARGING.](docs/images/schematic-p2-drivetrain.png)

*The P2 drivetrain at a glance: the engine, the K0 clutch, the e-machine on the gearbox input shaft, the torque converter, the 8-speed automatic, rear-wheel drive or xAllrad, and the limited-slip rear differential, with the VCU above and both energy stores below.*

**2. Operating strategy.** Driving Experience and EV mode are independent, with a clear precedence when their rules collide. In COMFORT and ECO PRO with AUTO EV the pedal has an electric zone you can feel, and the engine joins only when you kick down, keep asking for more, pass 110 km/h (ECO PRO 120 km/h) or the battery runs low; SPORT keeps the engine running, and MAX EV never starts it.

![Dark technical matrix. Three columns: AUTO EV (Alt+5, electric first), MAX EV (Alt+4, purely electric) and BATTERY CONTROL (Alt+B, charge to a target SOC of 10-100 %, default 90 %, then hold). Three rows: COMFORT (Alt+1), ECO PRO (Alt+2) and SPORT (Alt+3). Each row header lists the settings that stay the same in every EV mode: dampers 90 / 100 / 140 %, stability DSC / DSC / DTC, shift program COMFORT / ECO / SPORT, recuperation x1.00 / x0.90 / LOW x1.20, rear LSD open / open / SPORT lock. Each cell lists pedal map, engine start and stop rules, sailing and charging. COMFORT + AUTO EV (presets AUTO and HYBRID): EV zone 0-45 %, engine from 70 % pedal, fastest start from 85 %, above 110 km/h or on sustained demand, off about 0.3 s after a calm lift. ECO PRO + AUTO EV: EV zone 0-80 %, full-EV plateau 80-85 % (HUD label EV FULL), band up to the torque cap, engine after about 2-4 s at 85-90 %, at once from 90 %, kickdown at 95 % held 0.12 s, above 120 km/h, never idles decoupled. MAX EV cells (preset EV): pedal over the e-machine alone (83 kW at stage 0, 200 kW on the Plus models), engine never starts, below 8 % SOC the engine starts and the mode switches to AUTO EV. BATTERY CONTROL cells (preset HOLD): engine forced on below target minus 3 pp, also at a standstill; charging while driving up to 25 kW (about 10 kW at 85 km/h), quiet in P at about 2200 rpm, fastest in N at about 45-48 kW; no sailing below the target. In the SPORT row the AUTO EV and MAX EV cells are merged (preset SPORT): engine always on, e-machine as boost, 6th is the top gear, launch control. SPORT + BATTERY CONTROL keeps charging active. A bottom strip shows which rule wins when rules collide: SOC below 8 %, then BATTERY CONTROL, then the SPORT / HYBRID pin, then MAX EV, then standstill / creep, then the AUTO EV rules. A side panel lists the five presets with their pairs, the keyboard keys (Alt+F, Alt+E, Alt+M, Alt+PgUp/PgDn, Alt+R, Alt+G, Alt+K, and Alt+I for hill descent control on the models with the offroad level) and notes: modes, recuperation level and target SOC survive a reset and start-up modes are in the tuning menu, SPORT selects recuperation LOW or OFF with DSC OFF, the Actions app, DSC OFF, sailing and the 35d torque cap.](docs/images/schematic-mode-matrix.png)

*Two independent selectors, nine combinations: what the ETK 854 ActiveHybrid does for each pairing of Driving Experience (COMFORT / ECO PRO / SPORT) and EV mode (AUTO EV / MAX EV / BATTERY CONTROL). Row headers show the whole-car settings (dampers, DSC/DTC, shift program, recuperation, rear LSD). Each cell gives the pedal curve, engine start/stop rules, sailing and charging. A strip shows which rule wins when rules collide, and a side panel lists the five presets and the keys. Your selection stays after a vehicle reset; the modes the car starts in are set in the tuning menu.*

**3. Engine start without a jolt.** Crank through the slipping K0, rev-match, close at a few rpm of slip, blend the torque over. A fill loop in the e-machine cancels the clutch torque 2000 times a second.

![Two time-aligned charts on a dark background. Left, "Engine start: OFF to ON": a phase bar EV, CRANK 266 ms, SYNC 377 ms, ENGAGE 208 ms, BLEND 803 ms, ON from 1.65 s, above three stacked plots. Speed: engine speed (orange) rises from 0, fires at 239 ms and 781 rpm, and reaches the flat 1545 rpm gearbox input speed (grey) at ENGAGE, where it is 30 rpm higher. K0 capacity (light blue): it ramps to 89 Nm during CRANK, is 0 in SYNC, and closes to the 1150 Nm lock torque during ENGAGE (dashed, schematic). Torque: the e-machine (blue) jumps to 192 Nm during CRANK, which is about 100 Nm of drive plus 91 Nm of fill, while the K0 drags −90 Nm to spin the engine. During BLEND the engine torque (orange) rises from 0 to about 100 Nm as the e-machine falls to 0. The total drive torque (pale band) stays flat at 95–100 Nm next to the dashed command. Right, "Shut-down": phases ON, RELEASE (TORQUE) 647 ms, RELEASE (OPEN) 331 ms and OFF at 74 km/h. The engine torque falls from 69 to 0 Nm as the e-machine rises to 67 Nm, total about 66 Nm. The K0 stays locked and then opens at 3/s, and the ignition is cut only after the K0 is open, at 978 ms. Five cards at the bottom explain each phase and give the medians of the test runs.](docs/images/schematic-ice-start.png)

*A measured rolling engine start in COMFORT. The e-machine cranks the engine through the slipping K0 (266 ms). The engine is then rev-matched with the clutch open (377 ms), and the K0 closes with −1 rpm slip at the bite (208 ms). Finally the torque is handed over in 803 ms, and the drive torque stays within 6.2 Nm of the command throughout. The shut-down runs the same steps backwards, and the ignition is cut only after the K0 is open.*

**4. Sailing and recuperation.** Each `Alt+R` level is a deceleration that feels the same in every gear, from sailing with the engine off to one-pedal driving with hold. Brake-pedal recuperation blends with the friction brakes without changing the pedal feel. SPORT sets the level to LOW, SPORT with DSC OFF to OFF, and with rear-wheel drive the cluster then shows SPORT DRIFT: the e-machine no longer brakes the driven axle.

![Two-panel dark technical diagram. The left panel has four cards for the recuperation levels: OFF 0 m/s² (sailing allowed, K0 open, engine off), LOW 0.5 m/s² (like engine braking in a high gear), MED 1.2 m/s² (like a hybrid's B position, the start-up level) and HIGH 2.2 m/s² (one-pedal driving with a friction top-up and a hold below 1.5 km/h). Each card shows a measured value (0.21 / 0.70 / 1.39 / 2.30 m/s² including drag). A note says that the selected level survives a vehicle reset and that SPORT selects LOW, with DSC OFF the level OFF. A line chart of deceleration against gear 1st to 8th shows the green level targets as flat lines, while a red dashed line for a fixed 100 Nm motor torque falls from 2.12 m/s² in 1st to 0.30 m/s² in 8th. Below it, a table lists the e-machine torque the VCU commands per gear for each level, and values above the 300 Nm limit are highlighted. The right panel is a signal-flow diagram. The brake pedal demand and a chart of the e-machine share (100 % up to 35 % pedal, tapering to 0 at 80 %) feed into the deceleration target, then torque for this gear, then limits, then the e-machine. The measured torque that really reaches the wheels is subtracted from the pedal demand, and the friction brakes add the rest. A dashed trailer box shows that with a trailer coupled the e-machine share is 0 %, so the friction brakes follow the pedal 1:1 to both the car's and the trailer's brakes, measured at 0.63 bar dolly service brake. In SPORT DRIFT (SPORT, DSC OFF, rear drive) the brake pedal uses friction only.](docs/images/schematic-recuperation.png)

*Recuperation in the ETK 854 ActiveHybrid: each Alt+R level is a lift-off deceleration (0 / 0.5 / 1.2 / 2.2 m/s²) that feels the same in every gear. The selected level stays after a vehicle reset; SPORT selects LOW by itself, and OFF with DSC OFF. On the brake pedal the e-machine brakes first and the friction brakes add the rest. With a trailer coupled, the friction brakes follow the pedal 1:1.*

**5. Launch control.** The converter is preloaded against the brakes to three quarters of what the car can hold, while the e-machine loads the engine as a generator so the turbo spools before the car moves. In every mode, a brake-throttle guard stops brake plus throttle from pushing the car through its brakes.

![Launch control READY on the 40e Performance xAllrad with HUD and Actions app](docs/images/launch-ready.jpg)

*Launch control READY: the e-machine works as a generator load so the engine builds boost against the brakes*

**6. 8-speed shift program.** It plans with system torque, holds the gear while the K0 closes onto the engine and picks the gear the engine needs before the engine runs. ECO and COMFORT cruise at low revs; SPORT stays out of the overdrives: 6th is its top gear, 7th only when cruising relaxed. In manual mode the gearbox stays in the gear you selected.

![Two line charts side by side, petrol (40e) on the left and diesel (35d / 35d Performance) on the right. The x axis is load u from 0 to 1; the y axis is engine rpm right after an upshift, from 800 to 5600 rpm. ECO (teal) and COMFORT (white, with a dashed COMFORT+ line) rise gently from about 1100 rpm (petrol) or 1050 rpm (diesel) and sit inside a shaded torque-first band: 1100–1900 rpm (petrol) and 1050–1520 rpm (diesel) up to u 0.70. SPORT (red, solid at its base adaptation, dashed for SPORT++) runs much higher, 2870–3500 rpm at half load on petrol. An annotation says: 'SPORT: top gear 6th – no overdrive'. A grey bar at u = 1 marks the full-load upshift range for each gear pair: 4067–5118 rpm (petrol, 6100 rpm shift point) and 3267–4111 rpm (diesel, 4900 rpm). There are three cards below the charts. The first explains the torque-first logic: early upshifts, a downshift only once system torque runs out, and the 35d at 60 % pedal shifting 1→2 at 2751 instead of 4876 rpm. The second has a light-load cruise table: COMFORT 6th/8th/8th/8th and SPORT 4th/6th/6th/7th (relaxed) at 50/80/100/130 km/h. The third explains how to read the axes, the EV bonus, the trailer offset and the Shift Map Offset slider.](docs/images/schematic-shift-map.png)

*Upshift lines of the 8-speed shift program. ECO and COMFORT shift up early and stay in a narrow torque-first band of about 1100–1900 rpm (diesel 1050–1520 rpm) up to 70 % load. SPORT shifts much higher and keeps 6th as its top gear, with no overdrive. Every point is capped at the full-load upshift speed of its gear pair.*

**7. Driving dynamics.** Two-stage DSC trims engine and e-machine before it brakes a wheel. The rear differential's lock follows the Driving Experience, the DSC step and AWD/2WD, up to a full drift lock and a full offroad lock on wheel slip; the xAllrad models switch to 2WD at any time. With rear-axle steering, the DSC uses a yaw reference that includes the rear angle.

![Dark technical matrix. Rows: COMFORT, ECO PRO (both select DSC automatically) and SPORT (selects DTC). Columns: DSC, DTC, DSC OFF, each split into RWD models, xAllrad 2WD and xAllrad AWD. COMFORT and ECO PRO share their cells: with DSC OPEN (0 Nm, 0 %, 0 %, behaves like the stock open differential, marked DEFAULT), with DTC SPORT (power 60 %, coast 20 %, pre-load 60 Nm, no slip hold), with DSC OFF TRACK (80 %, 40 %, 100 Nm). SPORT row: with DSC SPORT. With DTC and rear drive, SPORT plus a slip hold of up to 1000 Nm (DEFAULT); with AWD, SPORT without hold (DEFAULT). With DSC OFF and rear drive, DRIFT (100 %, 70 %, 150 Nm) plus slip hold, with the handbrake freezing the hold; with AWD, TRACK. A full-width green row below, for a raised offroad level: OFFROAD (power 80 %, up to 100 % on wheel slip, coast 60 %, pre-load 120 Nm) replaces OPEN, SPORT and TRACK below 80 km/h, also with AWD, while DRIFT stays; the normal preset is back above 90 km/h. It has its own slip hold of up to 1000 Nm below 60 km/h, comparing each rear wheel with its speed in the bend (from 10 % slip, full at 25 %). A legend shows the HUD chips LSD 60% in blue (SPORT), LSD 80% in amber (TRACK), LSD 100% in red with a dot (DRIFT) and LSD 80% in green (OFFROAD; dot = slip hold above 50 %, chip hidden in OPEN), and explains lock rate, power/coast and the stock brake EDL. Lower cards: a line chart of extra lock against axle slip (0 Nm below 6 %, rising to 1000 Nm at 15 %), with the hold timing (builds up at 6 /s, held 0.25 s, released at 2 /s, drops at 10 /s on ABS, DSC braking or brake at 30 % or more). A card on ABS and DSC braking: pre-load at most 20 Nm, coast 0 %, opens 100 % to 0 % in 50 ms, measured 0.039 s (40e) / 0.041 s (35d), trailer mode caps to SPORT. A dashed side note: below about 2.5 km/h with the brake held or launch control armed the lock opens fully and the HUD shows LSD 0%, which is intended.](docs/images/schematic-lsd-matrix.png)

*The rear limited-slip differential picks its lock from Driving Experience, DSC step and drive mode: open in COMFORT / ECO PRO with DSC, 60 % in SPORT or DTC, 80 % TRACK with DSC OFF, and a 100 % DRIFT lock plus up to 1000 Nm of slip hold in SPORT + DSC OFF with rear drive. With the offroad level raised, the OFFROAD preset takes over below 80 km/h: 80 %, up to 100 % when a rear wheel slips. ABS and DSC braking open the lock within 50 ms, and it opens fully while the car is held at a standstill.*

**8. Chassis.** Adaptive dampers follow the Driving Experience in fine steps, and springs, anti-roll bars and steering are retuned for the heavier car without upsetting its balance.

**9. Towing.** Now you have basically unlimited torque, so of course you have to put it to use hauling ridiculous loads. Couple a trailer and the dampers, gearbox, differential and brakes adapt, while self-leveling keeps the rear level. For the really silly stuff there is an optional part that mounts an air compressor, powered by the HV battery, in the boot. Hook the game's dolly, or any other air-braked truck trailer, to the **pintle hook** of the heavy-duty hitch's combination mount, and the air supply connects with the coupling, just like a truck's gladhands. The air system is realistic: every brake application draws on the reservoir, the compressor kicks back in at 7.2 bar, and if the pressure drops below 3.4 bar the trailer's spring brakes clamp on. The DSC also damps trailer sway and pre-brakes for corners (see above).

![Dark technical diagram titled "ETK 854 ActiveHybrid – Trailer mode". Top left, a detection flow: coupling a trailer with key L or the interaction icon at the mod's own hitch leads to a coupler check (the car's own ball or pintle, re-checked every 0.5 s), which gives the white "TRAILER COUPLED" signal. It feeds the amber "TRAILER MODE" signal when no pin is set; Alt+T or the TRAILER button can pin trailer mode ON or OFF. Top right, a "Who triggers what" matrix. Trailer coupled (auto): dampers, lift, shift logic and LSD yes; brakes 1:1 yes; air supply yes. Alt+T ON with no trailer: yes, no, no. Coupled but pinned OFF: no, yes, yes. Air supply needs the trunk compressor and an air-braked trailer. Four amber-edged cards follow trailer mode. Adaptive dampers: COMFORT 90 to 115 %, ECO PRO 100 to 115 %, SPORT stays at 140 %. Self-leveling plus lift: the rear would sag about 40 mm without leveling, past the soft bump stop at 35 mm; it levels at 4 mm/s at a standstill and 1 mm/s when driving, up to 55 mm, plus a Trailer Mode Lift of 0 to 20 mm. Shift logic: +250 rpm lug floor, +200 rpm part-load upshift points, upshift torque check x0.8. Rear limited-slip diff: TRACK, DRIFT and OFFROAD are capped to SPORT (60 Nm, 60 / 20 %), no slip-hold lock. Two white-edged cards follow the real coupling. Brakes 1:1: the e-machine's share of the brake demand is 100 % up to 35 % pedal and 0 at 80 % without a trailer, and 0 % with one; measured dolly brake 0.63 bar at 15 % pedal and 45 km/h. Trailer air supply: compressor on at 7.2 bar and off at 8.6 bar; trailer valve opens at 6.0 bar and shuts below 3.4 bar; spring brakes forced on below 2.76 bar and fully off from 4.14 bar. Indicator chips: TRAILER, TRL RAISE, LEVEL, AIR 8.4, AIR 5.2 with an amber outline, AIR LOW, TRL BRK, TSA. Not changed: lift-off recuperation level; sailing, EV operation and engine start/stop except while the trailer stability acts. Limits: only the mod's hitches are detected (five models ship one), one air-braked trailer at a time. Bottom row, DSC with a trailer: trailer stability works with trailer mode on and DSC or DTC and estimates trailer mass and tongue load; sway stage 1 is silent, stage 2 lights the lamp and brakes one front wheel, stage 3 brakes the combination; corner pre-braking in DSC only; the rear-axle steering changes over at 40 km/h with at most 1° opposite below and 1.5° the same way above.](docs/images/schematic-trailer-mode.png)

*Couple a trailer at one of the mod's tow hitches and the ETK 854 switches to trailer mode. The dampers firm up to at least 115 %, the shift logic holds gears longer and the rear LSD is capped at its SPORT preset. A real coupling also puts the friction brakes on the pedal 1:1, so a braked trailer brakes along from the first touch, and the optional trunk compressor supplies an air-braked trailer. With DSC or DTC the trailer stability function damps sway in three stages, and with DSC it also brakes before corners.*

**10. Cooling.** An 850 W PWM fan stays off until 105 °C, then starts audibly and holds 101-105 °C while charging at a standstill. The Performance models add ram-air auxiliary radiators and an oil cooler.

![Dark technical schematic, four parts. Main line chart: fan duty (0-100 %) against coolant temperature (95-123 °C). While heating up, the duty is 0 until 105 °C, jumps to 35 %, stays flat to 106.8 °C, then rises 12.5 % per K to 100 % (850 W) at 112 °C. While cooling down, 35 % is held down to 101 °C (after at least 30 s of running), so a shaded band from 101 to 105 °C marks the standstill regulation band. A grey dashed loop shows driving above about 22 km/h: the fan stays off until 110 °C and switches off again below 108 °C. From 114 °C a red-tinted zone marks the base-game fan stage taking over as a failsafe, and above 120 °C the coolant boils over. A strip above the chart shows steam wisps at standstill: faint from 106 °C (fan on), light from 110 °C, heavy from 115 to 119 °C. A right-hand axis maps duty to the HUD chips FAN 1/2/3. White dots mark points measured in game. Top-right panel: measured standstill-charging cycle on the 40e at 15 °C. The fan runs 51 s and pulls the coolant from 106.4 to 101.0 °C, stays off 67 s until 105.0 °C, about 43 % on-time, up to 29.4 kW of extra cooling. Middle-right table for 35/50/75/100 % duty: coolant 105-106.8/108/110/≥112 °C, airflow 2.85/3.35/4.17/5.0 m/s, fan power 158/256/495/850 W, drawn from the battery 176/284/550/944 W, extra cooling at standstill 29.1/41.5/60.4/78.6 kW, HUD FAN 1/1/2/3. Bottom panel on the Performance cooling package. An offline replica of 600 s at full load: with the standard package the coolant passes 120 °C after 15-47 s (40e Performance) and 23-215 s (35d Performance); with the Performance package there is no event. The package adds a 4600 W/K auxiliary radiator that uses ram air only and a 240 W/K oil cooler that opens at 110 °C oil. A line chart of radiator capacity against road speed shows Performance 7874, standard 4252 and stock ETK 3496 W/K at 250 km/h, the same at standstill, and +85 % at speed.](docs/images/schematic-cooling.png)

*The 850 W PWM radiator fan stays off until 105 °C, starts at 35 % straight away and rises steplessly to 100 % at 112 °C. At standstill it holds the coolant between 101 and 105 °C, and on the move it stays off until 110 °C. The Performance models add an auxiliary radiator fed only by the airflow while driving, plus an oil cooler, for long full-throttle runs. These figures come from an offline replica of the game's thermal model; the in-game test is still pending.*

**11. Cockpit.** One picture and one colour code on every screen: HUD, Actions app, a cluster with READY needle and on-board computer, and an energy-flow centre screen. Both displays have switchable views, and the centre screen has a control panel.

![HUD showing ELECTRIC phase with K0 open and the engine off](docs/images/hud-electric.jpg)

*Electric driving: K0 open, engine off (40e Performance xAllrad)*

**12. Under the hood.** Tuning reference, about 300 data channels for your own apps, the failsafe, and how it was tested: an automated in-game test suite with 38 tests, scripted scenarios and my own test drives.

![Block diagram on a dark background. The top panel, labelled 'VCU · hybridControl', holds 14 numbered steps arranged as a snake. Row 1, left to right: 1 Inputs, 2 Battery monitor (SOC bands, EV lockout below 5 %), 3 E-machine envelope (stage caps 265/320/400/500 Nm, rev guard), 4 Pedal map (ECO PRO EV zone 80 % plus a full-EV plateau), 5 Sportiness index. Row 2, right to left: 6 Start/stop policy, 7 Sailing (25-160 km/h, SOC at least 10 %), 8 ICE arbiter + start sequencer (CRANK, SYNC, ENGAGE, BLEND; sole owner of K0, ignition and starter), 9 Launch control (generator load up to 290 Nm, brake-throttle guard), 10 Torque coordinator. Row 3, left to right: 11 EV creep, 12 Recuperation (OFF/LOW/MED/HIGH = 0/0.5/1.2/2.2 m/s², cruise hold, hill descent control), 13 BATTERY CONTROL (default target 90 %, up to 25 kW on the move, P quiet / N fast), 14 Outputs (launch hold outputs written last, display channels at 20 Hz). A dashed red failsafe box says that if step 8 or 10 fails to load, the engine runs, K0 stays closed and the e-machine leads under the system cap. Coloured side strips mark the domain: electric blue, engine orange, recuperation green, sailing light blue. Below it a blue bar is labelled 'electrics data bus · electrics.values · about 300 etk854hybrid_* channels'. The VCU reads pedal, brake, wheel speed, rpm and the shift torque factor from the bus and writes actuator channels to it. Under the bus sit three groups. Powertrain devices (physics, 2 kHz): Engine, K0 clutch, E-machine (own device with a per-tick fill loop and creep floor), Converter + 8-speed, HV battery. Satellite controllers: Shift logic, DSC parts, LSD lock scheduler, xAllrad mode, Self-leveling + offroad level, Adaptive dampers, Rear-axle steering, Trailer stability, Cooling, Air compressor, Charge port, Display data. Displays: HUD app, Actions app, Control panel, Instrument cluster (four views + AUTO), Centre screen (ENERGY, MAP, TRAILER, OFFROAD). Arrows run from Display data to the cluster and centre screen. Dashed command arrows run from the Actions app back to the satellites and to the VCU.](docs/images/schematic-software.png)

*Inside the hybrid control software: the VCU runs 14 steps in a fixed order every frame, from inputs to outputs, and shares about 300 channels on the electrics bus with the powertrain devices, the satellite controllers (from the shift logic to rear-axle steering, trailer stability and the charge port) and the HUD, cluster, centre screen and control panel.*

## Controls

| Key | Function |
|---|---|
| Alt+1 / 2 / 3 | COMFORT / ECO PRO / SPORT |
| Alt+F / Alt+E | cycle Driving Experience / EV mode |
| Alt+5 / 4 / B | AUTO EV / MAX EV / BATTERY CONTROL |
| Alt+PgUp / PgDn | target charge ±10 % |
| Alt+R | recuperation OFF / LOW / MED / HIGH |
| Alt+K | launch control |
| Alt+G | shift program AUTO / ECO / COMFORT / SPORT / MANUAL |
| Alt+M | presets |
| Alt+T / Alt+W | trailer mode / xAllrad AWD or 2WD |
| Alt+I | hill descent control on / off (new, with the offroad level) |
| Alt+H | centre-screen control panel (MENU) open / close |
| Alt+, / Alt+. | control panel: rotate left / right |
| Alt+J / Alt+Backspace | control panel: press / back |
| Alt+V / Alt+C | centre-screen view / cluster view |
| Ctrl+Q | DSC / DTC / DSC OFF (game key) |

All actions can be rebound under Options > Controls ("ETK 854: ..."), and almost all are a click in the Actions app or on the centre-screen panel; the main ones are also in the radial menu. The offroad level and the rear-axle steering have no key: switch the level with **OFFROAD** in the Actions app; for the steering, select OFF / ON + DSC / ON NO DSC in the Actions app's **R-STEER** row or on the panel's CHASSIS tab.

![Actions app with drive, EV, charge, recuperation, DSC, gearbox, chassis, rear-steering and display rows](docs/images/actions-app.jpg)

*The Actions app: every hybrid function at a click*

## Requirements and installation

**BeamNG.drive 0.41** (tested), no other mods needed.

1. Subscribe in the repository, or copy **etk_p2_hybrid_suite.zip** into `%LOCALAPPDATA%\BeamNG\BeamNG.drive\current\mods` **without unpacking it**. Updates keep this name, and your saved configurations keep working; remove older forum versions (etk854_activehybrid_v1.0.x.zip).
2. Enable the mod in the mod manager (a game update disables all mods once).
3. Vehicle selector (Ctrl+E) → tile **"ETK ActiveHybrid"**.
4. The UI layout loads automatically. If an app is missing, add "ETK 854 ActiveHybrid Cockpit" or "ETK 854 ActiveHybrid Actions" from the app menu.

## Known limits

- On the 35d at low revs, pedal travel above roughly 80 % (COMFORT) or 67 % (SPORT) adds no torque: the system torque cap is reached.
- Reverse is limited to about 35 km/h on purpose.
- Cold weather does not reduce the battery power yet.
- With a full battery there is no room for recuperation: an upshift after lifting off takes a little longer, cruise control lets the car run faster downhill, and hill descent control uses the wheel brakes only.
- The charging session works at freeroam stations only; career mode stays stock.
- The offroad settings of the rear differential and the xAllrad clutch have only run on flat test ground so far; I have no measurements from loose ground.
- Hill descent control is tested on dry slopes, not on ice. With a trailer it brakes only the car.
- The hybrid UI layout stays after switching to another vehicle, and every spawned ActiveHybrid (also a second or AI car) switches to it.
- Sailing, EV driving and engine start/stop ignore a trailer, except while the trailer stability intervenes.
- Trailer stability works only with trailer mode on and DSC or DTC; corner pre-braking only with DSC.
- With a trailer, a brisk turn-in can still give a short pre-braking pulse with the DSC lamp. The last two trailer-stability corrections (ending a corner step in a held bend, the torque limit after a late corner step) are checked offline and in the automated tests, not yet on a long drive.
- After a vehicle reload with a trailer coupled, the estimated trailer mass appears only after new samples.
- Rear-axle steering: the turning-circle figure is calculated; I have not measured it in game yet.
- The control panel takes clicks only while the mouse cursor is visible and no UI app covers the centre screen. After the watchdog reloads a page, the MAP view shows no roads until the vehicle is reloaded (Ctrl+R).
- Trailer air: one air-braked trailer at a time; the protection valve is verified in simulation only.
- When the e-machine is saturated, the 12 V starter takes over the engine start: later, but no harsher. A kickdown out of EV takes about 0.9-1.0 s until the engine is coupled (about 1.1 s when the starter has to step in).
- Around an engine start the gearbox can still take a gear back when you ask for a lot of power.
- Performance models: their full-throttle cooling is designed offline; sustained full-throttle runs in game and their fuel consumption are still pending.
- The 40e uses about 20 % more fuel than the real car it is modelled on; electric range is not measured.
- The LSD drift scenarios are still on the test plan; "LSD 0%" while the car is held at a standstill is intended.
- The trip computer is reset on the panel's DISPLAY tab.

## Credits and licences

- **Mod:** Deuflhard
- **Base vehicle, engines, sounds, the other tow hitch and cargo models:** base game by BeamNG GmbH
- **Own 3D models:** ball and pintle hook, trunk air compressor, charge port flap, front underride guard and tailgate letterings, made for this mod
- Contains modified BeamNG code under the bCDDL 1.1.
- The inline e-machine device builds partly on motorShaft.lua by NiZhaZi (NZZ) from the "E-CVT Hybrid Vivace" mod, MIT License, [github.com/NiZhaZi/Beamng_Hybrid_and_EV_Mod](https://github.com/NiZhaZi/Beamng_Hybrid_and_EV_Mod). Thank you!
- The mode names ActiveHybrid and ECO PRO only describe what the simulation is modelled on; no affiliation with their owners.

**How it all works:** the technical deep dive (twelve chapters, every system explained) is in the [wiki](https://github.com/WallnerK/beamng_etk-p2-hybrid-suite/wiki).

## Changelog

See [CHANGELOG.md](CHANGELOG.md).

## Source and licence

The folder [`mod/`](mod) holds exactly the files of the release zip (drop-in mod structure `settings/`, `ui/`, `vehicles/`). Own work is licensed under [CC BY-NC-SA 4.0](LICENSE.md); BeamNG-derived code stays under the bCDDL 1.1; see [LICENSE.md](LICENSE.md) and [CREDITS.md](CREDITS.md).
