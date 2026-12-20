# Direct Drive Motor Mount V2: design document

Started 2026-12-20 from a design-intent interview. Fusion: `Drone / Motor Mount / Direct Drive
Motor Mount V2` (to be created). The current `Direct Drive Motor Mount` file stays untouched as
the baseline.

## 1. Purpose and scope

The mount holds one rotor (motor + prop) on the end of the 16 mm carbon rod and tilts it fore/aft
on a servo. Flapjack is a twin tilt-rotor bicopter: rotors at y = +/-250 mm on the lateral axis,
roll from differential thrust, **pitch from collective tilt, yaw from differential tilt**
(`Firmware/tasks/control/mixer.c`). The tilt mechanism is therefore a pitch and yaw actuator, and
any play or flex in it is pitch and yaw error.

**In scope:** hover control. **Out of scope:** airplane-mode transition. The original design was
tall so the whole mount could pivot 90 deg and the props would clear the body; that requirement
is dropped. Forward flight would be a new mount revision with its own document.

## 2. Problems with the current mount

Measured from the current Fusion file:

- The tilt axis sits 56.4 mm above the rod centre, on two 2 mm plates (25 mm wide, about 80 mm
  tall, 58.6 mm apart) joined by one mid-height brace.
- Idle-side pivot: one 10x5x4 bearing in a 4 mm adapter on a 2 mm plate.
- Servo-side pivot: the MG90S output shaft itself. The horn is screwed to the swivel plate with
  two small screws at r = 14 mm, and the servo hangs outboard of the plate on its two tabs (M2).
- Rod interface: the rod passes through a 16 mm hole in each 2 mm plate, plus a separate clamp
  that is hard to print.

Observed on the bench (left = toward the left motor, forward = aircraft front):

1. **Racking.** Pushed left or right at the swivel plate, the legs and plate fold from a rectangle
   into a parallelogram.
2. **Twist.** One leg moves forward while the other moves back.
3. **Servo carries the motor.** The two M2 tab screws and the servo's output shaft are the only
   support on that side.

Cause: every joint is a pin. A 2 mm plate on a 16 mm rod, a single narrow bearing, and the servo
shaft each resist force but not moment, so legs + plate + rod form a four-bar linkage, and the
brace (parallel to plate and rod) triangulates nothing.

These modes matter because flight loads drive them directly: prop drag torque acts about the
motor shaft (twist mode, which also couples into differential-tilt yaw), and the gyroscopic
moment while tilting acts about the fore-aft axis (racking mode).

## 3. Requirements

| ID | Requirement |
|---|---|
| R-racking | No racking in the left-right plane: rigid or triangulated joints, no pin joints. |
| R-twist | Resist twist about the vertical axis: closed section or one-piece yoke. |
| R-pivot | Each pivot resists moments about the vertical and fore-aft axes (two spaced bearings, or supports spread wide), with no axial end play. |
| R-clamp | The rod interface resists moments about the vertical and fore-aft axes: grip >= 32 mm of rod (about 2x diameter). |
| R-servo | The servo transmits tilt torque only. Motor weight, thrust and crash loads never pass through the servo. |
| R-travel | +/-30 deg tilt required. Firmware limits travel to +/-45 deg. Bumpers at +/-50 deg. **No contact anywhere within +/-50 deg.** |
| R-fuse | A walking-speed tip-over costs at most a prop. Harder impacts break the printed plate or yoke, never the servo gears or the rod. The servo is never the strongest member in the load path. |
| R-loads | The mount carries the rotor only: no landing loads, no accessories (the old IMU seat and test-rig interface go). |
| R-removable | Each mount comes off the rod without removing the rod, so the rod can slide through the body with neither mount fitted. Position along the rod is adjustable. |
| R-height | Pivot as low as the motion envelope allows: target 30-35 mm above the rod centre. The minimum (about 29 mm) is set by the swivel plate and motor base sweeping past the top of the rod. |
| R-mass | Soft limit 50 g per mount (printed parts + hardware, excluding motor, servo and wiring). Stiffness wins a conflict. Weigh and record actuals. |
| R-print | Printable on a 0.6 mm nozzle; no small printed parts. |

### Loads (estimates)

| Load | Value | Reacted by |
|---|---|---|
| Rotor mass | 95 g placeholder (motor + prop + hardware) | Bearings, yoke |
| Hover thrust | about 4.2 N per rotor (0.85 kg all-up); full thrust unknown, likely above the sim's 8.3 N | Bearings, yoke; passes through the pivot, so no servo torque |
| Gyroscopic, from the aircraft rolling | about 0.05-0.14 N m (0.027 N m s of rotor momentum x 2-5 rad/s roll) | **Servo** (about the tilt axis) |
| Gyroscopic, from the rotor tilting | acts about the fore-aft axis | Bearings |
| Motor weight at 45 deg | about 0.01 N m (CG about 17 mm above the pivot) | Servo |
| Prop drag torque | about the motor shaft | Bearings (as a couple across the plate) |

## 4. Design decisions

### D1. Actuation: direct drive, torque only ("Plan A")

The motor plate rides on its own bearings on both sides; the servo only turns it.

- **Idle side (outboard):** a 5 mm steel pin fixed in the motor plate runs in two 10x5x4 (MR105)
  bearings about 8-10 mm apart in a 12-14 mm cheek. A shim or wave washer removes end play.
- **Servo side (inboard):** the plate has a 20 mm printed hub that turns in a 20x27x4 (6704)
  bearing in the cheek. The hub passes through the bearing, and the servo horn bolts to the hub's
  outer end face, in a gap between cheek and servo. The horn is larger than the bearing bore, so
  it also captures the plate axially.
- **Horn:** an aluminium clamping horn matched to the servo spline. It sits in a shallow pocket in
  the hub face, so torque is carried by its outline and the screws only retain it. Screws go into
  heat-set inserts, never self-tapped into plastic. No printed spline.
- **Servo:** held by a close-fitting pocket in the yoke on four sides. Its torque reaction goes
  into the pocket walls; the M2 tab screws only locate it axially. No strap.
- Considered and rejected: pushrod linkage (ball-link play, non-linear response to servo angle;
  that is the separate Linkage Driven Motor Mount file), printed gears or belt (backlash, overkill
  for +/-45 deg).

### D2. Servo: MG90D (180 deg)

| | MG90D (design servo) | MG90S (bench stand-in) | KST DS215MG (upgrade path) |
|---|---|---|---|
| Type | Digital, metal gear | Analog, metal gear | Digital, metal gear |
| Torque | 2.1 kg cm @ 4.8 V, 2.5 kg cm @ 6.6 V (about 2.4 @ 6 V) | about 2.0-2.8 kg cm | 3.1 kg cm @ 6 V |
| Speed | 0.08 s/60 deg @ 6 V | | not confirmed @ 6 V |
| Size | 22.8 x 12.2 x 28.5 mm, 13 g | 22.8 x 12.2 x 28.5 mm | 23 x 12 x 27.5 mm, 20 g |

- Supply: 6 V. Margin over the worst gyroscopic estimate: about 1.6x in an aggressive 5 rad/s
  roll, about 4x at 2 rad/s or less. Acceptable for the hover goal.
- **Buy the 180 deg version.** `devices/servos.h` treats 500/1500/2500 us as full range and
  `drivers/servo/sim.c` maps that to +/-90 deg; a 270 deg servo would make every tilt command
  1.5x too large.
- Cheap MG90Ds vary in bearing and backlash: buy a 4-pack, check each for play by hand, fit the
  two tightest.

### D3. Layout

Servo **inboard**, idle bearing **outboard**. Left and right yokes are mirror images. A tip-over
lands on the plain outboard cheek, and the servo lead and motor wires both leave inboard.

### D4. Structure: one-piece yoke

Both cheeks, the servo pocket and the lower half of the rod clamp are one printed part: a U with
thick cheeks and filleted, gusseted corners. Printed parts per mount: **yoke, motor plate (with
hub), clamp cap**.

### D5. Rod interface: two-piece cap clamp

- Lower half-bore in the yoke; cap held by 4x M3 into heat-set inserts, two each side of the rod.
- Grips >= 32 mm of rod. Bore open at both ends so the rod can pass through for adjustment.
- Thin rubber or grip-tape liner against rotation. Cross-pinning the carbon only if that slips.
- Chosen over a one-piece pinch collar because it tolerates an oversize or oval printed bore.

### D6. Rotational alignment on the rod

A printed jig on the motor plate's top face sets each plate level with the servo at 1500 us
before the clamp is tightened; witness marks on rod and clamp make refits repeatable. Residual
error is trimmed by a per-servo centre offset in firmware (see section 9). No flat ground into
the carbon.

### D7. Travel protection

Firmware clamps servo travel to +/-45 deg (about 1000-2000 us at the current scaling). Printed
bumpers on the yoke catch the plate at +/-50 deg, so a firmware fault stalls a servo instead of
putting a prop into structure.

### D8. Wiring

- ESCs stay in the body. Motor wires and the servo lead run along the outside of the rod, in
  clips or a channel in the clamp cap, and enter the yoke on the inboard side.
- At the pivot the motor wires drop through a slot in the motor plate and form a U-shaped loop
  under it, near the tilt axis, so tilting rolls the loop instead of bending the wire at one
  point. Silicone wire.
- 3.5 mm bullet connectors just inboard of the mount, so a mount comes off with the servo plug,
  the bullets and four clamp screws.

### D9. Material and printing

- Printer: Bambu P1S (enclosed), 0.6 mm nozzle (believed hardened steel; confirm before any
  carbon-fibre filament).
- **Prototype in PLA, then reprint in ABS.** PLA parts are for fit checks and short bench runs:
  PLA softens at about 55-60 deg C and a working 2812 base can reach 60-80 deg C, so check the
  motor screws and insert threads after every run. The first flight is on ABS parts.
- Rerun the fit test coupon in ABS before reprinting: ABS shrinks more than PLA, so the press fits
  are parameters (section 6) and get retuned.
- Rules: walls >= 2 mm (3 lines), no feature thinner than about 1.5 mm, insert bosses >= 2x insert
  outside diameter, 4+ walls, 40%+ gyroid.
- Orientation: **yoke** with the U profile flat on the bed (fore-aft axis vertical), so racking is
  carried in the layer plane; bearing and rod bores are horizontal, modelled as teardrops or
  printed small and reamed. **Motor plate** with the hub axis vertical, so the hub is round.
  **Cap** flat face down.
- If the stiffness check fails: geometry first (thicker cheeks, more gussets), then PETG-CF or
  ABS-CF.

### D10. Fasteners

M3 everywhere (one insert size, one driver), except the servo's own M2 tab screws.

## 5. Inputs

| Item | Value | Source |
|---|---|---|
| Motor | EMAX Pro Series 2812. 33.2 mm can, 5 mm shaft, 4x M3 on a 13.4 mm square (19 mm circle), wires exit the base | Fusion (confirmed accurate) |
| Prop | Gemfan 7040, 3-blade, 180 mm, 8 g | User |
| Rotor mass | **95 g placeholder** (motor + prop + hardware). Similar 2812s from other brands weigh 80-85 g; EMAX does not publish a mass | Estimate |
| Rod | 16 mm carbon, one mount at each end, slides through the body. Position and rotor spacing (250 mm from centre) are fixed inputs | User, sim |
| Servo supply | 6 V | User |

## 6. Fusion structure and parameters

- New design `Direct Drive Motor Mount V2` in `Drone / Motor Mount`. Left mount modelled, right
  mount a mirror in the same file.
- One component per printed part: yoke, motor plate, clamp cap. Bought parts (motor, MG90D,
  bearings, pin, horn) as reference bodies; motor geometry copied from the current file.
- Separate design `Fit Test Coupon`, driven by the same parameters: the 10 mm and 27 mm bearing
  bores, the 20 mm hub, the 16 mm rod bore, M3 insert holes.
- User parameters (names to follow the existing style):
  - bearing sizes (idle 10x5x4, servo-side 20x27x4) and press-fit allowances per material
  - pivot height above the rod centre (30-35 mm)
  - clamp grip length (>= 32 mm) and liner thickness
  - M3 insert hole sizes (existing: `HeatInsertM3InnerDia` 3.9, `HeatInsertM3OuterDia` 4.5,
    `HeatInsertM3Length` 4)
  - servo pocket (from the measured MG90D) and horn pocket
  - bumper angle (50 deg)

## 7. Bought parts (per mount; buy x2, servos as a 4-pack)

| Part | Qty | Notes |
|---|---|---|
| MG90D servo, 180 deg | 1 | |
| 10x5x4 bearing (MR105) | 2 | Idle side |
| 20x27x4 bearing (6704) | 1 | Servo side, hub bearing |
| 5 mm steel pin, about 25 mm (dowel, tube or M5 shoulder bolt) | 1 | Hollow or shoulder bolt saves mass |
| Aluminium clamping servo horn | 1 | Order after measuring the MG90D spline |
| M3 heat-set inserts | about 6-8 | Clamp, horn, servo tab retention |
| M3 socket screws | about 6-8 | Lengths from the CAD |
| Shim or wave washer, 5 mm bore | 1-2 | Idle-side end play |
| M3 motor screws | 4 | Probably supplied with the motor |
| 3.5 mm bullet connectors | 3 pairs | |
| Rubber or grip-tape liner | 1 strip | Clamp |

An assortment kit of M3 inserts and M3 socket screws covers the fasteners.

## 8. Acceptance checks

**Baseline the old mount first** (checks 1-3) before taking it apart.

| # | Check | Method | Pass |
|---|---|---|---|
| 1 | Free play | Servo powered at 1500 us, laser pointer taped to the motor top. Rock the motor gently each way and watch the dot on a wall 2 m away | No clunk you can feel; dot moves <= 17 mm (<= 0.5 deg) |
| 2 | Stiffness compared with today | Same laser setup; push the motor top left, right, fore and aft with about 5 N (luggage scale or kitchen-scale push), old mount first | New mount moves <= 1/5 of the old mount's distance in each direction |
| 3 | Lowest structural mode | Tap the motor during `bench imu-capture` (disarmed, props off), then FFT | Lowest mode >= 100 Hz and higher than the old mount's |
| 4 | Clearance | Sweep the plate by hand, servo off, through +/-50 deg | No contact except the bumpers |

Check 3 is a control requirement, not only a mechanical one: `Design/V4/vibration_plan.md` notes
that a structural mode in the tens of Hz cannot be filtered without lag the rate loop cannot
afford.

## 9. Open items

- [ ] Weigh motor + prop + nut; replace the 95 g placeholder.
- [ ] Which KV (930 or 1100). Does not change the mount.
- [ ] MG90D on arrival: spline tooth count (horn), tab hole spacing, output-shaft height above the
      tabs, and travel (command 500/1500/2500 us, measure the angles).
- [ ] Confirm the nozzle is hardened before any carbon-fibre filament.
- [ ] Confirm the prop clears the body within +/-50 deg (the inboard prop tip is about 160 mm from
      the centreline).
- [ ] Rod centre height above the centre of gravity (needed for the SIL, not the mount).
- [ ] Servo-side screw access: fixing the horn to both the spline and the hub face with the servo
      already in its pocket. Likely an aluminium horn with threaded holes, screws driven from
      inside the hollow hub. Resolve in CAD.

## 10. Related work outside this mount

- **Firmware travel limit:** clamp tilt servo output to +/-45 deg (`devices/servos.h` currently
  allows the full 500-2500 us).
- **Firmware centre trim:** per-servo centre offset in us, measured after assembly (D6).
- **SIL rotor height:** `tiltrotor.xml` uses a 60 mm placeholder. Pitch moment scales with the
  pivot's height above the CG (the thrust line passes through the pivot), so set it to the real
  value once the rod height above the CG is known.
- **SIL rotor mass and inertia:** the sim assumes 70 g per rotor assembly; motor + prop + servo +
  mount is more like 150-160 g, which raises roll inertia noticeably.
- **SIL thrust:** `ROTOR_TMAX_LBS` (850 g) is probably low for a 3-blade 7 in prop on a 2812.
- **SIL servo rate:** the model assumes 0.10 s/60 deg; the MG90D is rated 0.08 s/60 deg at 6 V.
