# Direct Drive Motor Mount V2: design document

Started 2026-12-20 from a design-intent interview. Fusion: `Drone / Motor Mount / Direct Drive
Motor Mount V2` (modelled 2026-12-20, see section 11). The current `Direct Drive Motor
Mount` file stays untouched as the baseline.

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
| R-height | Pivot as low as the motion envelope allows: target 30-35 mm above the rod centre, **modelled at 30 mm**. The limit is the motor plate sweeping past the saddle and bumpers, and the servo lying on its side so its tabs stay clear of the rod. |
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
- **The pin is held by an M3 grub screw, not its press fit alone.** A press fit in PLA loosens
  under creep and motor vibration however long it is, and the plate's 12 mm centre hole limits
  the depth to about 13 mm anyway. A cup-point M3 x 6 grub screw comes up through an M3 heat-set
  insert in a boss under the pin and bites on it. Use threadlocker, or file a small flat on the
  pin for the screw to seat on. Nothing else stops the pin walking outboard: the plate is
  captured by its boss and hub shoulder, the pin is not.
- **Servo side (inboard):** a separate printed **hub** turns in a 20x27x4 (6704) bearing in the
  cheek and bolts to the motor plate. Its 21.5 mm flange sits between the plate's servo-side boss
  and the bearing's inner race; its 20 mm body runs through the bearing into the horn cavity,
  where its end face carries the horn pocket.
- **Why the hub is a separate part:** a hub moulded onto the plate cannot be assembled. It has to
  enter the 6704 axially, but the plate fills the gap between the cheeks with about 1 mm to
  spare, so it cannot shift toward the idle side to make room (checked in Fusion). The servo
  pocket closes the horn cavity's other side, so the hub cannot come in from outside either. As a
  separate part it goes in from inside before the plate, and the plate then drops straight down
  between the cheeks.
- **Hub to plate:** two M2 x 12 socket screws through the hub into M2 heat-set inserts in the
  plate's boss. Both sit aft of the axis (Y -6, Z +/-2.5 mm), where a 1.5 mm hex key reaches them
  through the open end of the servo pocket; the forward wall of the pocket blocks a screw on the
  other side. They clamp the flange to the plate and carry the torque. The bearing centres the
  hub and the pin centres the plate, so the clearance holes let each sit on its own axis.
  Axially the plate and hub are captured between the inner races of the idle bearing and the
  6704.
- **Horn:** the servo's own stock horn (double arm), arms trimmed to 8.5 mm from the centre, in a
  pocket in the hub's end face, arms vertical with the plate level. The horn's moulded spline
  grips the servo, and the pocket walls carry the torque into the hub, so nothing printed forms
  teeth and nothing holds by friction. The horn is screwed to nothing: it is trapped between the
  pocket floor and the servo's top face (0.5 mm modelled gap, less than the spline engagement),
  so it cannot leave the spline and needs no centre screw. A plastic spline wears under
  vibration: check it for play at each inspection. A metal 20T horn that fits the MG90D's spline
  (about 4.8-4.9 mm across, not Kpower's 4.2 mm) drops into the same kind of pocket. The pocket
  is driven by the `Horn...` parameters, placeholders until the real horn is measured.
- **Assembly order:** bearings into the yoke; horn into the hub pocket (trimmed to 17 mm it passes
  the 20 mm bearing bore); hub through the 6704 from inside; plate, motor fitted, down between the
  cheeks against the hub flange; pin and shim through the MR105s, then the grub screw; the two hub
  screws through the servo pocket; servo slid in so its spline enters the horn (turn the hub to
  line it up); tab screws.
- **Servo:** lies on its side, length fore-aft and body aft. Standing upright, its tabs reached
  21 mm below the pivot and forced the rod down to 34 mm. A four-sided pocket boxes the part of
  the body between the horn and the tabs; the tabs seat on the pocket's end face, and the body
  below the tabs hangs free, as in a normal servo mount. Its torque reaction goes into the pocket
  walls; the M2 tab screws (self-tapping into 1.6 mm pilots) only locate it axially. No strap.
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

- The yoke's saddle is a half-tube over the rod (upper half-bore); the cap is the lower half-tube,
  held by 4x M3 into heat-set inserts. The screws sit directly under the two cheeks, so each
  cheek is bolted straight to the carbon.
- Grips 59 mm of rod. Bore open at both ends so the rod can pass through for adjustment. The
  halves stop 1 mm apart so they clamp the rod instead of meeting each other.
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

The bumpers are four 3 mm ribs on the saddle, cut by the motor plate's swept volume from -50 to
+50 deg. Cutting them by the plate at +/-50 deg alone leaves material the plate's edge passes
through on the way there, and that touched from about 30 deg. The swept volume is a fixed copy:
**if the motor plate's outline changes, regenerate the bumpers.**

### D8. Wiring

- ESCs stay in the body. Motor wires and the servo lead run along the outside of the rod, in
  clips.
- At the pivot the motor wires drop through a slot in the motor plate (rear, toward -y; rotate the
  motor in 90 deg steps to line its wire exit up with it) and form a U-shaped loop under the
  plate, near the tilt axis, so tilting rolls the loop instead of bending the wire at one point.
  Silicone wire.
- The loop leaves the yoke fore or aft through the 8 mm gap between the bumper ribs. A hole
  through the servo cheek was tried and dropped: there was no position with 2 mm walls clear of
  the 6704 bore and the servo pocket.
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
  printed small and reamed. **Motor plate** with the tilt axis vertical: servo-side boss face on the bed, idle end up, so
  the pin hole and insert holes print round. The grub screw boss has a 45 deg lead-in for that
  orientation; the plate's edges overhang the 22 mm boss by up to about 4 mm. **Hub** flange face
  on the bed: the hub prints round and the horn pocket is an open recess on top, with no bridging.
  **Cap** flat face down.
- If the stiffness check fails: geometry first (thicker cheeks, more gussets), then PETG-CF or
  ABS-CF.

### D10. Fasteners

M3 everywhere, except M2 at the servo: the tab screws, and the two hub screws into M2 inserts in
the plate (beside the horn pocket in a 20 mm hub there is no room for M3 heads).

## 5. Inputs

| Item | Value | Source |
|---|---|---|
| Motor | EMAX Pro Series 2812. 33.2 mm can, 5 mm shaft, 4x M3 on a 13.4 mm square (19 mm circle), wires exit the base | Fusion (confirmed accurate) |
| Prop | Gemfan 7040, 3-blade, 180 mm, 8 g | User |
| Rotor mass | **95 g placeholder** (motor + prop + hardware). Similar 2812s from other brands weigh 80-85 g; EMAX does not publish a mass | Estimate |
| Rod | 16 mm carbon, one mount at each end, slides through the body. Position and rotor spacing (250 mm from centre) are fixed inputs | User, sim |
| Servo supply | 6 V | User |

## 6. Fusion structure and parameters

- Design `Direct Drive Motor Mount V2` in `Drone / Motor Mount`. Left mount modelled, right
  mount mirrored about the aircraft centreline (250 mm inboard) by a mirror feature in each
  component, so it follows every change to the left.
- Components: `Yoke`, `Motor Plate`, `Hub`, `Clamp Cap` (bodies `... L` and `... R`), `Reference`
  (motor and servo copied from the old file, bearings, pin, stock horn placeholder, rod) and
  `Fit Test Coupon` (hidden).
- **The coupon is a component in this file, not a separate design,** so it shares the fit
  parameters exactly. A separate design would need a derive link to follow them. It has two
  bodies, each printed in the orientation of the part it tests: `Coupon Bores` (6704 seat, MR105
  seat, rod bore, M3 insert holes, with bores horizontal like the yoke) and `Coupon Hub` (the hub,
  pin hole and an M2 insert hole, with the hub vertical like the motor plate).
- Frame: X along the rod (+X inboard), Y forward, Z up; origin on the tilt axis at the plate centre.
- User parameters that drive geometry:

| Parameter | Default | Drives |
|---|---|---|
| `WingSparOuterDia`, `ClampLinerThk` | 16, 0.5 mm | `RodBoreDia` (yoke, cap, coupon) |
| `IdleBrgOD`, `IdleBrgFit` | 10, 0 mm | MR105 seats |
| `HubBrgOD`, `HubBrgFit` | 27, 0 mm | 6704 seat |
| `HubBrgID`, `HubFit` | 20, 0 mm | Hub diameter |
| `HornArmLen`, `HornArmWidth`, `HornArmThk`, `HornBossDia` | 8.5, 5.5, 1.8, 7 mm | Horn pocket (placeholders for the stock horn; arm length is after trimming) |
| `HornHeight` | 4 mm | Not yet driving geometry: the pocket floor (X 31.3) assumes it, so the horn's boss clears the servo by 0.5 mm |
| `HornPocketClr` | 0.15 mm | Horn pocket clearance per side |
| `PinDia`, `PinFit` | 5, -0.15 mm | Pin hole (`PinDia - PinFit` = 5.15 mm) in the plate and `Coupon Hub`. Negative is clearance: holes print undersize, and the grub screw holds the pin |
| `HeatInsertM3InnerDia` | 3.9 mm | Clamp insert holes |
| `HeatInsertM2InnerDia` | 2.7 mm | Hub screw inserts in the plate |

- Tune the `...Fit` values from the coupon, once for PLA and again for ABS.
- **Layout dimensions are fixed numbers, not parameters:** pivot height, cheek thickness, pocket
  size, bumper angle. The servo pocket will be redimensioned from the measured MG90D anyway.

## 7. Bought parts (per mount; buy x2, servos as a 4-pack)

| Part | Qty | Notes |
|---|---|---|
| MG90D servo, 180 deg | 1 | |
| 10x5x4 bearing (MR105) | 2 | Idle side |
| 20x27x4 bearing (6704) | 1 | Servo side, hub bearing |
| 5 mm steel pin, about 25 mm (dowel, tube or M5 shoulder bolt) | 1 | Hollow or shoulder bolt saves mass |
| Servo horn: the stock double-arm horn supplied with the servo | 1 | Arms trimmed to 8.5 mm from the centre. A metal 20T horn for the MG90D spline is the later upgrade |
| M3 heat-set inserts | 5 | Clamp (4), idle pin grub screw (1) |
| M3 x 6 grub screw, cup point | 1 | Holds the idle pin |
| M3 x 10 socket screws | 4 | Clamp: 6 mm cap ear, 1 mm gap, insert |
| M2 heat-set inserts | 2 | Hub screws, in the plate's servo-side boss |
| M2 screws | 2 + 2 | Hub to plate (M2 x 12 socket head), servo tabs (self-tapping, about 6 mm) |
| Shim or wave washer, 5 mm bore | 1-2 | Idle-side end play |
| M3 motor screws | 4 | Probably supplied with the motor |
| 3.5 mm bullet connectors | 3 pairs | |
| Rubber or grip-tape liner | 1 strip | Clamp |

An assortment kit of M2/M3 inserts and screws covers the fasteners. The motor screws are M3 x 8:
the plate is 8 mm with 3 mm counterbores.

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
- [x] Servo-side screw access: the hub screws are driven through the servo pocket before the
      servo goes in, and the horn needs no screw (D1).
- [x] Assembly: the hub is a separate part, so the plate drops in after it (D1).
- [ ] With the stock horn in hand: set the `Horn...` parameters (trim length, arm width and
      thickness, boss), check the horn's height against the 0.5 mm gap to the servo, and add the
      pocket to `Coupon Hub` to test the fit.
- [ ] **Mass is about 9 g over the soft limit in ABS** (section 11): accept, or take the remaining options there.
- [ ] Clamp insert walls are thin: about 1.25 mm between each M3 insert and the rod bore at the
      split. Watch for cracking when the inserts go in; if it cracks, widen the cheek feet and move
      the inserts outward.
- [ ] Wire loop: confirm the motor's wire exit lines up with the plate's rear slot and that the
      loop clears the bumper ribs through +/-45 deg.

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

## 11. As modelled (2026-12-20)

| Item | As modelled |
|---|---|
| Pivot height | 30 mm above the rod centre |
| Motor plate | 35 x 28 x 8 mm, motor base 4 mm above the tilt axis, 4 mm deep pockets under both ends (outside the motor screws and the bumper contact), with a solid rib left around the pin. 12 mm idle boss holds the pin 12.5 mm deep. A boss under the pin carries the grub screw's M3 insert. 22 mm servo-side boss ending 1 mm short of the 6704, with the hub's two M2 inserts |
| Hub | 21.5 x 1 mm flange on the 6704 inner race, 20 mm body to X 33.3 (6.8 mm past the bearing). Horn pocket 2 mm deep in the end face. Two M2 clearance holes, counterbored 2.3 mm |
| Idle cheek | 6 mm web with a 22 mm, 12 mm thick boss. The two MR105 seats are 8 mm apart (centres) |
| Servo cheek | 8 mm, 6704 seat plus a 4 mm lip (23 mm bore) |
| Servo pocket | 13 mm deep, ending at the tab plane, with a 24 mm horn cavity. The forward end wall is full height only where it frames the horn cavity |
| Clamp | Yoke saddle and cap are half-tubes 11 mm in outer radius (2.5 mm over the 17 mm bore). Cap ears 6 mm thick. M3 screws at the cheek centres, +/-12 mm either side of the rod |
| Bumpers | Four 3 mm ribs, 8 mm wire gap between them |
| Overall (left mount) | X -34.5 to 63.8 mm with the servo; Y -21.5 to 17.5 mm; Z -41 to +17.5 mm (motor excluded) |

**Checks run in Fusion** (both mounts):
- No overlaps between any two bodies at rest.
- Plate, motor, hub and horn swept against yoke, cap, rod and servo: clear up to exactly
  +/-50 deg; beyond that only the bumpers are hit.
- Assembly: the hub and horn slide 12 mm clear of the bearing without touching the yoke, the
  plate lowers from 30 mm above into place without touching anything, and a 1.5 mm key reaches
  both hub screws through the servo pocket.
- The `Horn...` parameters drive the pocket (each changed and restored).
- Fit parameters drive the model (`IdleBrgFit` changed and restored; the yoke regenerated).
- Every printed body is one solid; timeline healthy.

**Mass (estimated, not weighed):**

| | PLA (1.24 g/cm3) | ABS (1.04 g/cm3) |
|---|---|---|
| Yoke (23.0 cm3) | about 28.5 g | about 24 g |
| Motor plate (7.0 cm3) | about 8.5 g | about 7.5 g |
| Hub (3.4 cm3) | about 4 g | about 3.5 g |
| Clamp cap (5.3 cm3) | about 6.5 g | about 5.5 g |
| **Printed total** | **about 48 g** | **about 40 g** |
| Bearings, pin, horn, fasteners | about 18-20 g | about 18-20 g |
| **Per mount** | **about 67 g** | **about 59 g** |

The walls are thin enough that the parts print nearly solid at 4 walls, so infill barely changes
these numbers. History of the printed mass: 86 g first pass. Then 53 g after turning the servo on
its side, lowering the pivot from 34 to 30 mm, replacing the solid base with half-tubes and
stopping the pocket at the servo tabs. Then 47 g after thinning the half-tubes, pocketing the
plate ends and trimming the pocket end wall.

The flight (ABS) mount is still about 9 g over the 50 g soft limit. What is left would cost
printing or assembly ease, or stiffness: thinner cheeks, windows in the cheeks (overhangs in the
yoke's print orientation), or splitting the cap. The cheapest remaining saving is hardware: an
aluminium or hollow 5 mm pin instead of solid steel saves about 2.5 g.
