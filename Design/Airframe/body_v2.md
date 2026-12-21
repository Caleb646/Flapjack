# Body V2: design document

Started 2026-12-20 from a design-intent interview. Fusion: `Drone / 3D Model / Body V2`
(modelled 2026-12-20, see section 10). The older `Drone / 3D Model / Body` was an early sketch
and is not a baseline: nothing in it is carried over.

## 1. Purpose and scope

The body is the centre of the aircraft. It grips the 16 mm carbon rod halfway between the two
tilt-rotor mounts ([motor_mount_v2.md](motor_mount_v2.md)) and carries everything that is not a
rotor: the FC stack, the battery, both ESCs, the GPS, the ELRS receiver, the XIAO ESP32C3
telemetry bridge and the wiring. It stands on its own legs and has tether points for testing.

**In scope:** hover, including tethered hover tests. **Out of scope:** forward flight and
aerodynamic fairing; the body is open (D9).

## 2. Requirements

| ID | Requirement |
|---|---|
| R-rod | Grips the rod with two split clamps 60-80 mm apart. Resists sliding along the rod and rotating about it. No holes drilled in the rod. With both mounts off, undoing the clamps lets the rod slide out. |
| R-cg | Centre of gravity below the rotor pivots (they sit 30 mm above the rod centre), centred fore-aft under the rod and on the aircraft centreline. Pitch authority from tilting is thrust x sin(tilt) x the pivots' height above the CG, so a CG level with the pivots gives none. |
| R-trim | The battery slides fore-aft to put the CG under the rod. |
| R-tether | Four tether points, one at each corner, low and symmetric about the CG. Each takes at least 5x the aircraft's weight (about 45 N) without damage. Tethers clip on and off: the body is the same with or without them. |
| R-gear | Stands on four legs. Feet about 25 mm below the battery. A broken leg is replaced on its own. |
| R-props | Nothing on the body enters a prop disc at any tilt within +/-50 deg. The inboard prop tips are 160 mm from the centreline. |
| R-mag | Non-ferrous screws and standoffs at the FC stack (brass or nylon, H1 at least: 11.7 mm from the IST8310). High-current wiring stays below the rod and away from the stack. |
| R-radio | GPS with a clear sky view, above the FC. The two 2.4 GHz antennas (ELRS, XIAO) at opposite ends, about 100 mm or more apart, clear of the rod and battery. |
| R-access | With everything fitted: FC USB-C, XIAO USB-C, the FC's button and the XT60 can be reached, and the status LEDs can be seen. The battery swaps without tools. |
| R-level | A flat reference pad on the frame, parallel to the FC board, for setting each servo's zero tilt (D10). |
| R-spare | Spare zip-tie slots and two spare M3 insert points on the frame, for later additions. |
| R-mass | Soft limit 90 g for all printed body parts (clamps, frame, deck, tray, legs, cradles, mast), with flex. Hardware counted separately. Weigh and record actuals. |
| R-print | Printable on the P1S with the 0.6 mm nozzle; no small printed parts. PLA first, ABS for flight, legs PETG (D11). |

### Loads (estimates)

| Load | Value | Reacted by |
|---|---|---|
| All-up weight | about 0.92 kg, about 9 N (table below) | Rod clamps in flight, legs on the ground |
| Tether snatch | up to about 45 N per point (5x weight) | Leg top, through the frame to the rod clamps |
| Battery | 320 g; several g in a hard landing | Tray and straps |
| Body hanging below the rod | Its weight times the CG's offset from the rod, about the rod axis | Clamp grip (liner friction) |

| Item | Estimate |
|---|---|
| Two rotor assemblies (mount, servo, motor, prop) | about 350 g |
| Battery | 320 g (listed) |
| Body, printed | 80-100 g (90 g limit) |
| FC stack, ESCs, GPS, receiver, XIAO, wiring | about 120 g |
| Rod, cut to 570 mm | about 42 g |
| **Total** | **about 0.92 kg** |

## 3. Design decisions

### D1. Tethers: four corner points, detachable

- Four hard points at the body's corners, low and symmetric about the CG, so a tether's pull
  passes close to it and does not twist the aircraft.
- The same four points serve both setups: a ground line to each (to stakes or weights), or a
  short bridle from all four up to one ring above the CG for an overhead line. The bridle's
  apex at the centre is far from the props (inboard tips 160 mm out).
- The points are plain holes at the top of each leg (D6), sized for a small carabiner or split
  ring. Tethers clip on and off; an empty hole costs nothing.
- Each takes about 45 N (5x weight) to survive a snatch when a line goes taut.

### D2. Battery: Ovonic 4S 2200 mAh 35C, under the rod

- **Under the rod** for pitch authority (R-cg). The interview estimate (CG 20-40 mm below the
  rod, pivots 50-70 mm above it) left out the rotors. As modelled, the two rotor assemblies
  (about 167 g each, CG about 36 mm above the rod) outweigh the battery's pull down: the CG is
  about 3 mm **above** the rod and the pivots only about 27 mm above the CG, against the sim's
  60 mm. See section 10.
- **On a tray, held by two rubber-backed hook-and-loop straps** through slots in the tray, with
  a grippy pad. No end stops: the pack slides fore-aft to trim the CG (R-trim). A centre line on
  the tray and a matching mark on the pack.
- **Long axis fore-aft,** so the slide is along the axis that needs trimming.
- **The tray takes a pack up to about 110 x 40 x 40 mm.** The listed size (75 x 33 x 25 mm) and
  weight (320 g) cannot both be right: LiPo is about 2-2.5 g/cm3, and that size gives 5 g/cm3.
  A 320 g pack is more like 105 x 35 x 38 mm. Sized for either until the pack is measured.
- 4S points to the 1100 KV motors (the 930 KV suits 6S); confirm.

### D3. FC stack: above the rod, centred

- The FC and power board (both 70 x 70 mm, 12 mm M3 standoffs between them, roughly 30 mm tall
  with parts) sit on a deck **above the rod, centred over it** fore-aft and across, forward
  arrow forward. Close to the CG and the rotation axes, and above the battery's heat.
- **Four M3 mounting points on the stack's 60.4 mm square,** with room for rubber grommets, so it
  can be hard- or soft-mounted without reprinting (the vibration plan leaves soft-mounting open
  until the props-on capture).
- **Brass or nylon** screws and standoffs (R-mag).
- Connector sides, from the V4 boards: XT60 on the right edge; ESC plugs and battery pads
  forward; servo headers left. The battery lead comes up to the XT60 on the right; the ESC power
  wires run out to the sides along the rod.

### D4. Rod interface: two split clamps joined by a frame

- Two split clamps on the rod, 60-80 mm apart, the same style as the mounts: half-tube saddle,
  cap, 0.5 mm liner, M3 screws into heat-set inserts. No drilling; the body slides along the rod
  to centre it before clamping.
- A printed frame joins them and carries the FC deck above and the battery tray below. Two
  clamps spread along the rod stop the body rocking about any axis, and tether loads go through
  the frame into the rod.
- The rod is the backbone: the frame only has to be stiff across the clamp spacing.
- **Part split (as modelled):** the clamps split on a horizontal plane through the rod axis,
  with a 1 mm gap so the screws clamp. The **upper frame** is the deck with both saddles; the
  **lower frame** is the tray with both caps, the A-frames and the leg bosses. Four M3 x 20 screws
  go down through the upper frame's saddles into inserts in the lower frame's caps, at X +/-45
  (outside the FC stack, so they stay reachable with it fitted) and Y +/-13. The clamp screws are
  the only joint between the halves.
- Rejected: a single long clamp (rocks more easily under a tether snatch), a pin through a
  drilled rod (weakens the tube).

### D5. ESCs: one at each end of the frame

- Each ESC sits at its own end of the frame, outboard of that side's clamp, lying along the rod
  just above it, in a printed cradle with a zip tie.
- The motor wires go straight out along the rod to the bullets just inboard of each mount (the
  mount's D8), with no crossing and no loop near the FC.
- Open air for cooling, and 40 mm or more from the FC centre (R-mag).
- Power and signal leads run a short way inboard to the power board's forward pads and JST-GH
  plugs.
- Separate single ESCs, BLHeli_S on the J_H_30 board; left = ESC 1. Size to be measured.

### D6. Landing gear: four bolt-on PETG legs, with the tether points

- Four splayed legs, one from each corner of the frame, each its own part on two M3 screws.
- Footprint about 160 mm fore-aft by 120 mm along the rod; feet about 25 mm below the battery;
  small rounded feet, so it slides a little rather than catching on landing.
- **PETG:** it bends instead of snapping, for a part meant to take hits.
- The tether hole is at the top of each leg, where it joins the frame, so tether loads do not
  run down the leg.
- The props stay clear of the ground at any tilt: even at 50 deg the lowest prop tip is about
  level with the rod.
- Rejected: two fore-aft skids (steadier on grass, but heavier, and one break takes out a side).

### D7. GPS: on a short mast above the FC

- BN-880 centred over the FC deck, about 40 mm above the stack, patch up: the highest point,
  with nothing above it and some distance from the FC's noise. Its compass is unused.
- As modelled, the "mast" is four 40 mm nylon M3 standoffs on the stack's own top screws,
  carrying a printed X-shaped plate with a 30 mm pad for the GPS. Centred without an arch over
  the stack, and nylon keeps the magnetometer clear.

### D8. Radios: antennas at opposite ends

- **ELRS:** antenna vertical at the aft end, out past the body; receiver in a cradle near it.
- **XIAO ESP32C3 ("AIR", on J3):** at the forward end in a printed clip with a zip tie, with its
  U.FL antenna. Its USB-C port stays open, because the telemetry plan has you unplug J3 and
  flash or configure it over USB.
- About 100 mm or more between the two 2.4 GHz antennas (ELRS and ESP-NOW share the band), both
  clear of the rod's and battery's shadow.
- Receiver and XIAO leads are JST-GH to the FC.

### D9. Open body, no cover

- Everything stays visible and reachable (R-access); easier probing at the bench; lighter.
- In a tip-over the legs and the GPS mast hit first.
- A snap-on canopy could be added later on the same deck if dust, sun or crashes call for one.

### D10. Leveling pad and servo trim

- No separate jig. A flat pad on the frame's top, parallel to the FC board, takes a phone or a
  digital level.
- Procedure: stand the aircraft on its legs and zero the level on the pad. Command each servo to
  1500 us, put the level on that motor plate's top face, and adjust that servo's centre trim
  until it reads zero. Note both trims.
- This takes up the clamps, rod, mount rotation on the rod and servo splines in one step. The
  trims go into the per-servo centre offset already on the mount doc's firmware list.

### D11. Material, printing and mass

- Same as the mounts: PLA for the first prints, ABS for flight. Legs in PETG.
- 90 g soft limit for all printed parts (R-mass).
- Spare zip-tie slots and two spare M3 insert points on the frame's sides (R-spare).

### D12. Fasteners

- M3 for the clamps (into inserts), legs, spare points and FC stack mounting. Brass or nylon at
  the FC stack.

## 4. Inputs

| Item | Value | Source |
|---|---|---|
| Rod | 16 x 14 mm carbon tube (1 mm wall), bought 600 mm, cut to about 570 mm | User |
| Rotor positions | 250 mm each side of the centreline; pivots 30 mm above the rod centre | Mount doc, sim |
| Props | Gemfan 7040, 180 mm; inboard tips 160 mm from the centreline | Mount doc |
| Mount clamp | Runs 28.5 mm outboard to 30.5 mm inboard of each rotor axis | Mount doc |
| Battery | Ovonic 4S 2200 mAh 35C, XT60. Listed 75 x 33 x 25 mm and 320 g, which conflict (D2). Lead exit and lead length unknown | Listing; measure |
| FC stack | V4 FC + power board, 70 x 70 mm each, M3 holes on a 60.4 mm square, 12 mm standoffs, roughly 30 mm tall | `Design/V4/plan.md`, `power_plan.md` |
| ESCs | 2 x single BLHeli_S (J_H_30). Size unknown | Measure |
| GPS | BN-880 (u-blox M8). About 28 x 28 x 10 mm, to confirm | Measure |
| Receiver | ELRS (RadioMaster radio). Model, size and antenna type unknown | User |
| Telemetry | XIAO ESP32C3, about 21 x 18 mm, U.FL antenna | `Design/V4/wifi_telemetry_plan.md` |

## 5. Fusion structure (proposed)

- Design `Body V2` in `Drone / 3D Model`, beside the old sketch.
- Frame: X along the rod toward the right rotor, Y forward, Z up; origin on the rod axis at the
  aircraft centreline.
- Components: `Upper Frame`, `Lower Frame`, `Legs` (Leg FR modelled, the other three mirrored),
  `GPS Plate`, and `Reference` (rod, FC stack envelope, stack dampers, GPS standoffs, battery,
  ESCs, GPS, XIAO, ELRS receiver, and both rotors' prop discs at 0 and +/-50 deg, hidden). The
  ESC, receiver and XIAO cradles are slots and plates on the upper frame, not separate parts.
- User parameters: `WingSparOuterDia`, `ClampLinerThk`, `RodBoreDia` (drive both clamp bores),
  `HeatInsertM3InnerDia` and `M3Clearance` (every insert and screw hole), `BattL`/`BattW`/`BattH`
  and `FcHoleSpacing` (recorded for the placeholders; layout dimensions are fixed numbers, as in
  the mount).

## 6. Bought parts (aircraft)

| Part | Qty | Notes |
|---|---|---|
| M3 heat-set inserts | 18 | Clamps (4), FC stack (4), legs (8), spare points (2) |
| M3 x 20 socket screws | 4 | Clamps, from the top |
| M3 x 10 socket screws | 8 | Legs, from below |
| M3 6 mm nylon or brass standoffs, or rubber M3 dampers | 4 | Deck to power board (R-mag); dampers to soft-mount |
| M3 40 mm nylon standoffs and nylon screws | 4 + 4 | GPS plate on the stack's top screws |
| Battery straps, rubber-backed hook-and-loop, about 20 mm wide | 2 | |
| Anti-slip pad | 1 | On the tray |
| 0.5 mm rubber sheet or grip tape | 1 strip | Clamp liner (same as the mounts) |
| Small carabiners or split rings | 4 | Only for tethered tests |
| Tether line and bridle ring | | Only for tethered tests; line rated well above 45 N |
| Zip ties | 1 pack | Cradles, wiring |

## 7. Acceptance checks

| # | Check | Method | Pass |
|---|---|---|---|
| 1 | Prop clearance | In CAD, both prop discs at 0 and +/-50 deg against the whole body | No contact; at least 15 mm everywhere |
| 2 | Rod grip | Clamps tightened to snug; twist the body about the rod and push it along the rod by hand | No slip |
| 3 | Tether points | Hang the aircraft (no battery) from each point in turn, then pull each with about 45 N on a luggage scale | No cracking, no permanent bend |
| 4 | Landing | Drop onto the legs from about 20 cm, battery fitted, unpowered | No damage; at worst a leg bends back |
| 5 | Access | Plug and unplug FC USB-C, XIAO USB-C and the XT60, press the FC button, swap the battery | All without removing anything |
| 6 | Balance | Slide the battery to balance on the rod axis | Balanced with the pack within the tray's travel |
| 7 | Magnetometer | `magcal` with the aircraft complete | Fit succeeds; field magnitude consistent across orientations |
| 8 | Mass | Weigh all printed parts | <= 90 g (soft) |

## 8. Open items

- [ ] Measure the battery: size, weight with leads, lead exit face, XT60 lead length (D2).
- [ ] Measure the ESCs: size and wire exits (D5).
- [ ] ELRS receiver model, size and antenna type (D8).
- [ ] Confirm the BN-880 size and pick the mast height (D7).
- [ ] Confirm the 1100 KV motors for 4S (D2).
- [x] Part split: upper and lower frame, split through the rod (D4).
- [x] Clamp spacing: 90 mm (X +/-45), so the clamp screws clear the 70 mm stack (D4).
- [x] **CG height and pitch authority (section 10):** pivots about 27 mm above the CG, not 60.
      The SIL flies it with ample authority; the battery stays where it is.
- [x] `tiltrotor.xml` rotor height set to 27 mm; pitch rate P, I and D scaled by 60/27 in
      `cfg.h`. SIL: all plans pass, and pitch tracks as it did at 60 mm (`roll_pitch` peak
      10.6 deg, `climb_in_pitch_up` worst 1.74 deg). The tilt servos move about twice as much
      per frame (7.5 against 3.6 mrad), the cost of the higher gains.
- [ ] Re-scale the pitch gains by (60 / measured mm) once the built aircraft is balanced.
- [ ] ELRS antenna holder at the aft end: waits for the receiver model and antenna type (D8).
- [ ] FC stack modelled as a 70 x 70 x 30 mm envelope on 6 mm standoffs: check the power
      board's underside clearance and the stack's real height.
- [ ] XT60 lead route from the pack's end to the power board's right edge, clear of the props.
- [x] Rod centre height above the CG: about 3 mm the other way, the CG is above the rod
      (section 10). Answers the mount doc's open item.

## 9. Related work outside the body

- **SIL mass, CG and inertia:** `tiltrotor.xml` assumes 0.85 kg and a 60 mm pivot height above
  the CG. The modelled aircraft is about 0.90 kg with the pivots about 27 mm above the CG
  (section 10); update both, with the battery's mass low and the rotors' at +/-250 mm.
- **Firmware servo trims:** set with the leveling pad (D10).

## 10. As modelled (2026-12-20)

| Item | As modelled |
|---|---|
| Clamps | Two, at X +/-45 mm (90 mm apart), each 12 mm wide and 34 mm fore-aft; 17 mm bore (`RodBoreDia`), 1 mm split gap. M3 x 20 from the top at Y +/-13 into inserts in the caps |
| Upper frame | Deck top at Z +14, 3 mm thick, as bars: two along Y under the stack holes, two across joining the saddles, two end bars. Four M3 insert bosses on the 60.4 mm square. Leveling pad 50 x 25 mm aft (Y -66 to -41), XIAO plate forward (to Y +64) with zip-tie slots, ELRS zip-tie slots on the pad, two spare M3 inserts on the pad. ESC shelves out to X +/-96 with zip-tie slots and lightening windows |
| Lower frame | Caps Z -13 to -0.5. One A-frame per side (6 mm struts at 46 deg) down to corner bosses. Battery shelf 60 x 100 mm, top at Z -53.5, with a central cutout, windows, and four strap slots (3.5 x 20 mm) for 20 mm straps at Y +/-25 |
| Legs | PETG, 8 mm thick, flat profile (prints on its side). Two M3 screws into the corner bosses; tether eye 5.5 mm. Feet at Z -83 (30 mm below the battery), footprint about 136 x 169 mm |
| GPS plate | X plate on four 40 mm standoffs, top at Z +78 |
| Overall | Printed parts X +/-96, Y +/-85, Z -83 to +78 (GPS to +89) |

Print orientation: upper frame deck-top down (the leveling pad prints on the bed, so it is
flat); lower frame shelf down; legs on their side; GPS plate flat.

**Checks run in Fusion:**
- No overlaps between any two bodies (the GPS standoffs pass through the stack's envelope box
  by design).
- Prop discs at 0 and +/-50 deg: nearest approach 75.7 mm (left disc at +50 deg to the left ESC).
- Clamp screw holes line up with the cap inserts; leg screw holes with the corner-boss inserts.
- Every printed body is one solid; timeline healthy.

**Mass (estimated):**

| | PLA / PETG | ABS / PETG |
|---|---|---|
| Upper frame (28.2 cm3) | 35 g | 29 g |
| Lower frame (29.2 cm3) | 36 g | 30 g |
| GPS plate (5.0 cm3) | 6 g | 5 g |
| Legs, PETG (4 x 3.5 cm3) | 18 g | 18 g |
| **Printed total** | **95 g** | **83 g** |

The flight (ABS) build is under the 90 g soft limit; the PLA prototype is 5 g over.

**Centre of gravity (estimated):** printed parts at their modelled centroids; battery 320 g at the
placeholder's centre; FC stack 50 g, ESCs 12 g each, GPS 12 g, XIAO 3 g, receiver 2 g, rod
42 g, wiring 30 g at the rod; each rotor assembly 167 g (ABS mount 59 g, servo 13 g, motor and
prop 95 g) with its CG about 36 mm above the rod. Result: about 0.90 kg, CG centred, **about 3 mm
above the rod axis, so the pivots are about 27 mm above the CG** (the sim assumes 60 mm). Each
10 mm lower the battery hangs moves the CG down about 3.6 mm, so reaching 60 mm would mean
dropping the battery by roughly 90 mm.

**SIL check (2026-12-20):** `tiltrotor.xml` with the rotor force points at 27 mm instead of
60 mm, nothing else changed, against the 60 mm baseline, same firmware, lock-stepped:
`hover`, `roll_pitch` and `acceptance` all pass. Pitch needs very little tilt either way
(+/-0.046 rad in `roll_pitch`, against +/-0.52 rad of servo travel), and no airborne frame
saturates, so 27 mm leaves ample pitch authority. With today's gains, tuned for 60 mm, pitch
is looser: the `roll_pitch` doublet peaks at 12.6 deg instead of 10.7 deg, its last-5 s
pitch oscillation doubles (2.8 deg peak-to-peak instead of 1.5), and the worst
`climb_in_pitch_up` error rises from 1.7 to 2.3 deg (limit 3.0). No need to hang the battery
lower; the pitch rate gains want raising, roughly by 60/27, once the real height is known.
