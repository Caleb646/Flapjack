# V4 FC production review: summary of changes

This summarises how the 77 items in [`production_review.md`](production_review.md) were resolved
(2026-12-15). Each item there has the full reasoning and the original finding. The production files
were regenerated after the re-review.

## Board changes (`fc_brd.kicad_pcb`)

| Item | Change |
|---|---|
| 1 | `+5V_PWR`: pours on B.Cu and F.Cu, joined by 3 vias, for the 1 A paths |
| 2 | Buck input capacitor C29 moved next to U2, beside C30; C28 nudged to clear |
| 4, 5 | 29 silk labels on connectors and test points; J5 pin-1 mark is now a clear "1" |
| 6 | Board name, revision and date in silk; title block revision `V4` |
| 7 | U101's misleading filled silk block removed (library and board) |
| 8 | R134 (D1) 2.2k → 680R, so the green LED is brighter; no new part type |
| 9 | 61 GND stitching vias; every decoupling and sensor GND pad within 1.7 mm of one |
| 10 | Baro SPI rerouted on B.Cu around crystal Y1 |
| 11 | Test points TP1–TP6 for the five rails and +5V_EXT |
| 12 | Pours kept 1.7 mm back from H1–H4 (custom rule in `fc_brd.kicad_dru`) |
| 13 | X/Y axis arrows on silk for the IMU and magnetometer |
| 14 | Reference labels moved beside their own parts |
| 15 | "+" mark beside C128's positive pad |
| 16 | U108 `/FAULT` → `EXT_FAULT` on PH15 with a 10k pull-up (R143), schematic and board |
| 25 | All 295 footprint silk lines widened from 0.12 to 0.15 mm |
| 26 | Board plot settings subtract the soldermask from the silkscreen |
| 31 | BUCK_VO sense trace moved from 0.375 to 0.875 mm off L1's switch pad |
| 35 | IST8310 pin-1 mark is now a filled 0.6 mm dot |

DRC with zone refill and schematic parity matches the baseline after every change: 3
`lib_footprint_issues`, 0 unconnected, 0 parity. ERC also matches: 3 `footprint_link_issues` and 1
`lib_symbol_issues`.

## Schematic and BOM

- Item 3: J4 is now USB4105-GF-A-120 (C5184243).
- Item 8: R134 is now 680R.
- Item 16: R143 and the `EXT_FAULT` net are added.
- Item 17: `fc_brd/make_jlc.py` generates the JLCPCB BOM and CPL, with 9 rotation and offset
  corrections checked against JLCPCB's footprints. All 121 parts land within 0.29 mm.
- Item 66: the NextPCB BOM had a stale J4 (USB4105-GF-A, C3020560); it is now corrected. J5's DNP mark
  is cleared.

## Documents

- `plan.md`:
  - Rails are required (item 70).
  - The real quotes ($270 JLCPCB, $273 NextPCB) and the 44 part types are recorded.
  - Brass or nylon stack hardware near the magnetometer (item 33).
  - `EXT_FAULT` is added to the pin table (item 16).
  - A V4 firmware target checklist gathers items 46–65.
- This summary file is new.

## JLCPCB order form

| Setting | Value | Item |
|---|---|---|
| Stackup | JLC04161H-7628, no impedance control | 21, 77 |
| Via covering | Tented | 20 |
| Edge rails / fiducials | Added by JLCPCB | 19 |
| Assembly remark | Rails on the top and bottom edges only, mouse bites not V-cut, no rail on the right (J4 overhang) | 19, 27 |
| Depanel rails | Off | 19 |
| J5 | Fitted (in BOM/CPL) | 23 |
| J1–J3, PB1 | Hand-soldered, not in BOM/CPL | 22 |
| Placement preview | Check U1, U103, J4, D1–D6 | 17, 18, 72 |
| X-ray remark | Ask for U102 (BMP581) to be X-rayed | 73 |

Files: `~/Downloads/fc_brd_gerbers.zip` (12 files, no `B.Paste`), `fc_brd_bom.csv`, `fc_brd_cpl.csv`.
NextPCB: `fc_brd_nextpcb_bom.csv` and `fc_brd_nextpcb_centroid.xlsx`.

## Assembly and bench rules

1. Plug and unplug JST leads and the PB1 stack only with everything unpowered (item 38).
2. Seat PB1 with the screws loose, pressing only over PB1. Then tighten evenly on flat standoffs
   (item 32).
3. Use brass or nylon standoffs and non-ferrous screws, at least at H1 (item 33).
4. Calibrate the IMU and magnetometer after final assembly (items 32, 33).
5. Put open-cell foam over U102, glued around its edge, with the vent kept clear (item 34).
6. Use a USB-C supply of 1.5 A or more when the power board is absent (item 45).
7. Remove servos on S5/S6 before entering DFU (item 49).
8. On the first board, read the ROM bootloader version. On V9.0, add an extra reset after power-on
   (item 48).

## Re-review

The same five reviewers re-checked everything at commit 0ec6879 and found no blockers. The fixes are
items 78–83 in the review:
- capacitor `Spec` fields corrected to X5R;
- firmware notes corrected and extended;
- R134's and R121's labels moved;
- the 0.8 mm silk text accepted knowingly.

The Gerbers were regenerated after the label moves; only `F_Silkscreen` changed.

## Still open

- **Item 71, before ordering:** dry-fit a 1:1 print on the V3 power board.
- **Items 52 and 83:** three schematic notes need new wording: two still say "unconfirmed", and one says "TP1 and TP2", which now names this board's pads, not the power board's. The VCAP and HSE values were confirmed
  against DS12110, but no MCP tool edits schematic text.
- **Item 69:** magnetometer check with motors at hover, after build.
- **Items 51, 53–65:** V4 firmware target work. These don't block the board order.

## Judgement calls, no change

- Items 28–30, 36, 37, 39–41, 43, 47, 73 and 74 were checked and accepted, each with reasons in the
  review.
- The closest calls:
  - BMP581 lands are 25 µm smaller and further out than Bosch's recommendation (92 % pad overlap).
  - IST8310 VPP is left floating, which the datasheet allows.
  - Edge copper sits 0.25 mm from the rail edges. That relies on the mouse-bite request; if JLCPCB
    insists on V-cut, item 27 lists the board fix.

## Exceptions to editing only through the kicad MCP

Each was approved by the user for its own item:

- Item 6: title-block revision and date, set in pcbnew's Page Settings dialog.
- Item 7: `BMI323_BOS.kicad_mod` silk block removed with KiCad python.
- Item 14: text sizes.
- Item 16: two no-connect blocks deleted from the schematic files; C13's solid pad connection.
- Item 25: silk line widths.
- Item 26: plot settings.
- Item 35: IST8310 pin-1 dot.
