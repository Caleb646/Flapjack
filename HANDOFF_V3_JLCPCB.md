# Handoff: V3 JLCPCB part replacement (temporary, delete when done)

Written 2026-11-24 for the next Claude session. Branch `main` (V3 was fast-forwarded and pushed as `658767b`).

## The task

The user asked: "Lets try and replace all of the assembly required parts with a jlcpcb equivalent. The cost right now is way too high."
Scope: only JLCPCB-assembled SMT parts. User-supplied, hand-soldered parts (Samtec TFM/SFM board-to-board connectors, JST-GH, XT60, servo headers) are out of scope. They are still about $205 of the $756 estimate, so mention them as the other big cost lever.

Background: [Design/V3/jlcpcb_parts.md](Design/V3/jlcpcb_parts.md) is the original audit, dated 2026-11-22. It is now partly stale; see "Stock corrections" below. It must be rewritten at the end.

## Done so far (uncommitted)

**MCU changed to STM32H743IIT6 (LQFP176, single core).** The user chose it; JLCPCB C89597 shows 515 in stock, $8.79, Active.
- All 84 signals keep their port pins. MB1/MB2/PB1 connector order is unchanged, so the sensor and power boards are untouched.
- Regenerated `Design/V3/pinmap.md` and the whole `Design/V3/mcu_brd/` schematic, with a generated 4-unit symbol in `mcu_brd.kicad_sym`. Footprint `Package_QFP:LQFP-176_24x24mm_P0.5mm`.
- Supplies: 14 VDD with 14 × 100 nF + 4.7 µF; 2 VCAP (pins 81, 125) with 2.2 µF each; VDDA/VREF+ via FB2; VDD33USB to 3.3 V; VBAT and PDR_ON to 3.3 V. No SMPS, DSI, VDDLDO or VDD50USB.
- Bootloader pull-up pin numbers were updated. AN2606 Table 145 covers H74x/H75x, so the protection rules are unchanged.
- Checks pass: MCU board 71 parts, 0 ERC errors and 0 warnings, 0 net mismatches. Cross-board check: all 150 connector pins match, and physical mating is OK.
- `git status`: modified `Design/V3/pinmap.md` and `Design/V3/mcu_brd/*.kicad_sch` / `.kicad_sym`. Nothing is committed. Only commit if the user asks; commit messages end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- **Unconfirmed:** the STM32H743 datasheet (DS12110) and RM0433 could not be fetched, because st.com times out and the browser pane is denied. These items need the datasheet: VCAP value, VDD decoupling, HSE gm_crit, IDD max and LQFP176 θJA. They are marked "unconfirmed" in pinmap.md (open item 8). Ask the user to put DS12110 and RM0433 PDFs in `C:\Users\caleb\Downloads\stm docs`, as they did before for the H747.
- The firmware is not ported. It needs a STM32H743 platform with the `SINGLE_CORE` build (the CMake option already exists), a CM7-only linker script, and `PWR_LDO_SUPPLY`. This is listed in pinmap.md "Firmware changes". It is a separate task.

## Stock: trust only jlcpcb.com part pages

The research subagents used the jlcsearch.tscircuit.com mirror. **Its absences are wrong** (it missed INA226, W25N01GV, BORN TVS, ABM8-272, and others), but its positive counts agree with JLCPCB. The built-in browser pane can read `https://jlcpcb.com/partdetail/C<id>`: navigate there, then use `find "In Stock"`. Verified 2026-11-24:

| Part | C# | Stock | Note |
|---|---|---:|---|
| STM32H743IIT6 | C89597 | 515 | chosen MCU |
| W25N01GVZEIG | C88868 | 6,317 | keep NAND as is |
| XGL4020-222MEC | C6012410 | 590 | keep MCU buck inductor |
| ABM8-272-T3 | C20625731 | 8,550 | keep RP2040 12 MHz crystal |
| BLE18PS080SN1D | C3764407 | 15,196 | keep FB1 |
| BMI323 | C5368700 | 2,559 | ok |
| MMC5983MA | C404329 | 2,575 | ok |
| 10TPE220ML | C147767 | 1,816 | ok (need 30) |
| BMP390 | C5124834 | **0** | replace |
| BMP581 | C5362283 | 8,334 | proposed baro: same 2x2 LGA-10; pinout match with BMP390 NOT yet verified from Bosch datasheet; needs new driver |
| INA228AIDGSR | C2887910 | **0** | replace |
| INA228AQDGSRQ1 | C5214669 | 1 | |
| INA238 / INA237 | C2868250 / C2864837 | 0 / 0 | |
| INA226AIDGSR | C49851 | 45,356 | proposed: pin-compatible VSSOP-10, $0.67, but 36 V rating (40 V abs) vs 85 V, 16-bit, no accumulator (firmware integrates). TPS5430s are also 40 V abs max, so it is no weaker than the rest of the board |
| LTC2944IDD#PBF | C683672 | 107 | alternative: 60 V (65 V abs), charge counter, DFN-8, $13.10, new footprint |
| BORN 5.0SMDJ26A | C910143 | 1,819 | **TVS solved**: datasheet verified 5 kW, VRWM 26, VBR 28.9-31.9, VC 42.1 V @119 A. Same SMC footprint |
| XAL7070-153MEC | none | - | not in JLCPCB library at all (search verified) |
| SRP7050TA-150M | C2045384 | 1,113 | candidate 15 µH: Bourns datasheet, 81/92 mΩ, Irms 3.5 A, Isat 6 A, $0.74, new footprint |
| BCIHP1040SC-150M | C2921232 | 147 | candidate 15 µH: listing-only data, 45 mΩ, Isat 6 A, 11.6x10 mm, $0.30. Need 15 + attrition |
| XAL6060-153MEC | C19191628 | 438 | Coilcraft, 39.8 mΩ, Isat 5.8 A, $7.06 each: too expensive |
| BVN-Z-R0005-1.0 | C2688874 | 3,296 | proposed shunt (4-terminal 1216, 9 W, ±1 %, datasheet verified), new footprint needed; BVN datasheet pads: w 3.6, a 2.95, b 0.7, c 0.6, e 0.5 mm (read drawing to confirm geometry) |
| TAITIEN XXCBCLNANF-25M | C124313 | 4,255 | proposed 25 MHz HSE: CL 10 pF, ESR < 40 Ω, pads 1/3 crystal, 2/4 GND (datasheet verified). Use 12 pF Basic load caps |
| KEMET T521V107M016ATE050 | C212713 | 2,160 | proposed C28: 100 µF 16 V 50 mΩ, use `Capacitor_Tantalum_SMD:CP_EIA-7343-20_Kemet-V` |
| SK106C | C18199210 | 71,808 | proposed D2-D4: Preferred Extended, SMC (same footprint), 60 V 10 A |
| MPZ1005S121HT000 | C275478 | **3** | replace FB2 with BLM15PD121SN1D C76891 (918,568 stock), standard 0402 footprint |

**Not yet verified on jlcpcb.com** (status in the old audit): TPS5430 C9864, TPS62912 C3198056, TPS2116 C3235557, TPS2553 C55266, USBLC6 C7519, RP2040 C2040, W25Q16JV C131025, USB4105 C3020560, KMR221 C72443, EEH-ZA1H101P C109086, EEEFK1H221GP C343913, CL32B106KBJNNNE C138687, all Basic passives. Check each before finalizing.

## Modeled results (scratchpad scripts)

- **TPS5430 stability:** `jlc_replace\loop_swap.py`, which reuses `power_followup\loop_stack.py`. Worst-case phase margin:

  | Inductor | Servo rail | Electronics rail (with T521V) | Loss at 3 A (max DCR) |
  |---|---:|---:|---:|
  | XAL7070 (current) | 37.2° | 36.0° (36.2°) | 0.27 W |
  | BCIHP1040 | 38.1° | 37.3° (37.5°) | 0.45 W |
  | SRP7050 | not yet run | not yet run | 0.83 W |

  The user interrupted the SRP7050 run. That edit is in loop_swap.py, so run it again. Ymin polymer C28 option gave 35.7-37.0°.
- **TVS surge:** `jlc_replace\tvs_check.py`. Plug-in surge is OK with every option (≤ 35.1 V). Regen 60 A with the battery disconnected: 5.0SMDJ26A 39.0 V, one SMCJ26A 48.8 V, two SMCJ26A 42.3 V. With the BORN 5 kW part in stock, keep 5.0SMDJ26A.
- Run scripts with `C:\Program Files\KiCad\10.0\bin\python.exe -I` (system Python has no numpy).

## Basic-library swaps (from `jlc_replace\basic.md`; class from mirrors, confirm on JLCPCB)

- **MCU board:**
  - 100 nF 0402 → C1525.
  - 4.7 µF 0603 → C19666 (16 V X5R).
  - 2.2 µF 0603 VCAP → C23630.
  - 1 µF 0402 → C52923.
  - 10 µF 0805 buck input → C15850 (25 V X5R).
  - 22 µF 0805 → C45783 (25 V X5R, only Basic option; check TPS62912 effective-COUT 40-80 µF note).
  - 2.2 nF 0402 → C1531 (Preferred).
  - 470 nF 0402 NR → C47339 (Preferred, 10 V is fine on NR).
  - 13 pF HSE caps → 12 pF Basic C0G (look up C#).
  - Keep 10.7 k / 3.40 k divider: no Basic values, keep exact.
- **Sensor board:**
  - Yellow LED → C89811 (Preferred).
  - Green, blue and amber 0603 LEDs have no Basic part; keep Extended.
  - 680 Ω → C25130 (Preferred).
  - Keep 30.1 k / 27 Ω / 43.2 k: they set the TPS2116 threshold, RP2040 USB and TPS2553 ILIM.
  - BSS138 → AO3400A C20917 only if Q1-Q4 are not I2C level shifters (630 pF Ciss). They are defined at `gen_sensor.py` line ~259; check usage first.
  - KMR221 switch → TS-1088 C720477 (Basic). KiCad has `Button_Switch_SMD:SW_SPST_TS-1088-xR020`. Optional.
- **Power board:**
  - 100 nF 0402 → C1525.
  - 10 µF 1206 → C13585 (50 V X5R).
  - 270 Ω 0603 → C22966.
  - 10 k 0603 → C25804.
  - 10 µF 1210 50 V X7R: no Basic; use CL32B106KBJNNNE C138687.
  - Keep 3.24 k feedback resistor exact.

## Decisions still needed from the user

Present these as one list with recommendations:
1. **Barometer:** BMP581 (in stock, footprint drop-in if pinout verified, new driver). Recommend.
2. **Power monitor:** INA226 (drop-in, cheap, 36 V) or LTC2944 (60 V, charge counter, $13, new footprint). Recommend INA226 with the rating caveat. If chosen, update the pinmap "ADCRANGE=1" firmware note and the address (0x40 is the same).
3. **15 µH inductor:** SRP7050TA-150M (verified datasheet, higher loss) or BCIHP1040SC-150M (cheaper, lower DCR, unverified data, low stock). Finish the SRP7050 loop run first.
4. **Shunt:** BVN-Z-R0005-1.0 1216 (needs a footprint drawn from the Isabellenhuette datasheet) or a 2-terminal 3920 part (Yezhan ASR-M-5-0.5F C469433).
5. Whether to accept X7R → X5R downgrades on Basic capacitors.

## After decisions: apply and verify

- **Generators (masters; regenerate, don't hand-edit unless the user has edited in KiCad).** Re-running the unchanged `gen_mcu.py` reproduced the committed files exactly, so the generators are in sync. Check the sensor and power boards the same way before regenerating.
  - Old scratchpad: `C:\Users\caleb\AppData\Local\Temp\claude\fddeadcd65ac61c2\5111f4e5-633d-4f82-b6c3-b9aaf34ad4df\scratchpad`
    - `v3_map.py`, `v3_gen.py` (pinmap text), `st_db.py` (now loads STM32H743IITx)
    - `v3_sch\gen_mcu.py`, `gen_sensor.py`, `gen_power.py`, `schgen.py`, `check_board.py`, `xcheck.py`, `render_svg.py`
    - H747 backups: `*_h747.py.bak`, `out\v3_assign_h747.json.bak`.
  - New scratchpad: `C:\Users\caleb\AppData\Local\Temp\claude\1dcae025ee0feb3d\5111f4e5-633d-4f82-b6c3-b9aaf34ad4df\scratchpad\jlc_replace\` (`ics.md`, `power.md`, `basic.md`, `mcu_compat.py`, `survive.py`, `loop_swap.py`, `tvs_check.py`).
  - Regenerate:
    ```powershell
    $sp = "C:\Users\caleb\AppData\Local\Temp\claude\fddeadcd65ac61c2\5111f4e5-633d-4f82-b6c3-b9aaf34ad4df\scratchpad"; $py = "C:\Program Files\KiCad\10.0\bin\python.exe"
    & $py "$sp\v3_map.py" "$sp\out\v3_assign.json"; & $py "$sp\v3_gen.py"
    Copy-Item -LiteralPath "$sp\out\V3_PINMAP.md" -Destination "C:\Projects\Flapjack\Design\V3\pinmap.md" -Force
    & $py -I "$sp\v3_sch\gen_mcu.py"; & $py -I "$sp\v3_sch\gen_sensor.py"; & $py -I "$sp\v3_sch\gen_power.py"
    & $py -I "$sp\v3_sch\xcheck.py"
    ```
- Add an `LCSC` field to every assembled part. Fix the sensor designators `J_GPS`/`J_RC`/`J_TELEM`/`J_USB`, which export as `J_GPS?`.
- Update the pinmap text for changed parts (5 V regulators, surge, USB power, battery monitor sections).
- Rewrite `Design/V3/jlcpcb_parts.md` with verified stock, Basic/Extended counts, a new 5-set cost estimate and loading fees ($3 per Extended line per board order).
- The user may prefer the new KiCad MCP server over the scratchpad generators for schematic edits. Ask before switching methods.
