# Flapjack V3 JLCPCB Parts

**Updated:** 2026-11-24. Replaces the 2026-11-22 audit.
**Design:** `main` after the STM32H743IIT6 swap, with the JLCPCB substitutions below applied to the schematics.
**Build:** 5 sets of three boards.

## Summary

Every JLCPCB-assembled part is now a JLCPCB library part with stock, and every assembled symbol
carries an `LCSC` field. Nothing needs Global Sourcing or consignment. The estimated 5-set cost of
JLCPCB-assembled parts fell from **$525.91 to $329.08**. With the unchanged $230.56 of
user-supplied parts, the parts total is **$559.64**, down from $756.46.

| Board | BOM lines | Basic | Preferred | Extended | Parts, 5 sets | Loading fee per order, Standard PCBA |
|---|---:|---:|---:|---:|---:|---:|
| MCU board | 20 | 9 | 2 | 9 | $167.55 | $33 |
| Sensor board | 39 | 20 | 2 | 17 | $85.43 | $57 |
| Power board | 17 | 7 | 0 | 10 | $76.10 | $30 |
| **Total** | **76** | **36** | **4** | **36** | **$329.08** | **$120** |

The loading fee is $3 per non-Basic line per board order. Preferred Extended lines are free in Economic
PCBA only; the MCU and sensor boards need Standard PCBA (see [process constraints](#jlcpcb-process-constraints)),
so the table counts them. The previous worst case was $156.

Counts exclude DNP parts (sensor `R15`, `R16`; power `C24` to `C26`), which carry an LCSC field for
later but stay unpopulated, and the user-supplied parts listed at the end.

**Still not orderable:** no `.kicad_pcb` exists for any board, so there are no Gerber or CPL files yet.

### How stock and price were checked

- **Stock** without a mark was read on the jlcpcb.com part page on 2026-11-24. Stock marked `*` comes
  from the [CDFER](https://github.com/CDFER/jlcpcb-parts-database) JLCPCB snapshot dated mid-October 2026;
  those are Basic or Preferred passives with hundreds of thousands to millions in stock. The snapshot
  is a screen only: it listed 16,642 `MPZ1005S121HT000` when the live page showed 3.
- **Class, price ladder, minimum order and attrition** come from the snapshot. Five parts that had
  left the snapshot (`BMI323`, `BMP581`, `BLE18PS080SN1D`, `XGL4020-222MEC`, 680 R) use the previous
  audit's prices and purchase quantities.
- Do not trust the jlcsearch.tscircuit.com mirror's absences. It missed `INA226`, `W25N01GV`, the
  BORN TVS and others that JLCPCB stocks.
- Recheck stock on every Extended line on the day of ordering. `KMR221GLFS` fell from 5,135 to 262
  between the snapshot and today.

## Substitutions applied

| Refs | Was | Now | Why it is safe | Design change |
|---|---|---|---|---|
| MCU `U1` | `STM32H747BIT6` | `STM32H743IIT6` | Same port pins; see `pinmap.md` | Done earlier (commit `af70b93`) |
| MCU `Y1` | Abracon `ABM8-25.000MHZ-10-D1G-T` | TAITIEN `XXCBCLNANF-25M` | 25 MHz, CL 10 pF, ESR < 40 Ω, pads 1/3 crystal and 2/4 GND (datasheet) | Fields only. Load caps `C1`, `C2` 13 pF → 12 pF Basic |
| MCU `FB2` | TDK `MPZ1005S121HT000` (3 in stock) | Murata `BLM15PD121SN1D` | 120 Ω at 100 MHz, 1.3 A, 90 mΩ | Footprint → `Inductor_SMD:L_0402_1005Metric` |
| MCU `C28`, `C29`, `C31`-`C36` | TDK X7S 10 V / 25 V | Samsung Basic X5R 25 V | 25 V rating holds more capacitance at 3.3 V; check TPS62912 effective COUT | Fields only |
| Sensor `U2` | Bosch `BMP390` (0 in stock) | Bosch `BMP581` | Bosch DS002-07 and DS004-13: identical pin table and 10-pad LGA layout | Fields only. **New firmware driver** |
| Sensor `C28` | KEMET `T520W107M010ATE040` | KEMET `T521V107M016ATE050` | 100 µF polymer, 50 mΩ; modeled phase margin 41.0° (was 36.0°) | Footprint → `CP_EIA-7343-20_Kemet-V` |
| Sensor `Q1`-`Q4` | onsemi `BSS138` | AOS `AO3400A` (Basic) | NRST/RUN gate drivers, not I2C shifters, so 630 pF Ciss is harmless | Symbol → `Transistor_FET:AO3400A`, same pins |
| Sensor `SW1`-`SW3` | C&K `KMR221GLFS` | XUNPU `TS-1088-AR02016` (Basic) | 3.9 x 3.0 x 2.0 mm, 50 mA | Footprint → `SW_SPST_TS-1088-xR020` |
| Sensor LEDs `D1`, `D2`, `D4`, `D5` | Unassigned | NationStar / Everlight 0603 | Only red and white exist as Basic; yellow is Preferred | Fields only |
| Sensor `J_GPS`, `J_RC`, `J_TELEM`, `J_USB` | Unannotated (`J_GPS?`) | `J1`, `J2`, `J3`, `J4` | Needed for BOM and CPL | Designators only |
| Power `U1` | TI `INA228AIDGSR` (0 in stock) | TI `INA226AIDGSR` | Same VSSOP-10 pinout and 0x40 address; 36 V operating / 40 V abs, same as the TPS5430s; 16-bit, no accumulators | Symbol → `Sensor_Energy:INA226`. **New firmware driver** |
| Power `R1` | Isabellenhuette `BVR-Z-R0005-1.0` | Yezhan `ASR-M-5-0.5F` | 0.5 mΩ ±1 %, 3920, 9 W at 70 °C, ±70 ppm/°C | New footprint `Flapjack_Power:R_Shunt_3920_Kelvin` |
| Power `L1`-`L3` | Coilcraft `XAL7070-153MEC` (not in library) | Bourns `SRP7050TA-150M` | 15 µH, Isat 6 A, Irms 3.5 A; worst-case phase margin 40.7° servo / 41.0° electronics (was 37.2° / 36.0°) | New footprint `Flapjack_Power:L_Bourns_SRP7050TA`. About 0.8 W loss per inductor at 3 A |
| Power `D1` | Littelfuse `5.0SMDJ26A` | BORN `5.0SMDJ26A` | Datasheet: 5 kW, VRWM 26 V, VC 42.1 V at 119 A, same SMC case | Fields only |
| Power `C3` | `EEE-FK1H221P` | `EEE-FK1H221GP` | Panasonic catalog: same ratings and case | Fields only |
| Power `C4`, `C8`, `C12` | TDK `C3225X7R1H106K250AC` | Samsung `CL32B106KBJNNNE` | 10 µF 50 V X7R 1210 | Fields only |
| Power `C16`, `C18`, `C20`, `C22` | Samsung X7R 16 V 1206 | Samsung Basic X5R 50 V 1206 | No Basic X7R 10 µF 1206 exists | Fields only |
| Other passives | Generic or non-stocked MPNs | Basic or Preferred where a matching value exists | Values unchanged except `C1`, `C2` | Fields only |

**New footprints.** Both are in `Design/V3/power_brd/Flapjack_Power.pretty`, drawn from the
manufacturer land patterns. `L_Bourns_SRP7050TA` has two 2.5 x 3.5 mm pads at 8.4 mm overall.
`R_Shunt_3920_Kelvin` has two 2.7 x 6.2 mm pads at 11 mm overall. Pads 2 and 3 are 0.5 mm sense
taps inside the inner edges of pads 1 and 4, joined by `net_tie_pad_groups`, so the netlist keeps
`SHUNT_P` and `SHUNT_N` separate from the current path. Check both against the 3D bodies when layout starts.

**Kept on purpose:** the `B560C-13-F` catch diodes (31,101 in stock, Extended). `SK106C` (C18199210)
is Preferred, but its datasheet was not reviewed, and Preferred only saves the fee in Economic PCBA.

## MCU board

| Refs | Qty/set | Value | MPN | JLCPCB part | Class | Stock | Buy for 5 sets | Unit USD | Line USD |
|---|---:|---|---|---|---|---:|---:|---:|---:|
| C1, C2 | 2 | 12pF | `0402CG120J500NT` | [C1547](https://jlcpcb.com/partdetail/C1547) | Basic | 1,726,444* | 20 | $0.0037 | $0.07 |
| C3-C17, C22, C24, C26, C27, C38 | 20 | 100nF | `CL05B104KO5NNNC` | [C1525](https://jlcpcb.com/partdetail/C1525) | Basic | 22,560,770* | 110 | $0.0043 | $0.47 |
| C18 | 1 | 4.7uF | `CL10A475KO8NNNC` | [C19666](https://jlcpcb.com/partdetail/C19666) | Basic | 2,948,420* | 20 | $0.0297 | $0.59 |
| C19, C20 | 2 | 2.2uF | `CL10A225KO8NNNC` | [C23630](https://jlcpcb.com/partdetail/C23630) | Basic | 3,527,026* | 20 | $0.0182 | $0.36 |
| C21, C23, C25 | 3 | 1uF | `CL05A105KA5NQNC` | [C52923](https://jlcpcb.com/partdetail/C52923) | Basic | 7,514,754* | 25 | $0.0081 | $0.20 |
| C28, C29 | 2 | 10uF | `CL21A106KAYNNNE` | [C15850](https://jlcpcb.com/partdetail/C15850) | Basic | 3,710,191* | 20 | $0.0692 | $1.38 |
| C30 | 1 | 2.2nF | `0402B222K500NT` | [C1531](https://jlcpcb.com/partdetail/C1531) | Preferred | 756,034 | 20 | $0.0025 | $0.05 |
| C31-C36 | 6 | 22uF | `CL21A226MAQNNNE` | [C45783](https://jlcpcb.com/partdetail/C45783) | Basic | 3,360,923* | 30 | $0.2384 | $7.15 |
| C37 | 1 | 470nF | `CL05A474KP5NNNC` | [C47339](https://jlcpcb.com/partdetail/C47339) | Preferred | 840,783* | 20 | $0.0117 | $0.23 |
| FB1 | 1 | 8.5R@100MHz | `BLE18PS080SN1D` | [C3764407](https://jlcpcb.com/partdetail/C3764407) | Extended | 15,196 | 9 | $0.1496 | $1.35 |
| FB2 | 1 | 120R@100MHz | `BLM15PD121SN1D` | [C76891](https://jlcpcb.com/partdetail/C76891) | Extended | 918,440 | 20 | $0.0109 | $0.22 |
| L1 | 1 | 2.2uH | `XGL4020-222MEC` | [C6012410](https://jlcpcb.com/partdetail/C6012410) | Extended | 590 | 5 | $6.12 | $30.60 |
| R1 | 1 | 0R | `0402WGF0000TCE` | [C17168](https://jlcpcb.com/partdetail/C17168) | Basic | 9,136,350* | 20 | $0.0011 | $0.02 |
| R2-R11, R14, R15 | 12 | 10k | `0402WGF1002TCE` | [C25744](https://jlcpcb.com/partdetail/C25744) | Basic | 21,489,602* | 70 | $0.0033 | $0.23 |
| R12 | 1 | 10.7k | `0402WGF1072TCE` | [C270654](https://jlcpcb.com/partdetail/C270654) | Extended | 169,354 | 20 | $0.0017 | $0.03 |
| R13 | 1 | 3.40k | `0402WGF3401TCE` | [C4940](https://jlcpcb.com/partdetail/C4940) | Extended | 205,470 | 20 | $0.0018 | $0.04 |
| U1 | 1 | STM32H743IIT6 | `STM32H743IIT6` | [C89597](https://jlcpcb.com/partdetail/C89597) | Extended | 515 | 5 | $11.18 | $55.91 |
| U2 | 1 | TPS62912RPUR | `TPS62912RPUR` | [C3198056](https://jlcpcb.com/partdetail/C3198056) | Extended | 1,339 | 5 | $1.911 | $9.56 |
| U3 | 1 | W25N01GVZEIG | `W25N01GVZEIG` | [C88868](https://jlcpcb.com/partdetail/C88868) | Extended | 6,317 | 5 | $11.6 | $57.98 |
| Y1 | 1 | 25MHz 10pF | `XXCBCLNANF-25M` | [C124313](https://jlcpcb.com/partdetail/C124313) | Extended | 4,255 | 7 | $0.1569 | $1.10 |
| **Total** | | | | | | | | | **$167.55** |

## Sensor board

| Refs | Qty/set | Value | MPN | JLCPCB part | Class | Stock | Buy for 5 sets | Unit USD | Line USD |
|---|---:|---|---|---|---|---:|---:|---:|---:|
| C1-C4, C6, C8, C10, C13-C22, C25, C29 | 19 | 100nF | `CL05B104KO5NNNC` | [C1525](https://jlcpcb.com/partdetail/C1525) | Basic | 22,560,770* | 105 | $0.0043 | $0.45 |
| C5, C23, C24 | 3 | 1uF | `CL05A105KA5NQNC` | [C52923](https://jlcpcb.com/partdetail/C52923) | Basic | 7,514,754* | 25 | $0.0081 | $0.20 |
| C7 | 1 | 22uF 25V X5R | `CL21A226MAQNNNE` | [C45783](https://jlcpcb.com/partdetail/C45783) | Basic | 3,360,923* | 5 | $0.2384 | $1.19 |
| C9, C11, C12, C30 | 4 | 10uF 25V X5R | `CL21A106KAYNNNE` | [C15850](https://jlcpcb.com/partdetail/C15850) | Basic | 3,710,191* | 30 | $0.0692 | $2.08 |
| C26, C27 | 2 | 15pF C0G | `0402CG150J500NT` | [C1548](https://jlcpcb.com/partdetail/C1548) | Basic | 1,214,691* | 20 | $0.0038 | $0.08 |
| C28 | 1 | 100uF 16V polymer | `T521V107M016ATE050` | [C212713](https://jlcpcb.com/partdetail/C212713) | Extended | 2,160 | 5 | $1.282 | $6.41 |
| D1 | 1 | Green LED | `NCD0603G1` | [C84267](https://jlcpcb.com/partdetail/C84267) | Extended | 694,478 | 20 | $0.016 | $0.32 |
| D2 | 1 | Blue LED | `19-217/BHC-ZL1M2RY/6T` | [C2986058](https://jlcpcb.com/partdetail/C2986058) | Extended | 1,677,781 | 20 | $0.0171 | $0.34 |
| D3 | 1 | Red LED | `KT-0603R` | [C2286](https://jlcpcb.com/partdetail/C2286) | Basic | 7,858,146* | 20 | $0.0077 | $0.15 |
| D4 | 1 | Yellow LED | `NCD0603Y2` | [C89811](https://jlcpcb.com/partdetail/C89811) | Preferred | 205,068* | 20 | $0.0197 | $0.39 |
| D5 | 1 | Amber LED | `NCD0603O1` | [C84269](https://jlcpcb.com/partdetail/C84269) | Extended | 89,671 | 20 | $0.014 | $0.28 |
| D6 | 1 | White LED | `KT-0603W` | [C2290](https://jlcpcb.com/partdetail/C2290) | Basic | 1,902,212* | 20 | $0.0123 | $0.25 |
| J4 | 1 | USB-C | `USB4105-GF-A` | [C3020560](https://jlcpcb.com/partdetail/C3020560) | Extended | 3,842 | 5 | $1.023 | $5.11 |
| Q1-Q4 | 4 | AO3400A | `AO3400A` | [C20917](https://jlcpcb.com/partdetail/C20917) | Basic | 757,862* | 24 | $0.0895 | $2.15 |
| R1, R3, R4, R10, R20, R22, R27, R29, R33 | 9 | 10k | `0402WGF1002TCE` | [C25744](https://jlcpcb.com/partdetail/C25744) | Basic | 21,489,602* | 55 | $0.0033 | $0.18 |
| R2, R5, R19, R28, R30-R32 | 7 | 100k | `0402WGF1003TCE` | [C25741](https://jlcpcb.com/partdetail/C25741) | Basic | 9,721,665* | 45 | $0.0015 | $0.07 |
| R6-R9, R34, R36-R38 | 8 | 2.2k | `0402WGF2201TCE` | [C25879](https://jlcpcb.com/partdetail/C25879) | Basic | 2,038,473* | 50 | $0.0011 | $0.06 |
| R11, R12 | 2 | 5.1k | `0402WGF5101TCE` | [C25905](https://jlcpcb.com/partdetail/C25905) | Basic | 5,311,748* | 10 | $0.0024 | $0.02 |
| R13, R14 | 2 | 0R | `0402WGF0000TCE` | [C17168](https://jlcpcb.com/partdetail/C17168) | Basic | 9,136,350* | 20 | $0.0011 | $0.02 |
| R17 | 1 | 30.1k 1% | `0402WGF3012TCE` | [C29402](https://jlcpcb.com/partdetail/C29402) | Extended | 196,120 | 20 | $0.0015 | $0.03 |
| R18 | 1 | 10k 1% | `0402WGF1002TCE` | [C25744](https://jlcpcb.com/partdetail/C25744) | Basic | 21,489,602* | 20 | $0.0033 | $0.07 |
| R21 | 1 | 15k | `0402WGF1502TCE` | [C25756](https://jlcpcb.com/partdetail/C25756) | Basic | 1,413,135* | 5 | $0.001 | $0.01 |
| R23, R24 | 2 | 1k | `0402WGF1001TCE` | [C11702](https://jlcpcb.com/partdetail/C11702) | Basic | 14,385,321* | 20 | $0.0036 | $0.07 |
| R25, R26 | 2 | 27R | `0402WGF270JTCE` | [C25100](https://jlcpcb.com/partdetail/C25100) | Extended | 565,110 | 10 | $0.0019 | $0.02 |
| R35 | 1 | 680R | `` | [C25130](https://jlcpcb.com/partdetail/C25130) | Preferred | 181,659 | 20 | $0.0012 | $0.02 |
| R39 | 1 | 1.5k | `0402WGF1501TCE` | [C25867](https://jlcpcb.com/partdetail/C25867) | Basic | 1,809,989* | 20 | $0.0029 | $0.06 |
| R40 | 1 | 43.2k 1% | `0402WGF4322TCE` | [C25894](https://jlcpcb.com/partdetail/C25894) | Extended | 23,967 | 20 | $0.0017 | $0.03 |
| SW1 | 1 | BOOTSEL | `TS-1088-AR02016` | [C720477](https://jlcpcb.com/partdetail/C720477) | Basic | 561,602* | 9 | $0.0528 | $0.48 |
| SW2 | 1 | BOOT0 | `TS-1088-AR02016` | [C720477](https://jlcpcb.com/partdetail/C720477) | Basic | 561,602* | 9 | $0.0528 | $0.48 |
| SW3 | 1 | RESET | `TS-1088-AR02016` | [C720477](https://jlcpcb.com/partdetail/C720477) | Basic | 561,602* | 9 | $0.0528 | $0.48 |
| U1 | 1 | BMI323 | `BMI323` | [C5368700](https://jlcpcb.com/partdetail/C5368700) | Extended | 2,559 | 5 | $3.25 | $16.25 |
| U2 | 1 | BMP581 | `BMP581` | [C5362283](https://jlcpcb.com/partdetail/C5362283) | Extended | 8,334 | 6 | $2.83 | $16.98 |
| U3 | 1 | MMC5983MA | `MMC5983MA` | [C404329](https://jlcpcb.com/partdetail/C404329) | Extended | 2,575 | 5 | $2.088 | $10.44 |
| U4 | 1 | TPS2116DRLR | `TPS2116DRLR` | [C3235557](https://jlcpcb.com/partdetail/C3235557) | Extended | 56,855 | 5 | $0.377 | $1.89 |
| U5 | 1 | USBLC6-2SC6 | `USBLC6-2SC6` | [C7519](https://jlcpcb.com/partdetail/C7519) | Extended | 44,111 | 7 | $0.1781 | $1.25 |
| U6 | 1 | RP2040 | `RP2040` | [C2040](https://jlcpcb.com/partdetail/C2040) | Extended | 93,294 | 5 | $0.9966 | $4.98 |
| U7 | 1 | W25Q16JVSSIQ | `W25Q16JVSSIQ` | [C131025](https://jlcpcb.com/partdetail/C131025) | Extended | 7,546 | 5 | $1.264 | $6.32 |
| U8 | 1 | TPS2553DBVR | `TPS2553DBVR` | [C55266](https://jlcpcb.com/partdetail/C55266) | Extended | 41,969 | 5 | $0.5426 | $2.71 |
| Y1 | 1 | 12MHz | `ABM8-272-T3` | [C20625731](https://jlcpcb.com/partdetail/C20625731) | Extended | 8,550 | 5 | $0.6245 | $3.12 |
| **Total** | | | | | | | | | **$85.43** |

## Power board

| Refs | Qty/set | Value | MPN | JLCPCB part | Class | Stock | Buy for 5 sets | Unit USD | Line USD |
|---|---:|---|---|---|---|---:|---:|---:|---:|
| C1, C17, C19, C21, C23 | 5 | 100nF | `CL05B104KO5NNNC` | [C1525](https://jlcpcb.com/partdetail/C1525) | Basic | 22,560,770* | 35 | $0.0043 | $0.15 |
| C2 | 1 | 100uF 50V | `EEHZA1H101P` | [C109086](https://jlcpcb.com/partdetail/C109086) | Extended | 1,921 | 5 | $0.8114 | $4.06 |
| C3 | 1 | 220uF 50V | `EEEFK1H221GP` | [C343913](https://jlcpcb.com/partdetail/C343913) | Extended | 5,715 | 5 | $0.5803 | $2.90 |
| C4, C8, C12 | 3 | 10uF 50V | `CL32B106KBJNNNE` | [C138687](https://jlcpcb.com/partdetail/C138687) | Extended | 74,228 | 15 | $0.262 | $3.93 |
| C5, C9, C13 | 3 | 10nF | `CL21B103KBANNNC` | [C1710](https://jlcpcb.com/partdetail/C1710) | Basic | 1,669,883* | 25 | $0.0115 | $0.29 |
| C6, C7, C10, C11, C14, C15 | 6 | 220uF 10V | `10TPE220ML` | [C147767](https://jlcpcb.com/partdetail/C147767) | Extended | 1,816 | 30 | $0.9425 | $28.27 |
| C16, C18, C20, C22 | 4 | 10uF 50V X5R | `CL31A106KBHNNNE` | [C13585](https://jlcpcb.com/partdetail/C13585) | Basic | 2,368,794* | 24 | $0.2882 | $6.92 |
| D1 | 1 | 5.0SMDJ26A | `5.0SMDJ26A` | [C910143](https://jlcpcb.com/partdetail/C910143) | Extended | 1,819 | 5 | $0.4393 | $2.20 |
| D2-D4 | 3 | B560C | `B560C-13-F` | [C85100](https://jlcpcb.com/partdetail/C85100) | Extended | 31,101 | 16 | $0.1941 | $3.11 |
| L1-L3 | 3 | 15uH | `SRP7050TA-150M` | [C2045384](https://jlcpcb.com/partdetail/C2045384) | Extended | 1,113 | 15 | $0.7393 | $11.09 |
| R1 | 1 | 0.5m 1% 9W | `ASR-M-5-0.5F` | [C469433](https://jlcpcb.com/partdetail/C469433) | Extended | 61,955 | 5 | $0.3241 | $1.62 |
| R2, R4, R6 | 3 | 10k | `0805W8F1002T5E` | [C17414](https://jlcpcb.com/partdetail/C17414) | Basic | 56,926,084* | 25 | $0.0034 | $0.08 |
| R3, R5, R7 | 3 | 3.24k | `0805W8F3241T5E` | [C17609](https://jlcpcb.com/partdetail/C17609) | Extended | 65,335 | 25 | $0.0045 | $0.11 |
| R8-R13 | 6 | 270 | `0603WAF2700T5E` | [C22966](https://jlcpcb.com/partdetail/C22966) | Basic | 784,442* | 40 | $0.0021 | $0.08 |
| R14, R15 | 2 | 10k | `0603WAF1002T5E` | [C25804](https://jlcpcb.com/partdetail/C25804) | Basic | 32,380,385* | 20 | $0.0052 | $0.10 |
| U1 | 1 | INA226AIDGSR | `INA226AIDGSR` | [C49851](https://jlcpcb.com/partdetail/C49851) | Extended | 45,356 | 5 | $0.7557 | $3.78 |
| U2-U4 | 3 | TPS5430DDAR | `TPS5430DDAR` | [C9864](https://jlcpcb.com/partdetail/C9864) | Basic | 319,161 | 15 | $0.4934 | $7.40 |
| **Total** | | | | | | | | | **$76.10** |

`Unit USD` is the snapshot price at the purchase quantity. `Buy for 5 sets` is 5 sets plus JLCPCB's
attrition, or its minimum order where that is larger.

## Further cost levers

- **User-supplied connectors are now the largest single cost:** the Samtec board-to-board set is
  $205 of the $230.56. Pricing equivalent mated-height alternatives, or JLCPCB-placed versions, is the next big saving.
- **MCU board:** `W25N01GVZEIG` ($11.60) and `XGL4020-222MEC` ($6.12) are its two biggest lines after the MCU.
  Macronix `MX35LF1GE4AB-Z4I` (C402160) is about $4 cheaper per board but needs a driver check (ID,
  ECC and status bits) and a land-pattern comparison.
- **Loading fees:** 36 Extended lines cost $108 per full build. Many are single-value resistors
  (10.7 k, 3.40 k, 30.1 k, 27 R, 43.2 k, 3.24 k) that set thresholds, so they were kept exact.

## User-supplied, hand-soldered parts

| Part | Qty for 5 sets | Normal source | Unit USD used | Availability seen |
|---|---:|---|---:|---|
| `TFM-130-02-L-D-A` | 10 | [Samtec](https://www.samtec.com/products/tfm-130-02-l-d-a) | $7.20 | Samtec page showed no ready stock. JLCPCB also lists [C17202968](https://jlcpcb.com/partdetail/C17202968): 12 at $12.95 |
| `SFM-130-02-L-D-A` | 10 | [Samtec](https://www.samtec.com/products/sfm-130-02-l-d-a) | $8.46 | 534 ships tomorrow |
| `TFM-115-32-L-D-A` | 5 | [Samtec](https://www.samtec.com/products/tfm-115-32-l-d-a) | $4.72 | Samtec page showed no ready stock. JLCPCB also lists [C17413469](https://jlcpcb.com/partdetail/C17413469): 21 available |
| `SFM-115-02-L-D-A` | 5 | [Samtec](https://www.samtec.com/products/sfm-115-02-l-d-a) | $4.96 | 52 ships tomorrow |
| `TSW-103-08-G-S-RA` | 20 | [Samtec](https://www.samtec.com/products/tsw-103-08-g-s-ra) | $0.65 | 2,090 ships tomorrow |
| `XT60PW-M` | 5 | [LCSC C98732](https://www.lcsc.com/product-detail/C98732.html) | $0.58 | 138,596 |
| `SM06B-GHS-TB` | 10 | [LCSC C133065](https://www.lcsc.com/product-detail/C133065.html) | $0.31 | 17,782 |
| `SM04B-GHS-TB` | 5 | [LCSC C189895](https://www.lcsc.com/product-detail/C189895.html) | $0.45 | 17,304 |
| `SM02B-GHS-TB` | 10 | [LCSC C189893](https://www.lcsc.com/product-detail/C189893.html) | $0.43 | 705 |
| Battery and ESC wire | As needed | Normal hobby or electronics supplier | Not costed | Not checked |

### Hand-soldering risk note

- **Pitch:** Samtec TFM/SFM contacts are 1.27 mm pitch. The project footprints use 0.74 mm pads, leaving 0.53 mm gaps. JST-GH is 1.25 mm pitch.
- **Alignment pins:** the `-A` footprints use 1.42 mm non-plated holes at +/-20.005 mm for 2x30 parts and +/-10.48 mm for 2x15 parts. Keep them solder-free. Check the hole size against Samtec's recommended footprint before layout, because the extracted print did not give a usable hole dimension.
- **Stack height:** solder thickness adds directly to mated height. Samtec lists 0.15 mm coplanarity for 27 to 50 positions and 0.10 mm for up to 26. The `10TPE220ML` under the MCU board has 0.68 mm of budgeted clearance, so measure the first stack.
- **Assembly order:** after JLCPCB assembly, solder `MB1`, `MB2`, and `PB1` headers with a fine iron or tightly local hot air. Tack the sensor-board sockets, dry-fit the full stack on the specified 6.5 mm and 12 mm standoffs, then finish them. Solder JST-GH next, and the XT60, servo headers, and wires last.
- **Do not reflow populated boards** on a hot plate or in an oven. It can disturb JLCPCB-placed parts and reheat the LGA sensors.

### Sensor board side check

**Intended design: yes, JLCPCB assembly can become single-sided on the sensor board.** The schematic marks only `MB1`, `MB2`, and `PB1` as underside sockets, and those are hand-soldered in this plan. This is **not yet confirmed physically** because no sensor layout exists. Confirm that every other part is on the top side when the `.kicad_pcb` is created.

## JLCPCB process constraints

| Topic | Current public rule | Effect on V3 |
|---|---|---|
| Layers | Economic: 2, 4, 6. Standard: 1 to 32 | 4-layer MCU and power, 2-layer sensor are supported |
| Assembly tier | BMI323 and MMC5983 were listed **Standard Only** on 2026-11-22; STM32H743 and BMP581 not yet checked | MCU and sensor boards should be costed as Standard PCBA |
| Power board tier | Economic is single-sided with a fixed 255 +/-5 C reflow; Standard is 240 +/-5 C | Stocked power parts list both tiers. Check the electrolytic and POSCAP reflow limits before choosing Economic |
| Minimum size | Standard: 70 x 70 mm, smaller boards need rails or a panel | The roughly 46 x 50 mm MCU board needs rails or panelization. Sensor and power outlines are not defined yet |
| Double-sided | Standard only | Not needed on the sensor board if the sockets stay hand-soldered |
| Fine pitch | Standard minimum IC pitch 0.35 mm; Economic 0.40 mm | 0.5 mm LQFP176 and 0.4 mm RP2040 are within limits |
| LGA and QFN | Supported, with X-ray for applicable packages | No design change found |
| Alignment-pin connectors | No explicit public rule found | Avoided because Samtec parts are hand-soldered. For future machine placement, ask JLCPCB and use a Samtec `-P` or `-TR` option |
| Through-hole | Supported. Manual parts: $3.50 plus $0.0173 per joint | JLCPCB could solder the XT60 as a manual part. `TSW-103-08-G-S-RA` was not found in its library. Current plan remains hand-solder |
| BOM | CSV, XLS, or XLSX with Comment, Designator, Footprint, LCSC Part # | Requires an LCSC field |
| CPL | Designator, Mid X, Mid Y, Rotation, Layer in mm | KiCad `.pos` headers need renaming, or use the Fabrication Toolkit plugin. Check rotations in the JLCPCB preview |
| Global Sourcing | Review 1 to 3 business days, purchasing typically 9 to 20. Parts must reach the JLCPCB warehouse. Orders cannot be cancelled or returned after payment | No longer needed: every assembled part is a JLCPCB library part |

**Process issues that change the design or release flow:** create the layouts, and add rails or panelization for small Standard PCBA boards.

Sources: [Assembly capabilities](https://jlcpcb.com/capabilities/pcb-assembly-capabilities), [Assembly FAQ](https://jlcpcb.com/help/article/PCB-assembly-faqs), [Global Sourcing](https://jlcpcb.com/help/article/How-to-use-JLCPCB-Global-Sourcing-Parts-Service), [KiCad BOM and CPL guide](https://jlcpcb.com/help/article/how-to-generate-the-bom-and-centroid-file-from-kicad), [Samtec TFM print](https://suddendocs.samtec.com/prints/tfm-1xx-xx-xxx-d-xxx-mkt.pdf), [Samtec SFM print](https://suddendocs.samtec.com/prints/sfm-1xx-xx-xxx-d-xxx-mkt.pdf).
