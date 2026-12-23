# MANGO STM32F103 — MinGyu Choi (Rev2)

2026-11-09 generated from Allegro PCB Designer 22.1, STM32_BOARD_MinGyu_Choi_rev2.brd (based on header26_release, 2026-10-17).
Gerber RS274X: metric, 2 integer/5 decimal places, absolute coordinates, positive polarity, scale 1, offset 0, NO layer mirroring.
Excellon: METRIC, FILE_FORMAT 2:5, leading and trailing zeros kept (full digits), absolute coordinates, tool diameters in header, no repeat (R) codes.
Outline centreline: (0,0)-(0,30)-(60,30)-(60,0)-(0,0) mm. Two copper layers.
PTH: 235 holes = 170 x 0.3000 mm vias; 3 x 0.8000; 10 x 0.9000; 6 x 0.9398 (J1); 46 x 1.1430 (J2/J3/J4/J5).
NPTH: 2 x 1.0000 mm, USB locating holes at (54.6,11.8), (54.6,16.2).
All 0.3 mm vias are tented on both sides. Do not mirror bottom Gerber files.

## Rev2 changes from header26_release
- U4 (SP3232, TSSOP16): solder paste openings added on all 16 pads (1.651 x 0.3302 mm). Padstack SMD65REC13 -> SMD65REC13_PST.
- 11 GND stitching vias (0.3/0.6 mm) added; GND dynamic shapes set to delete isolated shapes. Unconnected copper islands: 110 -> 0.
- Silkscreen text stroke width 0.12 mm (and 0.10 mm undefined) -> 0.15 mm.
- Drill file: repeat codes removed, format declared in header.

## Verification (independent Gerber/Excellon parse)
- Copper connectivity: 91 multi-pad nets + 4 single pads (U3.4, J6.4 NC; R28.1, R31.1 to unplaced C14/C15) = matches netlist. Floating copper 0.
- Allegro DRC 0. Min copper spacing 0.127 mm, min trace 0.127 mm, copper to edge 0.44 mm.
- Min annular ring: vias 0.15 mm, headers 0.17 mm. Mask web min 0.15 mm. No silk on pads, no exposed vias.

Not submitted to any manufacturer. Confirm 0.127 mm spacing, 0.165 mm header annular ring and zero-expansion mask with the fabricator before ordering.
