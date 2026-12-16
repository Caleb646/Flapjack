"""Write the JLCPCB BOM and CPL csvs from the board and KiCad's position file. Read-only on the board.

Run with KiCad's python:
    kicad-cli pcb export pos --format csv --units mm -o pos_raw.csv fc_brd.kicad_pcb
    python make_jlc.py fc_brd.kicad_pcb pos_raw.csv fc_brd_bom.csv fc_brd_cpl.csv
"""
import sys, csv, re, math, pcbnew

# JLCPCB places each part on the EasyEDA footprint of its LCSC number, not on ours. These parts'
# EasyEDA footprints have a different 0 deg or origin, so the CPL would place them turned or shifted.
# Found 2026-12-15 by matching every BOM part's EasyEDA pads to the board pads: by pad number, and
# by cathode / + for the LEDs and C128. Rotation is added counter-clockwise, as KiCad counts it;
# the offset is in mm in the footprint's own frame at 0 deg (x right, y up).
JLC_FIX = {
    'C89597': (270, 0, 0),       # U1 LQFP-176
    'C97521': (270, 0, 0),       # U3 W25Q128 SOIC-8
    'C2683055': (270, 0, 0),     # U103 IST8310
    'C3235557': (270, 0, 0),     # U104 TPS2116
    'C7519': (270, 0, 0),        # U105 USBLC6, not 180 deg symmetric: a half turn swaps GND and VBUS
    'C55266': (180, 0, 0),       # U108 TPS2553
    'C5307809': (270, 0, 0),     # J5 FTSH-107
    'C212713': (180, 0, 0),      # C128, polarity bar on its pad 1 (+)
    'C5184243': (0, 0, 1.302),   # J4: the MC-311D footprint origin sits 1.302 mm from the GCT one
    'C133065': (0, 0, 0.175),    # J1, J3 SM06B-GHS-TB (2026-12-16): origin 0.175 mm toward the tabs
    'C189895': (0, 0, 0.25),     # J2 SM04B-GHS-TB (2026-12-16): origin 0.25 mm toward the tabs
}

b = pcbnew.LoadBoard(sys.argv[1])
pos = list(csv.DictReader(open(sys.argv[2], newline='')))
fps = {f.GetReference(): f for f in b.GetFootprints()}
def natkey(r): return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', r)]
groups = {}
for row in pos:
    f = fps[row['Ref']]
    lcsc = f.GetFieldText('LCSC').strip()
    assert lcsc, row['Ref']
    # one line per LCSC part: JLCPCB rejects a part number repeated across BOM lines
    key = (f.GetFPID().GetLibItemName().wx_str(), lcsc)
    g = groups.setdefault(key, ([], []))
    g[0].append(row['Ref'])
    if f.GetValue() not in g[1]: g[1].append(f.GetValue())
with open(sys.argv[3], 'w', newline='') as o:
    w = csv.writer(o); w.writerow(['Comment', 'Designator', 'Footprint', 'JLCPCB Part #'])
    for (fp, lcsc), (refs, vals) in sorted(groups.items(), key=lambda kv: natkey(sorted(kv[1][0], key=natkey)[0])):
        w.writerow([' / '.join(vals), ','.join(sorted(refs, key=natkey)), fp, lcsc])
with open(sys.argv[4], 'w', newline='') as o:
    w = csv.writer(o); w.writerow(['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'])
    for row in sorted(pos, key=lambda r: natkey(r['Ref'])):
        x, y, rot = float(row['PosX']), float(row['PosY']), float(row['Rot'])
        fix = JLC_FIX.get(fps[row['Ref']].GetFieldText('LCSC').strip())
        if fix:
            assert row['Side'] == 'top', row['Ref']
            a = math.radians(rot)
            x += fix[1] * math.cos(a) - fix[2] * math.sin(a)
            y += fix[1] * math.sin(a) + fix[2] * math.cos(a)
            rot = (rot + fix[0]) % 360
        w.writerow([row['Ref'], f'{x:.6f}mm', f'{y:.6f}mm', 'Top' if row['Side'] == 'top' else 'Bottom', f'{rot:g}'])
print('bom lines', len(groups), 'parts', sum(len(g[0]) for g in groups.values()))
lcs = [k[1] for k in groups]
print('LCSC on more than one line:', sorted({l for l in lcs if lcs.count(l) > 1}))
