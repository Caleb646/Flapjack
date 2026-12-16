"""Write the JLCPCB BOM and CPL csvs from the board and KiCad's position file. Read-only on the board.

Run with KiCad's python:
    kicad-cli pcb export pos --format csv --units mm --exclude-dnp -o pos_raw.csv power_brd.kicad_pcb
    python make_jlc.py power_brd.kicad_pcb pos_raw.csv power_brd_bom.csv power_brd_cpl.csv
"""
import sys, csv, re, math, pcbnew

# JLCPCB places each part on the EasyEDA footprint of its LCSC number, not on ours. These parts'
# EasyEDA footprints have a different 0 deg or origin, so the CPL would place them turned or shifted.
# Found 2026-12-15 by matching every BOM part's EasyEDA pads to the board pads by pad number. R1's
# EasyEDA 3920 has two pads against our four (Kelvin taps 2/3), so it was checked by its force pads.
# Rotation is added counter-clockwise, as KiCad counts it; the offset is in mm in the footprint's
# own frame at 0 deg (x right, y up).
JLC_FIX = {
    'C49851': (270, 0, 0),       # U1 INA226 MSOP-10
    'C147767': (180, 0, 0),      # C6/C7/C10/C11/C14/C15 10TPE220ML, polarized: unturned they go in backwards
    'C2045384': (180, 0, 0),     # L1-L3 SRP7050TA
    'C189893': (0, 0, 0.175),    # ESC1/ESC2 SM02B-GHS-TB: the EasyEDA origin sits 0.175 mm toward the opening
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
