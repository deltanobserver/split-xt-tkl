"""Split TKL, case fixings from below (the user's request, 2026-12-13): interior fixings for stiffness.

KiCad python:  python3.11 eco_fasteners_boss.py BOARD_FACTS.json BOARD.kicad_pcb KEYS.kicad_sch left|right

The case now fastens from underneath: an M2 screw comes up through the bottom part into a heat-set insert in a boss of
the top part that passes down through the PCB's plated 4.2 mm hole (tools/tkl/plates/print_parts.py top_insert), so a
hole no longer needs room for a screw head on top and can sit between keys.  The user marked interior sites on a picture
(red) and asked to drop the two holes in the 0.25u gap (H3, H5, blue); pairs mirror each other about the keyboard's
centre line (x = XC) within 5 mm where the boards allow.  Sites from .work/grid/pair_search.py + refine_sites.py: each
keeps the 4.8 mm pad 0.3 mm from every pad, 0.25 mm from courtyards, 0.5 mm inside the board edge; the bottom part's
pocket (4.3 mm) + 0.6 mm wall 0.2 mm from the parts under the PCB; the top part's 3.0 mm insert hole + 0.8 mm wall from
every plate and spacer opening.  'B' sites had tracks or vias inside the 2.75 mm keep-out: those are ripped here and
re-routed after (reroute steps in the README).

  role                         left              right            mirror miss
  H1 H2 H4 unchanged
  H3 outer block, lower        (20.05, -96.83) B  (392.48, -95.98)  1.28 mm
  H5 0.25u gap, middle         (63.99, -68.21)    (347.63, -71.11)  2.90 mm
  H6 bottom row                (112.0, -106.56)   (302.53, -106.58) 2.96 mm
  H7 beside the split          (153.4, -76.37) B  (229.61, -77.79) B   no mirror pair within 5 mm (either side's
                                                                       mirror site is 9-23 mm from a clear spot)
  H8 below the top split       (190.3, -21.6)     (202.22, -20.8)   mirror images in x about the halves' corners
     corner                                                          (x 196.26), 0.8 mm apart in y; 23.5 mm from
                                                                     each corner (the user: the case lifts there;
                                                                     within 30 mm).  eco_h8_site.py clears it first

Board: H3 / H5 move, H6..H8 are added (copies of H1's footprint, paths to new schematic symbols); every H* keeps a
'hole X Y' copper keep-out of r 2.75 (stale ones deleted); tracks and vias reaching into a keep-out are deleted and
listed (net, ends) for re-routing.  Schematic: H6..H8 symbols + GND symbols beside H5's.  board_facts.json's `holes`
is rewritten from the board (case frame).  Zones refilled.  Idempotent.
"""
import json
import math
import os
import re
import sys
import uuid
import pcbnew
from pcbnew import FromMM, ToMM

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hole_keepouts

FACTS, PCB, SCH, SIDE = sys.argv[1:5]
SHIFT = {'left': -20.0, 'right': 166.7375}[SIDE]
K = lambda x, y: (round(x - SHIFT, 4), round(20 - y, 4))            # case -> KiCad
C = lambda kx, ky: (round(kx + SHIFT, 4), round(20 - ky, 4))         # KiCad -> case
SITES = {'left': {'H3': (20.05, -96.83), 'H5': (63.99, -68.21), 'H6': (112.0, -106.56), 'H7': (153.4, -76.37), 'H8': (190.3, -21.6)},
         'right': {'H3': (392.48, -95.98), 'H5': (347.63, -71.11), 'H6': (302.53, -106.58), 'H7': (229.61, -77.79), 'H8': (202.22, -20.8)}}[SIDE]
KEEP_R = 2.75
NS = uuid.UUID('6f1c2b0e-5d1a-4e57-9a43-0b1e5c2d7a90')
U = lambda tag: str(uuid.uuid5(NS, '%s %s' % (SIDE, tag)))

DROP = []                                        # (a ref to remove again)
# ---- schematic: H6.. symbols (copies of H5's symbol and its GND symbol, 10.16 mm apart in the row)
sch = open(SCH).read()
proj = os.path.basename(PCB).replace('.kicad_pcb', '')
h5 = re.search(r'\(symbol \(lib_id "zx66:MountingHole_Pad"\) \(at ([\d.]+) ([\d.]+) 0\)[^\n]*\(reference "H5"\)[^\n]*\n', sch)
g5 = re.search(r'\(symbol \(lib_id "zx66:GND"\) \(at %s %s 0\)[^\n]*\n' % (re.escape(h5.group(1)), re.escape('%g' % round(float(h5.group(2)) + 2.54, 2))), sch)   # the GND symbol on H5's pin
assert h5 and g5, 'H5 symbol not found'
sheet_dir = os.path.dirname(SCH)
pwr = max(int(n) for f in os.listdir(sheet_dir) if f.endswith('.kicad_sch') for n in re.findall(r'#PWR(\d+)', open(os.path.join(sheet_dir, f)).read()))
x5 = float(h5.group(1)); added_sym = []
for k, ref in enumerate(sorted(r for r in SITES if r not in ('H3', 'H5')), start=1):
    if re.search(r'\(reference "%s"\)' % ref, sch):
        continue
    x = '%g' % round(x5 + 10.16 * k, 2)
    def mv(line, kind):
        line = re.sub(r'\(at %s ' % re.escape(h5.group(1)), '(at %s ' % x, line)
        old = re.findall(r'\(uuid ([0-9a-f-]{36})\)', line)
        for i, o in enumerate(old):
            line = line.replace(o, U('%s %s %d' % (ref, kind, i)))
        return line
    hs = mv(h5.group(0), 'hole').replace('"Reference" "H5"', '"Reference" "%s"' % ref).replace('(reference "H5")', '(reference "%s")' % ref)
    pwr += 1
    gs = re.sub(r'#PWR\d+', '#PWR%d' % pwr, mv(g5.group(0), 'gnd'))
    sch = sch.replace(g5.group(0), g5.group(0) + hs + gs, 1) if not added_sym else sch.replace(added_sym[-1], added_sym[-1] + hs + gs, 1)
    added_sym.append(gs)
for ref in DROP:
    m = re.search(r'\(symbol \(lib_id "zx66:MountingHole_Pad"\) \(at ([\d.]+) ([\d.]+) 0\)[^\n]*\(reference "%s"\)[^\n]*\n' % ref, sch)
    if m:
        g = re.search(r'\(symbol \(lib_id "zx66:GND"\) \(at %s %s 0\)[^\n]*\n' % (re.escape(m.group(1)), re.escape('%g' % round(float(m.group(2)) + 2.54, 2))), sch)
        sch = sch.replace(m.group(0), '').replace(g.group(0), ''); added_sym.append('drop ' + ref)
sym_uuid = {m.group(2): m.group(1) for m in re.finditer(r'\(symbol \(lib_id "zx66:MountingHole_Pad"\)[^\n]*?\(uuid ([0-9a-f-]{36})\)[^\n]*\(reference "(H\d)"\)', sch)}
if added_sym:
    open(SCH, 'w').write(sch)

# ---- board
b = pcbnew.LoadBoard(PCB)
FP = {f.GetReference(): f for f in b.GetFootprints() if re.fullmatch(r'H\d', f.GetReference())}
changed = []
sheet = FP['H1'].GetPath().AsString().rsplit('/', 1)[0]
for ref, (x, y) in sorted(SITES.items()):
    kx, ky = K(x, y)
    if ref not in FP:
        nf = FP['H1'].Duplicate(False)
        nf = pcbnew.Cast_to_BOARD_ITEM(nf).Cast() if not isinstance(nf, pcbnew.FOOTPRINT) else nf
        nf.SetReference(ref)
        nf.SetPath(pcbnew.KIID_PATH('%s/%s' % (sheet, sym_uuid[ref])))
        b.Add(nf); FP[ref] = nf; changed.append(ref + ' added')
    p = FP[ref].GetPosition()
    if abs(ToMM(p.x) - kx) > 1e-3 or abs(ToMM(p.y) - ky) > 1e-3:
        FP[ref].SetPosition(pcbnew.VECTOR2I(FromMM(kx), FromMM(ky))); changed.append(ref + ' moved')
for ref in DROP:
    if ref in FP:
        b.Remove(FP.pop(ref)); changed.append(ref + ' removed')
gnd = b.FindNet('GND')
for f in FP.values():
    for pd in f.Pads():
        pd.SetNet(gnd)

# keep-outs: one per hole, at its centre
centres = {r: (ToMM(f.GetPosition().x), ToMM(f.GetPosition().y)) for r, f in FP.items()}
ZN = [(z, re.fullmatch(r'hole ([-\d.]+) ([-\d.]+)', z.GetZoneName())) for z in list(b.Zones())]   # once: after a Remove the
have = []                                                                                           # lookups return bare pointers
for z, m in ZN:
    if not m:
        continue
    c = (float(m.group(1)), float(m.group(2)))
    if not any(math.dist(c, cc) < 0.01 for cc in centres.values()):
        changed.append('keep-out %s removed' % z.GetZoneName()); b.Remove(z)
    else:
        have.append(c)
for r, c in sorted(centres.items()):
    if not any(math.dist(c, h) < 0.01 for h in have):
        hole_keepouts.add(b, c[0], c[1], KEEP_R); changed.append('keep-out %s added' % r)

# copper reaching into a keep-out goes (re-route after)
locked = {it.m_Uuid.AsString() for g in b.Groups() if g.IsLocked() for it in g.GetItems()}
ripped = []
for t in list(b.GetTracks()):
    if t.GetClass() == 'PCB_VIA':
        p = t.GetPosition(); d = min(math.dist((ToMM(p.x), ToMM(p.y)), c) for c in centres.values()) - ToMM(t.GetWidth(pcbnew.F_Cu)) / 2
    else:
        s, e = t.GetStart(), t.GetEnd(); s, e = (ToMM(s.x), ToMM(s.y)), (ToMM(e.x), ToMM(e.y))
        def seg(c):
            vx, vy = e[0] - s[0], e[1] - s[1]; L2 = vx * vx + vy * vy
            u = 0 if L2 == 0 else max(0, min(1, ((c[0] - s[0]) * vx + (c[1] - s[1]) * vy) / L2))
            return math.dist(c, (s[0] + u * vx, s[1] + u * vy))
        d = min(seg(c) for c in centres.values()) - ToMM(t.GetWidth()) / 2
    if d < KEEP_R:
        assert t.m_Uuid.AsString() not in locked and not t.IsLocked(), ('locked copper in a keep-out', t.GetNetname())
        ripped.append((t.GetClass(), t.GetNetname(), round(d, 2)))
        b.Remove(t)
if changed or ripped:
    b.BuildConnectivity()
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(PCB)
holes = {h: list(C(*c)) for h, c in sorted(centres.items())}   # centres: FP's pointers go stale after a Remove
facts = json.load(open(FACTS)); facts[SIDE]['holes'] = holes; json.dump(facts, open(FACTS, 'w'), indent=1)
print(PCB, 'symbols added', len(added_sym), 'changed', changed or 'nothing')
print('ripped', len(ripped), sorted(set((c, n) for c, n, _ in ripped)))
print('holes', holes)
