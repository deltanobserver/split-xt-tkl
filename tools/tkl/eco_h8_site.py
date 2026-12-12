"""Split TKL, H8: a fixing below the top split corner (the user, 2026-12-13: the case lifts there without one; within 30 mm
of the corner).  Clears its site in the core bar; run before eco_fasteners_boss.py (which adds H8 and rips the rest).

KiCad python:  python3.11 eco_h8_site.py BOARD.kicad_pcb left|right          (a half; then sync_bar_master.py for the master)

The site, case frame: left (190.3, -21.6), right (202.22, -20.8), 23.5 mm below the corners, between the bar's power
circuit and the F row, mirror images in x about the halves' corners (x 196.26).  What bounds it:
  - the split face's two upper magnet pockets (x 193.21..195.51 left, 197.01..199.31 right; y -24.6..-1.3): the bottom
    part's insert pocket (r 2.15) keeps MAG_WALL 0.6 from them, so x <= 190.46 / >= 202.06.  Nearer the corner (the
    first try, (192.0, -10.0) with D104 moved) the fixing takes the y -6.4 magnet's place, and the face holds only two
    10 mm magnets: none would be left for it;
  - R113 above (B side): the bottom part's pocket keeps 0.6 from it (MIN_BOSS_WALL + PART_GAP);
  - the F-row switch housing below (keep-above): the top part's insert ring (r 2.3) stays out of it; the right's SW1
    (0 deg; the left's SW10 is at 180) reaches 1.3 mm higher, to y -23.13, so the right site is 0.8 mm higher too and
    its R113 (flat, not a mirror of the left's) moves up 0.5 mm, from y -18.0 to -17.5, its tracks' ends with it.
The keep-out (r 2.75) holds bar GND stitching vias (locked, in the bar group) and, on the right, the via C112 / C113's
GND tracks share: this script removes them (the re-route rejoins C112 / C113).  Idempotent.
"""
import math
import sys
import pcbnew
from pcbnew import FromMM, ToMM

PCB, SIDE = sys.argv[1:3]
SHIFT = {'left': -20.0, 'right': 166.7375}[SIDE]
K = lambda x, y: (x - SHIFT, 20 - y)                                    # case -> KiCad mm
C = lambda v: (ToMM(v.x) + SHIFT, 20 - ToMM(v.y))                       # KiCad -> case
HOLE = {'left': (190.3, -21.6), 'right': (202.22, -20.8)}[SIDE]
KEEP_R = 2.75
MOVE = {'left': {}, 'right': {'R113': ((202.862, -18.0), 0.5)}}[SIDE]    # ref: (case position now, case dy)

b = pcbnew.LoadBoard(PCB)
TR = list(b.GetTracks())                 # once: after a Remove the board's track list goes stale (this build)
done = []
for ref, ((x0, y0), dy) in MOVE.items():
    f = b.FindFootprintByReference(ref)
    at = C(f.GetPosition())
    if math.dist(at, (x0, y0 + dy)) < 0.01:
        continue
    assert math.dist(at, (x0, y0)) < 0.01, (ref, 'not where expected', at)
    pads = [pd.GetEffectivePolygon(pcbnew.B_Cu if f.IsFlipped() else pcbnew.F_Cu) for pd in f.Pads()]
    off = pcbnew.VECTOR2I(0, FromMM(-dy))
    for t in TR:                                                       # stretch the tracks ending on its pads
        if t.GetClass() != 'PCB_TRACK':
            continue
        for get, put in ((t.GetStart, t.SetStart), (t.GetEnd, t.SetEnd)):
            if any(p.Contains(get()) for p in pads):
                put(get() + off)
    f.SetPosition(f.GetPosition() + off)
    done.append('%s +%.1f' % (ref, dy))
c = pcbnew.VECTOR2I(*[FromMM(v) for v in K(*HOLE)])
gone = []
for t in TR:
    if t.GetNetname() != 'GND':
        continue
    w = t.GetWidth(pcbnew.F_Cu) if t.GetClass() == 'PCB_VIA' else t.GetWidth()
    seg = pcbnew.SEG(t.GetPosition(), t.GetPosition()) if t.GetClass() == 'PCB_VIA' else pcbnew.SEG(t.GetStart(), t.GetEnd())
    if seg.Distance(c) < FromMM(KEEP_R) + w // 2:
        g = t.GetParentGroup()
        if g:
            g.RemoveItem(t)
        gone.append((t.GetClass()[4:], [round(v, 3) for v in C(t.GetPosition())]))
        b.Remove(t)
# GND tracks left dangling into the keep-out's via: those whose end was on a removed via
vias = [pcbnew.VECTOR2I(*[FromMM(v) for v in K(*p)]) for k, p in gone if k == 'VIA']
for t in TR:
    if t.GetClass() == 'PCB_TRACK' and t.GetNetname() == 'GND' and t.GetParent() and \
            any((t.GetStart() - v).EuclideanNorm() < 1000 or (t.GetEnd() - v).EuclideanNorm() < 1000 for v in vias):
        if any(t.m_Uuid.AsString() == x.m_Uuid.AsString() for x in b.GetTracks()):
            g = t.GetParentGroup()
            if g:
                g.RemoveItem(t)
            gone.append(('TRACK', [round(v, 3) for v in C(t.GetStart())]))
            b.Remove(t)
b.BuildConnectivity()
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.Save(PCB)
print(PCB, 'moved', done, 'removed', len(gone), gone)
