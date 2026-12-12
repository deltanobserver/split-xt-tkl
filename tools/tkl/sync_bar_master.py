"""Copy a local bar edit made in a half back into its core-bar master, so the bar copy still matches (bar_match.py).

KiCad python:  python3.11 sync_bar_master.py SPLIT_TKL_DIR left|right X0 Y0 X1 Y1 [REF ...]

X0 Y0 X1 Y1: a box in the case frame round the edit.  In the master every track and via touching the box is
replaced by the half's tracks and vias touching it, on the bar's own nets (the half's key nets, its holes and their
keep-outs stay out); REF footprints take the half's position and orientation (less the bar's placement offset).
A 'half hole' keep-out is added in the master at every half H* hole inside the box, so the master's copper stays out
of the fixing's keep-out.  Zones refilled.  Idempotent.  First use: H8 (eco_h8_site.py: GND vias, the right R113).
"""
import math
import os
import sys
import pcbnew
from pcbnew import FromMM, ToMM

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout_tkl_split as LY
from gen_tkl import OX, OY
import hole_keepouts

D, SIDE = sys.argv[1:3]
X0, Y0, X1, Y1 = map(float, sys.argv[3:7]); REFS = sys.argv[7:]
SHIFT = {'left': -20.0, 'right': 166.7375}[SIDE]
bdx, bdy = OX[SIDE] + LY.BARS[SIDE] - 20.0, OY - 20.0
H = pcbnew.LoadBoard(os.path.join(D, SIDE, '%s.kicad_pcb' % SIDE))
MP = os.path.join(D, 'core-bar-%s' % SIDE, 'core-bar-%s.kicad_pcb' % SIDE)
M = pcbnew.LoadBoard(MP)
# the box in each board's KiCad frame (case y up, KiCad y down)
hb = (FromMM(X0 - SHIFT), FromMM(20 - Y1), FromMM(X1 - SHIFT), FromMM(20 - Y0))
mb = (hb[0] - FromMM(bdx), hb[1] - FromMM(bdy), hb[2] - FromMM(bdx), hb[3] - FromMM(bdy))
OFF = pcbnew.VECTOR2I(FromMM(bdx), FromMM(bdy))
ALIAS = {'VDD_3V3': 'VCC33', 'NRF_VDD': 'VCC33'}
FLUSH = FromMM(-1.3)          # the halves' J101 / J102 sit 1.3 mm further out (eco_usb_flush.py; bar_match.py FLUSH_DY)
flush_pads = [pd.GetBoundingBox() for r in ('J101', 'J102') for pd in H.FindFootprintByReference(r).Pads() if pd.IsOnLayer(pcbnew.B_Cu) and pd.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
def unflush(v):
    for bb in flush_pads:
        if bb.Contains(v):                                           # a track end on a flushed SMD pad (bar_match.py's rule)
            return pcbnew.VECTOR2I(v.x, v.y - FLUSH)
    return v


def touches(t, bx):
    r = pcbnew.BOX2I(pcbnew.VECTOR2I(bx[0], bx[1]), pcbnew.VECTOR2L(bx[2] - bx[0], bx[3] - bx[1]))
    return t.GetBoundingBox().Intersects(r)


def mnet(name):
    for n in (name, name.replace('/core/', ''), ALIAS.get(name.replace('/core/', ''), '')):
        if n and M.FindNet(n) is not None and M.FindNet(n).GetNetCode() > 0:
            return M.FindNet(n)
    return None


gone = [t for t in M.GetTracks() if touches(t, mb)]
for t in gone:
    M.Remove(t)
added = 0
for t in H.GetTracks():
    if not touches(t, hb):
        continue
    n = mnet(t.GetNetname())
    if n is None:
        continue                                   # a key net of the half
    if t.GetClass() == 'PCB_VIA':
        v = pcbnew.PCB_VIA(M); v.SetPosition(t.GetPosition() - OFF); v.SetWidth(t.GetWidth(pcbnew.F_Cu))
        v.SetDrill(t.GetDrillValue()); v.SetViaType(t.GetViaType()); v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetNet(n)
        M.Add(v)
    else:
        s = pcbnew.PCB_TRACK(M); s.SetStart(unflush(t.GetStart()) - OFF); s.SetEnd(unflush(t.GetEnd()) - OFF); s.SetWidth(t.GetWidth())
        s.SetLayer(t.GetLayer()); s.SetNet(n); M.Add(s)
    added += 1
for r in REFS:
    hf, mf = H.FindFootprintByReference(r), M.FindFootprintByReference(r)
    mf.SetPosition(hf.GetPosition() - OFF); mf.SetOrientation(hf.GetOrientation())
names = {z.GetZoneName() for z in M.Zones()}
for f in H.GetFootprints():
    if f.GetReference().startswith('H') and f.GetReference()[1:].isdigit():
        p = f.GetPosition()
        if hb[0] <= p.x <= hb[2] and hb[1] <= p.y <= hb[3]:
            x, y = ToMM(p.x - OFF.x), ToMM(p.y - OFF.y)
            if 'half hole %g %g' % (round(x, 3), round(y, 3)) not in names:
                rr = [ToMM(hz.GetBoundingBox().GetWidth()) / 2 for hz in H.Zones() if hz.GetIsRuleArea() and hz.GetBoundingBox().Contains(p)
                      and hz.GetZoneName().startswith('hole ')]
                z = hole_keepouts.add(M, x, y, min(rr) if rr else 2.75); z.SetZoneName('half hole %g %g' % (round(x, 3), round(y, 3)))
M.BuildConnectivity()
pcbnew.ZONE_FILLER(M).Fill(M.Zones())
M.Save(MP)
print(MP, 'replaced', len(gone), 'items with', added, 'from the half; moved', REFS)
