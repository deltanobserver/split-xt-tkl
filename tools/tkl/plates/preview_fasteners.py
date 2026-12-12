"""The joined top plates with the fixings and the line they mirror about (rev10-13: was a one-off image;
review 25: H4 is not mirrored; 2026-12-13 interior fixings (eco_fasteners_boss.py): H3 / H5 / H6 mirror within 3 mm,
H7 beside the split is not mirrored).  Hollow circles: each hole's mirror image where it misses the other half's hole
by more than 0.05 mm (its miss in mm beside it).

python preview_fasteners.py PLATES.json OUT.png        (shapely + Pillow, .work/venv-geo)"""
import sys, json
from PIL import Image, ImageDraw
from shapely.geometry import Polygon, MultiPolygon

XC = 205.7875                                   # the halves' mirror line (case frame; eco_fasteners_sym.py)
S, M = 4.0, 12                                  # px per mm, margin px
NEAR = {'H3': 3.0, 'H5': 3.0, 'H6': 3.0, 'H4': 15.0, 'H7': 80.0, 'H8': 1.0}   # allowed mirror miss, mm (H1 / H2: exact; H4 review 25:
                                                # the right one clear of the Space stabiliser's flange; H7 none near)
MIRROR = {'H8': 196.26}                         # a pair mirrored about another line: H8 about the halves' corners (the
                                                # split faces' magnets bound it the same distance from each face)
PL = json.load(open(sys.argv[1]))


def polys(d):
    g = d if isinstance(d, list) else [d]
    out = []
    for p in g:
        if isinstance(p, dict):
            out.append(Polygon(p['outer'], p.get('holes', [])))
        else:
            out.append(Polygon(p))
    return out


plates = {s: polys(PL[s]['top_plate']) for s in ('left', 'right')}
allp = MultiPolygon([q for v in plates.values() for q in v])
x0, y0, x1, y1 = allp.bounds
W, H = int((x1 - x0) * S) + 2 * M + 40, int((y1 - y0) * S) + 2 * M   # + room for the right labels
px = lambda x, y: (M + (x - x0) * S, M + (y1 - y) * S)
im = Image.new('RGB', (W, H), 'white'); dr = ImageDraw.Draw(im)
for s, ps in plates.items():
    for q in ps:
        dr.polygon([px(*c) for c in q.exterior.coords], fill=(225, 232, 240), outline=(90, 100, 120))
        for i in q.interiors:
            dr.polygon([px(*c) for c in i.coords], fill='white', outline=(170, 175, 185))
dr.line([px(XC, y1 + 2), px(XC, y0 - 2)], fill=(200, 60, 60), width=2)
for s in ('left', 'right'):
    for h, (x, y) in PL[s]['holes'].items():
        cx, cy = px(x, y); r = 2.5 * S
        dr.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(30, 90, 200), outline='black')
        dr.text((cx + r + 3, cy - 6), '%s %s' % (s[0].upper(), h), fill='black')
        mx = 2 * MIRROR.get(h, XC) - x                                 # its mirror image: must land on the other half's hole
        other = PL['right' if s == 'left' else 'left']['holes']
        miss = ((mx - other[h][0]) ** 2 + (y - other[h][1]) ** 2) ** 0.5 if h in other else None
        assert miss is not None and miss <= NEAR.get(h, 0.05), (s, h, 'mirror miss', miss)
        if miss is not None and miss > 0.05:            # draw where its mirror would be (hollow)
            mcx, mcy = px(mx, y)
            dr.ellipse([mcx - r, mcy - r, mcx + r, mcy + r], outline=(30, 90, 200), width=2)
            if s == 'left':
                dr.text((mcx + r + 3, mcy + 4), '%.1f' % miss, fill=(30, 90, 200))
im.save(sys.argv[2]); print('preview_fasteners', W, H)
