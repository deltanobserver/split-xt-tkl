"""The printed case (FDM in clear PETG, or JLC3DP SLA): two parts per half.

  part            Z (mm)          printed
  top part       -5.2 .. 2.2      visible face down: the top plate (1.0 .. 2.2) with the upper spacer on it (0 .. 1.0),
                                  the skirt round the PCB (-1.6 .. 0) and the outer wall down to -5.2 (2026-12-13: "waterfall")
  PCB            -1.6 .. 0
  bottom part    -5.0 .. -1.6     inside the top part's wall, visible face down: the floor with the ribs on it.  Printing sets the
                                  pocket depths freely: full depth (a 0.4 floor) under the radio module (ESP32-S3-MINI-1,
                                  2.4 +- 0.15: 0.39 to spare on a 1.76 board, 0.7 nominal), the battery's lead channel and J103's window, a 1.0 floor under the
                                  battery (rev10-12); 2.4 elsewhere (the tallest other parts:
                                  the centre posts 1.7, SOT-23 parts 1.45, the power switch 1.42, the reset / boot buttons 0.65), a 1.2 floor
                                  7.4 mm overall

Each part is a plate with its spacer standing on it, so nothing hangs over air: every inside face prints without
supports.  The only overhangs are the ceilings of the nut recesses, ~5 mm bridges.  The upper spacer clears only what
reaches above the PCB, and grips each switch housing (0.1 mm round the 14.0 cut-out, clip reliefs at the middle of each side; plates.py keep_above).  Walls narrower
than PRINT_WEB are removed; islands stay (they stand on the plate).

Under the PCB (2026-12-13, the user's request): a grid of RIB_W ribs, not a pocket round each part, so a part a little
off its place (or a printed PCB mock-up) still clears the case.  The ribs run along the key cells' edges: straight
across the half between the rows, and between neighbouring keys in each row where they keep most room from the parts
(the rows are staggered, so these don't line up from row to row).  A rib keeps RIB_CLR from every part body (plates.py
keep_body) and is cut where it can't.  The outer wall, the screw bosses and the magnet blocks complete it.

Fastening (2026-12-13, the user's request: no screw heads on top): M2 countersunk screws from the bottom face up
through the bottom part into heat-set inserts in the top part (FASTENER=top_insert, the default; FDM only).  Each insert
sits in a boss of the top part that reaches down through the PCB's plated 4.2 mm mounting hole (and locates the board),
under a TI_SKIN skin of top plate (the user: >= 0.5 mm, 1 mm wanted).  The older layouts,
screws from the top into hex nuts in the bottom part (FASTENER=nut) or into inserts in its top face (FASTENER=insert),
are kept.
Location (2026-12-13, the user's request: the locating pin was too fine to print true; it is gone): the top part's
skirt locates the PCB, and carries on down as the case's outer wall ("waterfall", the user's design), round all but the
USB-C ports and the power switch's window; the bottom part sits inside it, FIT_CLR a side, its face BOT_RECESS up, so
the seam is underneath.  The PCB's LOC1 hole is unused.

Usage (shapely + manifold3d + Pillow, .work/venv-geo):
    python print_parts.py GEO.json PLATES.json OUT_DIR
Magnets (rev10-12): three block-magnet slots per half behind the split face (MAGNETS), open upwards under the PCB (2026-12-13).

Writes OUT_DIR/split-tkl-print-{top,bottom}-{left,right}.stl (print orientation, bed at z 0, mm), print.json
(volumes, checks) and previews."""
import sys, os, json, math
import numpy as np
from shapely.geometry import Polygon, MultiPolygon, Point, LineString, box
from shapely.ops import unary_union
from shapely import affinity, contains_xy
import manifold3d as m3

GEO, PLATES, OUT = sys.argv[1:4]
os.makedirs(OUT, exist_ok=True)
FASTENER = os.environ.get('FASTENER', 'top_insert')

Z_TOP, Z_PLATE = 2.2, 1.0               # top plate 1.0 .. 2.2, upper spacer 0 .. 1.0 (Kailh's 2.20 flange-to-base)
PCB_T = 1.6
UNDER = 3.2                             # deepest pocket under the PCB (the radio module's, a FLOOR under it)
MODULE_H, SOLDER_T = 2.55, 0.1          # review 26: ESP32-S3-MINI-1 2.4 +- 0.15 (datasheet v1.7 fig. 11-1), solder joint
PCB_T_MAX = 1.76                        # 1.6 board at JLC's +-10 %: the module hangs that much lower
FLOOR = 0.4                             # under it: 2 layers at 0.2
BATT_FLOOR = 0.8                        # rev10-12: the battery pocket's own floor (was the 0.4 full-depth one): 5.2 mm
                                        # (2026-12-13: 0.8, was 1.0: the bottom part's face is BOT_RECESS up in the wall)
                                        # over it for a 4.0 cell (402070/402080), 1.0 for swelling; a 0.5-1 mm foam pad takes up the rest
SHALLOW = 2.4                           # every other pocket (tallest other parts: the SK6812MINI-E 1.79, the centre posts 1.70)
TALLEST_OTHER = 2.0                     # with margin; the TS2306A buttons are 0.74 (the old TS-1088 was 2.0)
Z_BOT = -PCB_T - UNDER - FLOOR          # -5.2
PRINT_WEB = 0.8                         # thinnest wall kept (2 lines of a 0.4 nozzle)
MIN_ISLAND = 2.0                        # mm^2: smaller wall islands are dropped
RIM_W = 0.8
SCREW_D, CSK_D = 3.1, 5.0               # top part: M2.5 clearance, 90 deg countersink (head 5.0)
SCREW_D_BOT = 3.2                       # bottom part above the nut / insert (rev10-1: 0.35 radial, so a print-scale
                                        # mismatch between the parts doesn't pull the head off the countersink's axis; was 2.9)
NUT_AF, NUT_T = 5.0, 2.0                # DIN 934 M2.5
NUT_AF_RECESS, NUT_RECESS = 5.15, 2.3   # press fit in PETG (tune on the test piece); nut 0.3 inside the bottom face
INSERT_HOLE, INSERT_DEPTH = 3.2, 3.2    # heat-set insert M2.5 x 3.0 (OD 3.5): pilot hole and depth from the top face
BOSS_WALL = 0.6                         # material round a recess / insert hole
MIN_BOSS_WALL, PART_GAP = 0.4, 0.2      # where a part is nearer: the wall left, and the gap to the part
SCREW_L = {'nut': 7, 'insert': 6, 'top_insert': 5}[FASTENER]   # countersunk: M2.5 x 7 into the nut, x 6 into an insert; M2 x 5 (top_insert)
# FASTENER=top_insert (2026-12-13, the user: the insert goes through the PCB, so thicken the top skin and use a smaller
# fastener): a boss TI_BOSS_D across hangs from the top part through the PCB's plated mounting hole (MountingHole_M2.5_SMTSO,
# 4.2 mm, JLC +-0.08) to TI_LEAD under the insert, and the insert, a generic knurled brass M2 x 3 x 3.2 (L 3.0, OD 3.2),
# sits in it, melted in from the boss's end; its top TI_GAP under the hole's end, TI_SKIN of top plate over that.  The
# boss's wall is thin (0.35 mm at the knurl), but the PCB's hole (0.11 a side at its smallest) and the bottom part's
# pocket (0.2) stand round it.  M2.5 inserts don't leave a boss wall in a 4.2 hole.
TI_OD = float(os.environ.get('TI_OD', 3.2))
TI_L = float(os.environ.get('TI_L', 3.0))
TI_HOLE = float(os.environ.get('TI_HOLE', 3.0))    # melt-in hole (tune on a test piece)
TI_SKIN, TI_GAP = 1.0, 0.2              # top plate over the hole (the user: >= 0.5, 1 wanted); hole past the insert
TI_LEAD = 0.4                           # the boss below the insert (lead-in for the iron)
TI_WALL = 0.8                           # top part's material round the hole (upper spacer and plate)
PCB_HOLE = 4.2 - 0.08                   # the board's mounting holes at their smallest
TI_BOSS_D = float(os.environ.get('TI_BOSS_D', 3.9))  # 0.11 a side in the smallest hole
TI_SCREW, TI_SCREW_D, TI_CSK_D = 2.0, 2.4, 4.0       # M2: clearance in the bottom part; DIN 7991 M2 head 4.0 (k 1.2)
TI_POCKET_CLR = 0.2                     # the bottom part's pocket round the boss, a side and under its end (+ the board's 0.16)
CUT_ALLOW = float(os.environ.get('CUT_ALLOW', 0.05))   # rev10-2: the plate's cut-outs this much larger each side in the
                                        # print (14.0 -> 14.10; the housing is 13.95 +/- 0.05 and printed holes come out
                                        # small: tune on the two-key test piece, e.g. 0.025 for resin)
# 2026-12-13 (the user's design): "waterfall" walls.  The top part's skirt carries on down to the bottom face (Z_BOT) as
# the case's outer wall, and the bottom part sits inside it, FIT_CLR clear, its face BOT_RECESS above the wall's edge.
# The wall is the skirt's width (0.55-0.7 mm): the PCB goes into the top part from below, so nothing of the wall may
# reach inside the board's edge; the bottom part's rim backs it.  The bottom part's ribs, rim, bosses and cradles stand
# up to the PCB's underside, and the screws clamp the PCB between them and the upper spacer: the PCB's underside is the
# bottom part's datum (a 1.44-1.76 board moves it 0.16 either way; it stays inside the wall).  At the USB-C ports (and
# their lobes) and the power switch's window the bottom part reaches the outer face as before (the receptacles' shells
# and the switch cap come in from below where a wall would stand); there what lies outside the PCB stops TONGUE_GAP
# under the skirt.
FIT_CLR = 0.15                          # the user (2026-12-13): 0.15 mm is a sound printed-to-printed clearance
BOT_RECESS = 0.2                        # the bottom part's face above the wall's bottom edge (1.6 board)
TONGUE_GAP = 0.2                        # >= the board's tolerance, 0.16
# 2026-12-13 (the user's request): the stabiliser wire held in.  The plate's wire slot is closed at the top by a
# STAB_SKIN skin (the plate's first layer, face down); the crossbar lies under it (its top ~0.2 under the plate's top
# face: Kailh's flange-on-plate height, P2PPCB's measured model), so the slot stays open from below as a groove.
# 0 = the open slot.
STAB_SKIN = float(os.environ.get('STAB_SKIN', 0.2))
# rev10-12: magnets hold the joined halves together (the split steps lock y; only x was free).  Block magnets
# MAG_L x MAG_T x MAG_H (N52 10 x 2 x 2, magnetised through MAG_T), long axis along the split face, the pole face
# behind it.  2026-12-13 (the user's request: no magnet showing on the bottom): each sits in a slot in the bottom part,
# MAG_FLOOR of floor under it, open upwards (under the PCB) and towards the split face, where the top part's wall closes
# it (waterfall: the wall and FIT_CLR are the face wall); glued in (opposite poles on the two halves).
# MAGNETS: (x of the split face, y of the pocket's centre), case frame, the same on both halves; MAG_SCAN=1 prints the
# y ranges where a pocket fits on each half.
MAG_L, MAG_T, MAG_H = 10.0, 2.0, 2.0
MAG_CLR, MAG_WALL, MAG_GLUE = 0.1, 0.6, 0.2              # pocket clearance per side; wall round the
                                        # rest of the pocket (and to a nut recess); extra depth for glue
MAG_END = 1.5                           # pocket wall to the end of its face segment (the step's fillet)
MAG_FLOOR = 0.4                         # the slot's floor (2 layers): the bottom face stays closed
MAGNETS = [(201.025, -105.7), (196.262, -19.5), (196.262, -6.4)]   # MAG_SCAN, both halves: x 201.025 y -110.05..-101.3,
                                        # x 196.262 y -19.85..-5.55; ~34 mm from the radio module's edge (the nearest steel screw, left H2: ~41)
# 2026-12-13 (the user's request): a grid of ribs under the PCB instead of a pocket round each part
PITCH = 19.05                           # the key grid: ribs between the rows and between neighbouring keys
RIB_W = 1.0                             # rib width (2-3 lines of a 0.4 nozzle)
RIB_CLR = 0.5                           # rib to a part body (courtyard / pad hull / body outline, switch pins + joint)
RIB_MIN = 4.0                           # mm^2: shorter rib stubs are dropped
GAP_FILL = 1.2                          # slots narrower than this between ribs and walls are filled (unprintable)
SEG = 48                                # circle segments
SIMPLIFY = 0.01                         # outline tolerance (mm) of the walls and the upper spacer: smaller meshes
# review 23: USB-C receptacles flush with the outer face (eco_usb_flush.py).  The case encloses each shell (a stadium,
# plates.py USB_HW / USB_R, its top level with the PCB's top face) with USB_CLR all round: a cradle in the bottom part
# (the stadium's lower half and a floor under it, CRADLE_W side walls, cleared round the shell's legs and wings), ribs
# on the top part filling the PCB slot's square corners to the stadium's radius (the router can't cut the curve), and
# a USB_CLR relief in the top part over the shell.
CRADLE_W = 0.8                          # cradle side walls
HORN_L = 2.0                            # corner ribs: length from the face
PART_M_USB = 0.3                        # cradle kept this far from other parts' pads and courtyards
LEG_ZONE = (4.3, 6.5, 0.6)              # cradle cleared 0.6 mm deep under the PCB from |x| 4.3 to 6.5 (shell wings and legs)
# review 23: the PCB recessed inside the case (plates.py PCB_RECESS, `pcb_outline`): a skirt on the top part, z -1.6 .. 0,
# from PCB_CLR outside the PCB's edge to the outer face (PCB_CLR_USB at the lobes round the USB-C legs, where the board
# stays 0.7 mm behind the face).  The skirt and the switches in the top plate locate the PCB (the LOC1 pin is gone).
PCB_CLR, PCB_CLR_USB = 0.3, 0.25     # design review 2: JLC outline +/-0.2 and the print's scale (was 0.2 / 0.1);
                                     # rev10-1: 0.25 at the USB lobes too (was 0.15; the skirt there is 0.45 wide)
USB_CLR_Z = 0.15                     # rev10-1: the USB opening this much taller above and below the shell's USB_CLR: the
                                     # shell hangs from the PCB's underside, the case from its top face (board 1.44-1.76)
# review 23: power switch cap (the user's request): a printed slider on SW101's lever (PCM12SMTR, LCSC's model: the lever
# 0.76 x 0.38 mm, z 0.914 .. 1.295 under the PCB, from the body's front 1.6254 mm ahead of the footprint origin to 3.0224,
# its two positions centred +-0.89 mm), in a pocket in the bottom part.  A fork slot drives the lever; the knob comes
# out through a window in the outer wall, CAP_PROUD past the face, with a dimpled grip; a lip under the window keeps
# the cap's flange in.
# rev10-7: C&K's drawing (PCM series, https://www.farnell.com/datasheets/3762412.pdf, p. I-47; LCSC's copy is the same):
# the lever is 1.3 mm wide, its two positions +-0.75 (1.5 mm travel), its tip 1.5 mm past the 2.6 mm body (3.1 from the
# footprint origin), and it spans 0.4 .. 1.2 mm from the seating plane (0.8 thick; the body 1.4).  LCSC's STEP model has
# the lever 0.76 wide at z 0.914 .. 1.295: wrong; the cap was built to it and its slot's roof hit the real lever.
# The slot is a U-notch open towards the PCB: on a thin board the lever's PCB-side face (z -1.84) is above the cap's top.
LEVER_X, LEVER_W, LEVER_Z, LEVER_Y = 0.75, 1.3, (0.4, 1.2), (1.6, 3.1)    # C&K: position, width, z from the PCB's
                                                                          # underside, body front .. tip (y)
PCB_TOL = 0.16                          # the lever hangs from the PCB's underside: the board is 1.6 +/- 0.16
CAP_W, CAP_CLR, CAP_PROUD = 3.6, 0.15, 0.3                      # slider width, gaps, knob past the face
CAP_LIP, CAP_FORK_CLR, CAP_BACK = 0.6, 0.14, 0.275             # lip depth (y), fork clearance a side (resin +-0.1..0.2:
                                                               # print the test piece's fork widths in 0.05 steps), body gap
CAP_TIP_CLR = 0.1                                              # slot end past the lever tip
CAP_TRAVEL = 1.25                       # free travel either side of centre (the cap needs +-(0.75 + CAP_FORK_CLR) = 0.89 to
                                        # throw the lever; the rest is room for the bottom part's misalignment)
CAP_TOP, CAP_FLANGE_Z0, CAP_KNOB_Z0 = -1.95, -4.5, -3.75        # slider top (0.19 under a 1.76 board), flange bottom
CAP_POCKET_Z0, CAP_WINDOW_Z0 = -4.65, -3.9                      # (0.6 into the lip, rev10-7), knob bottom (z)
DIMPLE_R, DIMPLE_D, DIMPLE_X, DIMPLE_Z = 0.5, 0.15, (-1.0, 0.0, 1.0), (-2.45, -3.25)   # spherical dimples: radius, depth, grid

G = json.load(open(GEO)); PL = json.load(open(PLATES))


def U(lst):
    return unary_union([Polygon(d['outer'], d['holes']).buffer(0) for d in lst]) if lst else Polygon()


def polys(g):
    return [g] if isinstance(g, Polygon) else [p for p in getattr(g, 'geoms', []) if isinstance(p, Polygon)]


def opened(g, w):
    return g.buffer(-w / 2, 16, join_style=1).buffer(w / 2, 16, join_style=1)


def hexagon(x, y, af, rot=0):
    """corners at rot + 60 k degrees"""
    r = af / math.sqrt(3)
    return Polygon([(x + r * math.cos(math.radians(rot + 60 * k)), y + r * math.sin(math.radians(rot + 60 * k))) for k in range(6)])


LABEL_Y, LABEL_H, LABEL_D = -2.6, 2.0, 0.3   # design review 3: USB / LINK debossed in the top face over each port
LABEL_FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def text_poly(s, cx, cy, h):
    """the text s as a shapely outline, its ink h mm tall, centred on (cx, cy), read from above (+z)"""
    from PIL import Image, ImageDraw, ImageFont
    try:
        font = ImageFont.truetype(LABEL_FONT, 160)
    except OSError:
        font = ImageFont.load_default()
    im = Image.new('1', (200 * len(s) + 100, 300), 0)
    ImageDraw.Draw(im).text((50, 50), s, fill=1, font=font)
    a = np.asarray(im, dtype=bool)
    ys, xs = np.nonzero(a)
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    k = h / (y1 - y0)                                  # mm per pixel
    boxes = []
    for r in range(y0, y1):                            # run-length boxes, one per row run
        row = np.concatenate(([0], a[r, x0:x1].astype(np.int8), [0]))
        d = np.flatnonzero(np.diff(row))
        for c0, c1 in zip(d[::2], d[1::2]):
            boxes.append(box(c0, -(r - y0) - 1, c1, -(r - y0)))
    g = unary_union(boxes).simplify(0.6)
    g = affinity.scale(g, k, k, origin=(0, 0))
    return affinity.translate(g, cx - k * (x1 - x0) / 2, cy + h / 2)


def disc(x, y, d):
    return Point(x, y).buffer(d / 2, SEG // 4)


def capsule(a, b, w):
    return LineString([a, b]).buffer(w / 2, SEG // 4)


def cs(geom):
    rings = []
    for p in polys(geom):
        if p.area < 1e-6:
            continue
        rings.append(list(p.exterior.coords)[:-1])
        rings += [list(h.coords)[:-1] for h in p.interiors]
    return m3.CrossSection(rings, m3.FillRule.EvenOdd)


def slab(geom, z0, z1):
    return m3.Manifold.extrude(cs(geom), z1 - z0).translate((0, 0, z0))


def write_stl(man, path):
    mesh = man.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32); t = np.asarray(mesh.tri_verts)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(t), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['n'] = n; rec['v'] = tri
    with open(path, 'wb') as fh:
        fh.write(b'split-xt-tkl printed case, mm'.ljust(80, b' ')); fh.write(np.uint32(len(t)).tobytes()); fh.write(rec.tobytes())
    return tri, n


def overhangs(tri, n, bed=0.0, nz=-0.75):
    """downward faces steeper than ~41 deg from horizontal that aren't on the bed: (area, centroids) """
    zc = tri[:, :, 2].mean(axis=1)
    sel = (n[:, 2] < nz) & (zc > bed + 1e-3)
    a = 0.5 * np.linalg.norm(np.cross(tri[sel, 1] - tri[sel, 0], tri[sel, 2] - tri[sel, 0]), axis=1)
    return float(a.sum()), tri[sel].mean(axis=1), a


report = {}
for side in ('left', 'right'):
    pp = PL[side]['print']
    plate = U(pp['plate']); sideops = U(pp['sideops'])
    up = pp['usb_ports']; FACE = up['face_y']; Y_B = FACE - up['slot_l']           # receptacle face / slot end
    UHW = up['hw'] + up['clr']                                                      # opening half-width
    usb = unary_union([box(x - UHW - CRADLE_W, Y_B, x + UHW + CRADLE_W, FACE + 1) for x in up['x']]).intersection(plate)
    keep_b = U(pp['keep_below']); keep_a = U(pp['keep_above']); hard = U(pp['keep_parts'])
    top_plate = U(PL[side]['top_plate']); bottom_plate = U(PL[side]['bottom_plate'])
    holes = PL[side]['holes']
    rx, ry = PL[side]['reset_hole']['at']; rd = PL[side]['reset_hole']['d']
    bx_, by_ = PL[side]['boot_hole']['at']; bd = PL[side]['boot_hole']['d']
    pinholes = unary_union([disc(rx, ry, rd), disc(bx_, by_, bd)])      # RESET and (review 26) BOOT
    rim = lambda extra, cut=usb: plate.difference(plate.buffer(-RIM_W, join_style=2)).difference(cut).difference(extra)

    pcb_out = U(pp['pcb_outline']); lobes = U(pp['pcb_lobes'])
    sw = next(fp for fp in G[side]['fps'] if fp['ref'] == 'SW101'); SWX, SWY = sw['pos']   # power switch (case frame)
    body = U(pp['keep_body']); deep2d = U(pp['keep_deep'])
    # ---- the upper spacer (top part, z 0 .. 1)
    upper = opened(plate.difference(keep_a), PRINT_WEB)
    upper = unary_union([upper, rim(Polygon(), Polygon())]).intersection(top_plate.buffer(1e-4))
    upper = unary_union([p for p in polys(upper) if p.area >= MIN_ISLAND]).simplify(SIMPLIFY, preserve_topology=True)
    upper = upper.intersection(top_plate.buffer(-1e-4)).buffer(0) if upper.difference(top_plate).area > 1e-6 else upper
    # ---- the skirt (top part, the PCB's layer) and the waterfall wall under it (2026-12-13)
    # skirt: round the recessed PCB, from PCB_CLR (PCB_CLR_USB at the USB lobes) to the outer face, hung from the upper
    # spacer; in each receptacle's slot only HORN_L deep (the corners round the shell: the old ribs)
    skirt_all = plate.difference(pcb_out.buffer(PCB_CLR, 16).difference(lobes)).difference(pcb_out.buffer(PCB_CLR_USB, 16).intersection(lobes))
    skirt_all = unary_union([p for p in polys(skirt_all.intersection(upper)) if p.area >= MIN_ISLAND])
    skirt_plan = skirt_all.difference(unary_union([box(px - UHW - 1.0, Y_B - 1.0, px + UHW + 1.0, FACE - HORN_L) for px in up['x']]))
    skirt_plan = unary_union([p for p in polys(skirt_plan) if p.area >= MIN_ISLAND])
    skirt_w = [round(plate.exterior.distance(pcb_out.exterior.difference(lobes.buffer(0.5))) - PCB_CLR, 3),   # min skirt: elsewhere,
               round(plate.exterior.distance(pcb_out.exterior.intersection(lobes.buffer(0.5))) - PCB_CLR_USB, 3)]   # at the USB lobes
    cap_hw = CAP_W / 2 + CAP_TRAVEL + CAP_CLR + 1.0
    open_zone = unary_union([box(px - UHW - CRADLE_W - 1.0, Y_B - 1.0, px + UHW + CRADLE_W + 1.0, FACE + 1) for px in up['x']] +
                            [box(SWX - cap_hw, SWY - 1.0, SWX + cap_hw, FACE + 1), lobes.buffer(1.0, join_style=2)])
    wall_plan = unary_union([q for q in polys(skirt_all.difference(open_zone)) if q.area >= MIN_ISLAND])
    assert wall_plan.intersection(pcb_out).area < 1e-6, (side, 'the wall reaches inside the PCB: the PCB could not go in')
    # the wall stands where the bottom part's rim stood (RIM_W from the face) before: clear of the part courtyards
    assert wall_plan.intersection(body).area < 1e-3, (side, 'the wall hits a part under the PCB')
    # the bottom part: inside the wall, FIT_CLR clear; at the open zones out to the face
    inner = plate.difference(wall_plan.buffer(FIT_CLR, 16, join_style=2))
    inner = max(polys(opened(inner, 0.3)), key=lambda q: q.area)
    assert inner.difference(plate).area < 1e-6

    # ---- 2D: the walls under the PCB (a grid of ribs, 2026-12-13)
    no_rib = unary_union([body.buffer(RIB_CLR, 16), deep2d.buffer(RIB_CLR, 16), usb])
    keys = [tuple(fp['pos']) for fp in G[side]['fps'] if fp['lib'].startswith('SW_Kailh_Choc')]
    rows = sorted({round(y, 1) for x, y in keys}); Hp = PITCH / 2
    bx0, by0, bx1, by1 = plate.bounds
    hy = []
    for y in sorted(r + sd * Hp for r in rows for sd in (-1, 1)):   # the rows' edges (a row's top is the next one's bottom)
        if not hy or y - hy[-1] > 1.0:
            hy.append(round(y, 2))
    hy.append(round((max(rows) + Hp + by1) / 2, 3))      # one more across the top strip (bar, battery)
    lines = [box(bx0, y - RIB_W / 2, bx1, y + RIB_W / 2) for y in hy]

    def best_x(xa, xb, y0, y1):
        """the x between two keys (their bodies' edges) where a rib from y0 to y1 keeps most room from the parts"""
        lo, hi = xa + 6.0, xb - 6.0
        near = body.intersection(box(lo - 3, y0, hi + 3, y1))
        mid = (xa + xb) / 2
        cand = [lo + k * 0.05 for k in range(int((hi - lo) / 0.05) + 1)] or [mid]
        score = lambda x: (round(min(near.distance(box(x - RIB_W / 2, y0, x + RIB_W / 2, y1)), 3.0), 2) if not near.is_empty else 3.0,
                           -abs(x - mid))
        return max(cand, key=score)
    vx = {}
    for r in rows:
        xs = sorted(x for x, y in keys if round(y, 1) == r)
        vx[r] = [best_x(xa, xb, r - Hp, r + Hp) for xa, xb in zip(xs, xs[1:])]
        lines += [box(x - RIB_W / 2, r - Hp, x + RIB_W / 2, r + Hp) for x in vx[r]]
    rt = max(rows)                                       # the top row's ribs carry on up through the top strip
    lines += [box(x - RIB_W / 2, rt + Hp, x + RIB_W / 2, by1) for x in vx[rt]]
    grid = unary_union(lines).intersection(inner)
    grid_ribs = grid.difference(no_rib)
    grid_ribs = unary_union([q for q in polys(opened(grid_ribs, PRINT_WEB)) if q.area >= RIB_MIN])
    rib_kept = round(grid_ribs.area / grid.area, 3)
    # the bottom part's rim, backing the wall: clear of the parts (in the open zones, at the face, as before)
    band = inner.difference(inner.buffer(-RIM_W, join_style=2)).difference(usb)
    lever_zone = unary_union([box(x - 6.5, FACE - RIM_W - 0.01, x + 6.5, FACE + 1) for x in up['x']] +   # see plates.py
                             [box(SWX - 4.5, FACE - RIM_W - 0.01, SWX + 4.5, FACE + 1)])                # the lever: the cap's pocket
    rim_b = band.difference(body.buffer(RIB_CLR, 16).difference(open_zone)).difference(body.buffer(PART_GAP, 16).difference(lever_zone))
    # (opened a hair under PRINT_WEB: the band is RIM_W = PRINT_WEB wide, and a full opening erases it).  In the open
    # zones it is the riser that closes the front face under the skirt, round the USB-C shells and the switch's window
    walls = unary_union([grid_ribs, opened(rim_b, PRINT_WEB - 0.1)])
    ti_pocket_d = TI_BOSS_D + 2 * TI_POCKET_CLR
    boss_r = (NUT_AF_RECESS / math.sqrt(3) if FASTENER == 'nut' else max(TI_CSK_D, ti_pocket_d) / 2 if FASTENER == 'top_insert' else INSERT_HOLE / 2) + BOSS_WALL
    fast_shape = lambda h, x, y: (hexagon(x, y, NUT_AF_RECESS, nut_rot[h]) if FASTENER == 'nut' else
                                  disc(x, y, max(TI_CSK_D, ti_pocket_d)) if FASTENER == 'top_insert' else disc(x, y, INSERT_HOLE))   # the widest recess
    boss_need, boss_wall, nut_rot, nut_edge = {}, {}, {}, {}
    for h, (x, y) in holes.items():
        # design review 2: each nut recess turned 0 or 30 deg, whichever leaves more wall to the parts and the faces
        # (left H5 by the split face: 1.43 mm at 30, 1.03 at 0)
        nut_rot[h] = max((0, 30), key=lambda a: min(hexagon(x, y, NUT_AF_RECESS, a).distance(hard) - PART_GAP,
                                                    hexagon(x, y, NUT_AF_RECESS, a).distance(inner.exterior)))
        recess = fast_shape(h, x, y)
        wall = recess.distance(hard) - PART_GAP         # the boss is cut back to PART_GAP from a part
        assert wall >= MIN_BOSS_WALL, (side, h, 'recess too near a part: wall %.2f' % wall)
        nut_edge[h] = round(recess.distance(inner.exterior), 2)   # the bottom part's own wall (the case wall outside it)
        assert nut_edge[h] >= 0.4, (side, h, "recess too near the bottom part's edge", nut_edge[h])
        boss_need[h] = disc(x, y, 2 * boss_r).difference(hard.buffer(PART_GAP, 16)).intersection(inner)
        boss_wall[h] = round(min(wall, BOSS_WALL), 2)

    # ---- magnets by the split face (rev10-12): a solid block round each slot, in the bottom part
    pb_ = plate.bounds; split_x = pb_[2] if side == 'left' else pb_[0]
    s_in = -1 if side == 'left' else 1                 # into the half from its split face
    ex = list(plate.exterior.coords)
    faces = [(a[0], min(a[1], b[1]), max(a[1], b[1])) for a, b in zip(ex, ex[1:])
             if abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) >= MAG_L + 2 * (MAG_CLR + MAG_END) and abs(a[0] - split_x) < 25
             and plate.contains(Point(a[0] + s_in * 0.3, (a[1] + b[1]) / 2))]
    nuts = unary_union([fast_shape(h, x, y) for h, (x, y) in holes.items()])
    floor_full_2d = inner.difference(pinholes)
    mag_back = {}
    def mag_pocket(xf, yc):
        """the slot: open towards the wall (from the bottom part's edge), MAG_T + 2 MAG_CLR deep"""
        if (xf, yc) not in mag_back:
            seg = LineString([(xf, yc), (xf + s_in * 10, yc)]).intersection(inner)
            mag_back[(xf, yc)] = round(min(abs(seg.bounds[0] - xf), abs(seg.bounds[2] - xf)), 3) if not seg.is_empty else 9.0
        b0 = mag_back[(xf, yc)]
        x0, x1 = sorted((xf + s_in * (b0 - 0.1), xf + s_in * (b0 + MAG_T + 2 * MAG_CLR)))
        return box(x0, yc - MAG_L / 2 - MAG_CLR, x1, yc + MAG_L / 2 + MAG_CLR)
    def mag_block(xf, yc):
        return mag_pocket(xf, yc).buffer(MAG_WALL, join_style=2).intersection(inner)
    def mag_ok(xf, yc):
        f = [fc for fc in faces if abs(fc[0] - xf) < 1e-3 and fc[1] + MAG_END <= yc - MAG_L / 2 - MAG_CLR and yc + MAG_L / 2 + MAG_CLR <= fc[2] - MAG_END]
        if not f:
            return False
        q = mag_block(xf, yc)
        return q.intersection(no_rib).area < 1e-4 and q.difference(floor_full_2d).area < 1e-4 and mag_pocket(xf, yc).distance(nuts) >= MAG_WALL \
            and not mag_pocket(xf, yc).intersects(open_zone)
    if os.environ.get('MAG_SCAN'):
        for xf, y0, y1 in faces:
            ok = [round(y0 + i * 0.25, 2) for i in range(int((y1 - y0) / 0.25) + 1) if mag_ok(xf, y0 + i * 0.25)]
            runs = []
            for y in ok:
                if runs and y - runs[-1][1] < 0.3:
                    runs[-1][1] = y
                else:
                    runs.append([y, y])
            print('MAG_SCAN', side, 'face x %.3f y %.2f..%.2f:' % (xf, y0, y1), runs or 'none')
    for xf, yc in MAGNETS:
        assert mag_ok(xf, yc) or os.environ.get("MAG_SCAN"), (side, "magnet pocket invalid", xf, yc)
    blocks = unary_union([mag_block(xf, yc) for xf, yc in MAGNETS])

    walls = unary_union([walls, blocks] + list(boss_need.values())).intersection(inner.difference(usb))
    fill = walls.buffer(GAP_FILL / 2, 16, join_style=2).buffer(-GAP_FILL / 2, 16, join_style=2)   # close slots too narrow to print
    walls = unary_union([walls, fill.difference(no_rib).intersection(inner.difference(usb))])
    walls = unary_union([p for p in polys(walls) if p.area >= MIN_ISLAND]).simplify(SIMPLIFY, preserve_topology=True)
    assert blocks.difference(walls.buffer(0.02)).area < 1e-3, (side, 'magnet blocks')
    hard_rim = hard.difference(lever_zone)
    body_rim = body.difference(lever_zone)
    clash = walls.difference(unary_union(list(boss_need.values()))).intersection(body_rim).area   # the bosses keep PART_GAP from `hard`
    assert clash < 1e-3, (side, 'walls hit a part', clash, [[round(v, 2) for v in q.bounds] for q in polys(walls.difference(unary_union(list(boss_need.values()))).intersection(body_rim))])

    # ---- 3D, case frame
    screws = unary_union([disc(x, y, SCREW_D) for x, y in holes.values()]) if FASTENER != 'top_insert' else Polygon()
    cutouts = unary_union([Polygon(i) for p_ in polys(top_plate) for i in p_.interiors])   # switch and stabiliser cut-outs
    top_plate_p = unary_union([Polygon(p_.exterior) for p_ in polys(top_plate)]).difference(cutouts.buffer(CUT_ALLOW, join_style=2))
    # (first-layer squish at the cut-outs: the slicer's elephant-foot compensation)
    top = slab(top_plate_p.difference(screws), Z_PLATE, Z_TOP) + slab(upper.difference(screws), 0, Z_PLATE)
    # the stabilisers' wire slots (the 1.4 mm part of each stabiliser's cut-out) closed by a STAB_SKIN skin at the top
    stab_cut = [q for q in polys(cutouts) if q.area < 0.9 * q.envelope.area]   # (the switch cut-outs are squares)
    wire_cover = unary_union([q.buffer(CUT_ALLOW, join_style=2).difference(opened(q, 2.0).buffer(CUT_ALLOW + 0.01, join_style=2))
                              for q in stab_cut])
    wire_cover = unary_union([q for q in polys(wire_cover) if q.area >= 5.0])
    assert len(polys(wire_cover)) == len(stab_cut), (side, 'wire slots', len(polys(wire_cover)), len(stab_cut))
    if STAB_SKIN > 0:
        top = top + slab(wire_cover, Z_TOP - STAB_SKIN, Z_TOP)
    stab_rep = {'skin_mm': STAB_SKIN, 'slots': len(stab_cut),
                'cover_mm': [[round(v, 2) for v in (q.bounds[2] - q.bounds[0], q.bounds[3] - q.bounds[1])] for q in polys(wire_cover)]}
    labels = unary_union([text_poly(lab, x, LABEL_Y, LABEL_H) for x, lab in PL[side]['ports']])
    assert top_plate.buffer(-0.5).contains(labels), (side, 'port label off the solid top plate')
    top = top - slab(labels, Z_TOP - LABEL_D, Z_TOP + 0.01)
    if FASTENER == 'top_insert':
        ti_top = Z_TOP - TI_SKIN - TI_GAP; ti_bot = ti_top - TI_L      # the insert, installed
        ti_end = ti_bot - TI_LEAD                       # the boss's end
        assert TI_SKIN >= 0.5, 'the user: at least 0.5 mm of top over the insert'
        assert TI_BOSS_D + 2 * 0.1 <= PCB_HOLE + 1e-9, ('boss too wide for the PCB hole', TI_BOSS_D)
        assert (TI_BOSS_D - TI_OD) / 2 >= 0.3, ('boss wall at the knurl', (TI_BOSS_D - TI_OD) / 2)
        ti_wall = {}
        void_u = plate.difference(upper); void_p = plate.difference(top_plate_p)
        for h, (x, y) in holes.items():
            # PETG round the insert's hole above the PCB: to the nearest opening in the upper spacer / the plate
            ti_wall[h] = [round(Point(x, y).distance(void_u) - TI_HOLE / 2, 2), round(Point(x, y).distance(void_p) - TI_HOLE / 2, 2)]
            ring = disc(x, y, TI_HOLE + 2 * TI_WALL)
            assert ring.difference(upper).area < 1e-3 and ring.difference(top_plate_p).area < 1e-3, (side, h, 'no wall round the insert')
            top = top + m3.Manifold.cylinder(0.01 - ti_end, TI_BOSS_D / 2, TI_BOSS_D / 2, SEG).translate((x, y, ti_end))
            top = top - m3.Manifold.cylinder(Z_TOP - TI_SKIN - ti_end + 0.01, TI_HOLE / 2, TI_HOLE / 2, SEG).translate((x, y, ti_end - 0.01))
    else:
        hcsk = (CSK_D - SCREW_D) / 2                    # 90 deg: depth = radius difference
        for x, y in holes.values():
            top = top - m3.Manifold.cylinder(hcsk + 0.01, SCREW_D / 2, CSK_D / 2 + 0.01, SEG).translate((x, y, Z_TOP - hcsk))
    ZB = Z_BOT + BOT_RECESS                             # the bottom part's face (waterfall: inside the wall)
    zf, zs, zw = ZB + FLOOR, -PCB_T - SHALLOW, -PCB_T
    zb = ZB + BATT_FLOOR; assert zf < zb < zs and zs - ZB >= 0.8
    batt_floor = U(pp['battery_floor'])
    assert zs <= -PCB_T - TALLEST_OTHER - 0.3 and zs > zf
    deep = U(pp['keep_deep']).difference(unary_union(list(boss_need.values())))
    sb = unary_union([disc(x, y, TI_SCREW_D if FASTENER == 'top_insert' else SCREW_D_BOT) for x, y in holes.values()])
    reset = pinholes
    if FASTENER == 'nut':
        cut = unary_union([hexagon(x, y, NUT_AF_RECESS, nut_rot[h]) for h, (x, y) in holes.items()]); zc = ZB + NUT_RECESS
        below, above_c = cut, sb                        # the recess up to zc, the screw hole above
    elif FASTENER == 'top_insert':
        zc = ZB; below, above_c = sb, sb                # the screw hole all the way (countersink and the insert's recess below)
    else:
        cut = unary_union([disc(x, y, INSERT_HOLE) for x, y in holes.values()]); zc = zw - INSERT_DEPTH
        below, above_c = Polygon(), cut                 # blind: the insert's hole from zc up
    modp = U(pp['module_pocket'])                      # review 26: the ESP32-S3-MINI-1 (2.4 +- 0.15) has a floor under it
    # the bottom part stands on the PCB's underside (waterfall), so the board's thickness doesn't change this
    mod_clr = (zw - zf) - (MODULE_H + SOLDER_T)          # worst case: the tallest module
    assert mod_clr >= 0.3, ('module pocket', mod_clr)
    floor_full = inner.difference(reset); floor_deep = inner.difference(deep).difference(reset)
    walls = walls.intersection(floor_deep)                  # (the simplified outline may stray 0.01 off it)
    # waterfall: one datum, the PCB's underside.  The ribs, rim and bosses stand up to it; what lies under the skirt
    # (in the open zones) stops TONGUE_GAP under it, and so does a rib where it passes under a pad (the switches' spare
    # pads and joints: plates.py keep_parts), so solder or a pad can't lift the board
    zr = zw - TONGUE_GAP
    walls_pcb = walls.difference(skirt_all.buffer(FIT_CLR + 0.01, 16, join_style=2)).difference(hard.buffer(PART_GAP, 16))
    walls_pcb = unary_union([q for q in polys(walls_pcb) if q.area >= MIN_ISLAND])
    zs_list = sorted({ZB, zf, zb, zs, zc, zr, zw})
    bot = None
    for z0, z1 in zip(zs_list, zs_list[1:]):
        zm = (z0 + z1) / 2
        g = (floor_full if zm < zf else unary_union([floor_deep, batt_floor]).intersection(floor_full) if zm < zb
             else floor_deep if zm < zs else walls if zm < zr else walls_pcb)
        g = g.difference(below if zm < zc else above_c)
        sl = slab(g, z0, z1); bot = sl if bot is None else bot + sl
    fast_vis = None                                     # the screws and inserts, as assembled (case frame; SolidCraft)
    if FASTENER == 'top_insert':
        hb = (TI_CSK_D - TI_SCREW_D) / 2                # countersink in the bottom face, 90 deg
        tip = ZB + SCREW_L
        pocket_z0 = ti_end - 0.16 - TI_POCKET_CLR       # under the boss's end on a thick board (the bottom part 0.16 lower)
        r_s = TI_SCREW / 2
        for x, y in holes.values():
            bot = bot - m3.Manifold.cylinder(hb + 0.01, TI_CSK_D / 2 + 0.01, TI_SCREW_D / 2, SEG).translate((x, y, ZB - 0.01))
            bot = bot - m3.Manifold.cylinder(zw + 0.01 - pocket_z0, ti_pocket_d / 2, ti_pocket_d / 2, SEG).translate((x, y, pocket_z0))
            screw = (m3.Manifold.cylinder(TI_CSK_D / 2 - r_s, TI_CSK_D / 2, r_s, SEG).translate((x, y, ZB)) +
                     m3.Manifold.cylinder(tip - ZB - (TI_CSK_D / 2 - r_s), r_s, r_s, SEG).translate((x, y, ZB + TI_CSK_D / 2 - r_s)))
            insert = m3.Manifold.cylinder(TI_L, TI_OD / 2, TI_OD / 2, SEG).translate((x, y, ti_bot)) - \
                m3.Manifold.cylinder(TI_L + 0.02, r_s, r_s, SEG).translate((x, y, ti_bot - 0.01))
            fast_vis = (fast_vis + screw + insert) if fast_vis is not None else screw + insert
        # a 1.44 / 1.76 board moves the bottom part (and the screw) 0.16 up / down
        assert tip + 0.16 <= ti_top, ('screw tip past the insert', tip)
        assert min(tip - 0.16, ti_top) - ti_bot >= 0.8 * TI_SCREW, ('thread engaged < 0.8 d', tip)   # 4.6 turns of M2 in brass
        assert pocket_z0 - ZB >= hb + 0.8, ('too little bottom part under the boss pocket', pocket_z0)
        ti_rep = {'insert': 'M%g x %.1f, OD %.1f' % (TI_SCREW, TI_L, TI_OD), 'hole': [TI_HOLE, round(Z_TOP - TI_SKIN, 2)],
                  'skin_mm': TI_SKIN, 'top_face_to_insert_mm': round(Z_TOP - ti_top, 2),
                  'insert_z': [round(ti_bot, 2), round(ti_top, 2)], 'boss': {'d': TI_BOSS_D, 'end_z': round(ti_end, 2),
                  'wall_at_knurl_mm': round((TI_BOSS_D - TI_OD) / 2, 2), 'pcb_hole_radial_clr_min_mm': round((PCB_HOLE - TI_BOSS_D) / 2, 3)},
                  'bottom_pocket': [round(ti_pocket_d, 2), round(pocket_z0, 2)], 'wall_above_pcb_mm_spacer_plate': ti_wall, 'screw_tip_z': round(tip, 2),
                  'bottom_csk': [TI_CSK_D, round(hb, 2)]}
    mag_z = ZB + MAG_FLOOR                              # the slot's floor; open to the top of the walls (under the PCB)
    for xf, yc in MAGNETS:                              # and towards the wall
        mx0, my0, mx1, my1 = mag_pocket(xf, yc).bounds
        bot = bot - m3.Manifold.cube((mx1 - mx0, my1 - my0, zw + 0.01 - mag_z)).translate((mx0, my0, mag_z))
    assert mag_z + MAG_H + MAG_GLUE <= zw - TONGUE_GAP, 'magnet slot: the magnet stands above the walls'

    # ---- USB-C: cradle (bottom part), corner ribs and relief (top part), the opening through both (review 23)
    gfp = G[side]['fps']
    others = unary_union([Polygon(d['outer'], d['holes']).buffer(0) for fp in gfp if fp['ref'] not in ('J101', 'J102')
                          and not fp['lib'].startswith(('LocatingHole', 'STAB')) for pd in fp['pads'] for d in pd['poly']] +
                         [Polygon(d['outer'], d['holes']).buffer(0) for fp in gfp if fp['ref'] not in ('J101', 'J102')
                          and fp['side'] == 'B' for d in fp['crt'].get('B', [])])
    zc = -up['r']                                       # shell centre: its top is level with the PCB's top face

    def stadium(px, c, y0, y1, dz=0.0):
        """the shell's outline + c (+ dz above and below), as a prism along y from y0 to y1"""
        a, rr = up['hw'] + c, up['r'] + c
        sec = m3.CrossSection.batch_hull([m3.CrossSection.circle(rr, SEG).translate((px + sx, zc + sz))
                                          for sx in (-(a - rr), a - rr) for sz in (-dz, dz)])
        return m3.Manifold.extrude(sec, y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))
    holes_usb = []
    usb_rep = {}
    for px in up['x']:
        plan = box(px - UHW - CRADLE_W, Y_B, px + UHW + CRADLE_W, FACE).intersection(inner).difference(others.buffer(PART_M_USB, 8))
        cradle = slab(plan.difference(pcb_out), zs - 0.01, zr) + slab(plan.intersection(pcb_out), zs - 0.01, zw)   # waterfall: up to the PCB
        x0l, x1l, dl = LEG_ZONE
        legs = slab(unary_union([box(min(px + s * x0l, px + s * x1l), Y_B - 1.0, max(px + s * x0l, px + s * x1l), FACE - RIM_W)
                                 for s in (-1, 1)]), zw - dl, zw + 0.01)
        hole = stadium(px, up['clr'], Y_B, FACE + 1.0, USB_CLR_Z)
        hb = hole.bounding_box()
        assert abs(hb[0] - (px - UHW)) < 0.01 and abs(hb[3] - (px + UHW)) < 0.01 and abs(hb[1] - Y_B) < 0.01 \
            and abs(hb[2] - (zc - up['r'] - up['clr'] - USB_CLR_Z)) < 0.01 and abs(hb[5] - up['clr'] - USB_CLR_Z) < 0.01, (side, 'USB opening', hb)
        bot = bot + cradle - legs - hole
        holes_usb.append(hole)
        rib_plan = skirt_plan.intersection(box(px - UHW - 1.0, FACE - HORN_L, px + UHW + 1.0, FACE))   # the skirt round the port
        ribs = slab(rib_plan, zw, 0.0) - hole
        usb_rep['%.4g' % px] = {'opening_w': round(2 * UHW, 2), 'opening_h': round(2 * (up['r'] + up['clr']), 2),
                                'opening_z': [round(hb[2], 2), round(hb[5], 2)], 'cradle_floor_z': round(hb[2], 2),
                                'rib_volume_mm3': round(ribs.volume(), 2), 'rib_plan_bounds': [round(v, 2) for v in rib_plan.bounds], 'cradle_plan_mm2': round(plan.area, 1)}

    skirt = slab(skirt_plan, zw, 0.0)
    for h in holes_usb:
        skirt = skirt - h
    # the waterfall wall (2026-12-13, the user's design): the skirt carries on down to the bottom face, round all but the
    # open zones
    skirt = skirt + slab(wall_plan, Z_BOT, zw + 0.01)
    wall_rep = {'min_w_mm': skirt_w[0], 'z': [Z_BOT, 0.0], 'fit_clr_mm': FIT_CLR, 'bottom_recess_mm': BOT_RECESS,
                'tongue_gap_mm': TONGUE_GAP, 'length_mm': round(sum(q.exterior.length for q in polys(wall_plan)) / 2, 1),
                'to_parts_mm': round(wall_plan.distance(body), 2)}
    wall_rep['share_of_perimeter'] = round(wall_rep['length_mm'] / plate.exterior.length, 2)
    top = top + skirt
    for h in holes_usb:
        top = top - h

    # ---- power switch cap (SW101): pocket + window in the bottom part, the cap itself a separate part
    lev_x0, lev_x1 = SWX + LEVER_X - LEVER_W / 2, SWX + LEVER_X + LEVER_W / 2     # the lever at one position (C&K)
    lev_z0, lev_z1 = zw - LEVER_Z[1], zw - LEVER_Z[0]
    body_y, tip_y = SWY + LEVER_Y[0], SWY + LEVER_Y[1]
    half = CAP_W / 2 + CAP_TRAVEL + CAP_CLR                                       # pocket / window half-width
    assert LEVER_X + CAP_W / 2 + CAP_CLR <= half, 'cap hits its pocket at a switch position'
    y_back, y_lip = body_y + CAP_BACK, FACE - CAP_LIP
    box3 = lambda x0, x1, y0, y1, z0, z1: m3.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))
    pocket = box3(SWX - half, SWX + half, body_y - 0.1, y_lip, CAP_POCKET_Z0, zw + 0.01)
    window = box3(SWX - half, SWX + half, y_lip - 0.01, FACE + 1.0, CAP_WINDOW_Z0, zw + 0.01)
    bot = bot - pocket - window
    cx = SWX + LEVER_X                                                             # cap centred on the lever (assembled view)
    flange = box3(cx - CAP_W / 2, cx + CAP_W / 2, y_back, y_lip - CAP_CLR, CAP_FLANGE_Z0, CAP_TOP)
    knob = box3(cx - CAP_W / 2, cx + CAP_W / 2, y_lip - CAP_CLR - 0.01, FACE + CAP_PROUD, CAP_KNOB_Z0, CAP_TOP)
    fork = box3(cx - LEVER_W / 2 - CAP_FORK_CLR, cx + LEVER_W / 2 + CAP_FORK_CLR, y_back - 0.01, tip_y + CAP_TIP_CLR,
                lev_z0 - PCB_TOL - CAP_CLR - 0.04, CAP_TOP + 0.01)        # U-notch, open towards the PCB
    cap = flange + knob - fork
    yc = FACE + CAP_PROUD + DIMPLE_R - DIMPLE_D
    for dx in DIMPLE_X:
        for z in DIMPLE_Z:
            cap = cap - m3.Manifold.sphere(DIMPLE_R, SEG).translate((cx + dx, yc, z))
    for dz in (-PCB_TOL, 0.0, PCB_TOL):                                            # thick / nominal / thin board
        lever = box3(lev_x0, lev_x1, body_y, tip_y, lev_z0 + dz, lev_z1 + dz)
        assert (cap ^ lever).volume() < 1e-6, ('cap hits the lever', dz)
        assert lev_z1 + dz > lev_z0 - PCB_TOL - CAP_CLR - 0.04 + 0.5, 'lever not in the notch'
    assert CAP_TOP <= zw - PCB_TOL - 0.15, 'cap top under a thick board'
    assert (cap ^ bot).volume() < 1e-6, 'cap hits the bottom part'
    assert (cap ^ top).volume() < 1e-6, 'cap hits the top part'
    assert CAP_KNOB_Z0 - CAP_WINDOW_Z0 >= CAP_CLR - 1e-9 and CAP_FLANGE_Z0 < CAP_WINDOW_Z0 and CAP_FLANGE_Z0 - CAP_POCKET_Z0 >= CAP_CLR - 1e-9
    assert y_back - body_y >= 0.2 and tip_y + CAP_TIP_CLR < FACE + CAP_PROUD - DIMPLE_D - 0.3 + 1e-9, 'cap: body gap / fork depth'
    cap_rep = {'w': CAP_W, 'knob_h': round(CAP_TOP - CAP_KNOB_Z0, 2), 'depth_y': round(FACE + CAP_PROUD - y_back, 2),
               'proud_mm': CAP_PROUD, 'travel_each_side_mm': round(half - CAP_CLR - CAP_W / 2, 2), 'lever_positions_mm': [-LEVER_X, LEVER_X], 'lever_w_mm': LEVER_W,
               'fork': [round(LEVER_W + 2 * CAP_FORK_CLR, 2), round(CAP_TOP - (lev_z0 - PCB_TOL - CAP_CLR - 0.04), 2), round(tip_y + CAP_TIP_CLR - y_back, 2)], 'fork_floor_z': round(lev_z0 - PCB_TOL - CAP_CLR - 0.04, 2),
               'window_z': [CAP_WINDOW_Z0, zw], 'lip_z_top': CAP_WINDOW_Z0, 'volume_mm3': round(cap.volume(), 2), 'genus': cap.genus()}
    # print orientation: knob face up (z' = y), the fork slot opening on the bed
    cap_p = cap.translate((-cx, -y_back, 0)).rotate((90, 0, 0))
    cb = cap_p.bounding_box(); cap_p = cap_p.translate((0, -(cb[1] + cb[4]) / 2, -cb[2]))

    # ---- checks
    rep = {'top_volume_mm3': round(top.volume(), 1), 'bottom_volume_mm3': round(bot.volume(), 1),
           'top_bbox': [round(v, 3) for v in top.bounding_box()], 'bottom_bbox': [round(v, 3) for v in bot.bounding_box()],
           'top_genus': top.genus(), 'bottom_genus': bot.genus(),
           'upper_on_plate_mm2': round(upper.difference(top_plate).area, 4), 'walls_on_floor_mm2': round(walls.difference(inner).area, 4),
           'walls_area': round(walls.area, 1), 'upper_area': round(upper.area, 1),
           'boss_wall_mm': boss_wall, 'magnets': {'size': [MAG_L, MAG_T, MAG_H], 'at': MAGNETS, 'pole_face_behind_split_mm': sorted(set(mag_back.values())), 'slot_floor_mm': MAG_FLOOR, 'magnet_top_z': round(mag_z + MAG_H + MAG_GLUE, 2)}, 'nut_rot_deg': nut_rot, 'nut_to_bottom_part_edge_mm': nut_edge,
           'deep_on_floor_mm2': round(floor_deep.difference(floor_full).area, 4),
           'battery_height_mm': round(Z_PLATE - zb, 2), 'battery_floor_mm': BATT_FLOOR, 'module_floor_mm': FLOOR, 'module_pocket_mm2': round(modp.area, 1), 'module_clearance_worst_mm': round(mod_clr, 2),
           'module_clearance_nominal_mm': round(zw - zf - 2.4 - SOLDER_T, 2), 'overall_mm': round(Z_TOP - Z_BOT, 2),
           'floor_deep_mm': FLOOR, 'floor_shallow_mm': round(zs - ZB, 2),
           'screw': ('M2 x %d countersunk from below, tip %.1f' % (SCREW_L, ZB + SCREW_L)) if FASTENER == 'top_insert' else 'M2.5 x %d countersunk, tip %.1f' % (SCREW_L, Z_TOP - SCREW_L), 'fastener': FASTENER, 'usb': usb_rep,
           'skirt': {'volume_mm3': round(skirt.volume(), 1), 'min_w_mm': skirt_w, 'clr': [PCB_CLR, PCB_CLR_USB]}, 'wall': wall_rep, 'stab_wire_cover': stab_rep, 'switch_cap': cap_rep,
           'pcb_support_mm2': round(walls_pcb.area, 1),
           'grid': {'rib_w_mm': RIB_W, 'rib_clr_mm': RIB_CLR, 'rows': len(rows), 'cross_ribs_y': hy, 'rib_area_kept': rib_kept,
                    'ribs_mm2': round(grid_ribs.area, 1)}}
    if FASTENER == 'nut':
        nut0 = ZB + NUT_RECESS - NUT_T
        rep['nut_z'] = [round(nut0, 2), round(nut0 + NUT_T, 2)]
        rep['thread_engaged_mm'] = round(min(nut0 + NUT_T, -PCB_T) - max(Z_TOP - SCREW_L, nut0), 2)
    elif FASTENER == 'top_insert':
        rep['thread_engaged_mm'] = [round(min(tip + d, ti_top) - ti_bot, 2) for d in (-0.16, 0.0, 0.16)]   # thick / nominal / thin board
        rep['top_insert'] = ti_rep
    else:
        rep['thread_engaged_mm'] = round(zw - max(Z_TOP - SCREW_L, zc), 2)
        assert Z_TOP - SCREW_L > ZB, 'screw tip out of the bottom face'
    # print orientation: top part turned face down by a 180 deg rotation about x ((x, y, z) -> (x, -y, Z_TOP - z)),
    # bottom part as it sits (z -> z - ZB).  Never mirror: until 2026-12-11 this was mirror((0, 0, 1)), which
    # printed the top parts as mirror images.
    top_p = top.rotate((180, 0, 0)).translate((0, 0, Z_TOP))
    bot_p = bot.translate((0, 0, -ZB))
    for nm, man in (('top', top), ('bottom', bot), ('switch-cap', cap)):   # case frame, as assembled (SolidCraft, renders)
        write_stl(man, os.path.join(OUT, 'split-tkl-case-%s-%s.stl' % (nm, side)))
    if fast_vis is not None:                            # not printed: the screws and inserts for the assembly
        write_stl(fast_vis, os.path.join(OUT, 'split-tkl-case-fasteners-%s.stl' % side))
    tri, n = write_stl(cap_p, os.path.join(OUT, 'split-tkl-print-switch-cap.stl'))   # the same part on both halves
    rep['switch_cap']['overhang_mm2'] = round(overhangs(tri, n)[0], 3)
    for nm, man in (('top', top_p), ('bottom', bot_p)):
        tri, n = write_stl(man, os.path.join(OUT, 'split-tkl-print-%s-%s.stl' % (nm, side)))
        area, where, a = overhangs(tri, n)
        rep[nm + '_overhang_mm2'] = round(area, 2)
        rep[nm + '_overhang_z'] = sorted(set(round(float(z), 2) for z in where[:, 2])) if len(where) else []
        rep[nm + '_triangles'] = len(tri)
    report[side] = rep
    print(side, json.dumps(rep))

    # ---- previews: the two parts' layers, 5 px/mm
    from PIL import Image, ImageDraw
    S = 5.0
    x0, y0, x1, y1 = plate.bounds
    W, H = int((x1 - x0) * S) + 20, int((y1 - y0) * S) + 20
    T = lambda pts: [((px - x0) * S + 10, (y1 - py) * S + 10) for px, py in pts]

    def mask(g):                                        # each polygon on its own, so islands in holes stay
        out = Image.new('1', (W, H), 0)
        for p in polys(g):
            one = Image.new('1', (W, H), 0); d1 = ImageDraw.Draw(one)
            d1.polygon(T(p.exterior.coords), fill=1)
            for h in p.interiors:
                d1.polygon(T(h.coords), fill=0)
            out.paste(1, mask=one)
        return out
    for nm, layers in (('top', [(top_plate, (205, 215, 230)), (upper, (90, 120, 170)), (wall_plan, (40, 60, 110)), (wire_cover, (230, 140, 40))]),
                       ('bottom', [(inner.difference(reset), (215, 225, 205)), (floor_deep, (170, 195, 150)), (walls, (90, 130, 70))])):
        im = Image.new('RGB', (W, H), 'white')
        for g, c in layers:                             # later layers drawn over earlier ones
            im.paste(c, mask=mask(g))
        dr = ImageDraw.Draw(im)
        for x, y in holes.values():
            dr.ellipse(T([(x - 1.55, y + 1.55), (x + 1.55, y - 1.55)]), outline=(200, 0, 0), width=2)
        im.save(os.path.join(OUT, 'preview-%s-%s.png' % (nm, side)))

json.dump({'parts': report, 'params': {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float, str))}},
          open(os.path.join(OUT, 'print.json'), 'w'), indent=1)
