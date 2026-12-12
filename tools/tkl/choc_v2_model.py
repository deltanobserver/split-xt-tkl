"""3D model of the Kailh Choc V2 switch (PG1353), for the KEY_Choc_V2_Body_Plate footprint (2026-12-13).

No downloadable V2 model with a known source was found (searched 2026-12-13: Kailh's sites, the KiCad keyswitch
libraries (V1 only), GrabCAD / MakerWorld (blocked), a Flux.ai project (no source or licence)), so this is modelled
from Kailh's own outline drawing, KHA-PG1353 (CPG135301D03 spec,
https://p.globalsources.com/IMAGES/PDT/SPEC/792/K1189041792.pdf, page 1):
  * housing below the flange 13.95 +/- 0.05 square, 2.20 from the flange's underside to the housing's base;
  * top housing 15.00 square, 3.10 above the flange's underside (5.30 overall from the base);
  * stem 6.40 above the flange's underside, a male MX cross (arms 4.00 x 1.30) on a 5.50 collar;
  * centre post 4.80, 3.30 below the base; two metal pins and a plastic peg, 3.00 below the base, at the footprint's
    pattern (pins (0, 5.9) and (5, 3.8), peg (-5, -5.15), post (0, 0), model frame: y = -footprint y).
  * the latch clips: not dimensioned on the drawing.  One hook on each of the +-x faces (the faces along the LED-pin
    axis, as the plate's clip reliefs assume), CLIP_W wide, standing CLIP_OUT proud of the 13.95 housing at its catch,
    which faces up CLIP_CATCH above the base (just under a 1.2 mm plate), with a lead-in ramp below it; sized like the
    Choc V1 STEP's hooks (14.5 mm across).  A real hook is a sprung tab; here it is solid.
  The flange's and the top housing's outlines and the slots round the clips are simplified.

PRINT version (the user, 2026-12-13): no clips, so a printed switch drops through the printed plate's 14.1 mm cut-out
(rigid printed hooks can't flex through it); otherwise the same.

Model frame (KiCad): z 0 at the PCB's top face = the housing's base, +z up; footprint origin at (0, 0).
    python choc_v2_model.py OUT_DIR        (cadquery) -> SW_Kailh_Choc_V2.step, SW_Kailh_Choc_V2_print.step, .stl"""
import sys, os
import cadquery as cq

OUT = sys.argv[1]
os.makedirs(OUT, exist_ok=True)
HOUSING, BASE_H = 13.95, 2.20            # Kailh: below the flange
FLANGE, FLANGE_T = 15.00, 0.85           # top housing outline at the flange (drawing: the ears 0.85 tall)
TOP_H = 3.10                             # top housing above the flange's underside
TOP_W0, TOP_W1, TOP_STEP = 13.9, 12.3, 0.70   # top housing: straight 13.9 for TOP_STEP over the flange, then tapering
STEM_H, COLLAR_D, COLLAR_H = 6.40, 5.50, 0.5  # stem top above the flange's underside; round collar under the cross
CROSS_L, CROSS_T = 4.00, 1.30
POST_D, POST_L, POST_CH = 4.80, 3.30, 0.5
PIN_L, PIN_W, PIN_T = 3.00, 0.9, 0.4     # metal pins (flat blades)
PEG_D = 1.45                             # plastic peg in the 1.6 mm NPTH
PINS = [(0.0, 5.9), (5.0, 3.8)]
PEG = (-5.0, -5.15)
CLIP_W, CLIP_OUT, CLIP_CATCH, CLIP_RAMP = 5.0, 0.30, 0.95, 0.80


def body(clips):
    z_f = BASE_H
    b = cq.Workplane('XY').rect(HOUSING, HOUSING).extrude(BASE_H).edges('|Z').fillet(0.4)
    fl = cq.Workplane('XY', origin=(0, 0, z_f)).rect(FLANGE, FLANGE).extrude(FLANGE_T).edges('|Z').fillet(0.8)
    st = cq.Workplane('XY', origin=(0, 0, z_f + FLANGE_T)).rect(TOP_W0, TOP_W0).extrude(TOP_STEP - FLANGE_T + 0.8)
    tp = (cq.Workplane('XY', origin=(0, 0, z_f + TOP_STEP + 0.8)).rect(TOP_W0, TOP_W0)
          .workplane(offset=TOP_H - TOP_STEP - 0.8).rect(TOP_W1, TOP_W1).loft())
    s = b.union(fl).union(st).union(tp)
    z_t = z_f + TOP_H
    collar = cq.Workplane('XY', origin=(0, 0, z_t)).circle(COLLAR_D / 2).extrude(COLLAR_H)
    cross = (cq.Workplane('XY', origin=(0, 0, z_t + COLLAR_H)).rect(CROSS_L, CROSS_T).extrude(z_f + STEM_H - z_t - COLLAR_H)
             .union(cq.Workplane('XY', origin=(0, 0, z_t + COLLAR_H)).rect(CROSS_T, CROSS_L).extrude(z_f + STEM_H - z_t - COLLAR_H)))
    s = s.union(collar).union(cross)
    post = cq.Workplane('XY').circle(POST_D / 2).extrude(-POST_L).faces('<Z').chamfer(POST_CH)
    peg = cq.Workplane('XY').center(*PEG).circle(PEG_D / 2).extrude(-PIN_L).faces('<Z').chamfer(0.3)
    s = s.union(post).union(peg)
    if clips:
        for sx in (-1, 1):
            # a hook on the +-x face: lead-in ramp from the face at z CLIP_CATCH - CLIP_RAMP out to CLIP_OUT at the catch
            x0 = sx * HOUSING / 2
            prof = (cq.Workplane('XZ').polyline([(x0 - sx * 0.2, CLIP_CATCH - CLIP_RAMP), (x0, CLIP_CATCH - CLIP_RAMP),
                                                 (x0 + sx * CLIP_OUT, CLIP_CATCH), (x0 - sx * 0.2, CLIP_CATCH)]).close()
                    .extrude(CLIP_W / 2, both=True))
            s = s.union(prof)
    pins = None
    for x, y in PINS:
        p = cq.Workplane('XY').center(x, y).rect(PIN_W, PIN_T).extrude(-PIN_L)
        pins = p if pins is None else pins.union(p)
    return s, pins


for name, clips in (('SW_Kailh_Choc_V2', True), ('SW_Kailh_Choc_V2_print', False)):
    s, pins = body(clips)
    asm = cq.Assembly(name=name)
    asm.add(s, name='housing', color=cq.Color(0.15, 0.15, 0.17))
    asm.add(pins, name='pins', color=cq.Color(0.80, 0.70, 0.35))
    asm.save(os.path.join(OUT, name + '.step'))
    cq.exporters.export(s.union(pins), os.path.join(OUT, name + '.stl'), tolerance=0.02, angularTolerance=0.2)
    bb = s.union(pins).val().BoundingBox()
    print(name, 'bbox', [round(v, 3) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)],
          'volume', round(s.union(pins).val().Volume(), 1))
