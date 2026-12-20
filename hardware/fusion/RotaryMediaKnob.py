# Rotary Media Knob - slim ergonomic enclosure + wiring diagram
# Parts: ESP32-C3 Super Mini, HW-040 (KY-040) encoder, 220mAh LiPo (~35x12x4.2),
#        TP4056 Type-C w/ protection (~28x17), SS12D00 slide switch, 6x6 tact switch, 3x 3mm LEDs
# World axes: X = left/right, Y = front(-)/back(+), Z = up. Units in mm (converted to cm).
import adsk.core, adsk.fusion, traceback, math, os

LOG = []
def log(msg):
    LOG.append(str(msg))

def P(x, y, z=0.0):
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)

def V(mm):
    return adsk.core.ValueInput.createByReal(mm / 10.0)

NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation

# ---------------- dimensions ----------------
WALL = 2.0
IX0, IX1, IY0, IY1, IR = -26.0, 26.0, -32.0, 40.0, 8.0      # interior
OX0, OX1, OY0, OY1, OR = IX0 - WALL, IX1 + WALL, IY0 - WALL, IY1 + WALL, IR + WALL
H = 13.5           # body height
LID_IN = H - WALL  # 11.5 underside of lid
PLATE = 1.6        # base plate thickness
KX, KY = 0.0, -14.5  # knob / encoder shaft centre
ENC_BODY = 6.5
ENC_PCB_TOP = LID_IN - ENC_BODY   # 5.0
BTN = (-5.5, 12.0)
LEDS = [(4.0, 12.0), (8.0, 12.0), (12.0, 12.0)]
BOSSES = [(-21.0, -27.0), (18.0, -28.5), (-23.0, 14.0), (21.0, 20.0)]
ESP = (-21.0, 16.5, -3.0, 39.0)      # x0,y0,x1,y1 board (USB to y 39.8)
TP = (-1.0, 11.8, 16.0, 39.8)
BAT = (12.0, -25.0, 24.0, 10.0)
ENC_PCB = (-9.25, -30.0, 9.25, -4.0)
SW = (-26.0, 1.7, -22.4, 10.3)


class Builder:
    def __init__(self, design):
        self.design = design
        self.root = design.rootComponent

    def new_comp(self, name):
        occ = self.root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        occ.component.name = name
        return occ.component

    def sketch(self, comp, plane=None, name=None):
        sk = comp.sketches.add(plane or comp.xYConstructionPlane)
        if name:
            sk.name = name
        return sk

    @staticmethod
    def sp(sk, x, y, z=0.0):
        return sk.modelToSketchSpace(P(x, y, z))

    def line(self, sk, a, b):
        return sk.sketchCurves.sketchLines.addByTwoPoints(self.sp(sk, *a), self.sp(sk, *b))

    def circle(self, sk, x, y, d, z=0.0):
        return sk.sketchCurves.sketchCircles.addByCenterRadius(self.sp(sk, x, y, z), d / 20.0)

    def rect(self, sk, x0, y0, x1, y1, z=0.0):
        pts = [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]
        lines = sk.sketchCurves.sketchLines
        sp = [self.sp(sk, *p) for p in pts]
        l0 = lines.addByTwoPoints(sp[0], sp[1])
        l1 = lines.addByTwoPoints(l0.endSketchPoint, sp[2])
        l2 = lines.addByTwoPoints(l1.endSketchPoint, sp[3])
        lines.addByTwoPoints(l2.endSketchPoint, l0.startSketchPoint)

    def rrect(self, sk, x0, y0, x1, y1, r):
        """rounded rectangle on an XY-parallel sketch (z=0)."""
        L = sk.sketchCurves.sketchLines
        A = sk.sketchCurves.sketchArcs
        q = math.pi / 2
        b = L.addByTwoPoints(self.sp(sk, x0 + r, y0), self.sp(sk, x1 - r, y0))
        a1 = A.addByCenterStartSweep(self.sp(sk, x1 - r, y0 + r), b.endSketchPoint.geometry, q)
        rt = L.addByTwoPoints(a1.endSketchPoint, self.sp(sk, x1, y1 - r))
        a2 = A.addByCenterStartSweep(self.sp(sk, x1 - r, y1 - r), rt.endSketchPoint.geometry, q)
        tp = L.addByTwoPoints(a2.endSketchPoint, self.sp(sk, x0 + r, y1))
        a3 = A.addByCenterStartSweep(self.sp(sk, x0 + r, y1 - r), tp.endSketchPoint.geometry, q)
        lf = L.addByTwoPoints(a3.endSketchPoint, self.sp(sk, x0, y0 + r))
        A.addByCenterStartSweep(self.sp(sk, x0 + r, y0 + r), lf.endSketchPoint.geometry, q)

    def slot(self, sk, cx, cy, cz, length, width, axis):
        """stadium slot in a vertical wall plane. axis: 'x' (slot along X, plane XZ) or 'y' (plane YZ)."""
        r = width / 2.0
        h = length / 2.0 - r
        L = sk.sketchCurves.sketchLines
        A = sk.sketchCurves.sketchArcs
        def W(u, v):
            return (cx + u, cy, cz + v) if axis == 'x' else (cx, cy + u, cz + v)
        l1 = L.addByTwoPoints(self.sp(sk, *W(-h, -r)), self.sp(sk, *W(h, -r)))
        a1 = A.addByThreePoints(l1.endSketchPoint.geometry, self.sp(sk, *W(h + r, 0)), self.sp(sk, *W(h, r)))
        l2 = L.addByTwoPoints(self.sp(sk, *W(h, r)), self.sp(sk, *W(-h, r)))
        A.addByThreePoints(self.sp(sk, *W(-h, r)), self.sp(sk, *W(-h - r, 0)), self.sp(sk, *W(-h, -r)))

    def extrude(self, comp, profs, z0, dist, op, bodies=None, name=None):
        ext = comp.features.extrudeFeatures
        coll = adsk.core.ObjectCollection.create()
        if isinstance(profs, (list, tuple)):
            for p in profs:
                coll.add(p)
        else:
            coll.add(profs)
        inp = ext.createInput(coll, op)
        inp.setDistanceExtent(False, V(dist))
        if abs(z0) > 1e-9:
            inp.startExtent = adsk.fusion.OffsetStartDefinition.create(V(z0))
        if bodies:
            inp.participantBodies = bodies
        f = ext.add(inp)
        if name:
            f.name = name
        return f

    def extrude_sym(self, comp, profs, total, op, bodies=None):
        ext = comp.features.extrudeFeatures
        coll = adsk.core.ObjectCollection.create()
        for p in profs:
            coll.add(p)
        inp = ext.createInput(coll, op)
        inp.setSymmetricExtent(V(total), True)
        if bodies:
            inp.participantBodies = bodies
        return ext.add(inp)

    def offset_plane(self, comp, base, dist_mm, check):
        planes = comp.constructionPlanes
        inp = planes.createInput()
        inp.setByOffset(base, V(dist_mm))
        pl = planes.add(inp)
        if not check(pl.geometry.origin):
            pl.deleteMe()
            inp = planes.createInput()
            inp.setByOffset(base, V(-dist_mm))
            pl = planes.add(inp)
        return pl

    def fillet(self, comp, edges, r):
        fil = comp.features.filletFeatures
        coll = adsk.core.ObjectCollection.create()
        for e in edges:
            coll.add(e)
        inp = fil.createInput()
        try:
            inp.edgeSetInputs.addConstantRadiusEdgeSet(coll, V(r), True)
        except Exception:
            inp.addConstantRadiusEdgeSet(coll, V(r), True)
        return fil.add(inp)

    def chamfer(self, comp, edges, d):
        ch = comp.features.chamferFeatures
        coll = adsk.core.ObjectCollection.create()
        for e in edges:
            coll.add(e)
        try:
            inp = ch.createInput2()
            inp.chamferEdgeSets.addEqualDistanceChamferEdgeSet(coll, V(d), True)
        except Exception:
            inp = ch.createInput(coll, True)
            inp.setToEqualDistance(V(d))
        return ch.add(inp)


def profiles_containing(sk, pts_mm):
    """return profiles whose bounding box contains given world XY points (z of sketch)."""
    out = []
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        bb = pr.boundingBox
        for (x, y) in pts_mm:
            if bb.minPoint.x - 1e-4 <= x / 10 <= bb.maxPoint.x + 1e-4 and bb.minPoint.y - 1e-4 <= y / 10 <= bb.maxPoint.y + 1e-4:
                out.append(pr)
                break
    return out


def smallest_profiles(sk, n):
    prs = [sk.profiles.item(i) for i in range(sk.profiles.count)]
    prs.sort(key=lambda p: p.areaProperties().area)
    return prs[:n]


def all_profiles(sk):
    return [sk.profiles.item(i) for i in range(sk.profiles.count)]


def largest_profile(sk):
    prs = all_profiles(sk)
    prs.sort(key=lambda p: -p.areaProperties().area)
    return prs[0]


def ring_profiles(sk):
    """for sketches made of outer+inner rectangles: return the ring profiles (not the inner islands)."""
    prs = all_profiles(sk)
    out = []
    for p in prs:
        if p.profileLoops.count > 1:
            out.append(p)
    return out


def bodies_coll(*bodies):
    return [b for b in bodies]


def step(name, fn):
    try:
        r = fn()
        log('OK   ' + name)
        return r
    except Exception:
        log('FAIL ' + name + '\n' + traceback.format_exc())
        return None


def build(app):
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.ParametricDesignType
    try:
        doc.name = 'Rotary Media Knob'
    except Exception:
        pass
    B = Builder(design)
    root = design.rootComponent
    S = {}

    # ===================== TOP COVER =====================
    cover = B.new_comp('Top Cover')
    S['cover'] = cover

    def body():
        sk = B.sketch(cover, name='Outline')
        B.rrect(sk, OX0, OY0, OX1, OY1, OR)
        f = B.extrude(cover, largest_profile(sk), 0, H, NEW, name='Body')
        b = f.bodies.item(0)
        b.name = 'Top Cover'
        S['cover_body'] = b
        top = [f.endFaces.item(0).edges.item(i) for i in range(f.endFaces.item(0).edges.count)]
        B.fillet(cover, top, 5.0)
    step('cover body + fillets', body)

    def shell():
        b = S['cover_body']
        bot = None
        for i in range(b.faces.count):
            fc = b.faces.item(i)
            g = fc.geometry
            if isinstance(g, adsk.core.Plane) and abs(abs(g.normal.z) - 1) < 1e-6 and abs(fc.pointOnFace.z) < 1e-6:
                bot = fc
        coll = adsk.core.ObjectCollection.create()
        coll.add(bot)
        sh = cover.features.shellFeatures
        inp = sh.createInput(coll, False)
        inp.insideThickness = V(WALL)
        sh.add(inp)
    step('cover shell', shell)

    def bottom_round():
        b = S['cover_body']
        for i in range(b.faces.count):
            fc = b.faces.item(i)
            g = fc.geometry
            if isinstance(g, adsk.core.Plane) and abs(abs(g.normal.z) - 1) < 1e-6 and abs(fc.pointOnFace.z) < 1e-6:
                for j in range(fc.loops.count):
                    lp = fc.loops.item(j)
                    if lp.isOuter:
                        B.fillet(cover, [lp.edges.item(k) for k in range(lp.edges.count)], 0.8)
                        return
    step('cover bottom round', bottom_round)

    def lid_holes():
        sk = B.sketch(cover, name='Lid holes')
        B.circle(sk, KX, KY, 7.4)          # encoder M7 bushing
        B.circle(sk, BTN[0], BTN[1], 8.0)  # device-switch button stem
        for (x, y) in LEDS:
            B.circle(sk, x, y, 3.2)        # 3mm LEDs
        B.extrude(cover, all_profiles(sk), LID_IN - 1, 5, CUT, [S['cover_body']], name='Lid holes')
        sk3 = B.sketch(cover, name='Button recess')
        B.circle(sk3, BTN[0], BTN[1], 12.0)
        B.extrude(cover, all_profiles(sk3), H - 0.8, 2, CUT, [S['cover_body']], name='Button recess')
    step('lid holes', lid_holes)

    def bosses():
        sk = B.sketch(cover, name='Bosses')
        for (x, y) in BOSSES:
            B.circle(sk, x, y, 5.6)
        B.extrude(cover, all_profiles(sk), PLATE, LID_IN - PLATE + 0.5, JOIN, [S['cover_body']], name='Screw bosses')
        sk2 = B.sketch(cover, name='Boss holes')
        for (x, y) in BOSSES:
            B.circle(sk2, x, y, 1.7)   # M2 self-tapping
        B.extrude(cover, all_profiles(sk2), PLATE, 8, CUT, [S['cover_body']], name='Boss holes')
    step('screw bosses', bosses)

    def back_ports():
        pl = B.offset_plane(cover, cover.xZConstructionPlane, OY1, lambda o: o.y > 0)
        pl.name = 'Back wall'
        esp_cx = (ESP[0] + ESP[2]) / 2
        tp_cx = (TP[0] + TP[2]) / 2
        # through slots
        sk = B.sketch(cover, pl, 'USB-C slots')
        B.slot(sk, esp_cx, OY1, 4.2, 10.0, 4.4, 'x')
        B.slot(sk, tp_cx, OY1, 4.8, 10.0, 4.4, 'x')
        B.extrude_sym(cover, all_profiles(sk), 8, CUT, [S['cover_body']])
        # plug overmold recesses (1.2 deep from outside)
        sk2 = B.sketch(cover, pl, 'USB-C recesses')
        B.slot(sk2, esp_cx, OY1, 4.2, 13.0, 7.0, 'x')
        B.slot(sk2, tp_cx, OY1, 4.8, 13.0, 7.0, 'x')
        B.extrude_sym(cover, all_profiles(sk2), 2.4, CUT, [S['cover_body']])
    step('back USB-C ports', back_ports)

    def side_switch():
        pl = B.offset_plane(cover, cover.yZConstructionPlane, OX0, lambda o: o.x < 0)
        pl.name = 'Left wall'
        sk = B.sketch(cover, pl, 'Power switch slot')
        B.slot(sk, OX0, (SW[1] + SW[3]) / 2, 6.5, 5.6, 2.4, 'y')
        B.extrude_sym(cover, all_profiles(sk), 6, CUT, [S['cover_body']])
    step('power switch slot', side_switch)

    # ===================== BASE PLATE =====================
    base = B.new_comp('Base Plate')
    S['base'] = base

    def plate():
        sk = B.sketch(base, name='Plate')
        c = 0.15
        B.rrect(sk, IX0 + c, IY0 + c, IX1 - c, IY1 - c, IR - c)
        f = B.extrude(base, largest_profile(sk), 0, PLATE, NEW, name='Plate')
        b = f.bodies.item(0)
        b.name = 'Base Plate'
        S['plate'] = b
    step('base plate', plate)

    def plate_features():
        pb = S['plate']
        # screw clearance + counterbore from below
        sk = B.sketch(base, name='Plate screws')
        for (x, y) in BOSSES:
            B.circle(sk, x, y, 2.3)
        B.extrude(base, all_profiles(sk), 0, PLATE, CUT, [pb], name='Screw holes')
        sk = B.sketch(base, name='Counterbores')
        for (x, y) in BOSSES:
            B.circle(sk, x, y, 4.2)
        B.extrude(base, all_profiles(sk), 0, 1.0, CUT, [pb], name='Counterbores')
        # rubber feet recesses (8mm dots)
        sk = B.sketch(base, name='Feet')
        for (x, y) in [(-17, -20), (16, -20), (-15, 30), (24, 30)]:
            B.circle(sk, x, y, 8.0)
        B.extrude(base, all_profiles(sk), 0, 0.6, CUT, [pb], name='Feet recesses')
    step('plate holes/feet', plate_features)

    def locators():
        pb = S['plate']
        g, t = 0.3, 1.0
        sk = B.sketch(base, name='Board locators')
        # ESP32: right side bar + partial front bar (clear of screw boss)
        x0, y0, x1, y1 = ESP
        B.rect(sk, x1 + g, y0 - g - t, x1 + g + t, y1 - 4)
        B.rect(sk, -19.0, y0 - g - t, x1 + g, y0 - g)
        # TP4056: U-frame open at the back
        x0, y0, x1, y1 = TP
        B.rect(sk, x0 - g - t, y0 - g - t, x1 + g + t, y0 - g)
        B.rect(sk, x0 - g - t, y0 - g, x0 - g, y1 - 4)
        B.rect(sk, x1 + g, y0 - g, x1 + g + t, y1 - 4)
        # battery: two side bars
        x0, y0, x1, y1 = BAT
        B.rect(sk, x0 - g - t, y0 - g, x0 - g, y1 - 4)
        B.rect(sk, x1 + g, y0 - g, x1 + g + t, y1 - 4)
        B.extrude(base, all_profiles(sk), PLATE, 1.2, JOIN, [pb], name='Board locators')
    step('board locators', locators)

    def supports():
        pb = S['plate']
        sk = B.sketch(base, name='Supports')
        # encoder PCB rails (PCB bottom = 3.4)
        B.rect(sk, ENC_PCB[0] + 0.5, ENC_PCB[1] + 1, ENC_PCB[0] + 2.5, ENC_PCB[3] - 1)
        B.rect(sk, ENC_PCB[2] - 2.5, ENC_PCB[1] + 1, ENC_PCB[2] - 0.5, ENC_PCB[3] - 1)
        B.extrude(base, all_profiles(sk), PLATE, (ENC_PCB_TOP - 1.6) - PLATE, JOIN, [pb], name='Encoder rails')
        # tact switch pedestal (switch top at LID_IN-1 = 10.5, switch height 5)
        sk = B.sketch(base, name='Button pedestal')
        B.rect(sk, BTN[0] - 4, BTN[1] - 4, BTN[0] + 4, BTN[1] + 4)
        B.extrude(base, all_profiles(sk), PLATE, (LID_IN - 1 - 5) - PLATE, JOIN, [pb], name='Button pedestal')
        # slide switch pedestal (body 3.5 tall, lever centred z=6.5)
        sk = B.sketch(base, name='Switch pedestal')
        B.rect(sk, IX0 + 0.3, SW[1] - 1, SW[2], SW[3] + 0.5)
        B.extrude(base, all_profiles(sk), PLATE, 4.75 - PLATE, JOIN, [pb], name='Switch pedestal')
    step('supports', supports)

    # ===================== KNOB =====================
    knob = B.new_comp('Knob')
    KZ0, KZ1, KD = 14.3, 26.3, 30.0

    def knob_body():
        sk = B.sketch(knob, name='Knob')
        B.circle(sk, KX, KY, KD)
        f = B.extrude(knob, all_profiles(sk), KZ0, KZ1 - KZ0, NEW, name='Knob body')
        b = f.bodies.item(0)
        b.name = 'Knob'
        S['knob'] = b
        S['knob_f'] = f
    step('knob body', knob_body)

    def knob_details():
        kb = S['knob']
        # grip grooves
        sk = B.sketch(knob, name='Grip grooves')
        n = 30
        for i in range(n):
            a = 2 * math.pi * i / n
            B.circle(sk, KX + 15.2 * math.cos(a), KY + 15.2 * math.sin(a), 1.8)
        B.extrude(knob, all_profiles(sk), KZ0 + 1.5, 8.0, CUT, [kb], name='Grip grooves')
        # finger dish
        sk = B.sketch(knob, name='Dish')
        B.circle(sk, KX, KY, 23.0)
        B.extrude(knob, all_profiles(sk), KZ1 - 0.6, 1, CUT, [kb], name='Finger dish')
        # indicator dot
        sk = B.sketch(knob, name='Indicator')
        B.circle(sk, KX, KY + 8.0, 1.8)
        B.extrude(knob, all_profiles(sk), KZ1 - 1.4, 2, CUT, [kb], name='Indicator')
        # underside recess for bushing + nut
        sk = B.sketch(knob, name='Underside')
        B.circle(sk, KX, KY, 12.5)
        B.extrude(knob, all_profiles(sk), KZ0, 4.5, CUT, [kb], name='Nut clearance')
    step('knob details', knob_details)

    def knob_dhole():
        kb = S['knob']
        sk = B.sketch(knob, name='D shaft')
        # 6.1mm D-shaft with 4.6mm flat (KY-040 shaft is 6mm D)
        r = 3.05
        flat = 4.6 - r   # flat at +x distance 1.55 from centre
        L = sk.sketchCurves.sketchLines
        A = sk.sketchCurves.sketchArcs
        yy = math.sqrt(r * r - flat * flat)
        l = L.addByTwoPoints(B.sp(sk, KX + flat, KY - yy), B.sp(sk, KX + flat, KY + yy))
        A.addByThreePoints(l.endSketchPoint.geometry, B.sp(sk, KX - r, KY), l.startSketchPoint.geometry)
        B.extrude(knob, all_profiles(sk), KZ0 + 4.0, 7.2, CUT, [kb], name='D shaft hole')
    step('knob D hole', knob_dhole)

    def knob_edges():
        kb = S['knob']
        top_e, bot_e = [], []
        for i in range(kb.edges.count):
            e = kb.edges.item(i)
            g = e.geometry
            if isinstance(g, adsk.core.Circle3D) and abs(g.radius - KD / 20.0) < 1e-4:
                if abs(g.center.z - (KZ1 - 0.0) / 10) < 1e-4:
                    top_e.append(e)
                elif abs(g.center.z - KZ0 / 10) < 1e-4:
                    bot_e.append(e)
        if top_e:
            B.fillet(knob, top_e, 1.5)
        if bot_e:
            B.chamfer(knob, bot_e, 0.6)
    step('knob edge round', knob_edges)

    # button cap
    def button_cap():
        sk = B.sketch(knob, name='Button cap')
        B.circle(sk, BTN[0], BTN[1], 7.6)
        f = B.extrude(knob, all_profiles(sk), LID_IN - 1.0, (H + 0.3) - (LID_IN - 1.0), NEW, name='Button stem')
        b = f.bodies.item(0)
        b.name = 'Button Cap'
        sk2 = B.sketch(knob, name='Button flange')
        B.circle(sk2, BTN[0], BTN[1], 11.0)
        B.extrude(knob, all_profiles(sk2), LID_IN - 1.0, 1.0, JOIN, [b], name='Button flange')
    step('button cap', button_cap)

    # ===================== ELECTRONICS (reference) =====================
    ref = B.new_comp('Electronics Reference')

    def box(name, x0, y0, x1, y1, z0, z1):
        sk = B.sketch(ref, name=name)
        B.rect(sk, x0, y0, x1, y1)
        f = B.extrude(ref, all_profiles(sk), z0, z1 - z0, NEW, name=name)
        f.bodies.item(0).name = name
        return f.bodies.item(0)

    def cyl(name, x, y, d, z0, z1):
        sk = B.sketch(ref, name=name)
        B.circle(sk, x, y, d)
        f = B.extrude(ref, all_profiles(sk), z0, z1 - z0, NEW, name=name)
        f.bodies.item(0).name = name
        return f.bodies.item(0)

    def electronics():
        ex = (ESP[0] + ESP[2]) / 2
        tx = (TP[0] + TP[2]) / 2
        box('ESP32-C3 SuperMini PCB', ESP[0], ESP[1], ESP[2], ESP[3], PLATE, PLATE + 1.0)
        box('ESP32 USB-C', ex - 4.5, ESP[3] - 6.6, ex + 4.5, ESP[3] + 0.8, PLATE + 1.0, PLATE + 4.2)
        box('ESP32-C3 chip', ex - 2.5, ESP[1] + 8, ex + 2.5, ESP[1] + 13, PLATE + 1.0, PLATE + 1.9)
        box('TP4056 PCB', TP[0], TP[1], TP[2], TP[3] - 0.8, PLATE, PLATE + 1.6)
        box('TP4056 USB-C', tx - 4.5, TP[3] - 7.4, tx + 4.5, TP[3], PLATE + 1.6, PLATE + 4.8)
        box('LiPo 220mAh', BAT[0], BAT[1], BAT[2], BAT[3], PLATE, PLATE + 4.2)
        box('HW-040 PCB', ENC_PCB[0], ENC_PCB[1], ENC_PCB[2], ENC_PCB[3], ENC_PCB_TOP - 1.6, ENC_PCB_TOP)
        box('Encoder body', KX - 6.2, KY - 6.7, KX + 6.2, KY + 6.7, ENC_PCB_TOP, ENC_PCB_TOP + ENC_BODY)
        cyl('Encoder bushing M7', KX, KY, 7.0, LID_IN, LID_IN + 7.0)
        cyl('Encoder shaft', KX, KY, 6.0, LID_IN + 7.0, ENC_PCB_TOP + 20.0)
        box('Slide switch SS12D00', SW[0] + 0.2, SW[1], SW[2], SW[3], 4.75, 8.25)
        box('Slide switch lever', OX0 + 0.6, (SW[1] + SW[3]) / 2 - 0.75, SW[0] + 0.2, (SW[1] + SW[3]) / 2 + 0.75, 5.75, 7.25)
        box('Tact switch 6x6', BTN[0] - 3, BTN[1] - 3, BTN[0] + 3, BTN[1] + 3, LID_IN - 6.0, LID_IN - 2.5)
        cyl('Tact plunger', BTN[0], BTN[1], 3.4, LID_IN - 2.5, LID_IN - 1.0)
        for i, (x, y) in enumerate(LEDS):
            cyl('LED%d 3mm' % (i + 1), x, y, 3.0, LID_IN - 4.5, LID_IN + 1.6)
    step('electronics reference', electronics)

    def colors():
        lib = None
        for nm in ['Fusion Appearance Library', 'Fusion 360 Appearance Library']:
            try:
                lib = app.materialLibraries.itemByName(nm)
                if lib:
                    break
            except Exception:
                pass
        if not lib:
            return
        def ap(name):
            try:
                a = lib.appearances.itemByName(name)
                if a:
                    return design.appearances.itemByName(name) or design.appearances.addByCopy(a, name)
            except Exception:
                return None
        cov = ap('Plastic - Matte (Black)') or ap('ABS (Black)')
        knb = ap('Aluminum - Anodized Rough (Blue)') or ap('Plastic - Glossy (Blue)')
        if cov:
            for c in [S['cover'], S['base']]:
                for i in range(c.bRepBodies.count):
                    c.bRepBodies.item(i).appearance = cov
        if knb:
            for i in range(knob.bRepBodies.count):
                knob.bRepBodies.item(i).appearance = knb
        grn = ap('Plastic - Glossy (Green)')
        if grn:
            for i in range(ref.bRepBodies.count):
                ref.bRepBodies.item(i).appearance = grn
    step('appearances', colors)

    # ===================== WIRING DIAGRAM =====================
    wd = B.new_comp('Wiring Diagram')
    step('wiring diagram', lambda: wiring(B, wd))

    try:
        app.activeViewport.fit()
    except Exception:
        pass


def text(sk, s, x, y, h=2.2):
    pt = sk.modelToSketchSpace(P(x, y, 0))
    try:
        inp = sk.sketchTexts.createInput2(s, h / 10.0)
        w = max(1, len(s)) * h * 0.75
        inp.setAsMultiLine(pt, sk.modelToSketchSpace(P(x + w, y + h * 1.6, 0)),
                           adsk.core.HorizontalAlignments.LeftHorizontalAlignment,
                           adsk.core.VerticalAlignments.BottomVerticalAlignment, 0)
        sk.sketchTexts.add(inp)
    except Exception:
        inp = sk.sketchTexts.createInput(s, h / 10.0, pt)
        sk.sketchTexts.add(inp)


def wiring(B, comp):
    ox, oy = 110.0, -40.0     # diagram placed to the right of the model
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = 'Wiring diagram (same net label = connected)'

    def block(title, x, y, w, h, left=(), right=()):
        X, Y = ox + x, oy + y
        B.rect(sk, X, Y, X + w, Y + h)
        text(sk, title, X + 1, Y + h + 1.2, 2.6)
        n = max(len(left), len(right), 1)
        step_ = h / (n + 1)
        for i, (pin, net) in enumerate(left):
            py = Y + h - step_ * (i + 1)
            B.line(sk, (X - 8, py, 0), (X, py, 0))
            text(sk, pin, X + 1, py - 1, 1.8)
            text(sk, net, X - 8 - len(net) * 1.5, py - 1, 1.8)
        for i, (pin, net) in enumerate(right):
            py = Y + h - step_ * (i + 1)
            B.line(sk, (X + w, py, 0), (X + w + 8, py, 0))
            text(sk, pin, X + w - len(pin) * 1.45 - 1, py - 1, 1.8)
            text(sk, net, X + w + 9, py - 1, 1.8)

    text(sk, 'ROTARY MEDIA KNOB - WIRING  (pins with the same NET name are wired together)', ox - 10, oy + 150, 3.0)

    block('LiPo 3.7V 220mAh', 0, 112, 26, 18, right=[('+', 'BAT+'), ('-', 'BAT-')])
    block('TP4056 Type-C (w/ protection)', 0, 72, 30, 28,
          left=[('B+', 'BAT+'), ('B-', 'BAT-')], right=[('OUT+', 'VOUT'), ('OUT-', 'GND')])
    block('Slide switch SS12D00', 0, 46, 30, 14, left=[('1', 'VOUT')], right=[('2 (com)', 'VSYS')])
    block('Battery divider', 0, 6, 30, 28,
          left=[('R1 100k top', 'VSYS'), ('R1/R2 mid', 'VBAT_ADC'), ('R2 100k bot', 'GND')])

    block('ESP32-C3 SuperMini', 75, 20, 36, 100,
          left=[('5V', 'VSYS'), ('GND', 'GND'), ('3V3', '3V3'), ('GPIO0 (ADC)', 'VBAT_ADC'),
                ('GPIO3', 'ENC_CLK'), ('GPIO4', 'ENC_DT'), ('GPIO5', 'ENC_SW'), ('GPIO6', 'BTN_DEV'),
                ('GPIO7', 'LED1'), ('GPIO10', 'LED2'), ('GPIO20', 'LED3')])

    block('HW-040 Rotary Encoder', 150, 92, 34, 30,
          left=[('CLK', 'ENC_CLK'), ('DT', 'ENC_DT'), ('SW', 'ENC_SW'), ('+', '3V3'), ('GND', 'GND')])
    block('Device button 6x6', 150, 66, 34, 14, left=[('pin A', 'BTN_DEV'), ('pin B', 'GND')])
    block('3x LED 3mm + 220R', 150, 14, 34, 40,
          left=[('R3 220 > LED1 A', 'LED1'), ('R4 220 > LED2 A', 'LED2'), ('R5 220 > LED3 A', 'LED3'),
                ('LED cathodes', 'GND')])

    notes = [
        'NOTES:',
        '- Use TP4056 OUT- as system GND (not B-), so the protection IC works.',
        '- Turn the slide switch OFF while the ESP32 USB-C is plugged in for flashing.',
        '- Encoder SW and device button: INPUT_PULLUP. Avoid GPIO2/8/9 (strapping pins).',
        '- Cut/straighten the HW-040 right-angle header and solder wires directly (slim fit).',
    ]
    for i, s in enumerate(notes):
        text(sk, s, ox - 10, oy - 6 - i * 4.0, 2.0)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        build(app)
    except Exception:
        log('FATAL\n' + traceback.format_exc())
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        with open(os.path.join(here, 'build_log.txt'), 'w') as fh:
            fh.write('\n'.join(LOG))
    except Exception:
        pass
