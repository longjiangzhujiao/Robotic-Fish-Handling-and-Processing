"""
Fish gripper v5: SMC MHL2-20D2 / AirTAC HFT20X100 + printed fingers (pin pad + flared half cups)
+ the pneumatic side: real body size, M5 air ports, elbow fittings and tubes, FR5 flange adapter with tube clips.

Units: mm. Axes: X = finger travel, Y = gripper width, Z = up. Z = 0 is the bottom of the finger plate feet.
Run:  python3 model.py   -> writes STL/STEP/SVG into ./out
Edit the numbers in the PARAMETERS block, run again.
"""
import os
import cadquery as cq

# ----------------------------- PARAMETERS ---------------------------------
# Gripper (SMC MHL2-20D2Z, SMC catalog; AirTAC HFT20X100 is the same geometry)
GAP_CLOSED = 162.0      # inner gap between finger plates, closed (E)
GAP_OPEN = 262.0        # inner gap, open (F)
PLATE_W = 65.0          # finger plate width (Y)
PLATE_H = 70.0          # finger plate height (Z), foot included
PLATE_T = 17.0          # upper plate thickness (X)
FOOT_T = 12.5           # foot thickness (X)
FOOT_H = 24.0           # foot height (Z)
BOLT_PITCH = 30.0       # M6 holes, centre to centre (Y)
BOLT_Z = 10.0           # M6 hole height above the foot bottom
BOLT_D = 6.5            # clearance hole for M6
BODY_L = 133.0          # body length (X) = C, SMC MHL2-20D2Z drawing (refs/SMC_MHL2-Z_catalog_EU.pdf p.10)
BODY_W = 65.0           # body width (Y) at the top face
BODY_H = PLATE_H - FOOT_H   # 46, body height
PORT_X = 44.0           # air ports M5x0.8 at x = +-H/2 (H = 88 for 20D2Z), on the -Y side face
PORT_DROP = 11.0        # port centre below the body top face (SMC)
TOP_HOLE_X, TOP_HOLE_Y = 60.0, 26.0   # 4 x M6 depth 12 in the top face: B = 120, 52 (SMC)
TOP_BORE_D = 27.0       # centring recess in the top face, dia 27 H9, 1.5 deep (SMC)

# Pneumatic side (v5): what must stay free around the body
FIT_OUT = 16.0          # elbow fitting centre stands this far off the port face
FIT_D = 11.0            # elbow / speed controller body diameter (SMC AS1201F-M5-06 class)
TUBE_D = 6.0            # air tube outer diameter
KEEP_Y = 25.0           # keep-out depth in front of the port face
KEEP_X = 14.0           # keep-out half width around each port

# Flange adapter: FR5 tool flange (ISO 9409-1-50-4-M6) -> gripper top face
AD_L, AD_W, AD_T = 140.0, 65.0, 15.0
FL_PCD = 50.0           # 4 x M6 on this circle, at 45 deg
FL_BOSS_D, FL_BOSS_H = 31.5, 3.0    # FR5 flange has a dia 31.5 H7 recess 6.2 deep (FAIRINO manual fig. 3.4-13); print 31.3
FL_OD = 63.0
M6_CLEAR, M6_CBORE_D, M6_CBORE_H = 6.6, 11.0, 7.0
CLIP_Y = 24.0           # tube clip ear sticks out this far on the port side
ROD_D = 10.0
ROD_PITCH = 52.0        # guide rod spacing (Y)

# Finger
FIN_W = 72.0   # V11: narrower bar (was 76); two 10 mm ribs leave a 52 mm bay between them. Old value:            # v6d: finger width (Y); ribs at the edges, 56 mm wide pin-cage window between them
FIN_T = 10.0            # bar thickness
ARM_IN = 20.0           # how far the vertical bar sits inboard of the plate face
FIN_DROP = 205.0        # v6c compact: 75% head seats ~182 behind the snout; +12 mm clearance to the gripper body (v6b was 210)
RING_D = 70.0           # v6e: slot width (X) when fully closed: tail wrist passes, tail fin (across X, 118) does not; 70 so the printed fish's rigid pectoral fins (168) pass the floor at full open (170)
SLOT_L = 170.0          # v6e: slot length (Y); the 75 % catfish body behind the head is 145-153 tall and sits ~14 mm off the head axis (MuJoCo fit check), 150 jammed 60 mm above the seat
RING_WALL = 6.0         # v7: guide wall thickness (was 8)
HORN, STOP_T = 6.0, 8.0     # v9: corner horns, 10 mm inward, 6 thick, as high as the guide wall
RAIL_L = 120.0          # v7: rail length along Y (open ends); the closed 70 x 170 stadium cup is gone
RING_FLANGE = 8.0       # v6c: narrower flat flange around the slot
HOOK_UP = 25.0          # cup wall height above the flange
FLARE = 15.0            # funnel flare: with 12 the lip opening (124) seats the head 14 mm deeper and the snout hits the gripper body
HOOK_IN = RING_D / 2 + RING_WALL  # kept for the gap maths: cup inner edge reach
FILLET = 5.0
RIB_D, RIB_W = 10.0, 10.0   # v6 stiffening ribs on the bar outer face (fit inside ARM_IN)
PAD_T = 5.0             # (v2 soft pad, kept for reference)
PAD_LEN = 120.0

# Pin-array pad module (v3), mounted on the bar inner face
PIN_D = 6.0             # nylon rod diameter
PIN_OUT = 15.0          # pin protrusion = travel
PIN_COLS, PIN_ROWS = 4, 5
PIN_PITCH_Y, PIN_PITCH_Z = 10.0, 20.0
CAP_D = 9.0             # TPU round cap on each pin tip
STANDOFF = PIN_OUT      # gap behind the guide block for pin tails
BLOCK_T = 16.0          # guide block thickness
PIN_LEN = BLOCK_T + PIN_OUT   # tail touches the bar when fully pushed back
COMB_T = 3.0            # sliding comb lock plate thickness (sits in a slot in the block)
MOD_W, MOD_H = FIN_W, 110.0
MOD_Z0 = -FIN_DROP + FIN_T + HOOK_UP + 6   # module bottom (pin module is optional in v6)

# v6d pin cage (after Huh et al., RA-L 2026, tml-ucsc.github.io/pinarraygripper): housing sits IN a window of the bar,
# its front face flush with the bar inner face, so the cage covers the whole head (snout to shoulder) without narrowing the gap.
CG_PIN_D = 3.0          # 304 stainless TUBE 3 x 0.5 mm (solid pins would weigh 2x)
CG_PIN_LEN = 65.0       # v6f: housing 14 + travel 45 + 6 retained (user: longer pins; tail-up needs tips 32 apart at full close to clamp the 43 mm peduncle)
CG_OUT = 45.0           # v6f: pin protrusion = travel; tips 32 apart at full close (faces 122), 62 at gap 192, 132 at full open (head 138 pushes free pins back 3 mm)
CG_HOUSE_T = 14.0       # printed housing holding the cast silicone brake (Ecoflex 00-30, channel w4 x h1.5 like the paper)
CG_COLS, CG_ROWS, CG_PITCH = 7, 21, 7.0   # v6f: 147 pins per finger (2 more rows, cage extended down to the funnel top)
CG_W = CG_COLS * CG_PITCH + 7            # 56
CG_H = CG_ROWS * CG_PITCH + 8            # 141
CG_Z0 = -FIN_DROP + FIN_T + HOOK_UP + 5           # v6f: 5 mm above the cup wall top (-165) ... up to -10; the fin base / peduncle sits right above the floor
CG_CAP_D = 4.5          # small rubber cap on each pin tip
CG_FL = 5.0             # screw flange above/below the window, on the bar outer face

# Fish (60 cm, ~2.5 kg). Stations: (x from snout, width, height)
FISH_STATIONS = [
    (0, 10, 12), (35, 45, 55), (110, 92, 100), (230, 82, 115),
    (350, 66, 95), (410, 45, 68), (475, 26, 42), (510, 11, 50), (550, 6, 110),
]
# ---------------------------------------------------------------------------

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts")
os.makedirs(OUT, exist_ok=True)


def finger_plate(sign):
    """One L-shaped finger plate of the gripper; inner face at x = sign*gap/2."""
    upper = cq.Workplane("XY").box(PLATE_T, PLATE_W, PLATE_H - FOOT_H, centered=(True, True, False)) \
        .translate((sign * PLATE_T / 2, 0, FOOT_H))
    foot = cq.Workplane("XY").box(FOOT_T, PLATE_W, FOOT_H, centered=(True, True, False)) \
        .translate((sign * FOOT_T / 2, 0, 0))
    plate = upper.union(foot)
    holes = cq.Workplane("YZ").pushPoints([(-BOLT_PITCH / 2, BOLT_Z), (BOLT_PITCH / 2, BOLT_Z)]) \
        .circle(BOLT_D / 2).extrude(100, both=True)
    return plate.cut(holes)


def gripper_body():
    body = cq.Workplane("XY").box(BODY_L, BODY_W, BODY_H, centered=(True, True, False)) \
        .translate((0, 0, FOOT_H))
    ports = cq.Workplane("XZ").pushPoints([(-PORT_X, PLATE_H - PORT_DROP), (PORT_X, PLATE_H - PORT_DROP)]) \
        .circle(2.1).extrude(8).translate((0, -BODY_W / 2 + 8, 0))
    tops = cq.Workplane("XY").pushPoints([(sx * TOP_HOLE_X, sy * TOP_HOLE_Y) for sx in (-1, 1) for sy in (-1, 1)]) \
        .circle(2.5).extrude(-12).translate((0, 0, PLATE_H))
    bore = cq.Workplane("XY").circle(TOP_BORE_D / 2).extrude(-1.5).translate((0, 0, PLATE_H))
    body = body.cut(ports).cut(tops).cut(bore)
    rods = cq.Workplane("YZ").pushPoints([(-ROD_PITCH / 2, FOOT_H + 23), (ROD_PITCH / 2, FOOT_H + 23)]) \
        .circle(ROD_D / 2).extrude((GAP_OPEN + 2 * PLATE_T) / 2 + 10, both=True)
    return body.union(rods)


def adapter_plate():
    """FR5 flange -> gripper top. Bottom face at z = PLATE_H. Flange bolts come up from below (counterbored,
    put them in before the gripper); gripper bolts go down from the top, outside the flange."""
    z0 = PLATE_H
    p = cq.Workplane("XY").box(AD_L, AD_W, AD_T, centered=(True, True, False))
    ear = cq.Workplane("XY").box(2 * (PORT_X + 12), CLIP_Y, AD_T, centered=(True, False, False)) \
        .translate((0, -AD_W / 2 - CLIP_Y, 0))
    p = p.union(ear)
    try:
        p = p.edges("|Z").fillet(4)
    except Exception:
        pass
    p = p.union(cq.Workplane("XY").circle(FL_BOSS_D / 2).extrude(FL_BOSS_H).translate((0, 0, AD_T)))
    p = p.union(cq.Workplane("XY").circle(TOP_BORE_D / 2 - 0.1).extrude(-1.2))
    import math
    fl = [(FL_PCD / 2 * math.cos(math.radians(a)), FL_PCD / 2 * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
    p = p.cut(cq.Workplane("XY").pushPoints(fl).circle(M6_CLEAR / 2).extrude(AD_T + FL_BOSS_H))
    p = p.cut(cq.Workplane("XY").pushPoints(fl).circle(M6_CBORE_D / 2).extrude(M6_CBORE_H))
    p = p.cut(cq.Workplane("XY").center(FL_PCD / 2, 0).circle(3.0).extrude(AD_T + FL_BOSS_H))       # 6 mm pin
    gh = [(sx * TOP_HOLE_X, sy * TOP_HOLE_Y) for sx in (-1, 1) for sy in (-1, 1)]
    p = p.cut(cq.Workplane("XY").pushPoints(gh).circle(M6_CLEAR / 2).extrude(AD_T))
    # snap-in tube clips above each port
    ty = -BODY_W / 2 - FIT_OUT
    for sx in (-1, 1):
        p = p.cut(cq.Workplane("XY").center(sx * PORT_X, ty).circle(TUBE_D / 2 + 0.2).extrude(AD_T))
        p = p.cut(cq.Workplane("XY").box(TUBE_D - 0.8, CLIP_Y, AD_T, centered=(True, False, False))
                  .translate((sx * PORT_X, -AD_W / 2 - CLIP_Y - 1, 0)))
    return p.translate((0, 0, z0))


def fittings(tube_up=22.0):
    """Two M5 elbow speed controllers + 6 mm tubes going up through the adapter clips (simplified)."""
    zp = PLATE_H - PORT_DROP
    ty = -BODY_W / 2 - FIT_OUT
    fit, tube = None, None
    for sx in (-1, 1):
        stem = cq.Workplane("XZ").center(sx * PORT_X, zp).circle(4).extrude(FIT_OUT + FIT_D / 2).translate((0, -BODY_W / 2, 0))
        elbow = cq.Workplane("XY").center(sx * PORT_X, ty).circle(FIT_D / 2).extrude(20).translate((0, 0, zp - 6))
        f = stem.union(elbow)
        t = cq.Workplane("XY").center(sx * PORT_X, ty).circle(TUBE_D / 2).extrude(PLATE_H + AD_T + tube_up - (zp + 14)) \
            .translate((0, 0, zp + 14))
        fit = f if fit is None else fit.union(f)
        tube = t if tube is None else tube.union(t)
    return {"fit": fit, "tube": tube}


def keepout():
    """Volume that must stay empty for fittings, tubes and a wrench: in front of the port face."""
    k = None
    for sx in (-1, 1):
        b = cq.Workplane("XY").box(2 * KEEP_X, KEEP_Y, PLATE_H - (PLATE_H - PORT_DROP - 12), centered=(True, False, False)) \
            .translate((sx * PORT_X, -BODY_W / 2 - KEEP_Y, PLATE_H - PORT_DROP - 12))
        k = b if k is None else k.union(b)
    return k


def flange_stub():
    return cq.Workplane("XY").circle(FL_OD / 2).extrude(12).union(
        cq.Workplane("XY").circle(38).extrude(70).translate((0, 0, 12))).translate((0, 0, PLATE_H + AD_T))


def finger(sign):
    """J finger with a half-round cup at the bottom. Built for sign=-1 (left), mirrored for right.
    Local frame: plate inner face at x = 0, fish side is +x, gripper centre at x = GAP_CLOSED/2."""
    t = FIN_T
    z_bot = -FIN_DROP
    pts = [
        (0, 0), (0, FOOT_H),                       # flange on the foot face
        (ARM_IN, FOOT_H),                           # v5: bar goes up the full flange height (was a 4 mm neck)
        (ARM_IN, z_bot),                            # bar inner face bottom
        (ARM_IN - t, z_bot),                        # bar outer face bottom
        (ARM_IN - t, FOOT_H - 3 * t),               # bar outer face up to arm bottom
        (t, FOOT_H - 3 * t), (t, 0),                # arm bottom -> flange
    ]
    pts = [p for i, p in enumerate(pts) if i == 0 or p != pts[i - 1]]   # drop duplicate points
    prof = cq.Workplane("XZ").polyline(pts).close().extrude(FIN_W / 2, both=True)
    try:
        prof = prof.edges("|Y").fillet(FILLET)
    except Exception:
        pass
    # v7 open rail (replaces the closed stadium cup): a straight ledge under the fish + a flared guide wall along its inner edge,
    # open at both Y ends so a fish BODY can pass through lengthwise (side grasp) and ~35 % lighter than the cup.
    cx = GAP_CLOSED / 2
    r_in = RING_D / 2
    rail = cq.Workplane("XY").box(cx - r_in - (ARM_IN - t), RAIL_L, t, centered=(False, True, False)).translate((ARM_IN - t, 0, 0))
    xw = cx - r_in
    wall = cq.Workplane("XZ").polyline([(xw, t), (xw - FLARE, t + HOOK_UP), (xw - FLARE - RING_WALL, t + HOOK_UP), (xw - RING_WALL, t)]).close() \
        .extrude(RAIL_L / 2, both=True)
    # v9 corner horns: at both open ends the guide wall turns INWARD by HORN mm (full wall height), like the four corners of the old funnel.
    # They catch the fish behind its widest line so it cannot slide out lengthwise (the 8 mm v8 lips sat below the fish and never touched it).
    for sy in (-1, 1):
        horn = cq.Workplane("XY").box(FLARE + HORN, STOP_T, HOOK_UP, centered=(False, True, False)).translate((xw - FLARE, sy * (RAIL_L / 2 - STOP_T / 2), t))
        wall = wall.union(horn)
    cup = rail.union(wall).translate((0, 0, z_bot))
    try:
        cup = cup.edges("|Z").fillet(2)
    except Exception:
        pass
    holes = cq.Workplane("YZ").pushPoints([(-BOLT_PITCH / 2, BOLT_Z), (BOLT_PITCH / 2, BOLT_Z)]) \
        .circle(BOLT_D / 2).extrude(100, both=True)
    # v6: two ribs on the outer face of the bar (10 x 10, full drop) -> ~4x stiffer against the clamp force
    for yy in (-FIN_W / 2 + RIB_W / 2, FIN_W / 2 - RIB_W / 2):
        rib = cq.Workplane("XY").box(RIB_D, RIB_W, FIN_DROP - 2, centered=(False, True, False)).translate((ARM_IN - t - RIB_D, yy, z_bot + t))
        prof = prof.union(rib)
    cb = cq.Workplane("YZ").pushPoints([(-BOLT_PITCH / 2, BOLT_Z), (BOLT_PITCH / 2, BOLT_Z)]) \
        .circle(M6_CBORE_D / 2).extrude(M6_CBORE_H).translate((ARM_IN - M6_CBORE_H, 0, 0))   # M6 head pockets, inner face
    f = prof.union(cup).cut(holes).cut(cb).cut(bay_windows())   # v6d: window for the cage housing
    if sign > 0:
        f = f.mirror("YZ")
    return f


def pin_cage(sign, push=0.0):
    """Pin-array cage module in the bar window (left finger frame). Front face flush with the bar inner face (x = ARM_IN).
    Returns dict: housing (with brake pocket and screw flanges), pins, caps."""
    xf = ARM_IN                               # front face = bar inner face
    xb = ARM_IN - CG_HOUSE_T                  # rear face, 4 mm proud of the bar outer face
    pts = [((c - (CG_COLS - 1) / 2) * CG_PITCH, CG_Z0 + CG_H / 2 + (r - (CG_ROWS - 1) / 2) * CG_PITCH)
           for c in range(CG_COLS) for r in range(CG_ROWS)]
    house = cq.Workplane("XY").box(CG_HOUSE_T, CG_W, CG_H, centered=(False, True, False)).translate((xb, 0, CG_Z0))
    for zz in (CG_Z0 - CG_FL, CG_Z0 + CG_H):  # flanges above and below the window, outside the bar
        house = house.union(cq.Workplane("XY").box(ARM_IN - FIN_T - xb, CG_W, CG_FL, centered=(False, True, False)).translate((xb, 0, zz)))
    pocket = cq.Workplane("XY").box(6.0, CG_W - 6, CG_H - 6, centered=(False, True, False)).translate((xb + 4, 0, CG_Z0 + 3))
    holes = cq.Workplane("YZ").pushPoints(pts).circle(CG_PIN_D / 2 + 0.3).extrude(200, both=True)
    house = house.cut(pocket).cut(holes)
    barb = cq.Workplane("XZ").center(0, CG_Z0 + CG_H - 8).circle(2.0).extrude(-10).translate((xb + 7, -CG_W / 2, 0))
    pins = cq.Workplane("YZ").pushPoints(pts).circle(CG_PIN_D / 2).extrude(CG_PIN_LEN).translate((xf + CG_OUT - CG_PIN_LEN - push, 0, 0))
    caps = None
    for (y, z) in pts:
        c = cq.Workplane("XY").sphere(CG_CAP_D / 2).translate((xf + CG_OUT - push, y, z))
        caps = c if caps is None else caps.union(c)
    brake = cq.Workplane("XY").box(5.6, CG_W - 6.4, CG_H - 6.4, centered=(False, True, False)).translate((xb + 4.2, 0, CG_Z0 + 3.2))   # cast silicone bladder (pins pass through it; inflating it clamps every pin)
    parts = {"housing": house.union(barb), "pins": pins, "caps": caps, "brake": brake}
    if sign > 0:
        parts = {k: v.mirror("YZ") for k, v in parts.items()}
    return parts


def brake_lines(gap, up=22.0):
    """Air supply of the two pin brakes: 4 mm tube from the barb on each cage housing straight up past the adapter (they join in a Y above
    the gripper and go to the 3/2 valve + precision regulator, 0 / 30 / 60 kPa). Global frame, for fingers at this gap."""
    out = None; zb = CG_Z0 + CG_H - 8; yb = -CG_W / 2 - 12; xb = ARM_IN - CG_HOUSE_T + 7
    for sgn in (-1, 1):
        x = sgn * (gap / 2 - xb)
        elbow = cq.Workplane("XY").sphere(3.2).translate((x, yb, zb))
        stub = cq.Workplane("XZ").center(x, zb).circle(2.0).extrude(12).translate((0, yb + 12, 0))
        riser = cq.Workplane("XY").center(x, yb).circle(2.0).extrude(PLATE_H + AD_T + up - zb).translate((0, 0, zb))
        part = elbow.union(stub).union(riser); out = part if out is None else out.union(part)
    return out


# ------------------------------- V11 modular bays -------------------------------
# Each finger bar has TWO identical windows (bays). Any bay takes a cover, a pin module or a suction module: same 52 x 76 opening,
# same 4 x M3 screw flange on the outside of the bar, same single 4 mm air barb (pressure for the pin brake, vacuum for the cups).
BAY_W, BAY_H = 52.0, 74.0
BAY_Z = (-FIN_DROP + FIN_T + HOOK_UP + 5, -FIN_DROP + FIN_T + HOOK_UP + 5 + BAY_H + 12)   # V13: lower -165..-91, upper -79..-5, 12 mm bridge      # lower bay -165..-89, upper bay -83..-7
PM_N, PM_PITCH, PM_D, PM_LEN, PM_OUT, PM_T = 5, 6.0, 3.0, 50.0, 20.0, 24.0   # pin module = UCSC spec: 5 x 5 steel pins dia 3 x 50, housing 24 thick
SC_D, SC_COLS, SC_ROWS, SC_PITCH, SC_OUT = 20.0, 2, 3, 24.0, 18.0            # suction module: 2 x 3 bellows cups dia 20, 18 mm proud of the face
# V12 tail modules for the LOWER bay (no air, nothing to cast):
#  springpins: staggered 7 x 11 field of spring-loaded pins. Pin = M3 x 50 socket-head screw (the head is the stop and the spring seat),
#              a soft compression spring behind each head, rubber cap on the tip. Pins conform to the fish and return by themselves.
#  pad:        soft silicone-sponge block on a backing plate (simplest possible control).
SP_ROWS, SP_COLS, SP_PX, SP_PZ = 11, 7, 7.0, 6.5          # staggered: odd rows 7 pins, even rows 6 -> 72 pins, field 42 x 65
SP_D, SP_LEN, SP_HEAD_D, SP_HEAD_H = 3.0, 50.0, 5.5, 3.0  # M3 x 50 socket head cap screw (aluminium ~1.1 g, stainless ~3.1 g)
SP_OUT = SP_LEN - FIN_T                                   # 40 mm proud of the bar face: tips 42 apart at full close -> they reach the 43 mm peduncle
SP_TRAVEL, SP_SOLID, SP_POCKET, SP_COVER = 38.0, 10.0, 5.9, 2.0   # travel (head 138 wide pushes the pins back 34), spring solid length, pocket dia, rear cover
SP_CH = SP_TRAVEL + SP_HEAD_H + SP_SOLID                  # spring chamber depth behind the guide plate = 51
PAD_T, PAD_BACK = 30.0, 3.0                               # silicone sponge 30 thick (must squash to ~6 for the head-up grasp), 3 mm backing
SP_RATE, SP_PRELOAD = 0.015, 0.15                        # V13 spring: 0.015 N/mm, 0.15 N at rest, ~0.7 N fully pushed (0.04 N/mm was too stiff in the V12 sim)
# combined module (lower bay): spring pins in the lower 44 mm (tail stem zone), two suction cups above them (head sides)
CB_ROWS, CB_PIN_H, CB_CUP_Z = 6, 44.0, 59.0              # 6 staggered pin rows = 39 pins; spring body 44 high; cup centres 59 above the bay bottom
CONFIGS = {"springpins": ("springpins", "cover"), "suction": ("suction", "cover"), "rails": ("cover", "cover"), "both": ("combo", "cover")}   # (lower bay, upper bay)
AIR_KINDS = ("pins", "suction", "combo")                 # modules that need the 4 mm module line


def cb_points(z0):
    pts = []
    for r in range(CB_ROWS):
        n = SP_COLS if r % 2 == 0 else SP_COLS - 1
        for c in range(n): pts.append(((c - (n - 1) / 2) * SP_PX, z0 + 5.5 + r * SP_PZ))
    return pts


def sp_points(zc):
    pts = []
    for r in range(SP_ROWS):
        n = SP_COLS if r % 2 == 0 else SP_COLS - 1
        for c in range(n): pts.append(((c - (n - 1) / 2) * SP_PX, zc + (r - (SP_ROWS - 1) / 2) * SP_PZ))
    return pts


def bay_windows():
    w = None
    for z0 in BAY_Z:
        b = cq.Workplane("XY").box(FIN_T + 2, BAY_W + 0.6, BAY_H + 0.6, centered=(False, True, False)).translate((ARM_IN - FIN_T - 1, 0, z0 - 0.3))
        w = b if w is None else w.union(b)
    return w


def _flange(z0, t=3.0):      # screw flange on the bar's outer face, 6 mm above and below the window
    return cq.Workplane("XY").box(t, BAY_W, BAY_H + 12, centered=(False, True, False)).translate((ARM_IN - FIN_T - t, 0, z0 - 6))


def _barb(z0, xback):
    return cq.Workplane("XZ").center(0, z0 + BAY_H - 10).circle(2.0).extrude(-10).translate((xback + 4, -BAY_W / 2 + 4, 0))


def bay_module(kind, z0, sign):
    """One bay insert in the LEFT finger frame (front face flush with the bar inner face x = ARM_IN). Returns {part: solid}."""
    plug = cq.Workplane("XY").box(FIN_T, BAY_W, BAY_H, centered=(False, True, False)).translate((ARM_IN - FIN_T, 0, z0))
    zc = z0 + BAY_H / 2
    if kind == "cover":
        # hollow tray: 3 mm skin flush with the bar face, 2 mm walls back to a frame-shaped screw flange (one piece, open at the rear)
        tray = plug.cut(cq.Workplane("XY").box(FIN_T - 3.0, BAY_W - 4, BAY_H - 4, centered=(False, True, False)).translate((ARM_IN - FIN_T, 0, z0 + 2)))
        frame = _flange(z0).cut(cq.Workplane("XY").box(3.0, BAY_W - 4, BAY_H - 4, centered=(False, True, False)).translate((ARM_IN - FIN_T - 3.0, 0, z0 + 2)))
        parts = {"cover": tray.union(frame)}
    elif kind == "pins":
        xb = ARM_IN - PM_T; side = (PM_N - 1) * PM_PITCH + 12
        pts = [((c - (PM_N - 1) / 2) * PM_PITCH, zc + (r - (PM_N - 1) / 2) * PM_PITCH) for c in range(PM_N) for r in range(PM_N)]
        house = plug.union(_flange(z0)).union(cq.Workplane("XY").box(PM_T - FIN_T, side, side, centered=(False, True, True)).translate((xb, 0, zc)))
        house = house.cut(cq.Workplane("YZ").pushPoints(pts).circle(PM_D / 2 + 0.2).extrude(200, both=True)).union(_barb(z0, xb))
        pins = cq.Workplane("YZ").pushPoints(pts).circle(PM_D / 2).extrude(PM_LEN).translate((ARM_IN + PM_OUT - PM_LEN, 0, 0))
        caps = None
        for (y, z) in pts:
            c = cq.Workplane("XY").sphere(2.25).translate((ARM_IN + PM_OUT, y, z)); caps = c if caps is None else caps.union(c)
        brake = cq.Workplane("XY").box(14.0, side - 4, side - 4, centered=(False, True, True)).translate((xb + 3, 0, zc))
        parts = {"pinhousing": house, "pins": pins, "pincaps": caps, "brake": brake}
    elif kind == "springpins":
        pts = sp_points(zc); xr = ARM_IN - FIN_T                       # rear face of the guide plate (= bar outer face)
        front = plug.union(_flange(z0)).cut(cq.Workplane("YZ").pushPoints(pts).circle(SP_D / 2 + 0.2).extrude(200, both=True))
        body = cq.Workplane("XY").box(SP_CH - 3.0, BAY_W, BAY_H, centered=(False, True, False)).translate((xr - SP_CH, 0, z0)) \
            .cut(cq.Workplane("YZ").pushPoints(pts).circle(SP_POCKET / 2).extrude(200, both=True))
        cover = cq.Workplane("XY").box(SP_COVER, BAY_W, BAY_H, centered=(False, True, False)).translate((xr - SP_CH - SP_COVER, 0, z0))
        pins = cq.Workplane("YZ").pushPoints(pts).circle(SP_D / 2).extrude(SP_LEN).translate((xr, 0, 0)) \
            .union(cq.Workplane("YZ").pushPoints(pts).circle(SP_HEAD_D / 2).extrude(SP_HEAD_H).translate((xr - SP_HEAD_H, 0, 0)))
        caps = None
        for (y, z) in pts:
            c = cq.Workplane("XY").sphere(2.6).translate((xr + SP_LEN, y, z)); caps = c if caps is None else caps.union(c)
        parts = {"spfront": front, "spbody": body, "spcover": cover, "pins": pins, "pincaps": caps}
    elif kind == "pad":
        back = plug.union(_flange(z0))
        pad = cq.Workplane("XY").box(PAD_T, BAY_W - 4, BAY_H - 4, centered=(False, True, False)).translate((ARM_IN, 0, z0 + 2))
        try: pad = pad.edges("|Y or |Z").fillet(6)
        except Exception: pass
        parts = {"padback": back, "pad": pad}
    elif kind == "combo":
        pts = cb_points(z0); xr = ARM_IN - FIN_T; xb = xr - 8; cz = z0 + CB_CUP_Z
        front = plug.union(_flange(z0)).cut(cq.Workplane("YZ").pushPoints(pts).circle(SP_D / 2 + 0.2).extrude(200, both=True))
        mani = cq.Workplane("XY").box(8.0, BAY_W - 8, BAY_H - CB_PIN_H - 4, centered=(False, True, False)).translate((xb, 0, z0 + CB_PIN_H + 2)).union(_barb(z0, xb))
        body = cq.Workplane("XY").box(SP_CH - 3.0, BAY_W, CB_PIN_H, centered=(False, True, False)).translate((xr - SP_CH, 0, z0)) \
            .cut(cq.Workplane("YZ").pushPoints(pts).circle(SP_POCKET / 2).extrude(200, both=True))
        cover = cq.Workplane("XY").box(SP_COVER, BAY_W, CB_PIN_H, centered=(False, True, False)).translate((xr - SP_CH - SP_COVER, 0, z0))
        pins = cq.Workplane("YZ").pushPoints(pts).circle(SP_D / 2).extrude(SP_LEN).translate((xr, 0, 0)) \
            .union(cq.Workplane("YZ").pushPoints(pts).circle(SP_HEAD_D / 2).extrude(SP_HEAD_H).translate((xr - SP_HEAD_H, 0, 0)))
        caps = None
        for (y, z) in pts:
            c = cq.Workplane("XY").sphere(2.6).translate((xr + SP_LEN, y, z)); caps = c if caps is None else caps.union(c)
        cups = None
        for y in (-SC_PITCH / 2, SC_PITCH / 2):
            cup = cq.Workplane("YZ").center(y, cz).circle(6).extrude(8).translate((ARM_IN, 0, 0)).union(
                cq.Workplane("YZ").center(y, cz).circle(6).workplane(offset=SC_OUT - 8).circle(SC_D / 2).loft().translate((ARM_IN + 8, 0, 0)))
            cups = cup if cups is None else cups.union(cup)
        parts = {"cbfront": front.union(mani), "spbody": body, "spcover": cover, "pins": pins, "pincaps": caps, "cups": cups}
    else:   # suction
        xb = ARM_IN - FIN_T - 8
        plate = plug.union(_flange(z0)).union(cq.Workplane("XY").box(8.0, BAY_W - 8, BAY_H - 8, centered=(False, True, True)).translate((xb, 0, zc))).union(_barb(z0, xb))
        cups = None
        for c in range(SC_COLS):
            for r in range(SC_ROWS):
                y = (c - (SC_COLS - 1) / 2) * SC_PITCH; z = zc + (r - (SC_ROWS - 1) / 2) * SC_PITCH
                cup = cq.Workplane("YZ").center(y, z).circle(6).extrude(8).translate((ARM_IN, 0, 0)).union(
                    cq.Workplane("YZ").center(y, z).circle(6).workplane(offset=SC_OUT - 8).circle(SC_D / 2).loft().translate((ARM_IN + 8, 0, 0)))
                cups = cup if cups is None else cups.union(cup)
        parts = {"sucplate": plate, "cups": cups}
    if sign > 0:
        parts = {k: v.mirror("YZ") for k, v in parts.items()}
    return parts


def modules(sign, config):
    out = {}
    for i, kind in enumerate(CONFIGS[config]):
        for k, v in bay_module(kind, BAY_Z[i], sign).items(): out[f"{k}{i}"] = v
    return out


def module_lines(gap, config, up=22.0):
    """4 mm air line from every active bay (pins: brake pressure, suction: vacuum) up past the adapter. Global frame."""
    out = None
    for i, kind in enumerate(CONFIGS[config]):
        if kind not in AIR_KINDS: continue                 # spring pins, pad and covers are passive: no line
        xb = (ARM_IN - PM_T if kind == "pins" else ARM_IN - FIN_T - 8) + 4; zb = BAY_Z[i] + BAY_H - 10; yb = -BAY_W / 2 - 8 - 5 * i
        for sgn in (-1, 1):
            x = sgn * (gap / 2 - xb)
            part = cq.Workplane("XY").sphere(3.0).translate((x, yb, zb)).union(cq.Workplane("XZ").center(x, zb).circle(2.0).extrude(-(yb + BAY_W / 2)).translate((0, -BAY_W / 2, 0))) \
                .union(cq.Workplane("XY").center(x, yb).circle(2.0).extrude(PLATE_H + AD_T + up - zb).translate((0, 0, zb)))
            out = part if out is None else out.union(part)
    return out


def assembly_v11(gap, config="rails"):
    a = cq.Assembly(name=f"fish_gripper_v11_{config}")
    a.add(gripper_body(), name="body"); a.add(adapter_plate(), name="adapter"); ft = fittings(); a.add(ft["fit"], name="fittings"); a.add(ft["tube"], name="tubes")
    for sign, nm in ((-1, "L"), (1, "R")):
        loc = cq.Location(cq.Vector(sign * gap / 2, 0, 0)); a.add(finger_plate(sign), name=f"plate_{nm}", loc=loc); a.add(finger(sign), name=f"finger_{nm}", loc=loc)
        for k, v in modules(sign, config).items(): a.add(v, name=f"{k}_{nm}", loc=loc)
    ml = module_lines(gap, config)
    if ml is not None: a.add(ml, name="module_lines")
    return a


def pin_cage_window():
    """Window through the bar for the cage housing."""
    return cq.Workplane("XY").box(FIN_T + 2, CG_W + 0.6, CG_H + 0.6, centered=(False, True, False)).translate((ARM_IN - FIN_T - 1, 0, CG_Z0 - 0.3))


def pad(sign):
    """v6 default: 5 mm TPU pad on the bar inner face, keeps the head from swinging sideways."""
    z0 = -FIN_DROP + FIN_T + HOOK_UP + FLARE + 10
    p = cq.Workplane("XY").box(PAD_T, FIN_W - 4, CG_Z0 - 6 - z0, centered=(True, True, False)) \
        .translate((ARM_IN + PAD_T / 2, 0, z0))
    if sign > 0:
        p = p.mirror("YZ")
    return p


def pin_module(sign, push=0.0):
    """Pin-array pad: standoffs + guide block with comb-lock slot, 30 pins, TPU caps.
    push = how far the pins are pressed back (0..PIN_OUT). Returns dict of solids (left finger frame)."""
    x0 = ARM_IN                       # bar inner face
    xb = x0 + STANDOFF                # guide block rear face
    xf = xb + BLOCK_T                 # guide block front face
    z0 = MOD_Z0
    # standoffs top and bottom, screwed to the bar
    so_h = 12.0
    standoffs = cq.Workplane("XY").box(STANDOFF, MOD_W, so_h, centered=(False, True, False)).translate((x0, 0, z0)) \
        .union(cq.Workplane("XY").box(STANDOFF, MOD_W, so_h, centered=(False, True, False)).translate((x0, 0, z0 + MOD_H - so_h)))
    block = cq.Workplane("XY").box(BLOCK_T, MOD_W, MOD_H, centered=(False, True, False)).translate((xb, 0, z0))
    # pin grid
    pts = [((c - (PIN_COLS - 1) / 2) * PIN_PITCH_Y, z0 + MOD_H / 2 + (r - (PIN_ROWS - 1) / 2) * PIN_PITCH_Z)
           for c in range(PIN_COLS) for r in range(PIN_ROWS)]
    holes = cq.Workplane("YZ").pushPoints(pts).circle(PIN_D / 2 + 0.2).extrude(200, both=True)
    # comb-lock slot through the block (plate slides in Z to pinch the pins)
    slot = cq.Workplane("XY").box(COMB_T + 0.4, MOD_W + 2, MOD_H - 2 * so_h, centered=(False, True, False)) \
        .translate((xb + BLOCK_T / 2 - COMB_T / 2, 0, z0 + so_h))
    housing = standoffs.union(block).cut(holes).cut(slot)
    comb = cq.Workplane("XY").box(COMB_T, MOD_W, MOD_H - 2 * so_h - 2, centered=(False, True, False)) \
        .translate((xb + BLOCK_T / 2 - COMB_T / 2, 0, z0 + so_h + 1))
    comb_slots = cq.Workplane("YZ").pushPoints(pts).slot2D(PIN_D + 3, PIN_D + 0.4, angle=90).extrude(200, both=True)
    comb = comb.cut(comb_slots)
    pins = cq.Workplane("YZ").pushPoints(pts).circle(PIN_D / 2).extrude(PIN_LEN) \
        .translate((xf + PIN_OUT - PIN_LEN - push, 0, 0))
    caps = None
    for (y, z) in pts:
        c = cq.Workplane("XY").sphere(CAP_D / 2).translate((xf + PIN_OUT - push, y, z))
        caps = c if caps is None else caps.union(c)
    parts = {"housing": housing, "comb": comb, "pins": pins, "caps": caps}
    if sign > 0:
        parts = {k: v.mirror("YZ") for k, v in parts.items()}
    return parts


# Suction pad module (baseline), same footprint and mounting as the pin module
CUP_D = 20.0            # bellows cup lip diameter
CUP_COLS, CUP_ROWS = 2, 4
CUP_PITCH_Y, CUP_PITCH_Z = 24.0, 24.0
SUC_PLATE_T = 10.0


def suction_module(sign):
    """Plate with vacuum channels + 8 bellows cups (simplified) + barb fitting. Left finger frame."""
    x0 = ARM_IN
    z0 = MOD_Z0
    plate = cq.Workplane("XY").box(SUC_PLATE_T, MOD_W, MOD_H, centered=(False, True, False)).translate((x0, 0, z0))
    barb = cq.Workplane("XZ").center(0, z0 + MOD_H - 8).circle(3).extrude(-12).translate((x0 + SUC_PLATE_T, 0, 0)) \
        .translate((0, MOD_W / 2 + 12, 0)).rotate((x0, 0, z0), (x0, 0, z0 + 1), 0)
    pts = [((c - (CUP_COLS - 1) / 2) * CUP_PITCH_Y, z0 + MOD_H / 2 + (r - (CUP_ROWS - 1) / 2) * CUP_PITCH_Z)
           for c in range(CUP_COLS) for r in range(CUP_ROWS)]
    cups = None
    for (y, z) in pts:
        body = cq.Workplane("YZ").center(y, z).circle(6).extrude(10).translate((x0 + SUC_PLATE_T, 0, 0))
        lip = (cq.Workplane("YZ").center(y, z).circle(6).workplane(offset=8).circle(CUP_D / 2).loft()
               .translate((x0 + SUC_PLATE_T + 10, 0, 0)))
        c = body.union(lip)
        cups = c if cups is None else cups.union(c)
    # side barb for the vacuum line
    fitting = cq.Workplane("XZ").circle(3).extrude(14).translate((x0 + SUC_PLATE_T / 2, -MOD_W / 2, z0 + MOD_H - 10))
    parts = {"plate": plate.union(fitting), "cups": cups}
    if sign > 0:
        parts = {k: v.mirror("YZ") for k, v in parts.items()}
    return parts


def fish():
    wp = cq.Workplane("YZ")
    for i, (x, w, h) in enumerate(FISH_STATIONS):
        wp = wp.workplane(offset=(x - (FISH_STATIONS[i - 1][0] if i else 0)) if i else x).ellipse(w / 2, h / 2)
    return wp.loft(ruled=False)


def assembly(gap, with_fish=True, fish_pose=None, pin_push=0.0, pad="soft"):
    a = cq.Assembly(name="fish_gripper")
    a.add(gripper_body(), name="body", color=cq.Color(0.75, 0.75, 0.78))
    a.add(adapter_plate(), name="adapter", color=cq.Color(0.95, 0.75, 0.2))
    ft = fittings()
    a.add(ft["fit"], name="fittings", color=cq.Color(0.2, 0.2, 0.2))
    a.add(ft["tube"], name="tubes", color=cq.Color(0.1, 0.5, 0.9))
    a.add(brake_lines(gap), name="brake_lines", color=cq.Color(1.0, 0.5, 0.1))
    for sign, nm in ((-1, "L"), (1, "R")):
        off = (sign * gap / 2, 0, 0)
        a.add(finger_plate(sign), name=f"plate_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.6, 0.6, 0.65))
        a.add(finger(sign), name=f"finger_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.2, 0.45, 0.85))
        if pad == "soft":
            cg = pin_cage(sign, push=pin_push)
            a.add(cg["housing"], name=f"cage_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.35, 0.35, 0.4))
            a.add(cg["pins"], name=f"cagepins_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.9, 0.9, 0.9))
            a.add(cg["caps"], name=f"cagecaps_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.1, 0.1, 0.1))
            a.add(cg["brake"], name=f"brake_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(1.0, 0.5, 0.1))
            continue
        if pad == "suction":
            sm = suction_module(sign)
            a.add(sm["plate"], name=f"sucplate_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.35, 0.35, 0.4))
            a.add(sm["cups"], name=f"cups_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.1, 0.65, 0.55))
            continue
        pm = pin_module(sign, push=pin_push)
        a.add(pm["housing"], name=f"pinhousing_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.35, 0.35, 0.4))
        a.add(pm["comb"], name=f"comb_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.8, 0.6, 0.2))
        a.add(pm["pins"], name=f"pins_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.9, 0.9, 0.9))
        a.add(pm["caps"], name=f"caps_{nm}", loc=cq.Location(cq.Vector(*off)), color=cq.Color(0.1, 0.65, 0.55))
    if with_fish:
        a.add(fish(), name="fish", loc=fish_pose or cq.Location(cq.Vector(0, 0, 0)), color=cq.Color(0.9, 0.5, 0.35))
    return a


def main():
    # Parts
    cq.exporters.export(finger(-1), f"{OUT}/finger_left.stl")
    cq.exporters.export(finger(1), f"{OUT}/finger_right.stl")
    pm = pin_module(-1)
    cq.exporters.export(pm["housing"], f"{OUT}/pin_housing.stl")
    cq.exporters.export(pm["comb"], f"{OUT}/pin_comb_lock.stl")
    cq.exporters.export(cq.Workplane("XY").sphere(CAP_D / 2).cut(cq.Workplane("XY").circle(PIN_D / 2 + 0.1).extrude(CAP_D)), f"{OUT}/pin_cap.stl")
    sm = suction_module(-1)
    cq.exporters.export(sm["plate"], f"{OUT}/suction_plate.stl")
    print(f"pins per pad: {PIN_COLS*PIN_ROWS}, rod {PIN_D} mm x {PIN_LEN} mm, {2*PIN_COLS*PIN_ROWS*PIN_LEN/1000:.1f} m of rod for two pads")
    cq.exporters.export(finger(-1), f"{OUT}/finger_left.step")
    cg = pin_cage(-1)
    cq.exporters.export(cg["housing"], f"{OUT}/pin_cage_housing.stl")
    hv = cg["housing"].val().Volume() / 1000
    print(f"pin cage: {CG_COLS*CG_ROWS} pins d{CG_PIN_D} tube x {CG_PIN_LEN}, {CG_W:.0f} x {CG_H:.0f} mm, z {CG_Z0:.0f}..{CG_Z0+CG_H:.0f}; housing {hv:.0f} cm3 (~{hv*1.27:.0f} g PETG), "
          f"tubes ~{CG_COLS*CG_ROWS*3.14159*((CG_PIN_D/2)**2-(CG_PIN_D/2-0.5)**2)*CG_PIN_LEN*7.9/1000:.0f} g steel per finger (solid steel {CG_COLS*CG_ROWS*3.14159*(CG_PIN_D/2)**2*CG_PIN_LEN*7.9/1000:.0f} g, solid carbon-fibre rod {CG_COLS*CG_ROWS*3.14159*(CG_PIN_D/2)**2*CG_PIN_LEN*1.6/1000:.0f} g); "
          f"cage faces {GAP_CLOSED + 40 - 2*ARM_IN:.0f} apart at gap 202, pin tips {GAP_CLOSED + 40 - 2*(ARM_IN + CG_OUT):.0f}")
    fsh = fish()
    cq.exporters.export(fsh, f"{OUT}/fish_60cm.stl")
    gb = gripper_body().union(finger_plate(-1).translate((-GAP_CLOSED / 2, 0, 0))) \
        .union(finger_plate(1).translate((GAP_CLOSED / 2, 0, 0)))
    cq.exporters.export(gb, f"{OUT}/gripper_MHL2-20D2_closed.stl")
    ad = adapter_plate()
    cq.exporters.export(ad, f"{OUT}/adapter_FR5_to_MHL2-20.stl")
    cq.exporters.export(ad, f"{OUT}/adapter_FR5_to_MHL2-20.step")
    cq.exporters.export(keepout(), f"{OUT}/pneumatic_keepout.stl")
    av = ad.val().Volume() / 1000
    print(f"adapter {av:.0f} cm3 -> PETG ~{av*1.27:.0f} g, Al ~{av*2.7:.0f} g")

    # Numbers
    f = finger(-1)
    vol = f.val().Volume()
    print(f"finger volume {vol/1000:.0f} cm3 -> PETG ~{vol/1000*1.27:.0f} g, Al ~{vol/1000*2.7:.0f} g each")
    print(f"fish volume {fsh.val().Volume()/1e6:.2f} L (~kg)")
    ring_closed = RING_D
    print(f"slot at full close: {RING_D:.0f} x {SLOT_L:.0f}; funnel top opening at gap 202: {RING_D + 2*FLARE + 40:.0f} x {SLOT_L + 2*FLARE:.0f}")
    pad_closed = GAP_CLOSED - 2 * (ARM_IN + STANDOFF + BLOCK_T + PIN_OUT)   # pin tips, pins fully out
    print(f"hook ring at full close: {ring_closed:.0f} mm; pad gap at full close: {pad_closed:.0f} mm; "
          f"pad gap at full open: {pad_closed + (GAP_OPEN-GAP_CLOSED):.0f} mm")

    # Assemblies: tail caged (closed), head clamped (partly open)
    # fish axis +X (snout -> tail). Tail caged: tail up, body hangs down; wrist (x=520) sits in the ring.
    tail = cq.Location(cq.Vector(0, 0, -FIN_DROP + FIN_T + 10 - 475), cq.Vector(0, 1, 0), -90)   # placeholder fish only
    a1 = assembly(GAP_CLOSED, fish_pose=tail)
    a1.export(f"{OUT}/assembly_tail_caged.step")
    head_gap = GAP_CLOSED + (92 - pad_closed) + 16   # pins pushed back 8 mm each side
    # Head clamped: head between the pads (x=120 station at pad centre), body hangs down.
    head = cq.Location(cq.Vector(0, 0, -FIN_DROP + FIN_T + HOOK_UP + 30 + 110), cq.Vector(0, 1, 0), 90)
    a2 = assembly(head_gap, fish_pose=head, pin_push=8)
    a2.export(f"{OUT}/assembly_head_clamped.step")
    a3 = assembly(GAP_OPEN, with_fish=False)
    a3.export(f"{OUT}/assembly_open_no_fish.step")
    a4 = assembly(GAP_CLOSED, with_fish=False)
    a4.export(f"{OUT}/assembly_closed_no_fish.step")
    a5 = assembly(GAP_OPEN, with_fish=False, pad="suction")
    a5.export(f"{OUT}/assembly_open_suction.step")

    # SVG views (line renders)
    for nm, asm in (("tail_caged", a1), ("head_clamped", a2), ("open", a3), ("closed", a4), ("open_suction", a5)):
        shape = asm.toCompound()
        for view, d in (("front", (0, -1, 0)), ("iso", (1, -1, 0.7)), ("below", (0.6, -1, -0.8))):
            shp = shape.rotate((0, 0, 0), (0, 1, 0), 90 if view == "front" else 180)
            cq.exporters.export(shp, f"{OUT}/view_{nm}_{view}.svg",
                                opt={"projectionDir": d, "width": 1200, "height": 800,
                                     "showHidden": False, "strokeWidth": 0.6})
    print("done ->", OUT)


if __name__ == "__main__":
    main()
