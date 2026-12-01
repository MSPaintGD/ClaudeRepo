import numpy as np, trimesh
from manifold3d import Manifold, OpType

SEG = 128

# ---------- measured from butter_baton_kit.stl ----------
BODY_D, BODY_H, BORE_D, FLOOR = 40.0, 110.0, 35.0, 3.0
FLANGE_D, FLANGE_T, PLUG_L = 40.0, 4.0, 8.0
CL = 0.3                       # radial clearance, same as the original lid (34.4 in 35.0)
PLUG_D = BORE_D - 2 * CL       # 34.4

# ---------- churner parameters ----------
SHAFT_D = 10.0
LID_HOLE_D = SHAFT_D + 0.8     # 0.4 radial (shaft slides freely)
DASHER_D = BORE_D - 2 * CL     # 34.4
DISC_T = 3.0
FIN_T, FIN_H = 2.0, 12.0
HUB_D = 12.0
SHAFT_L = 147.0                # disc bottom -> shaft top
FLAT = 4.2                     # D-flat distance from axis on the shaft top
FLAT_LEN = 22.0
PIN_D = 2.0                    # 1.75 mm filament pin


def cyl(h, r, z0=0.0, r2=None, seg=SEG):
    return Manifold.cylinder(h, r, r if r2 is None else r2, seg).translate((0, 0, z0))


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def union(ms):
    return Manifold.batch_boolean(list(ms), OpType.Add)


def to_tm(m):
    me = m.to_mesh()
    t = trimesh.Trimesh(vertices=np.array(me.vert_properties)[:, :3], faces=np.array(me.tri_verts), process=True)
    return t


# ================= LID =================
def make_lid():
    plug = union([cyl(1.0, PLUG_D / 2 - 0.8, 0, PLUG_D / 2), cyl(PLUG_L - 1.0, PLUG_D / 2, 1.0)])
    flange = union([cyl(FLANGE_T - 0.8, FLANGE_D / 2, PLUG_L),
                    cyl(0.8, FLANGE_D / 2, PLUG_L + FLANGE_T - 0.8, FLANGE_D / 2 - 0.8)])
    z_f = PLUG_L + FLANGE_T
    collar = union([cyl(7.0, 10.0, z_f), cyl(1.0, 10.0, z_f + 7.0, 9.0)])
    lid = union([plug, flange, collar])
    top = z_f + 8.0
    r = LID_HOLE_D / 2
    hole = union([cyl(top + 2, r, -1),
                  Manifold.cylinder(0.9, r + 0.9, r, SEG),                # entry chamfer, plug face
                  Manifold.cylinder(0.9, r, r + 0.9, SEG).translate((0, 0, top - 0.9))])  # collar top
    return lid - hole


# ================= DASHER =================
def make_dasher():
    R = DASHER_D / 2
    disc = union([cyl(0.4, R - 0.4, 0, R), cyl(DISC_T - 0.4, R, 0.4)])
    # fins along +-X, +-Y, kept 0.2 inside the disc radius
    fin_r = R - 0.2
    fins_box = union([box(-fin_r, fin_r, -FIN_T / 2, FIN_T / 2, DISC_T - 0.01, DISC_T + FIN_H),
                      box(-FIN_T / 2, FIN_T / 2, -fin_r, fin_r, DISC_T - 0.01, DISC_T + FIN_H)])
    fins = fins_box ^ cyl(DISC_T + FIN_H + 1, fin_r, -0.5)
    z_hub_top = DISC_T + FIN_H
    # hub + taper stay BELOW the fin tops, so the fin tops are the hard stop against the lid
    hub = cyl(FIN_H - 3.0 + 0.02, HUB_D / 2, DISC_T - 0.01)
    cone = cyl(3.0, HUB_D / 2, z_hub_top - 3.0, SHAFT_D / 2)
    shaft = cyl(SHAFT_L - z_hub_top + 0.01, SHAFT_D / 2, z_hub_top - 0.01)
    body = union([disc, fins, hub, cone, shaft])
    # holes in the disc
    holes = [cyl(DISC_T + 2, 4.0, -1).translate((11.2 * np.cos(np.radians(a)), 11.2 * np.sin(np.radians(a)), 0))
             for a in (45, 135, 225, 315)]
    body = body - union(holes)
    # D-flat on the top FLAT_LEN of the shaft
    body = body - box(FLAT, 10, -10, 10, SHAFT_L - FLAT_LEN, SHAFT_L + 1)
    # chamfer the tip
    ring = cyl(0.8, SHAFT_D, SHAFT_L - 0.8) - Manifold.cylinder(0.8, SHAFT_D / 2, SHAFT_D / 2 - 0.8, SEG).translate((0, 0, SHAFT_L - 0.8))
    body = body - ring
    # cross hole for the retaining pin (along Y), 14 mm below shaft top
    pin_z = SHAFT_L - 14.0
    body = body - Manifold.cylinder(SHAFT_D + 2, PIN_D / 2, PIN_D / 2, 32).rotate((90, 0, 0)).translate((0, (SHAFT_D + 2) / 2, pin_z))
    return body


# ================= HANDLE (printed bar-down, hub up) =================
HANDLE_H = 30.0
BORE_DEPTH = 22.0
def make_handle():
    bar_r, bar_len, zc = 10.0, 100.0, 7.5
    cap = union([Manifold.cylinder(bar_len - 2 * bar_r, bar_r, bar_r, 64).rotate((0, 90, 0)).translate((-(bar_len - 2 * bar_r) / 2, 0, zc)),
                 Manifold.sphere(bar_r, 64).translate((-(bar_len - 2 * bar_r) / 2, 0, zc)),
                 Manifold.sphere(bar_r, 64).translate(((bar_len - 2 * bar_r) / 2, 0, zc))])
    cap = cap ^ box(-60, 60, -20, 20, 0, 40)      # flat on the bed
    hub = union([cyl(HANDLE_H - 1.0, 11.0), cyl(1.0, 11.0, HANDLE_H - 1.0, 10.0)])
    h = union([cap, hub])
    bore = cyl(BORE_DEPTH + 1, (SHAFT_D + 0.3) / 2, HANDLE_H - BORE_DEPTH) ^ box(-10, FLAT + 0.15, -10, 10, 0, 100)
    # lead-in chamfer on bore mouth
    mouth = Manifold.cylinder(0.8, (SHAFT_D + 0.3) / 2, (SHAFT_D + 0.3) / 2 + 0.8, SEG).translate((0, 0, HANDLE_H - 0.8))
    mouth = mouth ^ box(-10, FLAT + 0.15 + 0.8, -10, 10, 0, 100)
    h = h - bore - mouth
    pin_z = HANDLE_H - BORE_DEPTH + 14.0
    h = h - Manifold.cylinder(30, PIN_D / 2 + 0.1, PIN_D / 2 + 0.1, 32).rotate((90, 0, 0)).translate((0, 15, pin_z))
    return h


# ================= STAND =================
POCKET_D = BODY_D + 2 * CL      # 40.6
POCKET_DEPTH = 30.0
SEAT_Z = 8.0                    # baton bottom sits this far above the table
STAND_TOP = SEAT_Z + POCKET_DEPTH
def make_stand():
    base = union([cyl(0.6, 52 - 0.6, 0, 52), cyl(5.0 - 0.6 - 1.5, 52, 0.6), cyl(1.5, 52, 5.0 - 1.5, 50.5)])
    cone = cyl(12.0, 32.0, 5.0 - 0.01, 26.0)
    col = cyl(STAND_TOP - 17.0 + 0.01, 26.0, 16.99)
    s = union([base, cone, col])
    pocket = union([cyl(POCKET_DEPTH + 1, POCKET_D / 2, SEAT_Z),
                    Manifold.cylinder(1.6, POCKET_D / 2, POCKET_D / 2 + 1.6, SEG).translate((0, 0, STAND_TOP - 1.6))])
    s = s - pocket
    # finger slots (through both side walls along X)
    slot = union([box(-40, 40, -7, 7, 32.0, STAND_TOP + 2),
                  Manifold.cylinder(80, 7, 7, 64).rotate((0, 90, 0)).translate((-40, 0, 32.0))])
    s = s - slot
    # vent / push-out hole in seat
    s = s - cyl(SEAT_Z + 1, 2.5, -0.5)
    # recesses for stick-on rubber feet (optional)
    for a in (45, 135, 225, 315):
        s = s - cyl(1.5, 6.0, -0.01).translate((38 * np.cos(np.radians(a)), 38 * np.sin(np.radians(a)), 0))
    return s


if __name__ == "__main__":
    parts = {"churner_lid": make_lid(), "churner_dasher": make_dasher(),
             "churner_handle": make_handle(), "baton_stand": make_stand()}
    for k, m in parts.items():
        t = to_tm(m)
        t.export(f"/home/claude/{k}.stl")
        print(k, t.bounds.round(2).tolist(), "wt", t.is_watertight, "vol", round(m.volume(), 1), "tris", len(t.faces))
