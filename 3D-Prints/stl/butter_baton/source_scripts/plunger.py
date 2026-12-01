import numpy as np, trimesh
from manifold3d import Manifold
from build import cyl, box, union, to_tm, SEG, BODY_H, FLOOR, PLUG_D, DASHER_D
from spin import BAR_L, BAR_R, BAR_ZC, HUB_R, H1, GZ, COLLAR_H, CONE_H, RIM_T, PLUG_L2

ROD_R, HOLE_R = 5.0, 5.25          # rod 10 mm, hole 10.5 mm (0.25 radial, print-in-place)
HEAD_R = DASHER_D / 2              # 17.2 -> 0.3 mm to the bore wall, same as your lid
CONE_HT, PLATE_T = HEAD_R - ROD_R, 3.0     # 45 degree cone under the plate: prints with no supports
HEAD_H = CONE_HT + PLATE_T         # 15.2
HEAD_CLEAR = 1.0                   # piston sits this far above the floor when pushed all the way down
RIB_R, RIB_W, RIB_L = 17.65, 1.2, 6.5   # 3 crush ribs on the plug: 0.15 mm press-fit so the lid stays put

def make_plunger():
    z_lid = H1 + GZ
    z_seat = z_lid + COLLAR_H + CONE_H + RIM_T
    z_plug_top = z_seat + PLUG_L2
    lid_top_use = BODY_H + (z_seat - z_lid)                      # collar face when the lid sits on the rim = 131
    L_rod = lid_top_use - (FLOOR + HEAD_CLEAR + HEAD_H)          # hub face -> where the cone meets the rod
    z_c0 = H1 + L_rod                                             # cone start (print z)
    # ---- handle (same T-bar as the spinner) ----
    a = (BAR_L - 2*BAR_R)/2
    cap = union([Manifold.cylinder(2*a, BAR_R, BAR_R, 64).rotate((0,90,0)).translate((-a,0,BAR_ZC)),
                 Manifold.sphere(BAR_R, 64).translate((-a,0,BAR_ZC)), Manifold.sphere(BAR_R, 64).translate((a,0,BAR_ZC))]) ^ box(-60,60,-20,20,0,40)
    hub = union([cyl(H1-0.8, HUB_R), cyl(0.8, HUB_R, H1-0.8, HUB_R-0.8)])
    rod = cyl(z_c0 - (H1-1) + 0.01, ROD_R, H1-1)
    # ---- piston head: 45-degree cone + perforated plate ----
    cone = Manifold.cylinder(CONE_HT+0.02, ROD_R, HEAD_R, SEG).translate((0,0,z_c0-0.01))
    plate = union([cyl(PLATE_T-0.4, HEAD_R, z_c0+CONE_HT), cyl(0.4, HEAD_R, z_c0+HEAD_H-0.4, HEAD_R-0.4)])
    head = union([cone, plate])
    HOLE_D, PITCH = 2.4, 3.8                       # 42 small holes in a hex pattern, ~20% open
    rmin, rmax = ROD_R + 1.2 + HOLE_D/2, HEAD_R - 1.6 - HOLE_D/2
    pts = [(PITCH*(i+0.5*j), PITCH*np.sqrt(3)/2*j) for i in range(-8,9) for j in range(-8,9)]
    pts = [(x,y) for x,y in pts if rmin <= np.hypot(x,y) <= rmax]
    cuts = [cyl(HEAD_H+2, HOLE_D/2, z_c0-1, HOLE_D/2, 32).translate((x,y,0)) for x,y in pts]
    head = head - union(cuts)
    rotor = union([cap, hub, rod, head])
    # ---- lid (same shape as the spinner lid, 10.5 hole, crush ribs) ----
    lid = union([cyl(COLLAR_H, 10.0, z_lid), cyl(CONE_H, 10.0, z_lid+COLLAR_H, 20.0), cyl(RIM_T, 20.0, z_lid+COLLAR_H+CONE_H),
                 cyl(PLUG_L2-1.0, PLUG_D/2, z_seat), cyl(1.0, PLUG_D/2, z_seat+PLUG_L2-1.0, PLUG_D/2-0.8)])
    ribs = union([box(PLUG_D/2-0.6, RIB_R, -RIB_W/2, RIB_W/2, z_seat-0.01, z_seat+RIB_L).rotate((0,0,ang)) for ang in (90, 210, 330)])
    lid = union([lid, ribs])
    r = HOLE_R
    hole = union([cyl(z_plug_top - z_lid + 2, r, z_lid-1), Manifold.cylinder(0.9, r+0.9, r, SEG).translate((0,0,z_lid)),
                  Manifold.cylinder(0.9, r, r+0.9, SEG).translate((0,0,z_plug_top-0.9))])
    lid = lid - hole
    return rotor, lid, dict(z_lid=z_lid, z_seat=z_seat, z_c0=z_c0, L_rod=L_rod, top=z_c0+HEAD_H, lid_top_use=lid_top_use)

if __name__ == "__main__":
    rotor, lid, info = make_plunger(); print({k: round(v,2) for k,v in info.items()})
    print('rotor<->lid min gap', round(rotor.min_gap(lid,3),3), '| interference', round((rotor^lid).volume(),4))
    t = to_tm(Manifold.compose([rotor, lid])); t.export('/home/claude/plunger_lid.stl')
    print('bounds', t.bounds.round(1).tolist(), 'bodies', len(t.split(only_watertight=False)), 'watertight', t.is_watertight)
