import numpy as np, trimesh
from manifold3d import Manifold, CrossSection, OpType
from build import *      # cyl, box, union, to_tm, make_stand, BODY_H, FLOOR, PLUG_D, CL ...

# ---- spin churner, print-in-place, printed handle-down ----
S_D, S_HOLE = 12.0, 12.8       # shaft / lid hole  (0.4 radial)
GZ = 0.4                       # vertical print-in-place gap
BAR_L, BAR_R, BAR_ZC = 100.0, 10.0, 6.0
HUB_R, H1 = 11.5, 22.0         # handle hub radius, hub top
COLLAR_H, CONE_H, RIM_T, PLUG_L2 = 8.0, 10.0, 3.0, 8.0
PADDLE_L, TWIST = 96.0, 180.0
BLADE_T = 3.0

def make_spinner():
    # ---------- rotor ----------
    a = (BAR_L - 2*BAR_R)/2
    cap = union([Manifold.cylinder(2*a, BAR_R, BAR_R, 64).rotate((0,90,0)).translate((-a,0,BAR_ZC)),
                 Manifold.sphere(BAR_R, 64).translate((-a,0,BAR_ZC)), Manifold.sphere(BAR_R, 64).translate((a,0,BAR_ZC))])
    cap = cap ^ box(-60,60,-20,20,0,40)
    hub = union([cyl(H1-0.8, HUB_R), cyl(0.8, HUB_R, H1-0.8, HUB_R-0.8)])
    z_lid = H1 + GZ                              # collar bottom
    z_seat = z_lid + COLLAR_H + CONE_H + RIM_T   # flange face that sits on the baton rim
    z_plug_top = z_seat + PLUG_L2
    z_p = z_plug_top + GZ                        # paddle start
    shaft = cyl(z_p + 10 - (H1-1), S_D/2, H1-1)
    phub = cyl(6.0, 8.0, z_p)
    cross = (CrossSection.square((PLUG_D, BLADE_T), center=True) + CrossSection.square((PLUG_D, BLADE_T), center=True).rotate(90))
    cross = cross ^ CrossSection.circle(DASHER_D/2, SEG)
    blades = Manifold.extrude(cross, PADDLE_L, int(PADDLE_L), TWIST).translate((0,0,z_p))
    rotor = union([cap, hub, shaft, phub, blades])
    # ---------- lid (45-degree cone top => no supports) ----------
    collar = cyl(COLLAR_H, 10.0, z_lid)
    cone   = cyl(CONE_H, 10.0, z_lid+COLLAR_H, 20.0)
    rim    = cyl(RIM_T, 20.0, z_lid+COLLAR_H+CONE_H)
    plug   = union([cyl(PLUG_L2-1.0, PLUG_D/2, z_seat), cyl(1.0, PLUG_D/2, z_seat+PLUG_L2-1.0, PLUG_D/2-0.8)])
    lid = union([collar, cone, rim, plug])
    r = S_HOLE/2
    hole = union([cyl(z_plug_top - z_lid + 2, r, z_lid-1),
                  Manifold.cylinder(0.9, r+0.9, r, SEG).translate((0,0,z_lid)),
                  Manifold.cylinder(0.9, r, r+0.9, SEG).translate((0,0,z_plug_top-0.9))])
    lid = lid - hole
    info = dict(z_lid=z_lid, z_seat=z_seat, z_plug_top=z_plug_top, z_p=z_p, top=z_p+PADDLE_L)
    return rotor, lid, info

if __name__ == "__main__":
    rotor, lid, info = make_spinner()
    print(info)
    print('rotor vol', round(rotor.volume()), 'lid vol', round(lid.volume()))
    print('rotor<->lid min gap', round(rotor.min_gap(lid, 5),3), '| interference', round((rotor^lid).volume(),4))
    both = Manifold.compose([rotor, lid])
    t = to_tm(both); t.export('/home/claude/churner_spin.stl')
    print('bounds', t.bounds.round(2).tolist(), 'bodies', len(t.split(only_watertight=False)), 'watertight', t.is_watertight)
