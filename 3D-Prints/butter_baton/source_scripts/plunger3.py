import numpy as np, trimesh
from manifold3d import Manifold
from plunger2 import *     # constants, make_stand_latch, helpers

ROD2_R = 7.0               # fat extension rod (it never enters the lid, so it can be stiffer: 14 mm)

def make_one():
    VIS = HANDLE_ABOVE_LID - HUB_H                      # 78 mm of bare rod between handle and hub
    z0 = BAR_ZC + BAR_R                                 # 16: top of the T-bar as printed
    z_hub0 = z0 + VIS; z_hub1 = z_hub0 + HUB_H
    z_lid = z_hub1 + GZ
    z_seat = z_lid + COLLAR_H + CONE2_H + RIM_T; z_plug_top = z_seat + PLUG_L
    lid_top_use = BODY_H + (z_seat - z_lid)
    L_rod = lid_top_use - (FLOOR + HEAD_CLEAR + HEAD_H); z_c0 = z_hub1 + L_rod
    a = (BAR_L-2*BAR_R)/2
    cap = union([Manifold.cylinder(2*a, BAR_R, BAR_R, 64).rotate((0,90,0)).translate((-a,0,BAR_ZC)),
                 Manifold.sphere(BAR_R, 64).translate((-a,0,BAR_ZC)), Manifold.sphere(BAR_R, 64).translate((a,0,BAR_ZC))]) ^ box(-60,60,-20,20,0,40)
    neck = Manifold.cylinder(4.0+0.02, 11.0, ROD2_R, SEG).translate((0,0,10.0))                  # 45 deg fillet bar -> rod
    rod2 = cyl(z_hub0-4.5-13.99+0.02, ROD2_R, 13.99)
    hubcone = Manifold.cylinder(4.5+0.02, ROD2_R, HUB_R, SEG).translate((0,0,z_hub0-4.5))       # 45 deg under the hub
    hub = union([cyl(HUB_H-0.8, HUB_R, z_hub0), cyl(0.8, HUB_R, z_hub1-0.8, HUB_R-0.8)])
    rod = cyl(z_c0-(z_hub1-1)+0.01, ROD_R, z_hub1-1)
    cone = Manifold.cylinder(CONE_HT+0.02, ROD_R, HEAD_R, SEG).translate((0,0,z_c0-0.01))
    plate = union([cyl(PLATE_T-0.4, HEAD_R, z_c0+CONE_HT), cyl(0.4, HEAD_R, z_c0+HEAD_H-0.4, HEAD_R-0.4)])
    head = union([cone, plate])
    HOLE_DIA, PITCH = 2.4, 3.8
    rmin, rmax = ROD_R+1.2+HOLE_DIA/2, HEAD_R-1.6-HOLE_DIA/2
    pts = [(PITCH*(i+0.5*j), PITCH*np.sqrt(3)/2*j) for i in range(-8,9) for j in range(-8,9)]
    pts = [(x,y) for x,y in pts if rmin <= np.hypot(x,y) <= rmax]
    head = head - union([cyl(HEAD_H+2, HOLE_DIA/2, z_c0-1, HOLE_DIA/2, 32).translate((x,y,0)) for x,y in pts])
    rotor = union([cap, neck, rod2, hubcone, hub, rod, head])
    lid = union([cyl(COLLAR_H, 10.0, z_lid), cyl(CONE2_H, 10.0, z_lid+COLLAR_H, LEDGE_R), cyl(RIM_T, 20.0, z_lid+COLLAR_H+CONE2_H),
                 cyl(PLUG_L-1.0, PLUG_D/2, z_seat), cyl(1.0, PLUG_D/2, z_seat+PLUG_L-1.0, PLUG_D/2-0.8)])
    ribs = union([box(PLUG_D/2-0.6, RIB_R, -RIB_W/2, RIB_W/2, z_seat-0.01, z_seat+RIB_L).rotate((0,0,ang)) for ang in (90,210,330)])
    lid = union([lid, ribs]); r = HOLE_R
    lid = lid - union([cyl(z_plug_top-z_lid+2, r, z_lid-1), Manifold.cylinder(0.9, r+0.9, r, SEG).translate((0,0,z_lid)),
                       Manifold.cylinder(0.9, r, r+0.9, SEG).translate((0,0,z_plug_top-0.9))])
    return rotor, lid, dict(z_lid=z_lid, z_seat=z_seat, lid_top_use=lid_top_use, z_c0=z_c0, top=z_c0+HEAD_H, z_hub0=z_hub0, z_hub1=z_hub1, z0=z0)

if __name__ == "__main__":
    rotor, lid, info = make_one(); print({k: round(v,1) for k,v in info.items()})
    print('rotor<->lid gap', round(rotor.min_gap(lid,3),3), '| overlap', round((rotor^lid).volume(),4))
    t = to_tm(Manifold.compose([rotor, lid])); t.export('/home/claude/plunger_one_piece.stl')
    print('bounds', t.bounds.round(1).tolist(), 'watertight', t.is_watertight, 'bodies', len(t.split(only_watertight=False)))
