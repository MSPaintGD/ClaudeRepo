import numpy as np, trimesh
from manifold3d import Manifold, CrossSection
from build import cyl, box, union, to_tm, make_stand, SEG, BODY_H, FLOOR, PLUG_D, DASHER_D, SEAT_Z, STAND_TOP
from spin import BAR_L, BAR_R, BAR_ZC, GZ

ROD_R, HOLE_R = 5.0, 5.25
HEAD_R = DASHER_D/2; CONE_HT, PLATE_T = HEAD_R-ROD_R, 3.0; HEAD_H = CONE_HT+PLATE_T
HEAD_CLEAR = 1.0
HUB_R, HUB_H = 11.5, 22.0              # coupler hub: rests on the lid collar when pushed down
COLLAR_H, CONE2_H, RIM_T, PLUG_L = 8.0, 8.2, 3.0, 8.0   # cone stops at r=18.2 -> 1.8 mm flat ledge for the latch hooks
LEDGE_R = 10.0 + CONE2_H
BORE_R, BORE_D = 5.2, 20.0             # socket for the extension rod
RIB_R, RIB_W, RIB_L = 17.6, 1.2, 6.5
HANDLE_ABOVE_LID = 100.0               # handle underside this far above the lid collar when pushed all the way down
PIN_D = 2.0

def make_A():
    z_lid = HUB_H + GZ
    z_seat = z_lid + COLLAR_H + CONE2_H + RIM_T
    z_plug_top = z_seat + PLUG_L
    lid_top_use = BODY_H + (z_seat - z_lid)                     # collar face height when seated = 129.2
    L_rod = lid_top_use - (FLOOR + HEAD_CLEAR + HEAD_H)
    z_c0 = HUB_H + L_rod
    hub = union([cyl(0.4, HUB_R-0.4, 0, HUB_R), cyl(HUB_H-1.2, HUB_R, 0.4), cyl(0.8, HUB_R, HUB_H-0.8, HUB_R-0.8)])
    brim = cyl(0.4, 19.0, 0)                                    # built-in brim ring for the tall print
    rod = cyl(z_c0-(HUB_H-1)+0.01, ROD_R, HUB_H-1)
    cone = Manifold.cylinder(CONE_HT+0.02, ROD_R, HEAD_R, SEG).translate((0,0,z_c0-0.01))
    plate = union([cyl(PLATE_T-0.4, HEAD_R, z_c0+CONE_HT), cyl(0.4, HEAD_R, z_c0+HEAD_H-0.4, HEAD_R-0.4)])
    head = union([cone, plate])
    HOLE_DIA, PITCH = 2.4, 3.8
    rmin, rmax = ROD_R+1.2+HOLE_DIA/2, HEAD_R-1.6-HOLE_DIA/2
    pts = [(PITCH*(i+0.5*j), PITCH*np.sqrt(3)/2*j) for i in range(-8,9) for j in range(-8,9)]
    pts = [(x,y) for x,y in pts if rmin <= np.hypot(x,y) <= rmax]
    head = head - union([cyl(HEAD_H+2, HOLE_DIA/2, z_c0-1, HOLE_DIA/2, 32).translate((x,y,0)) for x,y in pts])
    A = union([brim, hub, rod, head])
    A = A - cyl(BORE_D+1, BORE_R, -1) - Manifold.cylinder(40, PIN_D/2+0.1, PIN_D/2+0.1, 32).rotate((90,0,0)).translate((0,20,10.0))
    # lid
    lid = union([cyl(COLLAR_H, 10.0, z_lid), cyl(CONE2_H, 10.0, z_lid+COLLAR_H, LEDGE_R), cyl(RIM_T, 20.0, z_lid+COLLAR_H+CONE2_H),
                 cyl(PLUG_L-1.0, PLUG_D/2, z_seat), cyl(1.0, PLUG_D/2, z_seat+PLUG_L-1.0, PLUG_D/2-0.8)])
    ribs = union([box(PLUG_D/2-0.6, RIB_R, -RIB_W/2, RIB_W/2, z_seat-0.01, z_seat+RIB_L).rotate((0,0,a)) for a in (90,210,330)])
    lid = union([lid, ribs]); r = HOLE_R
    lid = lid - union([cyl(z_plug_top-z_lid+2, r, z_lid-1), Manifold.cylinder(0.9, r+0.9, r, SEG).translate((0,0,z_lid)),
                       Manifold.cylinder(0.9, r, r+0.9, SEG).translate((0,0,z_plug_top-0.9))])
    return A, lid, dict(z_lid=z_lid, z_seat=z_seat, lid_top_use=lid_top_use, L_rod=L_rod, z_c0=z_c0, top=z_c0+HEAD_H)

def make_B():
    VIS = HANDLE_ABOVE_LID - HUB_H                               # bare rod between coupler hub and handle = 78
    a = (BAR_L-2*BAR_R)/2
    cap = union([Manifold.cylinder(2*a, BAR_R, BAR_R, 64).rotate((0,90,0)).translate((-a,0,BAR_ZC)),
                 Manifold.sphere(BAR_R, 64).translate((-a,0,BAR_ZC)), Manifold.sphere(BAR_R, 64).translate((a,0,BAR_ZC))]) ^ box(-60,60,-20,20,0,40)
    z0 = BAR_ZC + BAR_R                                          # lowest point of the bar once flipped (16)
    neck = Manifold.cylinder(6.0, 11.0, 5.0, SEG).translate((0,0,8.0))      # 45 deg fillet from the bar into the rod
    tip = z0 + VIS + BORE_D
    rod = cyl(tip-13.99, ROD_R, 13.99)
    ring = cyl(0.8, 12, tip-0.8) - Manifold.cylinder(0.8, ROD_R, ROD_R-0.8, SEG).translate((0,0,tip-0.8))
    B = union([cap, neck, rod]) - ring
    B = B - Manifold.cylinder(14, PIN_D/2+0.05, PIN_D/2+0.05, 32).rotate((0,90,0)).translate((-7,0,tip-10.0))
    return B, dict(tip=tip, z0=z0, VIS=VIS)

# ---------- stand with latch arms ----------
ARM_R0, ARM_R1, ARM_W, HOOK_TIP_R = 21.0, 23.4, 14.0, 18.9
def make_stand_latch():
    s = make_stand()
    ledge_top = SEAT_Z + BODY_H + RIM_T            # 121.0 in the stand frame
    zh = ledge_top + 0.2
    poly = [(ARM_R0,36.0),(ARM_R1,36.0),(ARM_R1,zh+8.0),(ARM_R0,zh+8.0),(ARM_R0,zh+3.3),(HOOK_TIP_R,zh+1.2),(HOOK_TIP_R,zh),(ARM_R0,zh)]
    arm = Manifold.extrude(CrossSection([poly]), ARM_W).translate((0,0,-ARM_W/2))
    arm = arm.transform(np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0]], dtype=float))       # radial -> +Y, z up, width along X
    arms = union([arm, arm.rotate((0,0,180))])
    return union([s, arms]), dict(zh=zh, ledge_top=ledge_top)

if __name__ == "__main__":
    A, lid, ia = make_A(); B, ib = make_B(); S, isx = make_stand_latch()
    print({k: round(v,2) for k,v in {**ia, **ib, **isx}.items()})
    print('A rod<->lid gap', round(A.min_gap(lid,3),3), '| interference', round((A^lid).volume(),4))
    for n,m in (('plunger_lid',Manifold.compose([A,lid])),('plunger_extension_handle',B),('baton_stand_latch',S)):
        t = to_tm(m); t.export(f'/home/claude/{n}.stl'); print(n, t.bounds.round(1).tolist(), 'watertight', t.is_watertight, 'bodies', len(t.split(only_watertight=False)))
