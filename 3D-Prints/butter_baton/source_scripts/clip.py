import numpy as np, trimesh
from manifold3d import Manifold, OpType
from build import cyl, box, union, to_tm, SEG
from spin import BAR_R, BAR_ZC, BAR_L

# ---- bar frame: bar axis = X, bar circle centre at origin, flat face on TOP at z=+6 (use orientation) ----
FLAT_Z = BAR_ZC           # 6.0, flat is this far above the bar axis
CLR, WALL = 0.15, 3.0
R_IN, R_OUT = BAR_R + CLR, BAR_R + CLR + WALL     # 10.15 / 13.15
LIP_Z = -3.47             # lips end 20 deg below the axis  (opening chord = 19.08 < 20 -> snap)
ROOF_Z = FLAT_Z + 0.3     # roof sits 0.3 above the bar's flat (locks against twisting, +-2 deg)
X0, XE, X1 = 28.0, BAR_L/2 + 0.4, BAR_L/2 + 3.4   # clip starts 28 mm from shaft axis, end wall closes the tip
XP = 40.0                 # crank radius (knob axis distance from shaft axis)

def alongX(m, x0): return m.rotate((0,90,0)).translate((x0,0,0))

def make_clip():
    outer = alongX(Manifold.cylinder(X1-X0, R_OUT, R_OUT, SEG), X0) ^ box(X0-1, X1+1, -20, 20, LIP_Z, 30)
    cavity = alongX(Manifold.cylinder(XE-(X0-1), R_IN, R_IN, SEG), X0-1) ^ box(X0-2, XE+1, -20, 20, -30, ROOF_Z)
    body = outer - cavity
    # post, bearing washer, tall spinning grip (print-in-place), cap
    GRIP_H = 40.0
    zw = 15.0
    pad = cyl(zw-9.0, 8.0, 9.0).translate((XP,0,0))
    zs = zw + 0.4
    top = zs + 2.8 + GRIP_H + 2.5                     # top of the sleeve
    cap_z = top + 0.4
    post_top = cap_z + 3.2
    post = cyl(post_top-8.0, 5.0, 8.0).translate((XP,0,0))
    cap = union([cyl(2.4, 8.2, cap_z).translate((XP,0,0)), cyl(0.8, 8.2, cap_z+2.4, 7.4).translate((XP,0,0))])
    clip = union([body, pad, post, cap])
    sl = union([cyl(2.8+0.02, 8.2, zs, 11.0), cyl(GRIP_H+0.02, 11.0, zs+2.8-0.01), cyl(2.5, 11.0, zs+2.8+GRIP_H-0.01, 8.5)])
    hole = union([cyl(top-zs+2, 5.4, zs-1), Manifold.cylinder(0.8,6.2,5.4,SEG).translate((0,0,zs)), Manifold.cylinder(0.8,5.4,6.2,SEG).translate((0,0,top-0.8))])
    sleeve = (sl - hole).translate((XP,0,0))
    return clip, sleeve, dict(top=top, post_top=post_top)

if __name__ == "__main__":
    clip, sleeve, info = make_clip()
    print(info)
    print('sleeve<->clip min gap', round(sleeve.min_gap(clip,3),3), '| interference', round((sleeve^clip).volume(),4))
    both = Manifold.compose([clip, sleeve]).translate((0,0,-LIP_Z))        # lips on the bed
    t = to_tm(both); t.apply_transform(trimesh.transformations.translation_matrix([0,0,0]))
    # centre on origin in XY for the file
    t.apply_translation([-(t.bounds[0][0]+t.bounds[1][0])/2, -(t.bounds[0][1]+t.bounds[1][1])/2, 0])
    t.export('/home/claude/crank_clip.stl')
    print('bounds', t.bounds.round(2).tolist(), 'extents', t.extents.round(1).tolist(), 'bodies', len(t.split(only_watertight=False)), 'watertight', t.is_watertight)
