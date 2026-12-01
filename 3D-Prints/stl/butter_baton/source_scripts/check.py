import numpy as np, trimesh
from manifold3d import Manifold
from build import *

def from_tm(t):
    from manifold3d import Mesh
    return Manifold(Mesh(vert_properties=np.array(t.vertices, dtype=np.float32), tri_verts=np.array(t.faces, dtype=np.uint32)))

orig = trimesh.load('/mnt/user-data/uploads/butter_baton_kit.stl').split(only_watertight=False)
body = from_tm(orig[0]); olid = from_tm(orig[1])

lid = make_lid().translate((0,0,BODY_H - PLUG_L))              # plug bottom at z=102, flange on rim
dash_rest = make_dasher().translate((0,0,FLOOR))
dash_top_shift = (BODY_H-PLUG_L) - (FLOOR+DISC_T+FIN_H)        # fin tops touch plug underside
dash_top = make_dasher().translate((0,0,FLOOR+dash_top_shift))
def handle_at(dz):
    h = make_handle().rotate((180,0,0))                         # bar up, hub down
    return h.translate((0,0,FLOOR+SHAFT_L+dz + HANDLE_H-BORE_DEPTH))
h_rest = handle_at(0); h_top = handle_at(dash_top_shift)
stand = make_stand(); baton_in_stand = body.translate((0,0,SEAT_Z))

def vol(a,b): return round((a^b).volume(),4)
print('stroke (mm):', round(dash_top_shift,2))
print('--- interference volumes (must be 0) ---')
print('lid  vs baton        ', vol(lid, body))
print('dasher(rest) vs baton', vol(dash_rest, body), '| dasher(top) vs baton', vol(dash_top, body))
print('dasher(rest) vs lid  ', vol(dash_rest, lid), '| dasher(top) vs lid  ', vol(dash_top, lid))
print('handle(rest) vs lid  ', vol(h_rest, lid), '| handle(top) vs lid', vol(h_top, lid))
print('handle vs dasher shaft (expect tiny/0, pin holes aligned)', vol(h_rest, dash_rest), vol(h_top, dash_top))
print('baton vs stand       ', vol(baton_in_stand, stand))
print('--- minimum gaps (mm) ---')
print('dasher disc/fins to bore wall:', round(dash_rest.min_gap(body, 5),3))
print('shaft to lid hole           :', round(dash_rest.min_gap(lid, 5),3), '(at rest)', round(dash_top.min_gap(lid,5),3), '(top)')
print('lid plug to bore            :', round(lid.min_gap(body,5),3))
print('baton to stand pocket       :', round(baton_in_stand.min_gap(stand,5),3))
print('handle hub to lid collar at rest:', round(h_rest.min_gap(lid,50),3))
print('original lid still fits bore:', vol(olid.translate((0,0,BODY_H+0)), body))
# stand stability: tipping angle for baton+churner assembly (rough, equal density)
print('stand base radius 52, baton top z=122 -> tip angle >= ', round(np.degrees(np.arctan(52/ (122*0.6))),1), 'deg (CoM guess 0.6*H)')
