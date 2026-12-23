"""cad_anbau.py : 3D Builds source of grille, intake inserts, side vent, diffuser and tailpipes (right side), from the same outlines as anbau.py. Run before cad_licht.py, which writes the assembly."""
from anbau import *
from cad_licht import *
ABS='"ABS" (density: 0.00105 g/mm3)';ST_='"Stainless steel" (density: 0.0079 g/mm3)'
VORN=(1,.10,0);SCHR=(.93,.36,0)
def streifen(a,b,w):return LineString(np.array([a,b])).segmentize(20).buffer(w/2,cap_style='flat')
def bauen_anbau():
    K=Polygon(sz(KID)).buffer(0)
    teil('grille_frame','Nierenrahmen rechts',K.buffer(11),-10,9.4,VORN,'#d5d8db',ABS,'Chrome frame, lies on the edge of the bumper',innen=K.buffer(-6.5))
    sl=[LineString(sk(np.full(9,s),np.linspace(*[LineString([(s,500),(s,800)]).intersection(kidp.buffer(-2.5)).bounds[i] for i in(1,3)],9))).buffer(3.4,cap_style='flat') for s in SLATS]
    teil('grille_slats','Nierenstäbe rechts',sl,2,38,VORN,'#222326',ABS,'Eleven upright slats',wand=(K.buffer(-1.8),38,4))
    for nm,q,zs,lk,ti,x0 in(('middle',mid,(327,354,381,408),VORN,'Mitte',8),('side',sid,(332,361,390,417),SCHR,'außen',300)):
        pg=Polygon(q);bl=[]
        for z in zs:
            g=LineString([(x0,z),(1000,z)]).intersection(pg.buffer(9)).bounds;s=np.linspace(max(g[0],x0),g[2],14);bl.append(LineString(sk(s,0*s+z)).buffer(3.2,cap_style='flat'))
        b=big(Polygon(sz(np.array(big(pg.buffer(10).intersection(box(x0-1,0,1000,900))).exterior.segmentize(6).coords))).buffer(0));teil(f'intake_{nm}',f'Lufteinlass {ti} rechts',bl,13,38,lk,'#1b1c1e',ABS,'Four slim blades',wand=(b,49,4))
    g=Polygon(gill.exterior.coords).buffer(0);teil('vent_frame','Kiemenrahmen rechts',g.buffer(-1.2),-1.6,8,(0,1,0),'#d5d8db',ABS,'Slim chrome frame of the side vent',innen=g.buffer(-5));teil('vent_back','Kiemenrückwand rechts',g.buffer(-5.5),14,3,(0,1,0),'#0d0d0f',ABS,'Dark wall of the side vent')
    # diffuser: seen from behind, x = -L
    ls=np.linspace(-24,o_[-1,0]+16,13);zz=np.linspace(196,440,15);G=np.stack([conv(np.concatenate([dflaeche(np.c_[np.abs(ls),0*ls+min(max(z,208),432)])[:,:1]-(z<208)*12*(-1),ls[:,None],0*ls[:,None]+z],1)) for z in zz])     # rows from the bottom up
    G=G[:,:,:];m=G.shape
    if np.cross(G[7,-1]-G[7,0],G[-1,6]-G[0,6])[1]<0:G=G[:,::-1]
    pr=lambda p:np.c_[p[:,0],p[:,1]]            # frame below: x = -X, so the lateral distance reads positive
    e=np.array(big(umr.union(affinity.scale(umr,-1,1,origin=(0,0)).intersection(box(-30,0,1,900)).buffer(.2))).exterior.coords)
    t=''
    for i,l in enumerate(FINNEN,1):
        F_=finne(l);x0=heckx(l);q=np.c_[1484-(x0+F_[:,0]),F_[:,1]];q[:24,0]-=1.6;q=q[cad.rdp(q,.3)]
        t+=f'''  frame side_{i} = place(origin: [{f1(-l)}, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  sketch fin_plan_{i} on side_{i} {{ fin = polygon([{', '.join(f'[{f1(a)}, {f1(b)}]' for a,b in q)}]) }}
  fin_{i} = extrude(fin_plan_{i}, 7.2, both: true)
'''
    (PJ/'diffuser.part.txt').write_text(f'''partdown 2
part "Diffusor (rechte Hälfte)" {{
  material {ABS}
  color "#17181a"
  made by injection_mold

  // Curves across the car, from the lower front edge up to the bumper
  let rows = [
'''+',\n'.join('    ['+', '.join(p3(q) for q in r)+']' for r in G)+f'''
  ]
  panel = skin(rows, thick: 3, side: inside)

  // Seen from behind: the outline follows the bumper opening, the hole is for the two tailpipes
  frame look = place(origin: [0, 0, 0], z: [0, 1, 0], x: [-1, 0, 0])
  sketch outline_plan on look {{ outline = {path(e)} }}
  outline_cut = cut(outline_plan, outside: true)
  sketch pipe_plan on look {{ opening = {path(np.array(AUS.exterior.coords))} }}
  pipe_opening = cut(pipe_plan)
  // Three upright fins, drawn from the side
{t}  // Right half up to the middle of the car. The assembly uses it a second time as a mirror image.
  middle_cut = cut(above: yz)

  // Car axes: middle of the wheelbase, on the ground, nose toward the front
  frame origin_frame = place(origin: [0, 0, 0], z: [0, 0, 1])
}}
''')
    t=''
    for i,(l,z) in enumerate(ROHR,1):
        t+=f'''  frame tip_{i}_frame = place(origin: {p3(conv(np.array([heckx(l)+6,l,z])))}, z: [0, 1, 0], x: [-1, 0, 0])
  sketch tip_{i}_plan on tip_{i}_frame {{
    outside_{i} = ellipse({2*RX:.0f}, {2*RZ:.0f})
    inside_{i} = ellipse({2*RX-10.4:.1f}, {2*RZ-10.4:.1f})
    ring_{i} = outside_{i} - inside_{i}
  }}
  tip_{i} = extrude(tip_{i}_plan, 118, down: true)
'''
    M_=conv(np.array([heckx(ROHR[0][0])+80,(ROHR[0][0]+ROHR[1][0])/2,ROHR[0][1]]))
    t+=f'''  // A short web between the pipes, out of sight
  frame web_frame = place(origin: {p3(M_)}, z: [0, 1, 0], x: [-1, 0, 0])
  sketch web_plan on web_frame {{ web_shape = rect({ROHR[1][0]-ROHR[0][0]-2*RX+5:.1f}, 12) }}
  web = extrude(web_plan, 24, down: true)
'''
    (PJ/'tailpipes.part.txt').write_text(f'''partdown 2
part "Endrohre rechts" {{
  material {ST_}
  color "#b9b7b1"
  made by bend then weld

  // Two oval tips, one beside the other
{t}
  // Car axes: middle of the wheelbase, on the ground, nose toward the front
  frame origin_frame = place(origin: [0, 0, 0], z: [0, 0, 1])
}}
''')
if __name__=='__main__':bauen_anbau()
