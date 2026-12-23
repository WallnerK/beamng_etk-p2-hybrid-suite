"""bild.py out.png view(s|f|r|F|R) wire(0|1) [panel ...]: assembled panels, left side mirrored"""
import bpy,numpy as np,sys,glob,os
from mathutils import Vector
out,view,wire=sys.argv[1],sys.argv[2],int(sys.argv[3]);bpy.ops.wm.read_factory_settings(use_empty=True);sc=bpy.context.scene;H=os.path.dirname(os.path.abspath(__file__))
def mat(n,c,m,r,coat=0):
    a=bpy.data.materials.new(n);a.use_nodes=True;b=a.node_tree.nodes['Principled BSDF'].inputs;b['Base Color'].default_value=(*c,1);b['Metallic'].default_value=m;b['Roughness'].default_value=r;b['Coat Weight'].default_value=coat;b['Coat Roughness'].default_value=.03;return a
G=mat('g',(.006,.045,.026),.4,.3,1);W=mat('w',(.8,.85,.85),0,.6);D=mat('d',(.30,.33,.35),0,.55);B=mat('b',(.006,.006,.007),0,.7)
names=sys.argv[4:] or [os.path.basename(f)[5:-4] for f in glob.glob(H+'/netz_*.npz')]
for f in names:
    z=np.load(f'{H}/netz_{f}.npz')
    for s in(1,-1):
        t,n=z['t'].copy(),z['n'].copy()
        t[...,0]*=s;n[...,0]*=s
        if s<0:t,n=t[:,::-1],n[:,::-1]
        m=bpy.data.meshes.new(f);P=t.reshape(-1,3);m.from_pydata(P.tolist(),[],np.arange(len(P)).reshape(-1,3).tolist());m.shade_smooth();m.normals_split_custom_set([tuple(x) for x in n.reshape(-1,3).tolist()]);m.materials.append(D if wire else G);o=bpy.data.objects.new(f,m);sc.collection.objects.link(o)
        if wire:
            c=o.copy();c.data=m.copy();c.data.materials.clear();c.data.materials.append(W);sc.collection.objects.link(c);x=c.modifiers.new('x','WIREFRAME');x.thickness=.0035;x.use_even_offset=False;x.offset=0
for f in names if not wire else[]:
    t=np.load(f'{H}/grund_{f}.npz')['t']
    for s in(1,-1):
        P=(t*[s,1,1]).reshape(-1,3);m=bpy.data.meshes.new(f);m.from_pydata(P.tolist(),[],np.arange(len(P)).reshape(-1,3).tolist());m.materials.append(B);o=bpy.data.objects.new(f,m);sc.collection.objects.link(o)
AN=os.environ.get('LICHT','1')=='1'      # lamps lit
def glow(n,c,e,base):
    a=mat(n,base,0,.25,1);b=a.node_tree.nodes['Principled BSDF'].inputs;b['Emission Color'].default_value=(*c,1);b['Emission Strength'].default_value=e if AN else 0;return a
def scheibe(n,c,rough=.0):    # thin cover: tinted see-through plus reflection
    a=bpy.data.materials.new(n);a.use_nodes=True;t=a.node_tree;t.nodes.clear();o=t.nodes.new('ShaderNodeOutputMaterial');x=t.nodes.new('ShaderNodeMixShader');f=t.nodes.new('ShaderNodeFresnel');f.inputs[0].default_value=1.45;d=t.nodes.new('ShaderNodeBsdfTransparent');d.inputs[0].default_value=(*c,1);g=t.nodes.new('ShaderNodeBsdfGlossy');g.inputs['Roughness'].default_value=.02;g.inputs['Color'].default_value=(.45,.45,.45,1);t.links.new(f.outputs[0],x.inputs[0]);t.links.new(d.outputs[0],x.inputs[1]);t.links.new(g.outputs[0],x.inputs[2]);t.links.new(x.outputs[0],o.inputs[0]);return a
def innen_dunkel(a):       # the back of a lamp housing is trim, not reflector
    t=a.node_tree;o=next(n for n in t.nodes if n.type=='OUTPUT_MATERIAL');p=t.nodes['Principled BSDF'];x=t.nodes.new('ShaderNodeMixShader');g=t.nodes.new('ShaderNodeNewGeometry');b=t.nodes.new('ShaderNodeBsdfDiffuse');b.inputs[0].default_value=(.01,.01,.01,1);t.links.new(g.outputs['Backfacing'],x.inputs[0]);t.links.new(p.outputs[0],x.inputs[1]);t.links.new(b.outputs[0],x.inputs[2]);t.links.new(x.outputs[0],o.inputs[0]);return a
def rot():                 # classic red lens: clear red plastic, also red from its own body
    a=scheibe('rotglas',(.80,.025,.02));t=a.node_tree;x=next(n for n in t.nodes if n.type=='MIX_SHADER');d=next(n for n in t.nodes if n.type=='BSDF_TRANSPARENT');m=t.nodes.new('ShaderNodeMixShader');m.inputs[0].default_value=.30;b=t.nodes.new('ShaderNodeBsdfDiffuse');b.inputs[0].default_value=(.46,.006,.008,1);t.links.new(d.outputs[0],m.inputs[1]);t.links.new(b.outputs[0],m.inputs[2]);t.links.new(m.outputs[0],x.inputs[1]);return a
def matt(a):a.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.03;return a
LM=dict(scheibe=scheibe('sch',(.86,.91,.89)),scheibe_dunkel=scheibe('schd',(.74,.79,.77)),rahmen=matt(mat('rah',(.0025,.0025,.003),0,.5)),lack=G,spiegelglas=mat('spg',(.80,.83,.85),1,.02),schild=mat('schi',(.82,.82,.80),0,.35),zierstreifen=mat('zie',(.70,.71,.73),.85,.24,.6),fuge=mat('fug',(.004,.004,.004),0,.8),innen=mat('inn',(.13,.122,.112),0,.75),bremslicht_oben=glow('bro',(1,.02,.01),2.6,(.55,.03,.03)),felge=mat('fel',(.62,.63,.645),.95,.2,.5),reifen=mat('rei',(.012,.012,.013),0,.62),bremsscheibe=mat('brs',(.42,.42,.43),1,.32),sattel=mat('sat2',(.05,.055,.06),.3,.4),
 glas=scheibe('glas',(.93,.95,.96)),rotglas=rot(),reflektor=innen_dunkel(mat('ref',(.62,.62,.62),.0,.35)),chrom=mat('chr',(.78,.79,.80),1,.09),gitter=mat('git',(.02,.02,.022),0,.38,.4),edelstahl=mat('ede',(.60,.59,.57),1,.16),gehaeuse=mat('geh',(.012,.012,.014),0,.5),blende=mat('ble',(.01,.01,.011),0,.18,1),satin=mat('sat',(.42,.43,.45),1,.28),
 tagfahrlicht=glow('tfl',(.92,.96,1),5,(.8,.8,.8)),abblendlicht=glow('abl',(.8,.9,1),.35,(.03,.035,.045)),fernlicht=glow('fel',(.8,.9,1),.02,(.03,.035,.045)),blinker=glow('bli',(1,.30,.01),1.6,(.5,.45,.4)),ruecklicht=glow('rue',(1,.02,.012),3.6,(.95,.30,.27)),bremslicht=glow('bre',(1,.02,.01),2.6,(.8,.10,.09)),rueckfahrlicht=glow('rfl',(1,1,1),.0,(.75,.75,.75)))
for f in glob.glob(H+'/licht_*.npz')+glob.glob(H+'/anbau_*.npz') if not sys.argv[4:] else[]:
    z=np.load(f);na=[str(x) for x in z['namen']]
    for s in(1,-1) if 'ganz' not in z.files else(1,):
        t,n=z['t']*[s,1,1],z['n']*[s,1,1]
        if s<0:t,n=t[:,::-1],n[:,::-1]
        m=bpy.data.meshes.new('l');Q=t.reshape(-1,3);m.from_pydata(Q.tolist(),[],np.arange(len(Q)).reshape(-1,3).tolist());m.shade_smooth()
        for x in na:m.materials.append(D if wire else LM[x])
        m.polygons.foreach_set('material_index',z['m'].astype('i4'));m.normals_split_custom_set([tuple(x) for x in n.reshape(-1,3).tolist()]);o=bpy.data.objects.new('l',m);sc.collection.objects.link(o)
        if wire:
            c=o.copy();c.data=m.copy();c.data.materials.clear();c.data.materials.append(W);sc.collection.objects.link(c);x=c.modifiers.new('x','WIREFRAME');x.thickness=.0012;x.use_even_offset=False;x.offset=0
for f,nm in(('vorn','rad'),('hinten','rad'),('vorn','bremse'),('hinten','bremse')) if not sys.argv[4:] else[]:
    z=np.load(f'{H}/{nm}_{f}.npz');na=[str(x) for x in z['namen']];Q=z['t'].reshape(-1,3);m=bpy.data.meshes.new(nm);m.from_pydata(Q.tolist(),[],np.arange(len(Q)).reshape(-1,3).tolist());m.shade_smooth()
    for x in na:m.materials.append(D if wire else LM[x])
    m.polygons.foreach_set('material_index',z['m'].astype('i4'));m.normals_split_custom_set([tuple(x) for x in z['n'].reshape(-1,3).tolist()])
    for s in(1,-1):
        for wi in((0,1) if wire else(0,)):
            o=bpy.data.objects.new(nm,m if not wi else m.copy());o.location=z['ort']*[s,1,1];sc.collection.objects.link(o)
            if s<0:o.rotation_euler=(0,0,3.14159265);o.scale=(1,-1,1) if nm=='bremse' else(1,1,1)      # left wheel: turned round, brake: mirrored
            if wi:o.data.materials.clear();o.data.materials.append(W);x=o.modifiers.new('x','WIREFRAME');x.thickness=.0015;x.use_even_offset=False;x.offset=0
def area(l,r,s,e):
    a=bpy.data.lights.new('a','AREA');a.shape='RECTANGLE';a.size,a.size_y=s;a.energy=e;o=bpy.data.objects.new('a',a);o.location=l;o.rotation_euler=(Vector(r)-Vector(l)).to_track_quat('-Z','Y').to_euler();sc.collection.objects.link(o)
area((0,0,5),(0,0,0),(2.2,7),300);area((6,-3,2.6),(0,0,.6),(6,1.2),260);area((-6,-4,2.5),(0,0,.6),(5,1.2),200);area((0,8,3),(0,0,.6),(5,1.2),240);area((0,-8,3),(0,0,.6),(5,1),200)
bpy.ops.mesh.primitive_plane_add(size=60);bpy.context.object.data.materials.append(mat('floor',(.30,.31,.32),0,.4))
w=bpy.data.worlds.new('w');sc.world=w;w.use_nodes=True;w.node_tree.nodes['Background'].inputs[0].default_value=(.45,.48,.52,1);w.node_tree.nodes['Background'].inputs[1].default_value=.35
l,t,fl={'s':((13,.0,1.0),(0,.05,.72),84),'f':((5.6,-6.6,1.7),(0.05,-.15,.68),62),'r':((5.4,6.8,1.9),(.05,.15,.70),62),'F':((0,-12,1.1),(0,0,.72),150),'R':((0,12.5,1.15),(0,0,.76),160),'a':((4.2,-3.6,1.4),(.8,-1.55,.65),90),'b':((4.2,3.9,1.4),(.75,1.6,.75),90),'t':((3,-3,7),(0,-.1,.8),65),'p':((3.6,-2.6,1.9),(.62,-.35,1.15),95),'h':((2.2,-5.2,2.3),(.15,-1.5,.88),75),'k':((2.6,5.2,1.9),(.42,2.2,1.05),95),'L':((2.9,-4.6,1.05),(.70,-2.02,.70),165),'M':((1.6,5.6,1.15),(.62,2.40,.845),165),'S':((5.4,6.8,1.9),(.93,1.63,.70),210),'Q':((-.6,5.4,1.2),(.24,2.5,.82),190),'N':((1.3,-6.2,.95),(.28,-2.15,.55),120),'D':((1.5,6.2,.75),(.30,2.5,.42),120),'G':((2.2,6.4,1.35),(.18,2.55,.75),190),'T':((.8,6,1.5),(.15,2.5,.75),130),'n':((3.2,-3.6,.9),(.86,-1.75,.65),170)}.get(view) or eval(view)      # or directly: '((x,y,z),(tx,ty,tz),lens)'
c=bpy.data.cameras.new('c');c.lens=fl;o=bpy.data.objects.new('c',c);sc.collection.objects.link(o);sc.camera=o;o.location=l;o.rotation_euler=(Vector(t)-Vector(l)).to_track_quat('-Z','Y').to_euler()
sc.render.engine='CYCLES';sc.cycles.samples=int(os.environ.get('SA',24));sc.cycles.use_denoising=True;sc.cycles.max_bounces=8;sc.cycles.transparent_max_bounces=16;sc.render.resolution_x=int(os.environ.get('W',1400));sc.render.resolution_y=int(sc.render.resolution_x*.5);sc.view_settings.view_transform='AgX';sc.view_settings.look='AgX - Medium High Contrast';sc.render.filepath=out;bpy.ops.render.render(write_still=True)
