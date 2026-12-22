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
def area(l,r,s,e):
    a=bpy.data.lights.new('a','AREA');a.shape='RECTANGLE';a.size,a.size_y=s;a.energy=e;o=bpy.data.objects.new('a',a);o.location=l;o.rotation_euler=(Vector(r)-Vector(l)).to_track_quat('-Z','Y').to_euler();sc.collection.objects.link(o)
area((0,0,5),(0,0,0),(2.2,7),300);area((6,-3,2.6),(0,0,.6),(6,1.2),260);area((-6,-4,2.5),(0,0,.6),(5,1.2),200);area((0,8,3),(0,0,.6),(5,1.2),240);area((0,-8,3),(0,0,.6),(5,1),200)
bpy.ops.mesh.primitive_plane_add(size=60);bpy.context.object.data.materials.append(mat('floor',(.30,.31,.32),0,.4))
w=bpy.data.worlds.new('w');sc.world=w;w.use_nodes=True;w.node_tree.nodes['Background'].inputs[0].default_value=(.45,.48,.52,1);w.node_tree.nodes['Background'].inputs[1].default_value=.35
l,t,fl={'s':((13,.0,1.0),(0,.05,.72),84),'f':((5.6,-6.6,1.7),(0.05,-.15,.68),62),'r':((5.4,6.8,1.9),(.05,.15,.70),62),'F':((0,-12,1.1),(0,0,.72),150),'R':((0,12.5,1.15),(0,0,.76),160),'a':((4.2,-3.6,1.4),(.8,-1.55,.65),90),'b':((4.2,3.9,1.4),(.75,1.6,.75),90),'t':((3,-3,7),(0,-.1,.8),65)}[view]
c=bpy.data.cameras.new('c');c.lens=fl;o=bpy.data.objects.new('c',c);sc.collection.objects.link(o);sc.camera=o;o.location=l;o.rotation_euler=(Vector(t)-Vector(l)).to_track_quat('-Z','Y').to_euler()
sc.render.engine='CYCLES';sc.cycles.samples=int(os.environ.get('SA',24));sc.cycles.use_denoising=True;sc.cycles.max_bounces=5;sc.render.resolution_x=int(os.environ.get('W',1400));sc.render.resolution_y=int(sc.render.resolution_x*.5);sc.view_settings.view_transform='AgX';sc.view_settings.look='AgX - Medium High Contrast';sc.render.filepath=out;bpy.ops.render.render(write_still=True)
