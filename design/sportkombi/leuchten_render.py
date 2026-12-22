"""leuchten_render.py <npz> <out.png> <lit,lit,..> <view> [px] [samples]"""
import bpy,sys,numpy as np
from mathutils import Vector
f,out,lit,view=sys.argv[1:5];W=int(sys.argv[5]) if len(sys.argv)>5 else 1000;SA=int(sys.argv[6]) if len(sys.argv)>6 else 48;lit=lit.split(',')
d=np.load(f);T=d['T'].astype(float);M=d['M'];names=[str(x) for x in d['names']];n=len(T)
bpy.ops.wm.read_factory_settings(use_empty=True);me=bpy.data.meshes.new('k');me.from_pydata(T[...,:3].reshape(-1,3).tolist(),[],np.arange(3*n).reshape(-1,3).tolist())
C=dict(paint=((.012,.045,.10),.5,.3),gap=((.002,)*3,0,.9),house=((.010,.010,.011),0,.45),bezel=((.018,.018,.02),0,.22),satin=((.22,.225,.24),1,.32),chrome=((.75,.76,.78),1,.12),drl=((.80,.82,.85),0,.3),beam=((.55,.60,.66),.0,.02),blink=((.50,.50,.48),0,.3),tail=((.30,.006,.008),0,.25),brake=((.22,.006,.008),0,.25),rev=((.5,.5,.5),0,.3))
E=dict(drl=((1,.98,.95),4),beam=((.9,.95,1),6),blink=((1,.17,.0),1.5),tail=((1,.004,.003),1.5),brake=((1,.006,.004),5),rev=((1,1,1),8))
def mat(nm):
    m=bpy.data.materials.new(nm);m.use_nodes=True;N=m.node_tree;b=N.nodes['Principled BSDF']
    if nm in('glass','smoke'):
        o=N.nodes['Material Output'];t=N.nodes.new('ShaderNodeBsdfTransparent');g=N.nodes.new('ShaderNodeBsdfGlossy');g.inputs['Roughness'].default_value=.02;x=N.nodes.new('ShaderNodeMixShader');fr=N.nodes.new('ShaderNodeFresnel');fr.inputs[0].default_value=1.45;t.inputs[0].default_value=(.97,.98,1,1) if nm=='glass' else (.62,.30,.30,1)
        N.links.new(fr.outputs[0],x.inputs[0]);N.links.new(t.outputs[0],x.inputs[1]);N.links.new(g.outputs[0],x.inputs[2]);N.links.new(x.outputs[0],o.inputs[0]);return m
    base=nm.rstrip('0123456789');c,me_,r=C[base];I=b.inputs;I['Base Color'].default_value=(*c,1);I['Metallic'].default_value=me_;I['Roughness'].default_value=r;I['Coat Weight'].default_value=1 if nm in('paint','tail','brake','bezel') else 0
    if nm in lit or base in lit: I['Emission Color'].default_value=(*E[base][0],1);I['Emission Strength'].default_value=E[base][1]
    return m
for x in names:me.materials.append(mat(x))
me.polygons.foreach_set('material_index',M.astype(int));me.polygons.foreach_set('use_smooth',np.ones(n,bool));N=T[...,3:6].reshape(-1,3);N/=np.linalg.norm(N,axis=1,keepdims=True)+1e-9;me.normals_split_custom_set(N.tolist());s=bpy.context.scene;s.collection.objects.link(bpy.data.objects.new('k',me))
sg=-1 if 'front' in f else 1
def area(l,r,sz,e):
    L=bpy.data.lights.new('a','AREA');L.shape='RECTANGLE';L.size,L.size_y=sz;L.energy=e;q=bpy.data.objects.new('a',L);q.location=l;q.rotation_euler=(Vector(r)-Vector(l)).to_track_quat('-Z','Y').to_euler();s.collection.objects.link(q)
area((.6,sg*.6,1.6),(.65,0,0),(1.6,.35),11);area((2.6,sg*.1,1.0),(.7,0,0),(.8,.5),7);area((-.6,sg*1.6,.3),(.6,0,0),(.3,1.),5)
w=bpy.data.worlds.new('w');s.world=w;w.use_nodes=True;w.node_tree.nodes['Background'].inputs[0].default_value=(.35,.40,.46,1);w.node_tree.nodes['Background'].inputs[1].default_value=.22
s.render.engine='CYCLES';s.cycles.samples=SA;s.cycles.use_denoising=True;s.cycles.max_bounces=8;s.cycles.transparent_max_bounces=12;s.render.resolution_x=W;s.render.resolution_y=int(W*.5);s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
c=bpy.data.cameras.new('c');co=bpy.data.objects.new('c',c);s.collection.objects.link(co);s.camera=co
l,t,fl={'q':((1.25,sg*1.55,.36),(.655,-sg*.085,.035),88),'v':((.60,sg*2.4,.14),(.60,0,.035),130)}[view]
c.lens=fl;co.location=l;co.rotation_euler=(Vector(t)-Vector(l)).to_track_quat('-Z','Y').to_euler();s.render.filepath=out;bpy.ops.render.render(write_still=True)
