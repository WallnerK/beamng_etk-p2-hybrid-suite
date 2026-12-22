"""stufen.py out.png wire(0/1): three detail levels, normals taken from the dense panel"""
import bpy,numpy as np,sys
from scipy.spatial import cKDTree
out,wire=sys.argv[1],int(sys.argv[2]);bpy.ops.wm.read_factory_settings(use_empty=True);sc=bpy.context.scene
def mat(n,c,m,r,coat=0):
    a=bpy.data.materials.new(n);a.use_nodes=True;b=a.node_tree.nodes['Principled BSDF'];b.inputs['Base Color'].default_value=(*c,1);b.inputs['Metallic'].default_value=m;b.inputs['Roughness'].default_value=r;b.inputs['Coat Weight'].default_value=coat;b.inputs['Coat Roughness'].default_value=.03;return a
G=mat('g',(.006,.045,.026),.4,.3,1);W=mat('w',(.75,.8,.8),0,.6);D=mat('d',(.32,.34,.36),0,.55)
L=lambda f,e:np.fromfile(f'/tmp/claude-0/s/208883232197/scratchpad/panel/{f}_{e}.bin','f4').reshape(-1,3,3)/1000
for k,e in enumerate((sys.argv[3],)):
    for f in('hood','fender'):
        d=L(f,'voll');n=np.cross(d[:,1]-d[:,0],d[:,2]-d[:,0]);T=cKDTree(d.reshape(-1,3));z=np.load(f'/tmp/claude-0/s/208883232197/scratchpad/panel/{f}_{e}.npz') if e in 'AB' else None;t=z['t'] if z else L(f,e);fn=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]);fn/=np.linalg.norm(fn,axis=1,keepdims=True)+1e-12
        N=[]
        for v,q in ([] if z else zip(t.reshape(-1,3),np.repeat(fn,3,0))):
            j=np.unique(np.array(T.query_ball_point(v,2e-5))//3);a=n[j];u=a/(np.linalg.norm(a,axis=1,keepdims=True)+1e-15);s=a[u@q>.90];s=s.sum(0) if len(s) else q;N.append(s/(np.linalg.norm(s)+1e-15))
        if z:N=z['n'].reshape(-1,3)
        m=bpy.data.meshes.new(f);P=t.reshape(-1,3)+[(k%2)*1.95,(k//2)*-0.0,(k//2)*-1.75];m.from_pydata(P.tolist(),[],np.arange(len(P)).reshape(-1,3).tolist());m.shade_smooth();m.normals_split_custom_set([tuple(x) for x in N]);m.materials.append(D if wire else G);o=bpy.data.objects.new(f,m);sc.collection.objects.link(o)
        if wire and e!='voll':
            c=o.copy();c.data=m.copy();c.data.materials.clear();c.data.materials.append(W);sc.collection.objects.link(c);x=c.modifiers.new('x','WIREFRAME');x.thickness=.003;x.use_even_offset=False;x.use_replace=True;x.offset=0
def area(l,r,s,e):
    a=bpy.data.lights.new('a','AREA');a.shape='RECTANGLE';a.size,a.size_y=s;a.energy=e;o=bpy.data.objects.new('a',a);o.location=l;o.rotation_euler=r;sc.collection.objects.link(o)
area((2,-1,4),(0,0,0),(7,.7),260);area((2,-6,2.2),(1.25,0,0),(8,.5),200);area((-5,-1.4,1.7),(0,-1.35,0),(.45,5),330)
w=bpy.data.worlds.new('w');sc.world=w;w.use_nodes=True;w.node_tree.nodes['Background'].inputs[0].default_value=(.12,.13,.14,1)
c=bpy.data.cameras.new('c');c.type='ORTHO';c.ortho_scale=2.2;o=bpy.data.objects.new('c',c);sc.collection.objects.link(o);sc.camera=o
from mathutils import Vector
t=Vector((-.1,-1.5,.72));dv=Vector((-2.3,-1.9,1.1)).normalized();o.location=t+dv*9;o.rotation_euler=(-dv).to_track_quat('-Z','Y').to_euler()
sc.render.engine='CYCLES';sc.cycles.samples=24;sc.cycles.use_denoising=True;sc.render.resolution_x,sc.render.resolution_y=1000,640;sc.render.filepath=out;sc.render.image_settings.file_format='PNG';bpy.ops.render.render(write_still=True)
