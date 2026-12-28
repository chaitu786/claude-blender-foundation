# Foundation reel, one frame = one state(t). usage: scene.py OUTDIR pct samples frames(a-b[:step]|a,b,c)
import bpy,bmesh,sys,math,random,os,json,numpy as np
from mathutils import Vector,Matrix,noise,Euler
from bpy_extras.object_utils import world_to_camera_view as w2c
OUT,PCT,SMP,FR=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),sys.argv[4]
random.seed(4);bpy.ops.wm.read_factory_settings(use_empty=True);S=bpy.context.scene;FPS=24
with bpy.data.libraries.load(os.path.join(os.path.dirname(os.path.abspath(__file__)),'house.blend')) as (a,b):b.objects=a.objects
L0={o.name:o for o in b.objects}
def rgb(h):
    c=[int(h[i:i+2],16)/255 for i in(1,3,5)];return tuple(x/12.92 if x<=.04045 else((x+.055)/1.055)**2.4 for x in c)+(1,)
def smooth(a,b,x):
    if a==b:return float(x>=a)
    u=min(1,max(0,(x-a)/(b-a)));return u*u*(3-2*u)
def eo(a,b,x):u=min(1,max(0,(x-a)/(b-a)));return 1-(1-u)**3
def bounce(a,b,x):
    u=min(1,max(0,(x-a)/(b-a)))
    if u<.62:return (u/.62)**2
    v=(u-.62)/.38;return 1-.055*math.sin(math.pi*v)*(1-v)
def add(name,me,mats=()):
    o=bpy.data.objects.new(name,me);S.collection.objects.link(o)
    for m in mats:me.materials.append(m)
    return o
# ------------------------------------------------ crack path: x on the front wall for a height z
CR=[(.0,.42),(.34,.9),(.05,1.35),(.42,1.8),(.1,2.35),(.5,2.75),(-.05,3.25),(.3,3.75),(-.35,4.2),(.05,4.7),(-.6,5.2),(-.2,5.7),(-.85,6.25),(-.45,6.75),(-1.0,7.15),(-.75,7.6),(-1.0,8.0),(-.9,9.7)]
_r=random.Random(3);_q=[CR[0]]
for (x0,z0),(x1,z1) in zip(CR,CR[1:]):
    for u in(.36,.7):_q.append((x0+(x1-x0)*u+_r.uniform(-.09,.09),z0+(z1-z0)*u))
    _q.append((x1,z1))
CR=_q
def crx(z):
    if z<=CR[0][1]:return CR[0][0]
    for (x0,z0),(x1,z1) in zip(CR,CR[1:]):
        if z<=z1:return x0+(x1-x0)*(z-z0)/(z1-z0)
    return CR[-1][0]
# crack picture for the plaster: value = when the line reaches this pixel (0..1), white = never
from PIL import Image,ImageDraw
IW,IH=2200,1600                                    # covers x -5.5..5.5, z 0..8
px=lambda x,z:((x+5.5)*200,IH-z*200)
im=Image.new('L',(IW,IH),255);d=ImageDraw.Draw(im);R=random.Random(11)
def jag(p0,p1,t0,t1,w0,w1,amp,n):
    P=[]
    for i in range(n+1):
        u=i/n;P.append((p0[0]+(p1[0]-p0[0])*u+(R.uniform(-amp,amp) if 0<i<n else 0),p0[1]+(p1[1]-p0[1])*u+(R.uniform(-amp,amp) if 0<i<n else 0)))
    for i in range(n):
        u=i/n;d.line([px(*P[i]),px(*P[i+1])],fill=int((t0+(t1-t0)*u)*235),width=max(1,round(w0+(w1-w0)*u)))
    return P
Rj=[(-2.1,2.75,-.9,3.55),(-2.1,4.6,-1.0,3.9),(-2.1,6.3,-1.3,7.1),(1.5,2.75,.6,3.6),(1.5,4.6,.5,3.95),(1.5,6.3,.3,7.1),(1.5,1.25,.7,.5),(4.0,2.75,4.8,3.6),(4.0,4.6,4.7,4.0),(4.0,1.25,4.8,.5),(4.0,6.3,4.8,7.0),(-2.1,1.25,-1.2,.5)]
for i,(x0,z0,x1,z1) in enumerate(Rj):
    t=.25+.05*i%.5;P=jag((x0,z0),(x1,z1),t,t+.35,7,2,.07,9)
    for q in P[2:8:2]:jag(q,(q[0]+R.uniform(-.5,.5),q[1]+R.uniform(-.4,.4)),t+.2,t+.45,3,1,.04,5)
for (x0,z0),(x1,z1) in zip(CR,CR[1:]):
    if z0>7.1:break
    for _ in range(2):jag((x0,z0),(x0+R.choice((-1,1))*R.uniform(.3,.9),z0+R.uniform(-.4,.4)),.1+z0/12,.35+z0/12,5,1,.06,6)
im.save('/tmp/crack.png');CIM=bpy.data.images.load('/tmp/crack.png');CIM.colorspace_settings.name='Non-Color'
# ------------------------------------------------ house materials
def fix(m,clip=None,cracks=False):
    """copy that sticks to the moving house; clip = L/R side of the crack; cracks = drawn cracks"""
    m=m.copy();N,L=m.node_tree.nodes,m.node_tree.links
    tc=N.new('ShaderNodeTexCoord')
    for g in [n for n in N if n.type=='NEW_GEOMETRY']:
        for l in list(g.outputs['Position'].links):s=l.to_socket;L.remove(l);L.new(tc.outputs['Object'],s)
    for oi in [n for n in N if n.type=='OBJECT_INFO']:
        g=N.new('ShaderNodeNewGeometry')
        for l in list(oi.outputs['Random'].links):s=l.to_socket;L.remove(l);L.new(g.outputs['Random Per Island'],s)
    out=next(n for n in N if n.type=='OUTPUT_MATERIAL')
    if cracks:
        b=next(n for n in N if n.type=='BSDF_PRINCIPLED');mp=N.new('ShaderNodeMapping');mp.vector_type='POINT'
        sx=N.new('ShaderNodeSeparateXYZ');cx=N.new('ShaderNodeCombineXYZ');L.new(tc.outputs['Object'],sx.inputs[0])
        def ma(op,a,b_):
            q=N.new('ShaderNodeMath');q.operation=op
            for i,v in enumerate((a,b_)):
                if isinstance(v,(int,float)):q.inputs[i].default_value=v
                else:L.new(v,q.inputs[i])
            return q.outputs[0]
        L.new(ma('DIVIDE',ma('ADD',sx.outputs[0],5.5),11),cx.inputs[0]);L.new(ma('DIVIDE',sx.outputs[2],8),cx.inputs[1])
        ti=N.new('ShaderNodeTexImage');ti.image=CIM;ti.extension='CLIP';L.new(cx.outputs[0],ti.inputs[0])
        th=N.new('ShaderNodeValue');th.name='REV';th.outputs[0].default_value=0
        hit=ma('MULTIPLY',ma('LESS_THAN',ti.outputs[0],th.outputs[0]),ma('LESS_THAN',sx.outputs[1],-3.9))
        mx=N.new('ShaderNodeMix');mx.data_type='RGBA';L.new(hit,mx.inputs[0]);old=b.inputs['Base Color'].links[0].from_socket
        L.new(old,mx.inputs[6]);mx.inputs[7].default_value=rgb('#2a1a12');L.new(mx.outputs[2],b.inputs['Base Color'])
    if clip:
        cv=N.new('ShaderNodeFloatCurve');c=cv.mapping.curves[0]
        for i,(x,z) in enumerate(CR):
            p=(z/10,(x+2)/4)
            if i<2:c.points[i].location=p
            else:c.points.new(*p)
        for p in c.points:p.handle_type='VECTOR'
        cv.mapping.update();sx=N.new('ShaderNodeSeparateXYZ');L.new(tc.outputs['Object'],sx.inputs[0])
        def M(op,a,b_):
            q=N.new('ShaderNodeMath');q.operation=op
            for i,v in enumerate((a,b_)):
                if isinstance(v,(int,float)):q.inputs[i].default_value=v
                else:L.new(v,q.inputs[i])
            return q.outputs[0]
        L.new(M('DIVIDE',sx.outputs[2],10),cv.inputs[1])
        nz=N.new('ShaderNodeTexNoise');nz.inputs['Scale'].default_value=5;L.new(tc.outputs['Object'],nz.inputs[0])
        line=M('ADD',M('SUBTRACT',M('MULTIPLY',cv.outputs[0],4),2),M('MULTIPLY',M('SUBTRACT',nz.outputs[0],.5),.3))
        s=M('LESS_THAN' if clip=='L' else 'GREATER_THAN',sx.outputs[0],line)
        old=out.inputs['Surface'].links[0].from_socket;ms=N.new('ShaderNodeMixShader');tr=N.new('ShaderNodeBsdfTransparent')
        L.new(s,ms.inputs[0]);L.new(tr.outputs[0],ms.inputs[1]);L.new(old,ms.inputs[2]);L.new(ms.outputs[0],out.inputs['Surface'])
    return m
WH=[];WL=[];WR=[]              # whole house parts (g,f,r) / left / right piece
REV=[];cache={}
def fm(m,clip,cr):
    k=(m.name,clip,cr)
    if k not in cache:
        cache[k]=fix(m,clip,cr)
        if cr:REV.append(cache[k].node_tree.nodes['REV'])
    return cache[k]
def smoothoff(me):me.polygons.foreach_set('use_smooth',[False]*len(me.polygons))
for n,o in L0.items():
    if n[:2]!='H_':continue
    m=o.data.materials[0];skin='PlasterWhite' in m.name or 'Terracotta' in m.name
    q=add('W'+n,o.data.copy());q.data.materials.clear();q.data.materials.append(fm(m,None,False));q['part']=n[2];WH.append(q)
    bm=bmesh.new();bm.from_mesh(o.data)
    for f in list(bm.faces):f.tag=False
    def near(lo,hi):
        F=[f for f in bm.faces if min(v.co.x for v in f.verts)<.95 and max(v.co.x for v in f.verts)>-1.4 and min(v.co.z for v in f.verts)<hi-1e-5 and max(v.co.z for v in f.verts)>lo+1e-5]
        return list({x for f in F for x in(*f.verts,*f.edges)})+F
    for x,z in CR:bmesh.ops.bisect_plane(bm,geom=near(z,z),dist=1e-5,plane_co=(0,0,z),plane_no=(0,0,1))
    for (x0,z0),(x1,z1) in zip(CR,CR[1:]):
        g=near(z0,z1)
        if g:bmesh.ops.bisect_plane(bm,geom=g,dist=1e-5,plane_co=(x0,0,z0),plane_no=Vector((z1-z0,0,-(x1-x0))).normalized())
    me=bpy.data.meshes.new(n+'cut');bm.to_mesh(me);bm.free()
    for side,lst in(('L',WL),('R',WR)):
        b2=bmesh.new();b2.from_mesh(me);bmesh.ops.delete(b2,geom=[f for f in b2.faces if ((c:=f.calc_center_median()).x>crx(c.z))==(side=='L')],context='FACES')
        m2=bpy.data.meshes.new(n+side);b2.to_mesh(m2);b2.free();m2.materials.clear();m2.materials.append(fm(m,None,skin));lst.append(add(n+side,m2))
# ------------------------------------------------ simple boxes
_m={}
def mat(name,col,col2=None,rough=.85,sc=2.,bump=.3,emit=0):
    if name in _m:return _m[name]
    m=bpy.data.materials.new(name);m.use_nodes=True;N,L=m.node_tree.nodes,m.node_tree.links;b=N['Principled BSDF'];b.inputs['Roughness'].default_value=rough
    tc=N.new('ShaderNodeTexCoord');n=N.new('ShaderNodeTexNoise');n.inputs['Scale'].default_value=sc;n.inputs['Detail'].default_value=8;L.new(tc.outputs['Object'],n.inputs[0])
    r=N.new('ShaderNodeValToRGB');r.color_ramp.elements[0].position,r.color_ramp.elements[1].position=.35,.65;r.color_ramp.elements[0].color=rgb(col);r.color_ramp.elements[1].color=rgb(col2 or col)
    L.new(n.outputs[0],r.inputs[0]);L.new(r.outputs[0],b.inputs['Base Color'])
    if bump:
        n2=N.new('ShaderNodeTexNoise');n2.inputs['Scale'].default_value=sc*9;n2.inputs['Detail'].default_value=6;L.new(tc.outputs['Object'],n2.inputs[0])
        bp=N.new('ShaderNodeBump');bp.inputs['Strength'].default_value=bump;bp.inputs['Distance'].default_value=.05;L.new(n2.outputs[0],bp.inputs['Height']);L.new(bp.outputs[0],b.inputs['Normal'])
    if emit:b.inputs['Emission Color'].default_value=rgb(col);b.inputs['Emission Strength'].default_value=emit
    _m[name]=m;return m
def box(name,x0,x1,y0,y1,z0,z1,m,bev=.025):
    bm=bmesh.new();bmesh.ops.create_cube(bm,size=1)
    for v in bm.verts:v.co=Vector((x0+(v.co.x+.5)*(x1-x0),y0+(v.co.y+.5)*(y1-y0),z0+(v.co.z+.5)*(z1-z0)))
    if bev:bmesh.ops.bevel(bm,geom=bm.edges[:],offset=bev,segments=2,affect='EDGES')
    me=bpy.data.meshes.new(name);bm.to_mesh(me);bm.free();return add(name,me,[m])
CONC=mat('conc','#9d9b95','#bdbab2',.8,2.2,.25);CON2=mat('conc2','#b4b0a6','#cbc7bc',.85,3,.35);PCC=mat('pcc','#7f7d78','#a19e96',.95,5,.6)
BEAM=mat('beam','#c9c5ba','#dedad0',.75,2.4,.2);RUB=mat('rubble','#7d6a55','#9a8468',.95,4,.8)
XS,YS=(-5,0,5),(-4,0,4);C=.19
def footset(tag,hw,zb,th):
    o=[]
    for y in YS:
        for x in XS:
            a=box(tag+'F',x-hw,x+hw,y-hw,y+hw,zb,zb+th,CONC);e=box(tag+'P',x-hw*.6,x+hw*.6,y-hw*.6,y+hw*.6,zb+th,zb+th+.24,CONC) if hw>.8 else None
            c=box(tag+'C',x-C,x+C,y-C,y+C,zb+th,.46,CON2)
            o.append((x,y,a,e,c))
    return o
BAD=footset('b',.48,-1.45,.26)
BADW=[box('plinthL',-5.2,-.02,-4.17,4.17,-.12,.34,RUB),box('plinthR',.02,5.2,-4.17,4.17,-.12,.34,RUB)]
ZF=-2.75
GOOD=footset('g',1.12,ZF+.2,.34);PC=[box('pcc',x-1.4,x+1.4,y-1.4,y+1.4,ZF,ZF+.2,PCC,.02) for y in YS for x in XS]
BM=[]
for y in YS:
    for a,b_ in((-5,0),(0,5)):BM.append(('x',a,box('pb',a-(C+.03 if a<0 else -.24),b_+(C+.03 if b_>0 else .235),y-.23,y+.23,-.16,.42,BEAM)))
for x in XS:
    for a,b_ in((-4,0),(0,4)):BM.append(('y',a,box('pb',x-.23,x+.23,a,b_,-.155,.415,BEAM)))
# ------------------------------------------------ ground, cut open at y=-4
YC=-4.0
def fillmask(x,z):                                   # 1 = loose fill
    n=noise.noise(Vector((x*.7,z*.7,3)))*.45+noise.noise(Vector((x*2.5,z*2.5,8)))*.12
    return smooth(-.07,.07,min(x-(.75-z*.42)+n,z+2.62-.1*math.sin(x*.8)+n*.35))
def soilmat(name,plug=False):
    m=bpy.data.materials.new(name);m.use_nodes=True;N,L=m.node_tree.nodes,m.node_tree.links;b=N['Principled BSDF'];b.inputs['Roughness'].default_value=.95
    at=N.new('ShaderNodeAttribute');at.attribute_name='fill';tc=N.new('ShaderNodeTexCoord');sx=N.new('ShaderNodeSeparateXYZ');L.new(tc.outputs['Object'],sx.inputs[0])
    def ramp(sc,stops,det=8,vec=None):
        n=N.new('ShaderNodeTexNoise');n.inputs['Scale'].default_value=sc;n.inputs['Detail'].default_value=det;L.new(vec or tc.outputs['Object'],n.inputs[0]);r=N.new('ShaderNodeValToRGB')
        r.color_ramp.elements[0].position=.3;r.color_ramp.elements[0].color=rgb(stops[0]);r.color_ramp.elements[1].position=.7;r.color_ramp.elements[1].color=rgb(stops[-1])
        for i,s in enumerate(stops[1:-1]):e=r.color_ramp.elements.new(.3+.4*(i+1)/(len(stops)-1));e.color=rgb(s)
        L.new(n.outputs[0],r.inputs[0]);return r.outputs[0]
    mp=N.new('ShaderNodeMapping');mp.inputs['Scale'].default_value=(.25,.25,2.2);L.new(tc.outputs['Object'],mp.inputs[0])
    firm=ramp(1.6,('#3f2a1d','#5d3e29','#7a5537'),8,mp.outputs[0]);loose=ramp(2.6,('#8a714f','#b39669','#cfb58a'));comp=ramp(1.8,('#6d4a31','#7d583b'))
    def mixc(f,a,c):
        q=N.new('ShaderNodeMix');q.data_type='RGBA'
        if isinstance(f,(int,float)):q.inputs[0].default_value=f
        else:L.new(f,q.inputs[0])
        L.new(a,q.inputs[6])
        if isinstance(c,tuple):q.inputs[7].default_value=c
        else:L.new(c,q.inputs[7])
        return q
    q=mixc(at.outputs['Fac'],firm,loose);col=q.outputs[2]
    cmpn=mixc(0.,col,comp);cmpn.name='COMP';col=cmpn.outputs[2]
    def M(op,a,b_):
        k=N.new('ShaderNodeMath');k.operation=op
        for i,v in enumerate((a,b_)):
            if isinstance(v,(int,float)):k.inputs[i].default_value=v
            else:L.new(v,k.inputs[i])
        return k.outputs[0]
    nn=N.new('ShaderNodeTexNoise');nn.inputs['Scale'].default_value=1.5;L.new(tc.outputs['Object'],nn.inputs[0])
    top=M('GREATER_THAN',M('ADD',sx.outputs[2],M('MULTIPLY',nn.outputs[0],.3)),-.12);col=mixc(top,col,rgb('#33251a')).outputs[2]
    red=N.new('ShaderNodeValue');red.name='RED';red.outputs[0].default_value=0
    L.new(col,b.inputs['Base Color']);b.inputs['Emission Color'].default_value=rgb('#ff3a1c');L.new(M('MULTIPLY',at.outputs['Fac'],red.outputs[0]),b.inputs['Emission Strength'])
    n2=N.new('ShaderNodeTexNoise');n2.inputs['Scale'].default_value=9;n2.inputs['Detail'].default_value=10;L.new(tc.outputs['Object'],n2.inputs[0]);bp=N.new('ShaderNodeBump');bp.inputs['Strength'].default_value=.7;bp.inputs['Distance'].default_value=.07;L.new(n2.outputs[0],bp.inputs['Height']);L.new(bp.outputs[0],b.inputs['Normal'])
    if plug:
        lv=N.new('ShaderNodeValue');lv.name='LEV';lv.outputs[0].default_value=9
        s=M('LESS_THAN',sx.outputs[2],lv.outputs[0]);ms=N.new('ShaderNodeMixShader');tr=N.new('ShaderNodeBsdfTransparent');out=N['Material Output']
        L.new(s,ms.inputs[0]);L.new(tr.outputs[0],ms.inputs[1]);L.new(b.outputs[0],ms.inputs[2]);L.new(ms.outputs[0],out.inputs[0])
    return m
SO=soilmat('soil');PL=soilmat('plug',True)
PX=6.75;inpit=lambda x,z:abs(x)<PX-(z*.0) and z>ZF
def grid(name,m,keep,ax='xz',rng=(-16,16,-11,0),st=.07,plane=YC,fillk=True):
    nx=round((rng[1]-rng[0])/st);nz=round((rng[3]-rng[2])/st);V=[];Fc=[];A=[];idx={}
    for j in range(nz+1):
        for i in range(nx+1):
            x=rng[0]+i*st;z=rng[2]+j*st
            if rng[3]-z<1e-6:z=rng[3]
            f=fillmask(x,z) if fillk else 0
            if ax=='xz':
                p=Vector((x,plane,z));edge=min(1,(0-z)*3+.25) 
                dsp=(noise.fractal(p*1.1,1,2,4)*.10+f*(noise.cell(p*4.2)*.05+abs(noise.fractal(p*3.5,1,2,3))*.16))*edge
                V.append((x,plane-dsp,z))
            elif ax=='yz':V.append((plane+noise.fractal(Vector((x,z,plane)),1,2,4)*.12,x,z))
            else:V.append((x,z,plane+noise.fractal(Vector((x*.8,z*.8,plane)),1,2,4)*.10))
            A.append(f)
    for j in range(nz):
        for i in range(nx):
            if keep(rng[0]+(i+.5)*st,rng[2]+(j+.5)*st):a=j*(nx+1)+i;Fc.append((a,a+1,a+nx+2,a+nx+1))
    me=bpy.data.meshes.new(name);me.from_pydata(V,[],Fc);at=me.attributes.new('fill','FLOAT','POINT');at.data.foreach_set('value',A);me.polygons.foreach_set('use_smooth',[True]*len(Fc));me.update()
    return add(name,me,[m])
BASE=grid('base',SO,lambda x,z:not inpit(x,z));PLUG=grid('plug',PL,inpit)
PITW=[grid('pitback',SO,lambda x,z:True,rng=(-PX-.1,PX+.1,ZF-.2,0),st=.12,plane=5.4,fillk=False),grid('pitL',SO,lambda x,z:True,'yz',(YC,5.5,ZF-.2,0),.12,-PX,False),grid('pitR',SO,lambda x,z:True,'yz',(YC,5.5,ZF-.2,0),.12,PX,False),grid('pitF',SO,lambda x,z:True,'xy',(-PX-.1,PX+.1,YC-.22,5.5),.12,ZF-.03,False)]
CAP=grid('cap',mat('capsoil','#5d4029','#86613f',.95,2.4,.8),lambda x,z:True,'xy',(-PX,PX,YC-.02,5.4),.1,0,False)
# lawn (behind the cut) with a hole for the pit, plus grass
GR=mat('lawn','#557a35','#84a04b',.8,.9,.4)
def rect(n,x0,x1,y0,y1,z,m):me=bpy.data.meshes.new(n);me.from_pydata([(x0,y0,z),(x1,y0,z),(x1,y1,z),(x0,y1,z)],[],[(0,1,2,3)]);return add(n,me,[m])
for i,a in enumerate(((-90,-PX,YC,5.4),(PX,90,YC,5.4),(-90,90,5.4,160))):rect('lawn%d'%i,*a,.0,GR)
LID=rect('lid',-PX,PX,YC,5.4,-.002,GR)
def blades(name,n,ar,h,no=()):
    v,f=[],[]
    while len(f)<n:
        x,y=random.uniform(*ar[:2]),random.uniform(*ar[2:])
        if any(a<x<b_ and c<y<e for a,b_,c,e in no):continue
        a=random.uniform(0,6.283);hh=h*random.uniform(.5,1.3);dx,dy=math.cos(a)*.022,math.sin(a)*.022;k=len(v)
        v+=[(x-dx,y-dy,0),(x+dx,y+dy,0),(x+random.uniform(-.4,.4)*hh,y+random.uniform(-.4,.4)*hh,hh)];f.append((k,k+1,k+2))
    me=bpy.data.meshes.new(name);me.from_pydata(v,[],f);return add(name,me,[L0['M_LAWN'].data.materials[0]])
blades('grassO',52000,(-13,13,YC-.02,9),.17,[(-PX,PX,YC-1,5.4)]);GI=blades('grassI',15000,(-PX,PX,YC-.02,5.4),.17,[(-5.2,5.2,-3.99,4.2)])
for i,(k,x,y,s,r) in enumerate([(0,-9.2,3,1.35,0),(1,-8.3,9,1.5,1),(0,9.6,7.5,1.5,2),(1,11.5,2.5,1.3,3),(0,-14,12,1.8,4),(0,3,17,1.8,5),(1,-4,16,2,2),(0,15,16,2,1),(0,-20,22,2.2,3),(0,22,26,2.3,2),(1,9,25,2.2,4),(0,-9,27,2.2,0)]):
    for t in(('T_TreeLeaves','T_Trunk'),('T_TreeLeaves2','T_Trunk2'))[k]:o=add('tree',L0[t].data);o.location=(x,y,0);o.scale=(s,)*3;o.rotation_euler.z=r*1.1
# stones and rubble in the loose fill
def rock(m,seed):
    bm=bmesh.new();bmesh.ops.create_icosphere(bm,subdivisions=2,radius=1)
    for v in bm.verts:v.co*=1+noise.noise(v.co*1.3+Vector((seed*9,0,0)))*.55
    me=bpy.data.meshes.new('rock');bm.to_mesh(me);bm.free();me.materials.append(m);return me
RK=[rock(mat('r1','#8d8577','#b5ac9a',.9,2,.4),1),rock(mat('r2','#6f665a','#8f8576',.9,2,.4),2),rock(mat('r3','#c2a67c','#a98d63',.95,2,.4),3)]
bme=bpy.data.meshes.new('bk');bm=bmesh.new();bmesh.ops.create_cube(bm,size=1);bmesh.ops.bevel(bm,geom=bm.edges[:],offset=.04,segments=1,affect='EDGES');bm.to_mesh(bme);bm.free();bme.materials.append(mat('brk','#a14d2e','#bd6540',.9,3,.3))
ROCK=[]
while len(ROCK)<330:
    x,z=random.uniform(.2,9),random.uniform(-2.7,-.15)
    if fillmask(x,z)<.95:continue
    s=random.choice((.05,.06,.08,.1,.14,.2))*random.uniform(.7,1.2);bk=random.random()<.13
    o=bpy.data.objects.new('rk',bme if bk else random.choice(RK));S.collection.objects.link(o);o.location=(x,YC-.05-s*.25,z);o.scale=(.26,.12,.09) if bk else (s,s*.8,s*.75);o.rotation_euler=[random.uniform(0,6) for _ in'xyz'];ROCK.append((o,x,z,abs(x)<PX))
DEBR=[]                                             # plaster and brick bits thrown from the crack
for i in range(90):
    z=random.uniform(1,7.8);o=bpy.data.objects.new('db',bme if i%2 else rock(L0['H_g_PlasterWhiteWipe'].data.materials[0],i) if i<12 else random.choice(RK[:1]));S.collection.objects.link(o)
    s=random.uniform(.04,.15);DEBR.append((o,Vector((crx(z)+random.uniform(-.1,.2),-4.3,z)),Vector((random.uniform(-1.6,1.8),random.uniform(-3.2,-.6),random.uniform(-.3,2.4))),random.uniform(0,.55),s,[random.uniform(-9,9) for _ in'xyz']))
# soft dust: camera-facing cards
dm=bpy.data.materials.new('dust');dm.use_nodes=True;N,L=dm.node_tree.nodes,dm.node_tree.links;N.clear()
_o,_x,_t,_d=[N.new(k) for k in('ShaderNodeOutputMaterial','ShaderNodeMixShader','ShaderNodeBsdfTransparent','ShaderNodeEmission')];_d.inputs[0].default_value=rgb('#d9c3a3');_d.inputs[1].default_value=.85
_c,_g,_n,_i,_l=[N.new(k) for k in('ShaderNodeTexCoord','ShaderNodeTexGradient','ShaderNodeTexNoise','ShaderNodeObjectInfo','ShaderNodeVectorMath')];_g.gradient_type='SPHERICAL';_n.inputs['Scale'].default_value=1.6;_n.inputs['Detail'].default_value=6
def _M(op,a,b_):
    k=N.new('ShaderNodeMath');k.operation=op
    for i,v in enumerate((a,b_)):
        if isinstance(v,(int,float)):k.inputs[i].default_value=v
        else:L.new(v,k.inputs[i])
    return k.outputs[0]
_l.operation='ADD';L.new(_c.outputs['Object'],_l.inputs[0]);L.new(_i.outputs['Location'],_l.inputs[1]);L.new(_l.outputs[0],_n.inputs[0]);L.new(_c.outputs['Object'],_g.inputs[0])
_k=N.new('ShaderNodeMath');_k.operation='MULTIPLY';_k.use_clamp=True;L.new(_M('MULTIPLY',_g.outputs[1],_M('MULTIPLY',_M('SUBTRACT',_n.outputs[0],.32),3.2)),_k.inputs[0]);L.new(_i.outputs['Alpha'],_k.inputs[1])
L.new(_k.outputs[0],_x.inputs[0]);L.new(_t.outputs[0],_x.inputs[1]);L.new(_d.outputs[0],_x.inputs[2]);L.new(_x.outputs[0],_o.inputs[0])
DUST=[]
for i in range(26):
    me=bpy.data.meshes.new('d');me.from_pydata([(-1,-1,0),(1,-1,0),(1,1,0),(-1,1,0)],[],[(0,1,2,3)]);o=add('dust',me,[dm]);o.visible_shadow=False;o.visible_diffuse=False;o.visible_glossy=False;DUST.append((o,random.random(),random.uniform(-1,1),random.uniform(0,1)))
# ------------------------------------------------ light, sky, camera
sun=bpy.data.objects.new('Sun',bpy.data.lights.new('Sun','SUN'));S.collection.objects.link(sun);sun.data.energy=4.6;sun.data.color=rgb('#ffe2bd')[:3];sun.data.angle=math.radians(1.6);sun.rotation_euler=(math.radians(50),0,math.radians(-47))
fl=bpy.data.objects.new('Fill',bpy.data.lights.new('Fill','AREA'));S.collection.objects.link(fl);fl.data.energy=650;fl.data.size=14;fl.data.color=rgb('#ffd9b0')[:3];fl.location=(6,-22,-2);fl.rotation_euler=(math.radians(92),0,math.radians(12))
W=bpy.data.worlds.new('W');S.world=W;W.use_nodes=True;N,L=W.node_tree.nodes,W.node_tree.links;N.clear()
wo,mx,lp,am,bg,tc,sp,rp=[N.new(k) for k in('ShaderNodeOutputWorld','ShaderNodeMixShader','ShaderNodeLightPath','ShaderNodeBackground','ShaderNodeBackground','ShaderNodeTexCoord','ShaderNodeSeparateXYZ','ShaderNodeValToRGB')]
am.inputs[0].default_value=rgb('#b9cdf0');am.inputs[1].default_value=.7;L.new(tc.outputs['Generated'],sp.inputs[0]);L.new(sp.outputs[2],rp.inputs[0])
e=rp.color_ramp.elements;e[0].position=0;e[0].color=rgb('#f6d9b4');e[1].position=.42;e[1].color=rgb('#4f86bd');k=rp.color_ramp.elements.new(.12);k.color=rgb('#c9d6da')
L.new(rp.outputs[0],bg.inputs[0]);L.new(lp.outputs[0],mx.inputs[0]);L.new(am.outputs[0],mx.inputs[1]);L.new(bg.outputs[0],mx.inputs[2]);L.new(mx.outputs[0],wo.inputs[0])
cam=bpy.data.cameras.new('c');co=bpy.data.objects.new('c',cam);S.collection.objects.link(co);S.camera=co;cam.sensor_fit='VERTICAL';cam.sensor_height=36;cam.lens=50;cam.clip_end=500
def look(az,el,di,tg):
    a,e_=math.radians(az),math.radians(el);tg=Vector(tg);co.location=tg+Vector((math.sin(a)*math.cos(e_),-math.cos(a)*math.cos(e_),math.sin(e_)))*di;co.rotation_euler=(tg-co.location).to_track_quat('-Z','Y').to_euler()
def path(t,K):
    if t<=K[0][0]:return K[0][1:]
    for a,b_ in zip(K,K[1:]):
        if t<=b_[0]:u=smooth(a[0],b_[0],t);return [p+(q-p)*u for p,q in zip(a[1:],b_[1:])]
    return K[-1][1:]
# ------------------------------------------------ state
def vis(objs,on):
    for o in objs:o.hide_render=not on
allof=lambda s:[q for r in s for q in r[2:] if q]
def wrong(on,sink=0,rev=0,red=0):
    vis(WL+WR+BADW+allof(BAD),on)
    if not on:return
    th=math.radians(3.1)*sink;p=Vector((.05,0,.40));M_=Matrix.Translation(Vector((.03*sink,0,-.05*sink)))@Matrix.Translation(p)@Matrix.Rotation(th,4,'Y')@Matrix.Translation(-p)
    for o in WR+[BADW[1]]:o.matrix_world=M_
    for x,y,a,e_,c in BAD:
        if x>1:
            for q in(a,c):q.matrix_world=M_
    for n in REV:n.outputs[0].default_value=rev
    for o,x,z,_ in ROCK:
        u=sink*smooth(.8,4.5,x)*smooth(-2.7,-1.2,z);o.location.z=z-.30*u*(1 if z>-1.7 else .45);o.location.x=x+(.12*u if x>5 else -.1*u if x<4.4 else 0)
    for m in(SO,PL):m.node_tree.nodes['RED'].outputs[0].default_value=red
def ground(level,comp=0):                             # level 0 = untouched, ZF = fully dug
    full=level>-.01;dug=not full
    PL.node_tree.nodes['LEV'].outputs[0].default_value=9 if full else level;PL.node_tree.nodes['COMP'].inputs[0].default_value=comp
    vis([LID,GI],full);vis([CAP],dug and level>ZF+.03);CAP.location.z=level;vis(PITW,dug)
    for o,x,z,p in ROCK:o.hide_render=p and (comp>.5 or z>level-.05)
def good(on,pcc=1,ft=1,col=1,beam=1,h=(1,1,1)):
    for i,o in enumerate(PC):u=eo(i*.03,.6+i*.03,pcc);o.hide_render=not on or u<=0;o.location.z=(1-u)*2.2;
    for i,(x,y,a,e_,c) in enumerate(GOOD):
        u=bounce(i*.04,.6+i*.04,ft);z=(1-u)*4
        for q in(a,e_):q.hide_render=not on or ft<=i*.04;q.location.z=z
        u=eo(i*.03,.7+i*.03,col);c.hide_render=not on or u<=0;c.scale.z=max(u,.001);c.location.z=(ZF+.54)*(1-u)
    for i,(ax,s,o) in enumerate(BM):
        u=eo(i*.03,.6+i*.03,beam);o.hide_render=not on or u<=0
        if ax=='x':o.scale=(max(u,.001),1,1);o.location.x=(s-C)*(1-u)
        else:o.scale=(1,max(u,.001),1);o.location.y=s*(1-u)
    for o in WH:
        u=h['gfr'.index(o['part'])];o.hide_render=not on or u<=0;o.location.z=(1-bounce(0,1,u))*13
def dust(ev,t):                                      # ev: (start, x0,x1,z,size,strength)
    for i,(o,r,sg,ph) in enumerate(DUST):
        o.hide_render=True
        k=i%len(ev) if ev else 0
        if not ev:continue
        t0,x0,x1,z0,z1,sz,st=ev[k];u=(t-t0-ph*.25)/1.5
        if not 0<u<1:continue
        o.hide_render=False;x=x0+(x1-x0)*r;o.location=(x+sg*u*.9,-4.75-ph*.9,z0+(z1-z0)*ph+u*.9);s=sz*(.35+1.1*eo(0,1,u))*(.7+.6*r);o.scale=(s,s,s);o.rotation_euler=co.rotation_euler;o.color=(1,1,1,st*(1-u)**1.4*min(1,u*8))
def debris(t0,t):
    for o,p,v,dl,s,r in DEBR:
        u=t-t0-dl;o.hide_render=not 0<=u<1.7
        if o.hide_render:continue
        q=p+v*u+Vector((0,0,-4.9*u*u))
        if q.z<.1 and q.y>YC-.1:q.z=.06
        o.location=q;o.scale=(s*1.6,s*.8,s*.6);o.rotation_euler=[a*u for a in r]
# timeline (seconds)
T=dict(rew=(2.75,3.35),sink=(6.9,8.3),clear=10.55,dig=(11.0,13.0),pcc=(13.3,14.4),ft=(14.7,15.9),col=(15.7,16.6),beam=(17.5,18.8),fill=(18.7,19.7),h0=(19.4,20.1),h1=(19.85,20.55),h2=(20.3,20.95),end=23.6)
CAMW=[(0,17,5,25.5,(-.1)),(2.75,11,4,24,0)]
def ip(k,t):a,b_=T[k];return min(1,max(0,(t-a)/(b_-a)))
def state(t,shot=None):
    tags=[]
    if shot=='A':                                    # comparison picture, wrong half
        good(False);ground(0);wrong(True,1,.96,.10);debris(-9,t);dust([],t);look(13-2*t/3,3,33,(.1,-4,2.9));return tags
    if shot=='B':
        wrong(False);good(True);ground(-.012,1);vis([LID,GI],True);debris(-9,t);dust([],t);look(13-2*t/3,3,33,(.1,-4,2.9))
        for m in(SO,PL):m.node_tree.nodes['RED'].outputs[0].default_value=0
        return tags
    if t<T['clear']:
        good(False);ground(0)
        if t<T['rew'][1]:
            s=(.22+.78*eo(0,.9,t)+.05*math.sin(t*26)*math.exp(-t*2.2))*(1-smooth(*T['rew'],t));rv=min(.96,.35+t*.9)*(1-smooth(*T['rew'],t));wrong(True,s,rv,0);debris(-.18,t);dust([(-.35,-1.2,.6,1,7.5,1.5,.75),(-.3,1,6.5,-.1,.4,1.5,.8)],t)
        else:
            q=smooth(*T['sink'],t);wob=.03*math.sin(t*30)*(1 if T['sink'][0]<t<T['sink'][1]+.3 else 0);wrong(True,max(0,q+wob*q),ip('sink',t)*.96 if t>T['sink'][0] else 0,.16*smooth(5.0,5.6,t)+.35*q*(1-.5*smooth(8.6,9.4,t)))
            debris(T['sink'][0]+.55,t);dust([(T['sink'][0]+.5,-1.2,.6,1,7.5,1.5,.7),(T['sink'][0]+.2,1,6.5,-.1,.4,1.5,.8)],t)
        a=path(t,[(0,25,5,26,.5,3.9),(2.6,19,4,23.5,.1,4.1),(4.3,12,2,32,.15,1.7),(6.9,8,1,31,.2,1.6),(9.2,16,3,29.5,.4,2.4),(10.55,18,4,30,.4,2.2)]);sh=.05*math.exp(-t*2.5) if t<2 else .04*math.exp(-abs(t-7.7)*2.2)
        look(a[0],a[1],a[2],(a[3]+sh*math.sin(t*71),-4,a[4]+sh*math.sin(t*93)))
        if 3.6<t<10.4:tags+=[('FIRM SOIL','g',(-3.0,YC-.2,-2.15),smooth(3.7,4.0,t)*(1-smooth(10.1,10.4,t))),('LOOSE FILL','r',(3.0,YC-.3,-2.05),smooth(5.0,5.3,t)*(1-smooth(10.1,10.4,t)))]
    else:
        wrong(False);debris(-9,t)
        for m in(SO,PL):m.node_tree.nodes['RED'].outputs[0].default_value=0
        for o,x,z,_ in ROCK:o.location.z=z;o.location.x=x
        dg=ip('dig',t);bf=ip('fill',t);lv=ZF*smooth(0,1,dg) if t<T['fill'][0] else ZF*(1-smooth(0,1,bf));cp=0 if t<T['fill'][0]-.1 else 1
        ground(lv if (t>T['dig'][0]) else 0,cp)
        if bf>=1:ground(-.012,1);vis([LID,GI],True)
        good(True,ip('pcc',t),ip('ft',t),ip('col',t),ip('beam',t),(ip('h0',t),ip('h1',t),ip('h2',t)))
        ev=[]
        if t<14:ev=[(T['dig'][0]+.3,-6,6,-1,-.2,1.3,.55),(T['dig'][0]+1.1,-6,6,-2.4,-1.2,1.3,.5)]
        elif t<17:ev=[(T['ft'][0]+.45,-6,6,-2.7,-2.4,1.0,.5)]
        elif t>19:ev=[(19.83,-6,6,.1,.6,1.4,.7),(20.28,-6,6,3.4,3.8,1.2,.6),(20.7,-5,5,7,7.4,1.2,.5)]
        dust(ev,t);a=path(t,[(10.55,20,13,24.5,.2,1.0),(13,16,12,20.5,.1,-.2),(15.2,10,9,19,.3,-.4),(17.4,4,8,19.5,.1,-.2),(19.0,8,6,24,.1,1.0),(20.6,14,4,30.5,.1,2.0),(24,9,3,29,.1,2.2)])
        sh=sum(.07*math.exp(-(t-k)*8) for k in(19.83,20.28,20.72) if t>=k);look(a[0],a[1],a[2],(a[3],-4,a[4]+sh*math.sin(t*90)))
        f=lambda a_,b_:smooth(a_,a_+.25,t)*(1-smooth(b_-.25,b_,t))
        tags+=[('FIRM GROUND','g',(0,YC-.2,-3.55),f(12.5,14.9)),('CONCRETE BED','w',(-2.5,-5.4,ZF+.1),f(13.9,15.2)),('WIDE FOOTING','w',(-2.5,-5.2,ZF+.45),f(15.4,17.3)),('PLINTH BEAM','w',(2.5,-4.3,.85),f(17.9,19.4))]
    return tags
# ------------------------------------------------ render
R_=S.render;R_.engine='CYCLES';R_.resolution_x,R_.resolution_y,R_.resolution_percentage=1080,1920,PCT;c=S.cycles;c.samples=SMP;c.use_adaptive_sampling=True;c.adaptive_threshold=.03;c.use_denoising=True;c.max_bounces=4;c.diffuse_bounces=2;c.glossy_bounces=2;c.transparent_max_bounces=14;c.caustics_reflective=c.caustics_refractive=False;c.sample_clamp_indirect=4;R_.use_persistent_data=True
S.view_settings.view_transform='AgX';S.view_settings.look='AgX - Medium High Contrast';S.view_settings.exposure=.16;R_.image_settings.file_format='JPEG';R_.image_settings.quality=95
if __name__=='__main__':
    for m in bpy.data.materials:
        for n in (m.node_tree.nodes if m.node_tree else ()):
            if n.type=='TEX_NOISE':n.inputs['Detail'].default_value=min(4,n.inputs['Detail'].default_value)
    os.makedirs(OUT,exist_ok=True);import time
    if FR=='final':
        H=lambda a,b:list(range(a,b,2))+[b-1];fr=[str(x) for x in list(range(0,82))+H(82,164)+list(range(164,236))+H(236,254)+list(range(254,506))+H(506,533)];fr+=[k+str(x) for k in 'AB' for x in H(0,72)]
    elif ',' in FR or '-' not in FR:fr=[x for x in FR.split(',')]
    else:a,b_=FR.split('-');b_,_,s=b_.partition(':');fr=[str(x) for x in range(int(a),int(b_)+1,int(s or 1))]
    for f in fr:
        shot=f[0] if f[0] in'AB' else None;n=int(f.strip('AB'));fp=f'{OUT}/{shot or "f"}{n:04d}.jpg'
        if os.path.exists(fp):continue
        t0=time.time();R_.resolution_y=960 if shot else 1920;cam.sensor_fit='VERTICAL';cam.lens=50 if not shot else 80
        tg=state(n/FPS,shot);bpy.context.view_layer.update();J=[(k,c_,*[round(v,4) for v in w2c(S,co,Vector(p))[:2]],round(a,3)) for k,c_,p,a in tg if a>0]
        json.dump(J,open(fp[:-3]+'json','w'));R_.filepath=fp[:-4]+'tmp.jpg';bpy.ops.render.render(write_still=True);os.replace(fp[:-4]+'tmp.jpg',fp);print('T',f,round(time.time()-t0,1),flush=True)
