"""The campus's world model, ../campus.glb (see ../README.md), in simulator coordinates.

Modelled by Codex Astra from the campus brief. Deterministic; needs numpy:

    python3 web/lidar_sim/models/src/make_campus.py
"""
from math import cos, sin, pi, radians, hypot
from contextlib import contextmanager
from collections import defaultdict
from pathlib import Path
import random, json, struct, zlib
import numpy as np

rng = random.Random(121)
pick, uniform = rng.choice, rng.uniform
signs = (-1,1)
materials = {}
def material(name, rgb, rho, rough=.83, glow=0, tex=None, glass=False, gain=1):
    color = [(i/255.)**2.2 for i in bytes.fromhex(rgb)]
    lidar = dict(reflectivity=rho, roughness=rough, transmissivity=.9 if glass else 0, retroreflective_gain=gain)
    pbr = dict(baseColorFactor=color+[1],metallicFactor=0,roughnessFactor=rough)
    if tex is not None: pbr['baseColorTexture']=dict(index=tex)
    m = dict(name=name,pbrMetallicRoughness=pbr,extras=dict(lidar=lidar))
    if glow: m['emissiveFactor']=[v*glow for v in color]
    materials[name]=m
    return name
from math import degrees, atan2

M=material
asphalt=M('Asphalt','545b64',.1,tex=0)
paving=M('Concrete pavers','d6d2c8',.3,tex=0)
lawn=M('Fescue lawn','91b56c',.3,tex=5)
lawn2=M('Meadow','86a964',.3,tex=5)
kerb=M('Granite kerb','bbbcb6',.3)
white=M('Limestone','f4eddb',.46)
crete=M('Precast concrete','cfcabf',.3)
base=M('Basalt','767c7a',.28)
brick=M('Brick terracotta','c36a4b',.35,tex=1)
brown=M('Brick oxblood','964942',.35,tex=1)
buff=M('Brick buff','e7b278',.35,tex=1)
cedar=M('Red cedar rainscreen','d59154',.4,tex=2)
oak=M('Oiled oak','bd7845',.4)
slate=M('Roof membrane','808a91',.19)
standing=M('Zinc','596770',.34)
steel=M('Galvanised steel','afbfc3',.48)
iron=M('Graphite aluminium','2a3b45',.19)
black=M('Black powder coat','19252e',.13)
rubber=M('Tyres','141c23',.05)
cream=M('Ivory enamel','fff9e8',.75)
milk=M('Opal lens','fff5d5',.68,glow=.5)
sun=M('Saffron','ffb531',.56)
red=M('Vermilion','df5136',.36)
aqua=M('Verdigris','358888',.34)
teal=M('Petrol','114c56',.23)
navy=M('Ultramarine','2a527e',.26)
blue=M('Reflective blue','2465a6',.42,gain=100)
sign=M('Reflective white','fffce4',.77,gain=100)
stop=M('Reflective red','dc4332',.41,gain=100)
paint=M('Road paint','f6f4df',.64)
gold=M('Yellow thermoplastic','ffbe48',.51)
glass=[M('Low E glass '+str(i),s,.08,.63,tex=3,glass=True) for i,s in enumerate(('95cad9','6998af','83b5c3','517989'))]
clear=M('Atrium glazing','97c3cb',.08,.61,glass=True)
materials[clear].update(alphaMode='BLEND',doubleSided=True)
materials[clear]['pbrMetallicRoughness']['baseColorFactor'][3]=.21
solar=M('Photovoltaic cells','28405c',.12,.69,tex=4)
bark=M('Bark','624836',.31)
birch=M('Plane bark','a28d71',.32)
soil=M('Mulch','644133',.14)
greens=[[M('Foliage %d.%d'%(k,j),rgb,.3) for j,rgb in enumerate(ss.split())] for k,ss in enumerate((
 '326449 467e48 6e9e48 91b951','49702f 7c9c36 a5bd40 c9ce51','1a514c 276853 39825d 62985a',
 'ac4d2e db702c ef9529 f6b830','374c40 477060 588b72 78a388'))]
# Store flat faces per finish. Cross products and indexing are batched at export.
section='Shell'
parts=defaultdict(lambda:defaultdict(list))
origin=(0,0,0,1,0)
@contextmanager
def at(x=0,y=0,z=0,a=0):
    global origin
    old=origin
    X,Y,Z,c,s=old
    u,v=cos(radians(a)),sin(radians(a))
    origin=(X+c*x-s*y,Y+s*x+c*y,Z+z,c*u-s*v,s*u+c*v)
    yield
    origin=old

def xyz(x,y,z):
    X,Y,Z,c,s=origin
    return X+x*c-y*s,Y+y*c+x*s,Z+z

pruning=None
def face(m,*points):
    if pruning:
        # Prune the back of a small number of trees beside facades.
        x,y,u,v=pruning
        def limit(p):
            a,b,z=p
            dist=(a-x)*u+(b-y)*v
            delta=max(0,(.17 if z<.27 else .32)-dist)
            return a+u*delta*.86,b+v*delta*.86,z
        points=tuple(map(limit,points))
    parts[section][m].append(points)
def B(m,x,y,z,w,d,h):
    assert min(w,d,h)>0
    X,Y,Z=xyz(x,y,z)
    c,s=origin[3:]
    u,v=c*w*.5,s*w*.5
    p,q=-s*d*.5,c*d*.5
    a,b,e,f=[(X+i*u+j*p,Y+i*v+j*q) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
    prism(m,[a,b,e,f],Z-h/2,Z+h/2)
def prism(m,path,l,h):
    a=[(x,y,l) for x,y in path]
    b=[(x,y,h) for x,y in path]
    face(m,*a[::-1]);face(m,*b)
    for i in range(len(a)):face(m,a[i-1],a[i],b[i],b[i-1])
def rounded(m,x,y,z,w,d,h,r,n=2):
    r=min(r,w*.49,d*.49)
    path=[]
    for k,(i,j) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
        for l in range(n+1):
            t=(k+l/n)*pi/2
            path.append(xyz(x+(w/2-r)*i+r*cos(t),y+(d/2-r)*j+r*sin(t),0)[:2])
    X,Y,Z=xyz(x,y,z)
    prism(m,path,Z-h/2,Z+h/2)
def C(m,x,y,z,r,h,n=12,top=None):
    X,Y,Z=xyz(x,y,z)
    rings=[]
    for R,L in ((r,Z-h/2),(top or r,Z+h/2)):
        rings.append([(X+R*cos(i*2*pi/n),Y+R*sin(i*2*pi/n),L) for i in range(n)])
    a,b=rings
    face(m,*a[::-1]);face(m,*b)
    for i in range(n):face(m,a[i-1],a[i],b[i],b[i-1])
def rod(m,start,end,w,d=None):
    a,b=np.array([xyz(*p) for p in (start,end)])
    t=b-a
    u=np.array([t[1],-t[0],0.])
    if np.linalg.norm(u)<1e-7:u=np.array([1.,0.,0.])
    v=np.cross(t,u)
    u*=w*.5/np.linalg.norm(u);v*=(d or w)*.5/np.linalg.norm(v)
    p,q=[[tuple(r+i*u+j*v) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))] for r in (a,b)]
    face(m,*p[::-1]);face(m,*q)
    for i in range(4):face(m,p[i-1],p[i],q[i],q[i-1])

# Single-line architectural lettering, drawn in raised strokes on a local -Y face.
glyph={
'A':'005990 2474','B':'00097998867505759492817000','C':'991908010090','D':'00096997927000',
'E':'99090090 0575','F':'000999 0575','G':'991908010080918545','H':'0009 9099 0595',
'I':'4940','J':'9991802002','K':'0009 0499 3590','L':'090090','M':'0009549990','N':'00099099',
'O':'108091988919080110','P':'00097998867505','Q':'108091988919080110 4390','R':'00097998867505 4590',
'S':'99190806158594918000','T':'0999 4940','U':'090110809199','V':'094099','W':'0920457099','X':'0990 0099',
'Y':'094599 4540','Z':'09990090','0':'108091988919080110','1':'174940 1070','2':'0719899897100090',
'3':'09899896854585918000','4':'690395 7970','5':'99090585918000','6':'89190801108091858505',
'7':'099930','8':'1080919385150608198998868515030110','9':'908998891908061585','>':'199510','<':'890580','-':'1575'}
def label(txt,x,y,z,h,m=cream):
    widths=[.42 if c in 'I ' else .91 for c in txt]
    xx=x-(sum(widths)-.25)*h/2
    for c,width in zip(txt,widths):
        for stroke in glyph.get(c,'').split():
            path=[(xx+int(i)*h*.07-(.21*h if c=='I' else 0),y,z+(int(j)/9-.5)*h) for i,j in zip(stroke[::2],stroke[1::2])]
            for a,b in zip(path,path[1:]):letter(m,a,b,max(.015,h*.122))
        xx+=width*h

def png(arr):
    def chunk(k,v):return struct.pack('>I',len(v))+k+v+struct.pack('>I',zlib.crc32(k+v))
    h,w=arr.shape[:2]
    raw=b''.join(b'\0'+r.tobytes() for r in arr)
    return (b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,8,2,0,0,0))
            +chunk(b'IDAT',zlib.compress(raw,7))+chunk(b'IEND',b''))

def blur(arr,r):
    for axis in [0,1]:
        a=np.pad(arr,[(r+1,r) if j==axis else (0,0) for j in range(2)],mode='edge').cumsum(axis=axis,dtype='d')
        arr=(np.take(a,range(2*r+1,a.shape[axis]),axis=axis)-np.take(a,range(arr.shape[axis]),axis=axis))/(2*r+1)
    return arr

def F(m,*pts):face(m,*(xyz(*p) for p in pts))
def letter(m,a,b,w):
    x,y,z=a
    X,_,Z=b
    if x==X and z==Z:return
    k=.5*w/hypot(X-x,Z-z)
    u,v=k*(X-x),k*(Z-z)
    F(m,(x-u+v,y,z-v-u),(X+u+v,y,Z+v-u),(X+u-v,y,Z+v+u),(x-u-v,y,z-v+u))
def slab(m,x,y,w,d,l,h):B(m,x,y,(l+h)/2,w,d,h-l)
def rect(m,x,y,z,w,d):
    F(m,*[(x+i*w/2,y+j*d/2,z) for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]])
def panel(m,x,y,z,w,h):
    F(m,(x-w/2,y,z-h/2),(x+w/2,y,z-h/2),(x+w/2,y,z+h/2),(x-w/2,y,z+h/2))
def ring(w,d,r,n=3):
    return [(i*(w/2-r)+r*cos((k+j/n)*pi/2),l*(d/2-r)+r*sin((k+j/n)*pi/2))
        for k,(i,l) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))) for j in range(n+1)]
def strip(m,p,q,rev=False):
    for i in range(len(p)):
        v=p[i-1],p[i],q[i],q[i-1]
        if rev:v=v[::-1]
        if section in ('Parking','Terrace and public art','Loop and landscape') or pruning:
            face(m,v[0],v[1],v[2]);face(m,v[0],v[2],v[3])
        else:face(m,*v)

# The horizontal surfaces share an atlas of joint patterns and filtered contact shadows.
S=16
H,W=140*S,160*S
mask=np.ones((H,W),'f')
def shade(x,y,w,d,amount=.35,oval=False):
    X,Y=xyz(x,y,0)[:2]
    c,s=origin[3:]
    r=hypot(w,d)*.5
    i,j=max(0,int((X+30-r)*S)),max(0,int((110-Y-r)*S))
    dst=mask[j:int((110-Y+r)*S+1),i:int((X+30+r)*S+1)]
    v,u=np.ogrid[:dst.shape[0],:dst.shape[1]]
    u,v=(u+i+.5)/S-30-X,110-(v+j+.5)/S-Y
    a,b=abs(u*c+v*s)*2/w,abs(v*c-u*s)*2/d
    np.minimum(dst,1-amount,out=dst,where=(a*a+b*b<1 if oval else (a<1)&(b<1)))
def textures():
    v,u=np.ogrid[:H,:W]
    x,y=u/S-30,110-v/S
    dist=np.minimum(np.minimum(y-6,84-y),np.minimum(94-x,x-8+(y-6)/39))
    road=(dist<=2.1)&(dist>=-5)
    joint=((u%12==0)|(v%12==0))
    level=248-3*((u//12*13+v//12*23)%4)-joint*31
    level=np.where(road,250-14*(abs(abs(dist)-.84)<.21)-7*(abs(dist+3.6)<1.1),level)
    level=np.where(dist<-7,246-5*((v//48)%2),level)
    level=(level*blur(mask,2)**.52*blur(blur(mask,7),6)**.65*blur(mask,21)**.4)
    yield png(np.repeat((np.rint(level/4)*4).astype('u1')[:,:,None],3,axis=2))
    def mono(a):return png(np.repeat(np.clip(a,0,255).astype('u1')[:,:,None],3,axis=2))
    field=(251-7*((v//44)%2))*blur(mask,3)**.54*blur(blur(mask,8),7)**.68*blur(mask,19)**.31
    v,u=np.ogrid[:256,:512]
    r=np.random.default_rng(34)

    b=r.integers(207,256,(16,16))[v//16,((u+16*(v//16%2))%512)//32]
    mortar=((v%16<2)|((u+16*(v//16%2))%32<2))
    yield png(np.where(mortar[:,:,None],[255,251,240],np.repeat(b[:,:,None],3,axis=2)).astype('u1'))
    yield mono(219+16*np.sin(u*.34+np.sin(v*.05)*.5)+14*np.cos(u//32*7)-64*(u%32<3))
    # Dark transom and a diffuse skyline at the foot of each pane.
    horizon=68+16*np.sin(u*.017)+5*np.cos(u*.075)+3*np.sin(u*.31)
    yield mono(162+v*.33+7*np.sin(u*.012)-21*(v<horizon)-18*(v<29)+5*(v%32<2))
    yield mono(196+50*((u%32<2)|(v%32<2)))
    yield mono(np.rint(field[::2,::2]/4)*4)

route=[(8,6),(94,6),(94,84),(6,84)]
blocks=[(20,20,18,12,9,0),(50,18,14,10,14,.1),(78,22,16,14,7,-.15),
 (82,52,12,18,11,0),(76,72,20,10,6,.2),(48,66,16,12,18,0),
 (18,64,14,16,8,-.1),(14,42,10,12,5,0),(48,42,18,14,10,.05),
 (-10,40,10,30,12,0),(110,40,10,30,10,0)]
def plan():
    # Same 32-bit PRNG and consumption order as campus() in scenes.js
    seed=37
    def rand():
        nonlocal seed
        mask32=0xffffffff
        seed=(seed+0x6d2b79f5)&mask32
        t=((seed^(seed>>15))*(seed|1))&mask32
        t^=(t+(t^(t>>7))*(t|61))&mask32
        return (t^(t>>14))/4294967296
    trees=[];poles=[];cars=[]
    for i,(x,y) in enumerate(route):
        X,Y=route[(i+1)%4]
        l=hypot(X-x,Y-y)
        a=degrees(atan2(Y-y,X-x))
        with at(x,y,a=a):
            s=6
            while s<l-6:
                t=(1 if rand()<.5 else -1)*(5+3*rand())
                X,Y,_=xyz(s,t,0)
                if rand()<.7:
                    h=2.2+1.2*rand()
                    trees.append((X,Y,.15+.1*rand(),h,1.2+.8*rand(),2.5+2*rand()))
                else:poles.append((X,Y,a,t))
                s+=9+6*rand()
            s=15
            while s<l-10:
                cars.append((*xyz(s,-3.6,0)[:2],a))
                s+=22+18*rand()
    return trees,poles,cars
trees,poles,cars=plan()
def terrain():
    slab(asphalt,50,40,160,140,-.1,0)
    def edge(inset,outer):
        pts=[]
        for i,(x,y) in enumerate(route):
            t=inset if i in (1,2) else inset*(.73 if not outer else 1)
            r=5-inset if outer else 3.3
            dx=1 if i in (0,3) else -1
            dy=1 if i<2 else -1
            for j in range(9):
                a=(i+2+j/8)*pi/2
                pts.append((x+dx*(r+t)+r*cos(a),y+dy*(r+inset)+r*sin(a)))
        return pts
    for outer in (True,False):
        k=-4.94 if outer else 2.07
        def loop(t,z):return [(x,y,z) for x,y in edge(t,outer)]
        a,b,c,d=loop(k,0),loop(k,.118),loop(k+(-.03 if outer else .03),.15),loop(k+(-.22 if outer else .22),.15)
        strip(kerb,a,b,outer);strip(kerb,b,c,outer);strip(kerb,c,d,outer)
        e=[(x,y,.13) for x,y,z in d]
        strip(kerb,d,e,outer)
        if not outer:face(paving,*e)
        else:
            # Extend the pavement to the rectangular map boundary.
            corners=[(-30,-30),(130,-30),(130,110),(-30,110)]
            for i,(x,y) in enumerate(corners):
                corner=(x,y,.13)
                for j in range(i*9,i*9+8):face(paving,corner,e[j+1],e[j])
                face(paving,corner,(*corners[(i+1)%4],.13),e[(i*9+9)%36],e[i*9+8])
                X,Y=corners[i-1]
                face(paving,(X,Y,0),(x,y,0),corner,(X,Y,.13))
    # Lawn islands leave pedestrian streets and a paved central quad.
    for x,y,w,d,r in [(50,-15.4,159.96,29.15,3),(50,100.5,159.96,18.96,3),
        (-15,12,29.96,21,3),(-15.8,70,28.3,26,3),(114.8,12,30.35,21,3),
        (115,71,29.9,27,3),(-24,40,11.96,31,1),(124,40,11.96,31,1),
        (34.5,21,7,17,1),(62,20.5,8,17,1),(22,31,21,4,1),(28,42,12,13,2),
        (66,42,11,15,1.6),(78,36,10,6,1),(24,52,18,3,1),(47,54,22,4,1.5),
        (31.5,66,8,21,2),(61,65,5.5,15,1.1),(43,76.8,23,4.4,1.3),
        (83,63.5,10,2.3,.8),(71,79,9,2,.7)]:
        rounded(lawn if w<25 else lawn2,x,y,.143,w,d,.044,r,5)
    for i,(x,y) in enumerate(route):
        X,Y=route[(i+1)%4]
        l=hypot(X-x,Y-y)
        with at(x,y,a=degrees(atan2(Y-y,X-x))):
            cross=[(12,54),(28,60),(28,60),(27,54)][i]
            for t in cross:
                for j in range(10):
                    rect(paint,t,-4.44+.65*j,.006,2.65,.39)
                for side in signs:rect(paint,t+side*2.1,-.5,.006,.24,3.35)
            for j in range(5,int(l)-3,3):
                if min(abs(j-t) for t in cross)>3:
                    rect(paint,j,-2.32,.006,1.58,.105)
            for j in (6,l-7):
                rect(paint,j,0,.006,1.48,.17)
                F(paint,(j+.74,-.49,.006),(j+1.7,0,.006),(j+.74,.49,.006))
            for j in range(7,int(l)-3,14):
                if min(abs(j-t) for t in cross)<2.7:continue
                rect(iron,j,1.25 if i==3 else 1.81,.006,.8,.32)
                for n in range(7):rect(base,j+.1*(n-3),1.25 if i==3 else 1.81,.009,.036,.3)
    for x,y,a in cars:
        with at(x,y,a=a):
            for i in signs:rect(paint,3*i,0,.007,.11,2.28)

# Each facade is modelled in a frame whose negative y faces the street.
# Front and return faces of an applied extrusion, without its buried back.
def trim(m,x,y,z,w,d,h):
    p=[(x+i*w/2,z+j*h/2) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
    a,b=[[(u,v,t) for u,t in p] for v in (y,y+d)]
    F(m,*a)
    for i in range(4):F(m,b[i-1],b[i],a[i],a[i-1])
def reveal(m,x,w,lo,hi,depth):
    for s in signs:
        u=x+s*w/2
        v=[(u,0,lo),(u,depth,lo),(u,depth,hi),(u,0,hi)]
        F(m,*(v[::-1] if s>0 else v))
    rect(m,x,depth/2,lo,w,depth)
    F(m,(x-w/2,0,hi),(x-w/2,depth,hi),(x+w/2,depth,hi),(x+w/2,0,hi))
def arch(x,w,z,h,m,thick):
    def arc(r):
        return [(x+(w/2+r)*cos(i*pi/12),z+(h+r)*sin(i*pi/12)) for i in range(13)]
    for j in range(12):
        a,b=arc(0)[j:j+2];d,c=arc(thick)[j:j+2]
        F(m,*[(u,-.105,v) for u,v in (a,d,c,b)])
        F(m,(a[0],-.105,a[1]),(b[0],-.105,b[1]),(b[0],.18,b[1]),(a[0],.18,a[1]))
        F(m,(d[0],-.105,d[1]),(d[0],.02,d[1]),(c[0],.02,c[1]),(c[0],-.105,c[1]))
def balcony(x,w,z):
    B(crete,x,-.54,z,w,1.12,.17)
    B(iron,x,-1.03,z+1.09,w,.065,.075)
    B(iron,x,-1.03,z+.2,w,.045,.055)
    for i in range(9):
        B(iron,x+(i/8-.5)*(w-.06),-1.03,z+.576,.035,.043,1.015)
    for s in signs:
        B(iron,x+s*(w/2-.03),-.5,z+1.09,.06,1.01,.068)
        B(aqua,x+s*(w/2-.03),-.51,z+.54,.045,.99,.92)
def door(w,name,col,k):
    for j in range(3):
        slab(base if not j else crete,0,-.87+.18*j,3.6-.24*j,1.76-.36*j,.12+j*.119,.25+j*.119)
    for s in signs:
        trim(iron,s*.49,.066,1.59,.98,.149,2.21)
        panel(glass[1],s*.49,.056,1.64,.853,1.96)
        B(steel,s*.128,.013,1.55,.042,.09,.55)
        trim(steel,s*.49,.033,.61,.89,.04,.143)
        if w>2.22:trim(iron,s*(w/2-.043),.086,1.61,.086,.124,2.26)
    trim(iron,0,.04,2.72,w,.18,.1)
    depth=1.84 if k!=7 else 1.47
    B(iron,0,-depth*.49,2.89,4.36,depth+.08,.16)
    B(col,0,-depth,3.14,4.42,.158,.56)
    label(name,0,-depth-.09,3.14,min(.32,4.37/len(name)))
    for s in signs:
        B(milk,s*.82,-.88,2.802,1.13,.18,.035)
        if k in (0,2,4,8,9):
            B(iron,1.57*s,-depth+.23,1.52,.11,.13,2.64)
        else:rod(steel,(1.76*s,0,3.68),(1.76*s,-depth+.07,2.97),.055)
def cladding(k,side,L,H,wall,col,n,main):
    front=side==main
    # Number and spacing of structural bays
    approx=[2.64,2.65,3.36,3.46,4,2.5,3.25,3,3.36,2.8,3.5][k]
    count=max(3,round(L/approx))
    if front and count%2==0:count+=1 if L/count>2.65 else -1
    if k==3 and side==1:count=5
    if k==6 and side==3:count=4
    pitch=(L-.54)/count
    story=(H-.72)/n
    lightwell=k==3 and side==1
    if lightwell:
        panel(base,(pitch+.27)/2,0,.265,L-pitch-.27,.53)
        panel(base,-L/2+.135,0,.265,.27,.53)
    else:panel(base,0,0,.265,L,.53)
    panel(wall,0,0,H-.22,L,.44)
    for s in signs:panel(wall,s*(L/2-.135),0,(H-.44+.53)/2,.27,H-.97)
    for j in range(count):
        x=(j-(count-1)/2)*pitch
        bay=k==3 and side==1 and j==0
        garden=k==6 and side==3 and j==1
        for f in range(n):
            entry=front and j==count//2 and f==0
            terrace=k in (3,9) and f and side in ([0,1,2] if k==3 else [1,3]) and (j+f//2)%3!=0
            bottom=.53+f*story
            top=bottom+story-(.25 if f==n-1 else 0)
            if bay and f==0:bottom=0
            if k==3 and side==1 and j==4:terrace=False
            width=pitch*[.68,.94,.8,.79,.81,.63,.83,.93,.73,.69,.88][k]
            sill=[.53,.24,1.72,.47,1.88,.43,.31,.12,.38,.51,.68][k]
            lo=bottom+sill
            hi=top-[.52,.28,.54,.58,.64,.54,.27,.43,.63,.57,.55][k]
            if k==2 and side in (0,2):lo=bottom+.56
            if terrace:lo=bottom+.03
            if entry:width,lo,hi=pitch-.11,.53,max(2.79,hi)
            if garden:width,lo,hi=pitch-.12,bottom+.01,top-.03
            if bay:
                width,lo,hi=pitch-.32,bottom,top
                if f!=0:continue
                top=hi=H-.44
            dep=.76 if bay else (.25 if k in (0,5,9) else .195)
            for s in signs:
                panel(wall,x+s*(pitch+width)/4,0,(top+bottom)/2,(pitch-width)/2,top-bottom)
            if lo>bottom:panel(wall,x,0,(bottom+lo)/2,width,lo-bottom)
            if hi<top:panel(wall,x,0,(top+hi)/2,width,top-hi)
            reveal(base if k in (1,3,7,8,10) else wall,x,width,lo,hi,dep)
            pane=clear if garden else pick(glass[:3] if k in (1,4,7,10) else glass[1:])
            mid=(lo+hi)/2
            trim(iron,x,dep-.035,mid,width,.05,hi-lo) if not garden else None
            panel(pane,x,dep-.046,mid,width-.108,hi-lo-.104)
            if garden:
                for s in signs:
                    trim(iron,x+s*(width/2-.03),.125,mid,.065,.1,hi-lo)
                    trim(iron,x,.125,mid+s*((hi-lo)/2-.029),width,.1,.064)
            if entry:
                door(width,names[k],col,k)
                continue
            if bay:continue
            if k==0 and f==1:
                # Masonry spandrel over a semicircular fanlight
                r=width/2
                for seg in range(12):
                    a,b=[i*pi/12 for i in (seg,seg+1)]
                    xa,xb=x+r*cos(a),x+r*cos(b)
                    za,zb=hi-r-.02+r*sin(a),hi-r-.02+r*sin(b)
                    F(wall,(xb,-.004,zb),(xa,-.004,za),(xa,-.004,hi),(xb,-.004,hi))
                arch(x,width,hi-r-.02,r,white,.142)
                for s in signs:trim(white,x+s*(r+.071),-.105,(hi-r-.02+lo)/2,.142,.12,hi-r-.02-lo)
            frame=white if k in (0,5,9) else iron
            for t in ((-.17,.17) if width>2.47 else (0,)):
                trim(frame,x+t*width,dep-.116,mid,.063,.081,hi-lo-.06)
            if not terrace:
                trim(frame,x,dep-.128,hi-min(.51,(hi-lo)*.33),width-.07,.087,.065)
            if k in (0,3,5,6,8,9):
                trim(white,x,-.125,lo,width+.16,.27,.104)
            if terrace:balcony(x,pitch-.15,bottom-.09)
            if k==7 and side in (0,1,3):
                # Cafe's striped canvas valance
                proj=.435 if side==3 else .68
                for t in range(7):
                    m=cream if t%2 else red
                    u=x+(t-3)*pitch/7
                    rod(m,(u,-.015,3.86),(u,-proj,3.44),pitch/7,.055)
                    panel(m,u,-proj-.002,3.364,pitch/7,.17)
            if k==10 or (k==2 and side==0):
                for t in range(2):
                    trim(col,x,-.39,hi-.34*t,width+.08,.45,.063)
        if k in (1,2,4,5,6,7,8,10):
            mat={1:white,2:oak,4:teal,5:crete,6:oak,7:iron,8:white,10:iron}[k]
            trim(mat,x-pitch/2,-.29,(H-.12)/2,.153,.31,H-.4)
            if k==1:
                trim(col,x-pitch/2+.154,-.34,(H+1)/2,.067,.34,H-2)
            if k==4 and (not front or j!=count//2):
                rod(white,(x-pitch*.46,-.17,.59),(x+pitch*.46,-.17,H-.46),.16)
            if k==2 and side in (1,3):
                for t in range(5):
                    trim(oak,x+(t-2)*pitch*.18,-.132,1.19,.085,.15,1.58)
    for f in range(1,n):
        if not (k==3 and side==1):
            trim(white if k in (0,1,8) else base,0,-.146,.35+f*story,L,.156,.175)
    trim(white if k in (0,1,3,5,8) else col,0,-.17,H-.51,L,.19,.225)
    for s in (1,-1) if L>16 else (1,):
        C(standing,s*(L/2-.186),-.105,H/2,.067,H-.21,7)
        for z in (.42,H-.79):
            C(iron,s*(L/2-.186),-.105,z,.089,.09,7)
            B(iron,s*(L/2-.186),-.055,z,.075,.15,.067)
    if front and k in (1,3,5,8,9):
        x=L/2-1.29
        trim(col,x,-.41,H-2.25,1.48,.42,3.61)
        label('%02d'%(k+1),x,-.427,H-2.75,.65)
        label('A',x,-.427,H-1.39,.9,sun)
def roofs(k,w,d,h):
    z=h-.43
    slab(slate,0,0,w,d,z-.08,z)
    for s in signs:
        for x,y,a,l in [(0,s*(d/2-.12),0,w),(s*(w/2-.12),0,90,d-.48)]:
            with at(x,y,a=a):
                slab(crete,0,0,l,.24,z,h-.08)
                slab(standing,0,0,l+.07,.32,h-.08,h)
    with at(z=z):
        if k in (0,2,4,6,8):
            for j in range(3 if k!=6 else 1):
                x=(j-1)*w*.26 if k!=6 else -w*.33
                with at(x,0):
                    slab(steel,0,0,2.61,d*.59,0,.33)
                    for s in signs:
                        rod(glass[0],(0,0,.94),(1.24*s,0,.33),d*.57,.062)
                        F(standing,(-s*1.26,-s*d*.285,.33),(s*1.26,-s*d*.285,.33),(0,-s*d*.285,.94))
                        for i in range(6):
                            y=(i/5-.5)*d*.57
                            rod(white,(0,y,.985),(1.26*s,y,.36),.065)
                    B(iron,0,0,.985,.148,d*.59,.12)
        if k in (1,3,5,7,9,10):
            for j in range(2 if d<=12 else (4 if d<24 else 7)):
                y=-d/2+1.94+j*2.6
                slab(standing,0,y,w*.72,.84,0,.52)
                rod(solar,(0,y-.97,.31),(0,y+.97,.79),w*.73,.09)
                for i in range(7):
                    x=(i/6-.5)*w*.73
                    rod(steel,(x,y-.97,.365),(x,y+.97,.845),.045)
        # Extractors and screened mechanical lofts
        if k in (1,3,5,9,10):
            slab(crete,-1.7,d/2-2.22,3.8,2.8,0,1.95)
            slab(standing,-1.7,d/2-2.22,4,2.95,1.95,2.1)
            for j in range(7):trim(base,-1.7,d/2-3.68,.51+j*.17,2.48,.08,.097)
        with at(w/2-1.55,d/2-1.45):
            slab(base,0,0,2.14,1.54,0,.21)
            slab(steel,0,0,2.04,1.45,.21,1.14)
            for s in signs:
                C(iron,s*.48,0,1.16,.422,.075)
                for i in range(5):B(base,s*.48,(i-2)*.13,1.21,.62,.032,.035)
        if k in (1,10):
            for i in range(4):
                C(standing,w*.36-i*.69,-d*.42,1.09,.19,2.18)
                C(steel,w*.36-i*.69,-d*.42,2.25,.265,.16)

names=['LIBRARY','PHYSICS','LECTURE HALL','EAST HOUSE','SPORT','ARTS','BOTANY','CAFE','UNION','WEST HOUSE','DESIGN']
def architecture():
    global section
    for k,(x,y,w,d,h,yaw) in enumerate(blocks):
        section=names[k]
        with at(x,y,a=degrees(yaw)):
            shade(0,0,w+1.4,d+1.4,.39)
            shade(-.11*h,.17*h,w+.17*h,d+.23*h,.32)
            mat=[brick,iron,cedar,brown,standing,buff,white,teal,crete,brick,cedar][k]
            col=[teal,red,navy,aqua,teal,navy,teal,red,red,navy,aqua][k]
            n=[2,4,1,3,1,5,2,1,2,3,2][k]
            main=[0,0,0,1,2,2,0,2,0,1,3][k]
            for side,(X,Y,L) in enumerate([(0,-d/2,w),(w/2,0,d),(0,d/2,w),(-w/2,0,d)]):
                with at(X,Y,a=90*side):cladding(k,side,L,h,mat,col,n,main)
            if k!=6:
                inset=.84 if k==3 else .32
                slab(base,0,0,w-2*inset,d-2*inset,.09,h-.51)
            else:
                slab(base,2.36,0,8.64,d-.65,.09,h-.51)
                slab(base,-4.34,-4.05,4.68,7.26,.09,h-.51)
                slab(base,-4.34,6.55,4.68,2.22,.09,h-.51)
                slab(cedar,-2,0,.24,d,.13,h-.5)
                for v in (-.42,5.42):
                    slab(teal,-4.5,v,5,.15,.13,h-.5)
            roofs(k,w,d,h)
def write():
    data=bytearray()
    doc=dict(asset={'version':'2.0','generator':'Astra / make_campus.py'},scene=0,scenes=[dict(nodes=[])],
             nodes=[],meshes=[],materials=list(materials.values()),bufferViews=[],accessors=[],images=[],textures=[])
    def view(blob):
        while len(data)%4:data.append(0)
        doc['bufferViews'].append(dict(buffer=0,byteOffset=len(data),byteLength=len(blob)))
        data.extend(blob)
        return len(doc['bufferViews'])-1
    def acc(arr,pos=False):
        a=dict(bufferView=view(arr.tobytes()),componentType={'f':5126,'H':5123,'I':5125,'B':5121}[arr.dtype.char],
               count=len(arr),type='SCALAR' if arr.ndim==1 else 'VEC'+str(arr.shape[1]))
        if pos:a.update(min=arr.min(axis=0).tolist(),max=arr.max(axis=0).tolist())
        if arr.dtype.char=='B':a['normalized']=True
        doc['accessors'].append(a)
        return len(doc['accessors'])-1
    for i,buf in enumerate(textures()):
        doc['images'].append(dict(bufferView=view(buf),mimeType='image/png'))
        doc['textures'].append(dict(source=i))
    count=0
    for name,group in parts.items():
        main=[]
        instances=placements.get(name,[(0,0,0,1,0)])
        for X,Y,Z,c,s in instances:
            doc['scenes'][0]['nodes'].append(len(doc['nodes']))
            t=atan2(s,c)/2
            doc['nodes'].append(dict(name=name,mesh=len(doc['meshes']),
                translation=[X,Z,-Y],rotation=[0,sin(t),0,cos(t)]))
        doc['meshes'].append(dict(name=name,primitives=main))
        before=count
        for m,faces in group.items():
            verts=[];indices=[]
            seen=set()
            for f in faces:
                if f in seen:continue
                seen.add(f)
                if name=='Avenue trees' and m in (bark,birch) and len(f)>3:
                    for j in range(2,len(f)):
                        indices.append((len(verts),len(verts)+1,len(verts)+2))
                        verts.extend([f[0],f[j-1],f[j]])
                    continue
                base=len(verts)
                verts.extend(f)
                indices.extend((base,base+i-1,base+i) for i in range(2,len(f)))
            count+=len(indices)*len(instances)
            p=np.array(verts)
            idx=np.array(indices,dtype='<u2' if len(p)<65535 else '<u4')
            a,b,c=p[idx[:,0]],p[idx[:,1]],p[idx[:,2]]
            n=np.cross(b-a,c-a)
            L=np.linalg.norm(n,axis=1)
            assert np.min(L)>1e-9,(name,m,np.min(L))
            normals=np.zeros_like(p)
            normals[idx.ravel()]=np.repeat(n/L[:,None],3,axis=0)
            def convert(v):return (v[:,[0,2,1]]*[1,1,-1]).astype('<f4')
            attrs=dict(POSITION=acc(convert(p),True),NORMAL=acc(convert(normals)))
            if m in (asphalt,lawn,lawn2,paving):
                uv=(p[:,:2]+[30,-110])/[160,-140]
            elif m in glass:
                height=p[:,2].reshape(-1,4)
                v=(height-height.min(1)[:,None])/np.maximum(.01,np.ptp(height,axis=1)[:,None])
                uv=np.column_stack((np.tile([0,1,1,0],len(p)//4),.01+.98*v.ravel()))
            elif m in (brick,brown,buff,cedar,solar):
                u=p[:,0]*(-normals[:,1])+p[:,1]*normals[:,0]
                uv=np.stack((u/4.8,p[:,2]/1.68),axis=1)
                if m==cedar:uv[:,0]*=2.2
                if m==solar:uv=p[:,:2]/[3,1.9]
            else:uv=None
            if uv is not None:attrs['TEXCOORD_0']=acc(uv.astype('<f4'))
            main.append(dict(attributes=attrs,indices=acc(idx.ravel()),material=list(materials).index(m),mode=4))
        print(name,count-before)
    while len(data)%4:data.append(0)
    doc['buffers']=[dict(byteLength=len(data))]
    header=json.dumps(doc,separators=(',',':')).encode()
    header+=b' '*(-len(header)%4)
    total=28+len(header)+len(data)
    (Path(__file__).resolve().parent.parent/'campus.glb').write_bytes(struct.pack('<4sIII4s',b'glTF',2,total,len(header),b'JSON')+header+
                                   struct.pack('<I4s',len(data),b'BIN\0')+data)
    print(count,'triangles;',total,'bytes')


def branch(m,start,end,r,t,n=6):
    # Closed tapered tube in a local orthonormal basis.
    a,b=np.array([xyz(*p) for p in (start,end)])
    w=b-a
    w/=np.linalg.norm(w)
    u=np.cross(w,[0,0,1] if abs(w[2])<.94 else [0,1,0])
    u/=np.linalg.norm(u)
    v=np.cross(w,u)
    arc=[u*cos(2*pi*i/n)+v*sin(2*pi*i/n) for i in range(n)]
    p,q=[[tuple(x+d*l) for d in arc] for x,l in ((a,r),(b,t))]
    strip(m,p,q)
    face(m,*p[::-1]);face(m,*q)

def cluster(pal,x,y,z,w,d,h,n=5):
    # Ragged interlocking sprays, with lighter leaves at the outer tips
    bot,top=xyz(x,y,z-h*.91),xyz(x+w*.15,y,z+h)
    a=uniform(0,6.28)
    rings=[]
    for t in (-1,1):
        q=[]
        for i in range(n):
            theta=a+(i+.21*t)*2*pi/n
            r=uniform(.69,1.12)
            q.append(xyz(x+w*r*cos(theta),y+d*r*sin(theta),z+h*t*uniform(.14,.61)))
        rings.append(q)
    u,v=rings
    level=rng.randrange(2)
    for i in range(n):
        face(pal[level],bot,u[i],u[i-1])
        face(pal[1+level],u[i-1],u[i],v[i-1])
        face(pal[1+level],u[i],v[i],v[i-1])
        face(pal[2+level],top,v[i-1],v[i])

def tree(x,y,r,lo,w,h,species,i=-1):
    pal=greens[species]
    full=i>=0
    mat=birch if species==1 else bark
    with at(x,y):
        shade(0,0,1.55,1.55,.6,True)
        shade(-w*.44,w*.52,w*2.18,w*2.23,.31,True)
        if full:
            C(iron,0,0,.147,.68,.052,12)
            C(soil,0,0,.177,.59,.016,12)
            for j in range(12):
                with at(a=j*30):B(base,0,.49,.192,.042,.32,.019)
        C(mat,0,0,.36,r*1.54,.51,8,r)
        branch(mat,(0,0,.52),(0,0,lo+.25),r,r*.63,8)
        if full:
            for j in range(5):
                with at(a=j*72):branch(mat,(0,0,.63),(.41,0,.177),r*.58,.05,5)
        dx,dy=0,0
        # Fan branches away from nearby masonry. Botany has an indoor tree.
        if i in (3,7,13):
            dy={3:-1.16,7:1.13,13:-1.39}[i]
            w=min(w,1.36)
        if i==5:dx,w=1.27,1.31
        if i==11:dx,w=.53,1.35
        if species==4:w*=.78
        crown=(dx,dy,lo+h*.7)
        branch(mat,(0,0,lo-.18),crown,r*.74,.036)
        layers=3 if full else 2
        for k in range(layers):
            count=(7-k if full else 4-k)
            for j in range(count):
                ang=2*pi*(j/count+.37*k)+uniform(-.22,.22)
                rad=(.69-.15*k)*w
                a,b=cos(ang)*rad,sin(ang)*rad
                z=lo+h*(.25+.21*k+uniform(-.055,.067))
                p=(dx+a,dy+b,z)
                t=(dx*.69+a*.6,dy*.69+b*.6,z-.56)
                if full:
                    branch(mat,(0,0,lo-.56+.35*k),t,r*.43,.067,5)
                    branch(mat,t,p,.073,.03,5)
                    e=(dx+a-.43*b,dy+b+.43*a,z+.33)
                    branch(mat,t,e,.048,.023,4)
                    cluster(pal,*e,.38*w,.36*w,h*.149,4)
                else:branch(mat,(0,0,lo-.35),p,r*.57,.042,4)
                scale=w*uniform(.48,.67)*(1 if full else 1.22)
                cluster(pal,*p,scale,scale,h*(.27 if full else .36),6 if full else 5)
        cluster(pal,dx,dy,lo+h*.76,.59*w,.62*w,.28*h,6)
def landscaping():
    global section
    section='Avenue trees'
    global pruning
    for i,row in enumerate(trees):
        if i in (3,5,7,13):
            k,angle={3:(1,-pi/2),5:(3,0),7:(4,pi/2),13:(0,-pi/2)}[i]
            x,y,w,d,h,a=blocks[k]
            u,v=cos(angle+a),sin(angle+a)
            r=(w if i==5 else d)/2
            pruning=x+r*u,y+r*v,u,v
        tree(*row,[2,1,0,3,0,1,4,3,2,0,1,0,3,0][i],i)
        pruning=None
    # Small sprays beyond the scaffold break up the outline of the avenue canopy.
    # Separate random stream preserves the placement of the other groves.
    state=rng.getstate()
    for i,(x,y,r,lo,w,h) in enumerate(trees):
        if i in (3,5,7,11,13):continue
        pal=greens[[2,1,0,3,0,1,4,3,2,0,1,0,3,0][i]]
        for j in range(14):
            t=2*pi*j/14
            d=w*uniform(.72,.98)*(.78 if i==6 else 1)
            cluster(pal,x+d*cos(t),y+d*sin(t),lo+h*uniform(.27,.64),.398,.354,.434,4)
    rng.setstate(state)
    section='Quad and perimeter groves' 
    for x,y in [(35,23),(34,16),(62,25),(24,31),(29,39),(31,45),(65,45),(68,39),(75,36),
        (31,60),(33,70),(45,54),(60,62),(49,77),(22,52),(60,70)]:
        tree(x,y,.18,2.44,uniform(1.63,2.16),uniform(3.4,5.6),pick([0,1,2,4]))
    for k in range(4):
        count=13 if k<2 else 8
        for j in range(count):
            u=-8+j*9.6+uniform(-2,2)
            v=uniform(0,8)
            x,y=[(u,-7-v),(u,96+v),(-21-v*.6,6+j*11),(122+v*.52,6+j*11)][k]
            tree(x,y,.24,uniform(2.15,3.1),uniform(2.28,3.19),uniform(3.75,6.26),pick([0,0,1,2,2,3,4]))

paints=[M('Car paint '+str(i),s,.4,.66) for i,s in enumerate(('247485','db4933','e5dfcd','375586','d69437','82949d','36444e'))]
windscreen=M('Automotive glass','2e4a5b',.08,.57,glass=True)
tail=M('Rear lamp lens','f33326',.48)
# Ordinary glTF mesh references allow the simulator to expand rigid copies
# while keeping only one set of vertex and index buffers in the file.
placements=defaultdict(list)
def shared(name,build,*args):
    global origin,section
    placements[name].append(origin)
    if len(placements[name])>1:return
    save=origin,section
    origin,section=(0,0,0,1,0),name
    build(*args)
    origin,section=save

def running_gear():
    for s in signs:
        for x in (-1.435,1.431):wheel(x,s)

def wheel(x,s):
    y=.862*s
    with at(x,y,.345):
        for r,t,a,b,m in [(.345,.345,-.13,.038,black),(.345,.344,.038,.073,rubber),
                          (.344,.305,.073,.095,rubber),(.226,.214,.095,.107,steel),(.169,.167,.107,.113,iron)]:
            branch(m,(0,a*s,0),(0,b*s,0),r,t,16)
        for j in range(6):
            t=j*pi/3
            rod(steel,(0,.123*s,0),(.186*cos(t),.123*s,.186*sin(t)),.052,.03)
        branch(base,(0,s*.12,0),(0,s*.152,0),.077,.073,8)
def auto(m,kind):
    wagon=kind in (1,2)
    tall=kind==2
    h=[1.48,1.59,1.84,1.39][kind]
    waist=[.88,.94,1.02,.83][kind]
    shade(0,0,4.8,2.14,.79)
    def profile(x0,x1,w,z,r):
        return [(x+(x0+x1)/2,y,z) for x,y in ring(x1-x0,2*w,r,2)]
    rings=[profile(-2.16,2.18,.819,.166,.28),profile(-2.24,2.24,.88,.308,.23),
        profile(-2.21,2.22,.906,waist-.21,.28),profile(-2.18,2.05,.855,waist-.04,.26),
        profile(-2.08 if wagon else -1.72,1.33,.827,waist,.15),
        profile(-1.84 if wagon else -1.02,.67 if tall else .56,.69,h-.095,.17),
        profile(-1.73 if wagon else -.94,.49,.61,h,.19)]
    local=rings
    rings=[[xyz(*p) for p in loop] for loop in local]
    face(black,*rings[0][::-1])
    for j in range(6):strip([black,m,m,m,windscreen,m][j],rings[j],rings[j+1])
    face(m,*rings[-1])
    for s in signs:
        for j in (3,4,5,9,10,11):
            if s==1:
                a=local[4][j];b=local[5][j]
                rod(black,a,b,.064)
        rod(black,(-.3,.831*s,waist),(-.34,.692*s,h-.07),.096,.074)
        if wagon:rod(m,(-1.39,.839*s,waist),(-1.27,.69*s,h-.08),.066)
        for x in (-.64,.57):B(steel,x,.881*s,waist-.14,.185,.067,.043)
        rod(iron,(1,.79*s,waist),(1,.98*s,waist+.087),.06)
        rounded(m,.98,1.018*s,waist+.126,.205,.183,.126,.054)
        if wagon:
            B(iron,-.66,s*.55,h+.048,2.02,.062,.072)
            for x in (-1.52,.24):B(black,x,s*.55,h,.085,.065,.11)
        B(iron,2.193,.59*s,waist-.215,.123,.44,.168)
        B(milk,2.238,.593*s,waist-.202,.073,.413,.097)
        B(tail,-2.201,.574*s,waist-.228,.112,.463,.191)
        B(sun,-2.254,.659*s,waist-.203,.038,.185,.048)
    # Door seams, wheel arches, wipers, a filler flap, the exhaust and an aerial.
    for s in signs:
        for x in ((-1.13,-.33,.63) if wagon else (-.9,-.26,.63)):
            rod(black,(x,.887*s,.34),(x,.908*s,waist-.21),.017,.012)
            rod(black,(x,.908*s,waist-.21),(x,.872*s,waist-.06),.017,.012)
        rod(black,(-1.02,.89*s,.335),(1.02,.89*s,.335),.05,.03)
        for x in (-1.435,1.431):
            arc=[(x+.405*cos(j*pi/8),.9*s,.345+.405*sin(j*pi/8)) for j in range(9)]
            for a,b in zip(arc,arc[1:]):rod(black,a,b,.05,.035)
        rod(black,(1.3,.42*s-.2,waist+.02),(1.0,.42*s+.13,waist+(h-waist)*.42),.02)
    B(iron,-1.62,-.9,waist-.3,.17,.02,.15)
    branch(steel,(-2.31,-.52,.23),(-2.1,-.52,.24),.036,.036,8)
    rod(black,(-1.55 if wagon else -.8,0,h-.02),(-1.72 if wagon else -.97,0,h+.2),.018)
    shared("Running gear",running_gear)
    B(black,2.224,0,.48,.058,.812,.269)
    for t in range(3):B(base,2.257,0,.414+.068*t,.023,.747,.022)
    for s in signs:
        B(black,2.238*s,0,.33,.091,1.63,.097)
        B(sign,2.282*s,0,.419,.03,.416,.114)
        B(blue,2.304*s,s*.17,.419,.023,.052,.101)
        for j in range(5):B(iron,2.303*s,(j-2)*.051,.419,.02,.022,.052)
def parking():
    global section
    section='Parking'
    for i,(x,y,a) in enumerate(cars):
        with at(x,y,a=a):auto(paints[[3,1,2,4,0,1,6,2,0,5,3][i]],[0,1,3,1,0,3,2,1,2,3,0][i])


def lamp(x,y,a,banner=False,special=False):
    with at(x,y,a=a):
        shade(0,0,.83,.83,.42,True)
        shared('Road lamp' if not special else 'Inset lamp',build_lamp,special)
        if banner:shared('Pennant '+banner,flag,banner)

def build_lamp(special):
    C(base,0,0,.231,.235,.212,8)
    C(iron,0,0,.554,.15,.63,10,.116)
    C(iron,0,0,3.38,.093,5.29,10,.069)
    for z in (.81,5.62):C(steel,0,0,z,.127,.087,10)
    reach=1.52 if special else 1.07
    rod(iron,(0,0,5.89),(0,-reach,6.12),.115,.105)
    rounded(iron,0,-reach,6.085,.48,.91,.154,.19)
    rounded(milk,0,-reach,6.003,.406,.84,.056,.18)
def flag(banner):
    for z in (2.83,4.94):B(steel,.47,0,z,1.12,.057,.056)
    B(banner,.564,0,3.88,.828,.041,2.11)
    for s in signs:
        with at(.564,0,a=90+90*s):
            label('A',0,-.027,4.435,.69,cream)
            label('ASTRA',0,-.027,3.78,.16)
            panel(sun,0,-.028,3.12,.819,.149)

def traffic(x,y,a,kind):
    with at(x,y,a=a):
        shade(0,0,.5,.5,.47,True)
        C(steel,0,0,1.342,.052,2.43,8)
        C(iron,0,0,.284,.09,.29,8)
        if kind=='20':
            for m,d,r in ((base,.035,.407),(stop,.094,.398),(sign,.126,.317)):
                branch(m,(0,-d,2.316),(0,-d-.039,2.316),r,r,20)
            label(kind,0,-.177,2.32,.285,black)
        else:
            B(steel,0,-.055,2.29,.792,.067,.81)
            panel(sign,0,-.094,2.29,.773,.79)
            panel(blue,0,-.102,2.29,.717,.73)
            if kind=='P':label('P',0,-.116,2.29,.51,sign)
            else:
                F(sign,(-.326,-.11,2.024),(.326,-.11,2.024),(0,-.11,2.591))
                for i in signs:
                    letter(black,(0,-.12,2.238),(.105*i,-.12,2.09),.034)
                    letter(black,(0,-.12,2.344),(-.098*i,-.12,2.271+.04*i),.027)
                letter(black,(0,-.12,2.23),(-.015,-.12,2.38),.051)
                panel(black,-.032,-.12,2.417,.062,.061)
                for i in range(5):panel(black,.095*(i-2),-.12,2.049,.057,.025)

def guide(x,y,a,directions):
    with at(x,y,a=a):
        shade(0,0,1.86,.76,.45)
        B(base,0,0,.227,1.66,.49,.205)
        B(iron,0,0,1.407,1.48,.24,2.218)
        B(teal,0,0,2.259,1.515,.261,.572)
        B(sun,0,0,2.576,1.52,.267,.068)
        for side in (0,180):
            with at(a=side):
                label('ASTRA',0,-.146,2.253,.254)
                for i,txt in enumerate(directions):
                    z=1.735-.456*i
                    panel(base,0,-.134,z-.19,1.249,.018)
                    label(txt,0,-.15,z,.151)

def bollard(x,y):
    shade(x,y,.51,.51,.46,True)
    with at(x,y):shared("Bollard",build_bollard,0,0)
def build_bollard(x,y):
    C(iron,x,y,.543,.108,.817,9)
    C(steel,x,y,.949,.111,.047,9,.095)
    C(sign,x,y,.826,.11,.085,9)

def bench(x,y,a):
    with at(x,y,a=a):
        shade(0,0,2.21,.87,.57)
        shared("bench",build_bench)
def build_bench():
    for s in signs:
        u=s*.762
        B(iron,u,0,.313,.082,.466,.38)
        B(steel,u,0,.184,.184,.53,.092)
        B(iron,u,0,.494,.092,.627,.078)
        rod(iron,(u,.203,.42),(u,.376,1.034),.057)
        B(iron,u,-.038,.755,.062,.506,.052)
        B(iron,u,-.24,.616,.062,.047,.267)
    for t in range(5):B(oak,0,-.244+.115*t,.561,2,.1,.064)
    for t in range(3):B(oak,0,.219+.031*t,.738+.114*t,2,.061,.094)

def bin_at(x,y):
    with at(x,y):
        shade(0,0,.81,.8,.52,True)
        shared("bin_at",build_bin_at)
def build_bin_at():
    C(iron,0,0,.552,.293,.838,10,.33)
    C(black,0,0,1.016,.288,.15,10)
    C(teal,0,0,1.143,.366,.143,10,.256)
    for i in range(10):
        with at(a=36*i):
            B(oak,0,.303,.578,.139,.053,.68)
def cycle(m):
    # Diamond frame and two open rims in the local xz plane
    for x in (-.54,.54):
        for j in range(14):
            p,q=[(x+.328*cos(i*pi/7),0,.470+.328*sin(i*pi/7)) for i in (j,j+1)]
            rod(rubber,p,q,.048,.044)
            if j%2==0:rod(steel,p,(x,0,.48),.013)
    for a,b in (((-.54,.48),(-.17,1.04)),((-.54,.48),(-.11,.44)),((-.11,.44),(-.18,1.137)),
        ((-.11,.44),(.338,1.036)),((-.17,1.04),(.338,1.036)),((.54,.48),(.31,1.163))):
        rod(m,(a[0],0,a[1]),(b[0],0,b[1]),.045)
    B(black,-.191,0,1.15,.244,.175,.062)
    B(iron,.312,0,1.165,.054,.52,.051)
    branch(iron,(-.11,-.077,.44),(-.11,.077,.44),.106,.106,9)
def rack(x,y,a):
    with at(x,y,a=a):
        shade(0,0,3.63,1.74,.31)
        shared("rack",build_rack)
def build_rack():
    for i in range(5):
        with at((i-2)*.793,0,a=90):
            for t in signs:
                C(standing,t*.438,0,.549,.038,.843,7)
                rod(standing,(t*.438,0,.97),(t*.36,0,1.053),.077)
            B(standing,0,0,1.054,.745,.078,.078)
            if i in (0,2,3):
                with at(0,.11,a=4):cycle([red,teal,sun,aqua][i])

def bed(x,y,w,a,flower=False):
    with at(x,y,a=a):
        shade(0,0,w+.49,1.68,.47)
        B(crete,0,0,.318,w,1.068,.388)
        B(white,0,0,.518,w+.07,1.108,.097)
        B(soil,0,0,.563,w-.167,.91,.05)
        for j in range(int(w*1.77)):
            u=(j+.5)*w/int(w*1.77)-w/2
            cluster(pick([greens[0],greens[2],greens[4]]),u,uniform(-.11,.11),.715,.431,.51,uniform(.31,.56))
            if flower:
                for t in signs:
                    cluster(greens[3],u+t*.121,uniform(-.26,.26),.983,.164,.145,.147,4)
def site():
    global section
    section='Lighting and signs'
    for i,(x,y,a,t) in enumerate(poles):
        lamp(x,y,a+(180 if t<0 else 0),[teal,red,aqua,False,False,False,navy,teal,red,False,teal][i],i==4)
    for i,(x,y,a) in enumerate([(19,-.23,180),(36,.21,180),(60,.19,180),(100,33,-90),(100,59,-90),
                         (84,90,0),(48,90,0),(14,90,0),(.4,61,90),(1.2,15,90)]):
        lamp(x,y,a,[teal,red,navy][i%3])
    for pt in [(16.77,9.17, -90,'X'),(44,.32,-90,'P'),(58.2,9.48,-90,'20'),(88.93,31,0,'X'),
               (99.92,43,0,'P'),(99.87,63,0,'X'),(69,80.42,90,'X'),(57,89.9,90,'P'),
               (37,80.47,90,'20'),(.65,60,180,'X'),(1.28,50.7,180,'P'),(10.31,33,180,'X')]:
        traffic(*pt)
    for pt in [(25.3,10.5,0,['LIBRARY','UNION','CAFE']),(89.77,39.2,90,['PHYSICS','SPORT','DESIGN']),
               (58,79.9,180,['ARTS','BOTANY','UNION']),(11.53,50.9,-90,['CAFE','ARTS','BOTANY']),
               (38.37,33.16,-32,['UNION','LIBRARY','ARTS'])]:
        guide(*pt)
    with at(34,11):
        shade(0,0,10.42,1.08,.57)
        B(brown,0,0,.474,10,.4,.718)
        B(white,0,0,.846,10.13,.495,.105)
        label('ASTRA UNIVERSITY',0,-.226,.507,.457)
        for s in signs:
            C(teal,s*4.62,0,.74,.303,1.27,8)
            C(white,s*4.62,0,1.387,.336,.105,8)
    with at(62,76,a=degrees(.1)):
        shade(0,0,.81,8.24)
        B(crete,0,0,.46,.4,8,.68)
        B(oak,0,0,.827,.47,8.03,.089)
    section='Public realm'
    for pt in [(88,36,0),(15.7,10.4,0),(42,11.2,0),(65,10.5,0),(82,12,0),(89.01,26,90),
               (90,55,90),(66,79,180),(39,80,180),(24,79,180),(11.48,29,-90),
               (36.4,40,90),(36.4,45,90),(37.2,53,-90),(59.6,44,-90),(54,32.3,180)]:
        bench(*pt)
    for pt in [(17.21,10.42),(40.56,11.13),(89.04,27.65),(67.64,79.23),(11.52,30.58),
               (36.43,46.78),(55.67,32.31),(90,53.37)]:
        bin_at(*pt)
    for pt in [(26,12.76,0),(89.65,46.48,90),(29,80,180),(21,42,90),(42.6,32.89,0)]:rack(*pt)
    for pt in [(26.9,10.52,2,0),(46,10.45,3.7,0),(70,10.6,3.6,0),(84,10.76,4.45,0),
        (89.62,17,4,90),(89.66,42,2.87,90),(89.66,61,3.47,90),(81.47,80,5,0),
        (54,80.84,3.45,0),(34.5,80,4,0),(14,77,5,0),(10.107,22.63,5,90),
        (11.73,32.85,3,90),(37.49,42.7,8.19,90),(51,33,2.6,0),(58.17,37.13,3,90)]:
        bed(*pt,flower=True)
    for x,y,a in [(20,9.49,0),(50,9.49,0),(78,9.49,0),(90.34,52,90),(48,80.04,0),
                  (10.52,54,90),(48,32,0)]:
        with at(x,y,a=a):
            for t in (-2.4,-1,1,2.4):bollard(t,0)

def cafe_set():
    C(iron,0,0,.192,.335,.125,10)
    C(iron,0,0,1.44,.053,2.58,8)
    C(oak,0,0,.858,.564,.092,12)
    C(steel,0,0,2.788,.086,.18,8)
    for i in range(12):
        a,b=i*pi/6,(i+1)*pi/6
        m=red if i%2 else cream
        p,q=[(1.31*cos(t),1.31*sin(t),2.373) for t in (a,b)]
        r,s=[(x,y,z-.12) for x,y,z in (p,q)]
        F(m,p,q,(0,0,2.77))
        F(m,r,s,q,p)
        F(m,s,r,(0,0,2.73))
    for i in range(4):
        with at(a=90*i):
            B(oak,0,.935,.591,.481,.446,.063)
            B(teal,0,1.149,.846,.481,.063,.37)
            for s in signs:
                rod(iron,(s*.191,.748,.14),(s*.191,1.11,.576),.045)
                rod(iron,(s*.191,1.115,.14),(s*.191,.743,.576),.045)
                B(iron,s*.191,1.115,.782,.044,.047,.412)

def landmarks():
    global section
    section='Terrace and public art'
    for x,y in [(20.92,46.74),(21.55,50.14),(17.82,50.14)]:
        shade(x,y,2.94,2.94,.46,True)
        with at(x,y,a=x*40):shared('Cafe terrace',cafe_set)
    # Ribbed steel torus on a square granite plinth at the southwest corner of the Union.
    with at(34.15,37.2,a=-31):
        shade(0,0,3.4,3.4,.42,True)
        C(base,0,0,.267,1.28,.286,16)
        C(white,0,0,.498,1.06,.187,16)
        B(iron,0,0,.722,.95,.88,.27)
        for s in signs:
            with at(a=s*37):
                loops=[]
                for j in range(40):
                    a=j*pi/20
                    loops.append([xyz((1.42+u)*cos(a),s*.416*sin(2*a)+v,
                                      2.143+(1.36+u)*sin(a)) for u,v in
                                  ((-.112,-.105),(.112,-.105),(.112,.105),(-.112,.105))])
                for j in range(40):strip(red if s>0 else sun,loops[j-1],loops[j])
    # Campus clock on the arts building overlooking the quad
    with at(48,60,14.68):
        B(navy,0,-.335,0,3.675,.38,5.45)
        for y,m,r in ((-.53,steel,1.67),(-.62,iron,1.56),(-.68,cream,1.49)):
            branch(m,(0,y+.046,0),(0,y-.061,0),r,r,40)
        for j in range(12):
            a=pi*j/6
            rod(iron,(1.21*cos(a),-.758,1.21*sin(a)),(1.397*cos(a),-.758,1.397*sin(a)),.069)
        rod(iron,(0,-.791,0),(-.68,-.791,.39),.121)
        rod(red,(0,-.817,0),(.957,-.817,.594),.091)
        label('ARTS',0,-.548,-2.26,.432)
    # Evergreen windbreaks at the far corners of the grounds
    for x,y in [(-9,5),(-12,11),(-16,15),(-11,79),(-9,85),(4,96),(10,99),
                (93,98),(98,101),(110,78),(113,73),(107,10),(113,8),(119,5)]:
        with at(x,y,a=x*39):
            shade(-.56,.47,4.8,4.45,.47,True)
            shared('Cypress',cypress)
def cypress():
    C(bark,0,0,3.38,.214,6.52,8,.062)
    for i in range(9):
        with at(a=i*103):
            r=1.79-i*.147
            h=1.56+i*.691
            a=[xyz(r*cos(j*pi/6),r*sin(j*pi/6),h+.18*(j%2)) for j in range(12)]
            b=[xyz(.44*r*cos(j*pi/6),.44*r*sin(j*pi/6),h+1.39) for j in range(12)]
            for j in range(12):
                face(greens[2][0],a[j],a[j-1],xyz(0,0,h+.142))
                face(greens[2][j%2+1],a[j-1],a[j],b[j])
                face(greens[2][j%2+1],a[j-1],b[j],b[j-1])
                face(greens[2][2],b[j-1],b[j],xyz(.017,.03,h+2.39))

# Street furniture that stands on the pavement (0.13 m up) or the lawns, with its front to local -Y.
def vending(col):
    B(iron,0,0,.05,1.0,.7,.1)
    rounded(col,0,0,.97,1.06,.76,1.74,.05)
    B(cream,0,-.385,1.33,.94,.03,.86)
    B(black,0,-.39,.42,.72,.03,.2)
    B(iron,.36,-.395,.74,.16,.03,.2)
    B(milk,.36,-.415,.79,.1,.02,.05)
    for j in range(3):
        z=1.04+.27*j
        B(iron,0,-.41,z-.03,.9,.05,.02)
        for i in range(8):
            m=[red,aqua,sun,navy,cream,teal,gold][(i*3+j*2)%7]
            C(m,-.385+.11*i,-.425,z+.08,.032,.19,7,.026)
        for i in range(4):B(sun,-.33+.22*i,-.4,z-.06,.09,.02,.03)
def shelter():
    # Glazed on three sides; the front faces the road.
    for s in signs:
        for y in (-.55,.55):B(iron,1.95*s,y,1.25,.08,.08,2.5)
        B(clear,1.95*s,0,1.3,.03,.98,1.75)
    for i in range(3):B(clear,-1.28+1.28*i,.55,1.3,1.2,.03,1.75)
    for i in (1,2):B(iron,-1.95+1.3*i,.55,1.25,.06,.06,2.5)
    B(iron,0,.55,.4,3.86,.06,.05)
    rounded(iron,0,-.05,2.56,4.25,1.65,.12,.1)
    B(milk,0,-.05,2.49,3.3,.16,.03)
    B(oak,-.35,.28,.47,2.5,.36,.06)
    for x in (-1.4,.7):B(iron,x,.28,.22,.07,.3,.44)
    B(teal,1.5,.44,1.35,.72,.1,1.35)
    panel(cream,1.5,.38,1.35,.62,1.2)
    for j in range(5):panel(navy,1.5,.375,1.75-.18*j,.48,.04)
    C(steel,-2.45,-.6,1.35,.035,2.7,8)
    branch(blue,(-2.45,-.65,2.5),(-2.45,-.6,2.5),.26,.26,16)
    label('BUS',-2.45,-.67,2.5,.17,sign)
def postbox():
    B(iron,0,0,.3,.14,.14,.6)
    rounded(red,0,0,.98,.5,.42,.76,.07)
    rounded(red,0,0,1.38,.54,.46,.05,.08)
    B(black,0,-.215,1.2,.34,.02,.045)
    B(cream,0,-.215,.9,.24,.02,.2)
def hydrant():
    C(red,0,0,.05,.17,.1,10)
    C(red,0,0,.38,.11,.58,10)
    C(red,0,0,.72,.14,.1,10,.05)
    for s in signs:branch(red,(0,0,.5),(.2*s,0,.5),.06,.06,8)
    branch(steel,(0,0,.42),(0,-.2,.42),.08,.08,8)
def meter():
    C(iron,0,0,.55,.035,1.1,8)
    rounded(steel,0,0,1.26,.2,.15,.34,.05)
    B(black,0,-.08,1.33,.13,.02,.1)
    B(sun,0,-.08,1.18,.1,.02,.05)
def cabinet():
    B(crete,0,0,.06,1.34,.54,.12)
    B(teal,0,0,.72,1.24,.46,1.2)
    B(teal,0,0,1.35,1.32,.54,.06)
    for s in signs:
        B(iron,.03*s,-.235,.72,.012,.02,1.1)
        for j in range(5):B(iron,.31*s,-.237,.96+.05*j,.36,.02,.018)
        B(steel,.09*s,-.245,.7,.03,.03,.14)
def notices(txt):
    for s in signs:B(iron,.8*s,0,1.0,.08,.08,2.0)
    B(iron,0,0,1.38,1.6,.09,1.02)
    B(teal,0,0,2.0,1.76,.3,.07)
    for a in (0,180):
        with at(a=a):
            panel(cream,0,-.05,1.38,1.5,.92)
            for i in range(4):
                panel([red,sun,aqua,navy][(i+a//90)%4],-.55+.36*i,-.056,1.32-.05*(i%2),.29,.42)
            label(txt,0,-.06,1.73,.12,navy)
def picnic():
    for i in range(5):B(oak,0,-.3+.15*i,.74,1.8,.13,.05)
    for s in signs:
        for i in range(2):B(oak,0,s*(.66+.15*i),.45,1.8,.13,.05)
        x=.62*s
        B(oak,x,0,.68,.08,.7,.08);B(oak,x,0,.39,.08,1.7,.08)
        for t in signs:rod(oak,(x,.25*t,.7),(x,.68*t,0),.08)
def easel(txt):
    for t in signs:
        rod(iron,(-.29,t*.24,.02),(-.29,t*.02,1.06),.035);rod(iron,(.29,t*.24,.02),(.29,t*.02,1.06),.035)
        F(black,*[(x*t,-t*y,z) for x,y,z in ((-.27,.225,.14),(.27,.225,.14),(.27,.04,1.02),(-.27,.04,1.02))])
    with at(0,-.145,.72):label(txt,0,0,0,.15,cream)
def recycling():
    for i,m in enumerate((aqua,sun,navy)):
        x=-.6+.6*i
        rounded(iron,x,0,.5,.54,.52,1.0,.06)
        rounded(m,x,0,1.04,.56,.54,.1,.07)
        B(m,x,-.265,.62,.4,.02,.34)
        B(black,x,-.28,.9,.26,.02,.08)
def cone():
    B(black,0,0,.02,.38,.38,.04)
    C(stop,0,0,.38,.145,.7,10,.03)
    C(sign,0,0,.44,.115,.13,10,.093)
def barricade():
    for s in signs:
        for t in signs:rod(iron,(.66*s,.25*t,0),(.66*s,0,1.0),.045)
    for z in (.62,.9):
        for i in range(7):B(stop if i%2 else sign,-.66+.22*i,-.045*(1.2-z)/.3,z,.22,.03,.18)
def roadworks():
    # An open trench by the kerb, its spoil, and what keeps the traffic off it.
    B(black,0,0,.012,2.6,.9,.02)
    for i in range(7):
        t=i*2.4
        cluster([soil]*4,-.2+.5*cos(t),.95+.2*sin(t),.14,.42,.3,.2,5)
    for s in signs:
        with at(1.75*s,0,a=90*s):barricade()
        for y in (-.72,.6):
            with at(1.35*s,y):cone()
    with at(0,-.72):cone()
def scooter(m):
    for x in (-.58,.6):
        branch(rubber,(x,-.05,.22),(x,.05,.22),.22,.22,14)
        branch(steel,(x,-.06,.22),(x,.06,.22),.12,.12,8)
    B(m,0,0,.27,.62,.3,.08)
    rounded(m,-.45,0,.5,.66,.3,.36,.1)
    rounded(black,-.38,0,.73,.66,.27,.1,.09)
    F(m,(.3,-.19,.3),(.3,.19,.3),(.44,.15,.86),(.44,-.15,.86))
    F(m,(.33,.19,.3),(.33,-.19,.3),(.47,-.15,.86),(.47,.15,.86))
    rod(iron,(.6,0,.25),(.42,0,.98),.06)
    rod(black,(.42,-.3,1.0),(.42,.3,1.0),.035)
    B(milk,.5,0,.86,.08,.16,.12);B(tail,-.8,0,.56,.04,.16,.07)
    rounded(iron,-.72,0,.86,.28,.32,.26,.05)
def bicycle(m):
    cycle(m)
    rod(iron,(-.11,.05,.44),(-.2,.24,.14),.025)

FURNITURE=[ # what, its contact shadow, arguments, places (x, y, turned by)
    (vending,(1.25,1.0,.5),(red,),[(13.12,35.35,0),(53.1,72.75,180),(-3.7,46.5,90)]),
    (vending,(1.25,1.0,.5),(navy,),[(14.27,35.35,0),(54.25,72.75,180),(-3.7,47.65,90)]),
    (shelter,(4.4,1.8,.45),(),[(70,0,180),(100.35,53,-90)]),
    (postbox,(.8,.7,.5),(),[(63,10.7,0),(89.4,57,90)]),
    (hydrant,(.6,.6,.45,True),(),[(40.4,9.6,0),(90.6,69.5,90),(11,74.6,180),(11.3,27,-90),(74,9.6,0)]),
    (meter,(.4,.4,.4,True),(),[(26,.55,180),(52,.55,180),(80.3,.55,180),(99.4,24.2,-90),(99.4,45.1,-90),(47,89.4,0),(74.6,89.4,0)]),
    (cabinet,(1.5,.8,.5),(),[(66.7,14.6,0),(87.8,66.5,90),(30.2,16,90),(35.8,77.7,180)]),
    (notices,(1.9,.5,.4),('NEWS',),[(31,33.7,0),(63.2,31.5,20),(26.6,54.9,0)]),
    (picnic,(2.1,1.9,.4),(),[(29,46.4,15),(25.4,40.2,80),(64.6,42.4,-20),(68.4,46,60),(29.7,64.7,40),(33.4,73,0),(36,26,70),(60.2,23.6,10)]),
    (easel,(.8,.7,.4),('CAFE',),[(17,52.6,0),(8.95,35.3,-90),(32,41.6,90)]),
    (easel,(.8,.7,.4),('OPEN',),[(23,12.4,0),(55.2,10.6,0)]),
    (recycling,(2.0,.8,.5),(),[(33,9.75,0),(89.6,69,90),(44.4,80.2,180),(59.7,40.4,90)]),
    (roadworks,(3.6,2,.3),(),[(97.5,29.7,90)]),
    (scooter,(1.7,.6,.45),(red,),[(64,2.2,80)]),
    (scooter,(1.7,.6,.45),(cream,),[(65.1,2.2,84)]),
    (scooter,(1.7,.6,.45),(aqua,),[(66.2,2.2,78)]),
    (bicycle,(1.7,.4,.35),(navy,),[(30.6,12.6,4),(62.9,57.4,95),(20.6,37.5,88)]),
    (bicycle,(1.7,.4,.35),(sun,),[(30.8,13.3,-3),(63.5,57.6,88),(21.3,37.4,93)]),
    (bicycle,(1.7,.4,.35),(red,),[(64.1,57.4,91),(22,37.5,87),(73.6,34.2,8)]),
]
def furniture():
    global section
    for i,(build,shadow,args,places) in enumerate(FURNITURE):
        section='Furniture'
        for x,y,a in places:
            road=build in (roadworks,scooter)
            with at(x,y,0 if road else .13,a):
                shade(0,0,*shadow)
                shared('%s %d'%(build.__name__,i),build,*args)
def sprays():
    # Loose twigs all over the avenue crowns, so that they are not smooth lumps.
    global section
    section='Avenue trees'
    for i,(x,y,r,lo,w,h) in enumerate(trees):
        if i in (3,5,7,11,13):continue
        pal=greens[[2,1,0,3,0,1,4,3,2,0,1,0,3,0][i]]
        for j in range(70):
            u,t=uniform(-.55,1),uniform(0,2*pi)
            d=w*uniform(.82,.98)*(1-u*u)**.5*(.78 if i==6 else 1)
            size=uniform(.13,.24)
            cluster(pal,x+d*cos(t),y+d*sin(t),lo+h*(.5+.42*u),size,size,size*.8,3)

if __name__=='__main__':
    section='Loop and landscape'
    terrain()
    architecture()
    landscaping()
    parking()
    site()
    landmarks()
    # Last, so that the random numbers of what is above stay the same.
    furniture()
    sprays()
    write()
