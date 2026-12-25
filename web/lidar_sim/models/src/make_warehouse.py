"""The warehouse's world model, ../warehouse.glb (see ../README.md), in simulator coordinates.

Modelled by Codex Astra from the warehouse brief. Deterministic; needs numpy:

    python3 web/lidar_sim/models/src/make_warehouse.py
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
    pbr = dict(baseColorFactor=color+[.25 if glass else 1],metallicFactor=0,roughnessFactor=rough)
    if tex is not None: pbr['baseColorTexture']=dict(index=tex)
    m = dict(name=name,pbrMetallicRoughness=pbr,extras=dict(lidar=lidar))
    if glass: m['alphaMode']='BLEND'
    if glow: m['emissiveFactor']=[v*glow for v in color]
    materials[name]=m
    return name

floor=material('Power floated concrete','ffffff',.3,.93,tex=0)
threshold=material('Dock sill','777f84',.36)
concrete=material('Precast concrete','b1b6b2',.32)
panel=material('Insulated wall panel','eeeade',.68)
chalk=material('Porcelain enamel','f1f0e6',.69)
metal=material('Galvanized steel','a3b3bb',.43,.71)
frame=material('Powder coated steel','354753',.21)
black=material('Charcoal ABS','202e37',.11)
rubber=material('Black rubber','161f27',.05)
teal=material('Petrol enamel','166469',.27)
mint=material('Sea glass enamel','87beb6',.48)
blue=material('Rack uprights','205794',.28)
beam=material('Rack beams','ff721f',.5)
sun=material('Safety yellow','ffb919',.56)
red=material('Fire red','d23c2c',.35)
rose=material('Vermilion powder coat','ef5e37',.41)
navy=material('Marine enamel','243e57',.2)
glass=material('Glazing','68b5d3',.08,.61,glass=True)
high=material('Clerestory polycarbonate','c6ecfa',.53,glow=.43)
screen=material('Display','142335',.09,.68,.16)
light=material('Opal diffuser','fff7e1',.77,glow=.94)
led=material('Indicator','57ffd5',.45,glow=.65)
printmat=material('Screen printed signs','ffffff',.57,tex=1,gain=55)
label=material('Adhesive labels','ffffff',.74,tex=1)
tape=material('Safety tape','ffffff',.55,tex=1,gain=100)
card=material('Cardboard','ffffff',.45,tex=1)
wrap=material('Shrink wrap','ffffff',.6,.67,tex=1)
oak=material('Sawn pine','ffffff',.4,tex=1)
mesh=teal
soil=material('Soil','463833',.12)
leaves=[material('Leaf '+str(i),s,.3) for i,s in enumerate(('245446','387659','78a663','4c9267'))]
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

# Height field of the undersides, for soft contact shading baked into the floor.
scale=32
H,W=42*scale,62*scale
cover=np.ones((H,W),dtype=np.float32)*2
def shadow(x,y,z,w,d):
    if section in templates or z>1.2 or z<-.01:return
    X,Y=(x+1)*scale,(41-y)*scale
    c,s=origin[3:]
    w,d=w*scale*.5,d*scale*.5
    dx,dy=abs(c)*w+abs(s)*d,abs(s)*w+abs(c)*d
    i,j=max(0,int(X-dx)),max(0,int(Y-dy))
    region=cover[j:int(Y+dy+1),i:int(X+dx+1)]
    if not region.size:return
    v,u=np.ogrid[:region.shape[0],:region.shape[1]]
    u,v=u+i+.5-X,Y-j-.5-v
    np.minimum(region,z,out=region,where=(abs(c*u+s*v)<=w)&(abs(c*v-s*u)<=d))

def face(m,*points):
    parts[section][m].append((points,None))
def B(m,x,y,z,w,d,h):
    assert min(w,d,h)>0
    X,Y,Z=xyz(x,y,z)
    shadow(X,Y,Z-h/2,w,d)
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
    shadow(X,Y,Z-h/2,w,d)
    prism(m,path,Z-h/2,Z+h/2)
def C(m,x,y,z,r,h,n=12,top=None):
    X,Y,Z=xyz(x,y,z)
    shadow(X,Y,Z-h/2,1.65*r,1.65*r)
    rings=[]
    for R,L in ((r,Z-h/2),(top or r,Z+h/2)):
        rings.append([xyz(x+R*sin(i*2*pi/n),y-R*cos(i*2*pi/n),L-origin[2]) for i in range(n)])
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

# Single-line architectural lettering for the sign atlas.
glyph={
'A':'005990 2474','B':'00097998867505759492817000','C':'991908010090','D':'00096997927000',
'E':'99090090 0575','F':'000999 0575','G':'991908010080918545','H':'0009 9099 0595',
'I':'4940','J':'9991802002','K':'0009 0499 3590','L':'090090','M':'0009549990','N':'00099099',
'O':'108091988919080110','P':'00097998867505','Q':'108091988919080110 4390','R':'00097998867505 4590',
'S':'99190806158594918000','T':'0999 4940','U':'090110809199','V':'094099','W':'0920457099','X':'0990 0099',
'Y':'094599 4540','Z':'09990090','0':'108091988919080110','1':'174940 1070','2':'0719899897100090',
'3':'09899896854585918000','4':'690395 7970','5':'99090585918000','6':'89190801108091858505',
'7':'099930','8':'1080919385150608198998868515030110','9':'908998891908061585','>':'199510','<':'890580','-':'1575'}
def plant(x,y,size=1,z=0,pot=chalk):
    with at(x,y,z):
        h=.48*size
        C(pot,0,0,h/2,.19*size,h,14,.26*size)
        C(pot,0,0,h,.27*size,.05*size,14)
        C(soil,0,0,h+.028*size,.235*size,.012,14)
        for i in range(14 if size>.5 else 9):
            with at(a=i*137.5+uniform(-12,12)):
                f=i/14
                reach=uniform(.335,.54)*size*(1-.38*f)
                w=uniform(.063,.117)*size
                b=(.56+f*.48)*size
                tip=(.7+f*.91+uniform(-.1,.106))*size
                rod(leaves[0],(.065*size,0,h),(.37*reach,0,b),max(.011,.015*size))
                root=xyz(.37*reach,0,b)
                end=xyz(reach,0,tip)
                # Folds along a curved central rib, with pointed blade ends.
                mat=pick(leaves)
                prev=None
                for t,width in ((.28,.81),(.61,1.),(.83,.58)):
                    xx=(.37+.63*t)*reach
                    zz=b+t*(tip-b)+sin(t*pi)*(.153-.056*f)*size
                    ring=[xyz(xx,0,zz),xyz(xx,-width*w,zz-.048*size),
                          xyz(xx,0,zz-.067*size),xyz(xx,width*w,zz-.048*size)]
                    for k in range(4):
                        if prev is None:face(mat,root,ring[k],ring[k-1])
                        else:
                            face(mat,prev[k-1],prev[k],ring[k])
                            face(mat,prev[k-1],ring[k],ring[k-1])
                        if t==.83:face(mat,ring[k-1],ring[k],end)
                    prev=ring

def chair(x,y,a=0,col=mesh):
    with at(x,y,a=a):
        for i in range(5):
            with at(a=i*72):
                rod(frame,(0,0,.142),(.3,0,.09),.047,.041)
                rounded(rubber,.3,0,.041,.079,.063,.082,.023,1)
        C(black,0,0,.18,.054,.21,8)
        C(metal,0,0,.338,.034,.144,8)
        rounded(black,0,0,.405,.48,.43,.05,.058)
        rounded(col,0,0,.47,.54,.512,.09,.085)
        rod(frame,(0,.16,.411),(0,.32,.766),.102,.057)
        for s in signs:
            B(frame,.264*s,.034,.535,.034,.052,.25)
            rounded(black,.264*s,.009,.676,.065,.264,.036,.03,1)
        # Reclined upholstered shell, articulated lumbar section.
        rounded(black,0,.265,.758,.493,.091,.407,.039)
        rounded(col,0,.226,.759,.454,.063,.369,.03)
        B(frame,0,.319,.693,.344,.028,.051)

def monitor(x,y,z,active=True,a=0):
    with at(x,y,z,a):
        rounded(frame,0,0,.017,.306,.196,.034,.032,1)
        B(metal,0,.026,.177,.068,.05,.29)
        B(black,0,-.006,.309,.183,.092,.137)
        rounded(black,0,-.062,.34,.62,.047,.373,.021,1)
        B(screen,0,-.091,.347,.59,.012,.329)
        B(metal,0,-.092,.167,.082,.015,.012)
        if active:
            B(teal,-.228,-.102,.348,.118,.01,.293)
            for j in range(3):
                B(mint,-.233,-.113,.462-.04*j,.079,.012,.013)
                B(pick([rose,sun,blue]),-.082+j*.14,-.103,.446,.122,.012,.054)
            for j in range(8):
                h=uniform(.034,.145)
                B(blue if j%3 else mint,-.104+.047*j,-.103,.222+h*.5,.033,.012,h)

def table(x,y,w,d,h=.75,m=chalk):
    rounded(m,x,y,h-.026,w,d,.052,.06)
    for i in signs:
        xx=x+i*(w/2-.12)
        B(frame,xx,y,h-.083,.071,d-.126,.062)
        for j in signs:
            B(frame,xx,y+j*(d/2-.101),(h-.088)/2,.068,.068,h-.088)
    B(frame,x,y,h-.087,w-.26,.079,.063)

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


# Pack only painted surfaces into a single atlas, with bleed for mipmapping.
atlas=np.zeros((2048,2048,3),'u1')
tiles={}
cursor=[0,0,0]
def tile(key,pic):
    h,w=pic.shape[:2]
    x,y,step=cursor
    if x+w+12>2048:x,y,step=0,y+step,0
    assert y+h+12<=2048,key
    atlas[y:y+h+12,x:x+w+12]=np.pad(pic,((6,6),(6,6),(0,0)),mode='edge')
    cursor[:]=[x+w+12,y,max(step,h+12)]
    tiles[key]=np.array([(x+6,y+h+6),(x+w+6,y+h+6),(x+w+6,y+6),(x+6,y+6)])/2048
    return key

def lettering(pic,txt,cx,cy,h,col,width=.14):
    # Stroke the same alphabet as the office wayfinding onto the signs.
    w=[.39 if c in 'I ' else .88 for c in txt]
    x=cx-(sum(w)-.25)*h/2
    for c,k in zip(txt,w):
        for line in glyph.get(c,'').split():
            path=[(x+(.07*int(i)-(.28 if c=='I' else 0))*h,cy+(.5-int(j)/9)*h)
                  for i,j in zip(line[::2],line[1::2])]
            for (a,b),(u,v) in zip(path,path[1:]):
                dx,dy=u-a,v-b
                if not (dx or dy):continue
                r=width*h*.5
                l=max(0,int(min(a,u)-r-1));t=max(0,int(min(b,v)-r-1))
                region=pic[t:int(max(b,v)+r+2),l:int(max(a,u)+r+2)]
                Y,X=np.ogrid[:region.shape[0],:region.shape[1]]
                X=X+l-a;Y=Y+t-b
                f=np.clip((X*dx+Y*dy)/(dx*dx+dy*dy),0,1)
                region[(X-dx*f)**2+(Y-dy*f)**2<=r*r]=col
        x+=h*k
ink=(25,46,61)
paper=(255,250,231)
yellow=(255,186,22)
zones=[(177,55,40),(213,95,32),(16,117,116),(30,88,139),(99,82,139),(62,105,72)]
def graphic(txt,bg=ink):
    key=(txt,bg)
    if key in tiles:return key
    w,h=(164,160) if len(txt)<=2 else (376,92)
    pic=np.full((h,w,3),bg,'u1')
    pic[-10:]=yellow
    lettering(pic,txt,w/2,h*.47,min(h*.56,(w-36)/(.88*len(txt))),paper)
    return tile(key,pic)
def designs():
    rand=np.random.default_rng(29)
    Y,X=np.ogrid[:128,:256]
    tile('hazard',np.where((((X+Y*.69)//49)%2==0)[:,:,None],yellow,ink))
    sticker=np.full((96,160,3),paper,'u1')
    sticker[8:28,8:152]=ink
    lettering(sticker,'ATLAS  4706',80,18,13,paper)
    sticker[39:72,9:151:2]=np.where(rand.random((1,71,1))<.71,ink,paper)
    sticker[78:84,9:96]=ink
    tile('id',sticker)
    for i in range(3):
        tone=np.array([(209,164,109),(179,129,84),(235,198,145)])[i]
        grain=5*np.sin(Y*.8+np.sin(X*.02+Y*.063))+rand.integers(-9,9,(128,1))
        tile('wood'+str(i),np.uint8(tone+grain[:,:,None]))
    for i,col in enumerate([(199,146,92),(226,179,123),(180,124,77),(231,212,174),(207,162,111),(242,229,200)]):
        pic=np.full((160,192,3),col,'u1')
        pic[:,83:109]=np.multiply(col,.83)
        pic[:,95:97]=np.multiply(col,.54)
        tile('lid'+str(i),pic.copy())
        pic[38:]=col
        pic[:3]=np.multiply(col,.66)
        pic[-4:]=np.multiply(col,.71)
        pic[5:7]=np.multiply(col,.8)
        pic[151:154]=np.multiply(col,.82)
        if i%3!=2:
            x=10 if i%2 else 101
            pic[63:111,x:x+80]=sticker[::2,::2]
        if i in (1,3,4):
            pic[126:142]=zones[i]
        if i%2==0:
            for x in [20,38]:
                pic[98:116,x-2:x+3]=ink
                for j in range(8):pic[92+j,x-j:x+j+1]=ink
            pic[118:121,11:47]=ink
        else:lettering(pic,'A5',143,94,26,ink)
        tile('kraft'+str(i),pic)
    y,x=np.ogrid[:256,:256]
    for i,col in enumerate([(233,237,228),(166,204,207),(101,141,162),(239,221,193)]):
        v=rand.integers(-5,5,(256,1))+11*np.sin(.15*y+.007*x)+5*np.sin(.47*y-.013*x)
        v+=np.where((y+.045*x)%47<3,12,0)
        v-=np.maximum(0,13-np.minimum(x,255-x))*1.5
        pic=np.clip(col+v[:,:,None],0,255).astype('u1')
        tile('edge'+str(i),pic[:64,128:])
        pic[58:106,39:119]=sticker[::2,::2]
        tile('film'+str(i),pic)

def quad(m,key,*points):
    parts[section][m].append((points,tiles[key]))
def decal(m,key,x,y,z,w,h):
    quad(m,key,*[xyz(x+i*w/2,y,z+j*h/2) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))])
def sign(txt,x,y,z,w,h,bg=ink):
    B(frame,x,y,z,w+.045,.074,h+.045)
    decal(printmat,graphic(txt,bg),x,y-.041,z,w,h)

def package(m,x,y,z,w,d,h,side,top,ends=None):
    X,Y,Z=xyz(x,y,z)
    shadow(X,Y,Z-h/2,w,d)
    a,b=[[xyz(x+i*w/2,y+j*d/2,z+k*h/2) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))] for k in signs]
    quad(m,top,*a[::-1]);quad(m,top,*b)
    for i in range(4):
        quad(m,ends if ends and i%2==0 else side,a[i-1],a[i],b[i],b[i-1])

def pine(x,y,z,w,d,h,i=0):
    package(oak,x,y,z,w,d,h,*(['wood'+str(i)]*2))
def box(x,y,z,w,d,h,i):
    package(card,x,y,z+h/2,w,d,h,'kraft'+str(i),'lid'+str(i),'kraft'+str((i+2)%6))

# Repeated subassemblies use ordinary glTF nodes sharing mesh data.
templates=defaultdict(list)
def use(name):
    templates[name].append(origin)
    if name.startswith('Skid'):
        shadow(*origin[:3],1.17,.96)
def pallet(i):
    for j in (-1,0,1):
        pine(0,j*.414,.013,1.17,.132,.026,i)
        pine(j*.516,0,.073,.138,.96,.094,1)
    for j in range(6):pine(0,(j-2.5)*.164,.135,1.17,.14,.03,(i+(j%3==1))%3)

def goods(kind,detail=True):
    use(pick(['Skid 0','Skid 1','Skid 2']))
    with at(z=.15):
        if kind=='boxes':
            n=pick([2,2,3]) if detail else 2
            h=uniform(.29,.49)
            rows=rng.randint(2,int(1.63/h))
            i=pick(range(6))
            for j in range(n):
                for k in range(2):
                    count=rows if rng.random()<.68 else rng.randint(1,rows)
                    for l in range(count):
                        with at((j-(n-1)/2)*1.136/n+uniform(-.006,.006),(k-.5)*.462,l*h,uniform(-1,1)):
                            box(0,0,0,1.136/n-.026,.437,h,pick(range(6)) if rng.random()<.19 else i)
        elif kind=='film':
            h=uniform(.78,1.63)
            key='film'+str(pick([0,0,1,2,3]))
            film_load(h,key)
            if rng.random()<.51:
                for x in (-.32,.32):
                    B(teal,x,0,h+.006,.035,.791,.012)
                    for s in signs:
                        rod(teal,(x,s*.461,0),(x,s*.457,h-.06),.035,.017)
                        rod(teal,(x,s*.457,h-.06),(x,s*.39,h+.007),.035,.017)
        elif kind=='crate':
            h=uniform(.65,1.49)
            pine(0,0,h/2,1.024,.817,h,2)
            for s in signs:
                for x in (-.47,.47):pine(x,s*.427,h/2,.081,.037,h,0)
                for z in (.052,h-.052):pine(0,s*.461,z,1.06,.031,.104)
                rod(oak,(-.444,s*.426,.05),(.444,s*.426,h-.05),.032,.08)
                for z in (.061,h-.061):pine(s*.53,0,z,.036,.881,.104)
                with at(a=90+90*s):decal(label,'id',-.225,-.412,h*.64,.24,.146)
        elif kind=='drum':
            col=pick([teal,blue,red,navy,rose])
            for x in (-.255,.255):
                for y in (-.229,.229):
                    drum(x,y,col,detail)
        elif kind=='bins':
            col=pick([teal,blue,rose,mint])
            for j in range(2):
                for k in range(rng.randint(2,4)):
                    x=(j-.5)*.56
                    z=.35*k
                    B(col,x,0,z+.16,.522,.86,.32)
                    B(frame,x,0,z+.335,.546,.89,.03)
                    for a in (0,180):
                        with at(x,0,z,a):
                            B(black,0,-.435,.248,.193,.026,.056)
                            decal(label,'id',.093,-.434,.112,.168,.095)

def drum(x,y,col,detail):
    n=12 if detail else 10
    # Stepped chimes and rolled beads, with the printed shipping band around the belly
    with at(x,y):
        C(col,0,0,.37,.206,.74,n)
        for z in (.026,.714):
            C(frame,0,0,z,.218,.04,n)
        if detail:
            for z in (.185,.55):
                C(col,0,0,z,.217,.028,n)
            C(metal,.104,0,.748,.037,.016,8)
        for i in range(n):
            with at(a=360*(i+.5)/n):
                u=.208*sin(pi/n)
                v=-.208*cos(pi/n)
                if i in (0,n//2):decal(label,'id',0,v,.37,u*2,.104)
                else:face(chalk,xyz(-u,v,.318),xyz(u,v,.318),xyz(u,v,.422),xyz(-u,v,.422))

rows=[9,12.5,20,23.5,31,34.5]
def rack_frame():
    for s in signs:
        B(blue,0,s*.5,3,.1,.1,6)
        B(frame,0,s*.5,.026,.19,.211,.052)
        B(sun,0,s*.5,.247,.142,.144,.4)
        B(black,0,s*.5,.34,.15,.15,.067)
        for z in (2,4):B(beam,0,s*.5,z,.117,.12,.226)
    for i in range(6):
        y=(-1)**i*.47
        rod(blue,(0,y,.29+i*.93),(0,-y,1.22+i*.93),.046,.047)
    for z in (.288,5.87):B(blue,0,0,z,.053,.92,.06)
def rack_deck(span):
    for s in signs:
        B(beam,0,.5*s,0,span-.1,.098,.14)
        with at(a=90+90*s):
            decal(label,'id',0,-.553,0,.184,.105)
    for j in range(-3,4):
        B(metal,0,j*.143,.042,span-.09,.021,.018)
    n=round(span/.215)
    for i in range(n):
        B(metal,(i-(n-1)/2)*(span-.12)/n,0,.0605,.019,.977,.019)

def barrier():
    for s in signs:
        B(frame,0,.47*s,.036,.254,.26,.072)
        B(sun,0,.47*s,.432,.156,.155,.792)
        B(black,0,.47*s,.697,.17,.17,.109)
    for h in (.245,.554):
        B(sun,0,0,h,.12,.82,.144)
        for a in signs:
            with at(a=a*90):decal(tape,'hazard',0,-.063,h,.774,.127)

def roll_cage(x,y,a,loads,col):
    with at(x,y,a=a):
        B(col,0,0,.176,.834,.712,.088)
        for s in signs:
            for t in signs:
                wheel(.324*s,.256*t,.07,.07,.044)
                B(metal,.324*s,.256*t,.124,.086,.074,.085)
                B(frame,.397*s,.331*t,.912,.041,.04,1.417)
            for j in range(5):
                B(metal,.397*s,0,.413+j*.284,.026,.678,.028)
            for j in range(3):
                B(metal,.397*s,(j-1)*.149,.903,.023,.019,1.388)
            B(frame,.397*s,0,1.618,.043,.7,.041)
        for j in range(6):
            B(metal,0,.332,.273+j*.269,.792,.031,.028)
        for j in range(5):
            B(metal,.125*(j-2),.33,.918,.019,.021,1.4)
        for i in range(loads):
            box(-.159,0,.22+.344*i,.388,.566,.344,i)
            if i<loads-1:box(.198,0,.22+.344*i,.298,.53,.344,4)
        B(col,0,.308,1.472,.721,.033,.254)
        decal(label,'id',0,.286,1.466,.29,.164)

def staging():
    roll_cage(10.89,12.5,-82,3,teal)
    roll_cage(49.19,20,89,2,blue)
    roll_cage(10.91,31,-93,0,rose)
    roll_cage(4.86,24.38,161,4,teal)
    roll_cage(56.34,17.42,61,3,sun)
    # Low guard rails separate the collection area from the pedestrian crossing.
    for x in (1.052,2.974,4.896,6.818):
        B(frame,x,3.16,.054,.289,.283,.108)
        C(sun,x,3.16,.576,.097,.936)
        C(black,x,3.16,.813,.104,.12)
    for z in (.38,.941):B(sun,3.936,3.16,z,5.79,.083,.094)
    for x,i in [(1.989,4),(3.55,3),(5.071,2)]:
        with at(x,1.966,a=2*i):
            use('Skid 1')
            for j in range(i):
                box(0,0,.15+.279*j,1.025,.801,.279,i)
    for x,y in [(10.71,9.21),(49.52,30.828),(48.973,31.286),(6.967,3.601)]:
        rounded(rubber,x,y,.037,.411,.402,.074,.05,1)
        C(rose,x,y,.35,.171,.552,12,.047)
        C(chalk,x,y,.355,.124,.095,12,.103)

def locator(j):
    key='location'+str(j)
    if key not in tiles:
        pic=np.full((42,112,3),ink,'u1')
        pic[:,0:22]=yellow
        lettering(pic,'%02d'%j,64,21,26,paper)
        tile(key,pic)
    return key

def rack(row):
    y=rows[row]
    stock=[['boxes','film','boxes','crate'],['drum','film','boxes','bins'],
           ['film','boxes','crate','bins'],['boxes','drum','boxes','film'],
           ['crate','bins','film','boxes'],['boxes','film','boxes','bins']][row]
    xs=[12+2.7*j for j in range(14)]+[48.05]
    for x in xs:
        with at(x,y):
            use('Upright')
            for s in signs:shadow(*xyz(0,.5*s,0),.17,.2)
    for j,(a,b) in enumerate(zip(xs,xs[1:])):
        x=(a+b)*.5
        short=j==13
        for z in (2,4):
            with at(x,y,z):
                use('Short deck' if short else 'Deck')
                if not short:
                    for angle in (0,180):
                        with at(a=angle):
                            decal(printmat,locator(j+1),-.996,-.553,0,.329,.12)
        for l,z in enumerate((0,2.07,4.07)):
            if short:
                if (l+row)%4:
                    with at(x,y,z):
                        pine(0,0,.026,.744,.91,.052)
                        for t in (-.31,0,.31):pine(t,0,.093,.1,.88,.082,1)
                        pine(0,0,.154,.77,.92,.04)
                        for k in range((row+l)%3+1):
                            box(0,0,.174+.421*k,.72,.771,.421,(row+l)%6)
                continue
            # Leave both vacant and single-position bays. Keep a different
            # mix of stock for each group of bays and each picking level.
            kind=stock[(j//3+2*l+row)%4]
            empty=rng.random()<.065
            for s in signs:
                if empty or rng.random()<(.22 if l==0 else .17):continue
                with at(x+s*.64,y+uniform(-.018,.018),z,uniform(-3.9,3.9)):
                    goods(kind if rng.random()<.74 else pick(stock),l==0)
    for s,x in [(-1,12),(1,48.05)]:
        with at(x+s*.34,y):barrier()
        with at(x+s*.086,y,a=90*s):
            B(frame,0,.04,2.777,1.052,.064,.114)
            B(frame,0,.041,2.592,1.041,.038,.256)
            sign('ABCDEF'[row]+('1' if s<0 else '2'),0,0,3.32,1.04,1.0,zones[row])
            sign(['PARCEL','BULK','EXPORT','STORES','SPARES','PICK'][row],0,0,2.596,1.01,.291)
            for u in signs:
                B(blue,.49*u,.045,1.166,.064,.048,.788)
            B(metal,0,.023,1.7,1.08,.042,.31)
            decal(tape,'hazard',0,-.002,1.7,1.055,.29)

def wall(length,doors):
    # Local interior is -Y. Continuous parapet, precast toe and standing seams.
    for left,right in zip([0]+[x+2 for x in doors],[x-2 for x in doors]+[length]):
        w=right-left
        x=(left+right)/2
        B(panel,x,0,4.5,w,.2,9)
        B(concrete,x,-.138,.665,w,.076,1.33)
        B(teal,x,-.124,1.55,w,.048,.44)
        B(sun,x,-.13,1.836,w,.046,.07)
        B(frame,x,-.175,.103,w,.066,.206)
        for i in range(round(w)):
            B(metal,left+.5+i,-.12,5.415,.044,.04,7.07)
        for i in range(int(w//4)):
            u=left+i*4+2
            B(frame,u,-.152,7.41,3.71,.062,1.51)
            B(high,u,-.19,7.41,3.54,.02,1.331)
            for j in (-1,0,1):B(metal,u+j*.89,-.22,7.41,.055,.054,1.36)
    for x in doors:
        B(panel,x,0,5.55,4,.2,6.9)
        B(panel,x,2,4.5,4.4,.3,9)
        for s in signs:B(concrete,x+s*2.081,.975,4.5,.162,1.75,9)
        B(threshold,x,1.425,-.05,4,.85,.1)


def dock(num):
    # Lintel in the simulator plan is 2.1 m. Door set back in the recess.
    B(rubber,0,1.744,1.065,4,.212,2.13)
    for i in range(6):
        z=.178+.35*i
        B(metal,0,1.625,z,3.955,.04,.327)
        if i==3:
            for j in range(-2,3):
                B(frame,.73*j,1.58,z,.53,.062,.25)
                B(high,.73*j,1.545,z,.44,.02,.172)
    for s in signs:
        if s==1 and num==4:continue
        B(frame,2.12*s,-.141,1.74,.233,.213,3.48)
        B(sun,2.12*s,-.252,1,.188,.024,1.94)
        decal(tape,'hazard',2.12*s,-.27,1.59,.18,.73)
        C(rubber,2.27*s,-.79,.054,.198,.108)
        C(sun,2.27*s,-.79,.612,.12,1.104)
        C(black,2.27*s,-.79,.96,.125,.11)
        B(rubber,1.82*s,.28,.207,.277,.67,.414)
    # A deep fascia carries the signs clear of the structural column on bay 02.
    t=-.938 if num in (2,4) else -.224
    for s in signs:
        # Keep the right bracket inside the north pillar.
        u=1.624 if num==4 and s>0 else 1.792
        B(frame,s*u,t/2,2.931,.091,-t,1.367)
        B(frame,s*1.977,t,2.281,.099,.231,.429)
        B(led if num in (1,4) else red,s*1.977,t-.13,2.281,.083,.03,.377)
    B(frame,0,t,2.271,4.05,.22,.336)
    B(light,0,t-.124,2.287,3.57,.062,.089)
    sign('0'+str(num),-1.64,t,3.08,1.04,1.04,zones[num-1])
    sign(['INBOUND','RECEIVING','OUTBOUND','TRANSFER'][num-1],.61,t,3.071,3.23,.776)
    B(frame,2.72,-.246,1.35,.42,.227,.735)
    B(chalk,2.72,-.38,1.35,.354,.049,.656)
    B(frame,2.72,-.163,1.35,.218,.104,.454)
    for i in range(3):B([red,sun,led][i],2.72,-.419,1.54-.191*i,.132,.04,.116)
    length=2.68 if num==4 else 3.71
    for cx,width in ([(-1,1.304),(1,1.304)] if num==2 else [(0,3.22)]):
        with at(cx,1.595-length/2):
            B(rubber,0,0,.021,width,length,.042)
            B(frame,0,0,.053,width-.276,length-.124,.022)
            for s in signs:B(sun,s*(width/2-.079),0,.054,.096,length-.124,.023)
            n=int((width-.32)/.191)
            for i in range(n):
                B(metal,(i-(n-1)/2)*.191,-length/2+.148,.076,.154,.19,.024)
            for j in range(7):B(metal,0,length/2-.25-j*(length-.67)/6,.069,width-.391,.027,.01)

def pillar(x,y,w):
    B(concrete,x,y,4.5,w,w,9)
    B(frame,x,y,.073,w+.17,w+.17,.146)
    B(sun,x,y,.686,w+.04,w+.04,1.08)
    for z in (.47,1.045):B(black,x,y,z,w+.057,w+.057,.155)
    for a in range(0,360,90):
        with at(x,y,a=a):decal(tape,'hazard',0,-w/2-.008,1.43,w-.02,.316)
def shell():
    B(floor,30,20,-.05,62,42,.1)
    for x,y,a,l,doors in [(60,0,180,60,[12,30,48]),(60,40,-90,40,[]),(0,40,0,60,[40]),(0,0,90,40,[])]:
        with at(x,y,a=a):wall(l,doors)
    for i,x in enumerate([12,30,48]):
        with at(x,0,a=180):dock(i+1)
    with at(40,40):dock(4)
    for x in range(6,60,12):
        for y in (.5,39.5):pillar(x,y,.5)
    for x in (5,55):
        for y in (16.25,27.25):pillar(x,y,.6)

def overhead():
    B(panel,30,20,9.05,62,42,.1)
    for x,y in [(12,-1.425),(30,-1.425),(48,-1.425),(40,41.425)]:B(panel,x,y,9.05,4,.85,.1)
    for x in range(1,60,2):B(metal,x,20,8.935,.085,39.8,.13)
    for x in (5,12,18,24,30,36,42,48,55):
        for z in (8.02,8.822):B(frame,x,20,z,.185,39.8,.138)
        for j in range(25):
            y=.17+1.585*j
            z=8.02+.802*(j%2)
            rod(frame,(x,y,z),(x,y+1.585,16.842-z),.085)
    for x,y,txt,bg in [(18,16.25,'BULK',zones[1]),(42,16.25,'EXPORT',zones[2]),(24,27.25,'STORES',zones[3]),(42,27.25,'SPARES',zones[4]),(30,4,'RECEIVING',zones[0]),(18,37.5,'PICK',zones[5])]:
        for dy in signs:
            B(frame,x,y+dy*1.23,6.56,.044,.041,2.94)
        with at(x,y,5.134,90):
            B(frame,0,0,0,3.041,.116,.891)
            for a in (0,180):
                with at(a=a):decal(printmat,graphic(txt,bg),0,-.064,0,2.954,.812)
    for y in (4,10.75,16.25,21.75,27.25,32.75,37.5):
        for x in range(3,60,6):B(frame,x,y+.723,8.698,.036,.036,.604)
        B(metal,30,y,8.213,59.6,.16,.121)
        B(red,30,y+.723,8.392,59.5,.09,.106)
        for x in range(3,60,6):
            for s in signs:B(frame,x+.976*s,y,7.914,.035,.035,.52)
            B(frame,x,y,7.672,2.684,.449,.129)
            B(light,x,y,7.585,2.548,.38,.054)


def wheel(x,y,z,r,w):
    # Axle along local Y
    n=16 if r>.15 else 8
    for R,D,m in [(r,w,rubber),(.61*r,w+.024,metal),(.34*r,w+.047,frame)]:
        path=[(x+R*cos(i*2*pi/n),z+R*sin(i*2*pi/n)) for i in range(n)]
        a,b=[[xyz(u,y+s*D/2,v) for u,v in path] for s in signs]
        face(m,*a);face(m,*b[::-1])
        for i in range(n):face(m,a[i-1],b[i-1],b[i],a[i])

def forklift():
    with at(56,22,a=22.918):
        rounded(frame,0,0,.355,2.13,.98,.41,.136)
        rounded(sun,.09,0,.687,2.12,1.014,.562,.16,3)
        rounded(black,.05,0,.947,1.57,1.053,.118,.1)
        rounded(sun,.675,0,1.069,.791,1.046,.231,.16)
        rounded(frame,.11,0,1.062,.574,.626,.138,.09)
        rounded(black,.082,0,1.163,.497,.564,.114,.075)
        rod(black,(.318,0,1.12),(.423,0,1.601),.55,.113)
        for s in signs:
            wheel(-.724,s*.502,.335,.335,.213)
            wheel(.752,s*.498,.273,.273,.201)
            B(frame,.565,s*.45,1.658,.079,.076,1.121)
            rod(frame,(-.832,s*.45,.884),(-.635,s*.45,2.194),.077)
            B(frame,-.031,s*.45,2.175,1.275,.079,.105)
            B(red,1.065,s*.333,1.049,.06,.153,.097)
            B(frame,-.648,s*.389,2.068,.15,.172,.115)
            B(light,-.734,s*.389,2.068,.041,.136,.084)
            with at(a=90+90*s):
                decal(printmat,graphic('ATLAS'),0,-.514,.76,.687,.16)
            B(black,-1.162,s*.415,1.225,.158,.104,2.331)
            B(metal,-1.25,s*.326,1.176,.086,.084,2.232)
            B(frame,-1.316,s*.237,.634,.092,.099,1.089)
            B(frame,-1.89,s*.237,.106,1.211,.119,.063)
            C(metal,-1.068,.212*s,1.24,.043,1.97,8)
        for z in (.259,1.373,2.311):B(frame,-1.162,0,z,.14,.813,.118)
        for z in (.312,.78,1.137):B(frame,-1.308,0,z,.11,.885,.088)
        for i in range(7):B(frame,-.553+i*.17,0,2.212,.087,.885,.063)
        C(sun,.466,.321,2.318,.075,.171)
        rod(black,(-.654,0,.962),(-.48,0,1.387),.094)
        C(frame,-.48,0,1.389,.2,.041)
        for i in range(3):
            rod(frame,(-.35,.229+.067*i,.93),(-.277,.229+.067*i,1.265),.028)
            C(black,-.277,.229+.067*i,1.266,.03,.065,8)

def jack(x,y,a,col):
    with at(x,y,a=a):
        for s in signs:
            wheel(.53,.199*s,.042,.042,.074)
            B(col,0,s*.199,.098,1.34,.146,.068)
            rod(col,(-.654,.199*s,.27),(-.369,.199*s,.095),.123,.092)
            rod(black,(-.717,0,.354),(-.976,s*.146,1.128),.036)
        rounded(col,-.625,0,.205,.167,.563,.211,.032)
        wheel(-.734,0,.087,.087,.156)
        C(frame,-.712,0,.253,.071,.24)
        B(rubber,-.979,0,1.128,.054,.353,.049)
        B(frame,-.909,0,.968,.031,.244,.034)

def bench(x,y,a,title):
    with at(x,y,a=a):
        table(0,0,3.16,1,.916,teal)
        pine(0,0,.949,3.223,1.038,.066,2)
        for s in signs:
            B(frame,s*1.412,.396,1.619,.07,.089,1.37)
        B(metal,0,.374,1.492,2.77,.072,1.01)
        B(frame,0,.238,2.008,2.926,.487,.064)
        B(light,0,.113,1.964,2.7,.158,.03)
        sign(title,0,.092,2.305,2.161,.493)
        monitor(-.83,.101,.982)
        B(black,-.862,-.224,1,.501,.177,.036)
        for i in range(4):
            B(pick([sun,mint,chalk]),-.314+i*.347,.322,1.622,.309,.035,.286)
            B(frame,-.313+i*.347,.283,1.736,.094,.044,.04)
        for k in range(3):box(.924,-.083,.982+k*.225,.461,.43,.225,1)
        for s in signs:
            for k in range(2):C(chalk,s*(1.164+k*.134),.131,2.23,.062,.38)
        B(frame,-.114,-.119,1.052,.528,.434,.14)
        B(metal,-.114,-.119,1.134,.548,.451,.036)
        for i in range(3):
            B(mint if i!=1 else teal,-.822+i*.806,0,.241,.719,.719,.482)
            B(frame,-.822+i*.806,0,.508,.752,.746,.052)
            decal(label,'id',-.822+i*.806,-.364,.292,.24,.146)
def cabin():
    # Dispatch office in the northwest corner, glazed on two sides
    with at(3.59,35.83):
        for x in (-1.46,1.46):
            B(frame,x,0,2.945,.6,2.083,.093)
            B(light,x,0,2.889,.552,1.96,.034)
        B(panel,0,-2.166,1.5,5.6,.127,3)
        B(panel,-2.731,0,1.5,.138,4.21,3)
        B(navy,0,0,3.064,5.814,4.571,.153)
        for x,y,a,w in [(2.729,0,-90,4.21),(0,2.165,0,5.6)]:
            with at(x,y,a=a):
                B(teal,0,0,.53,w,.137,1.06)
                B(chalk,0,0,2.702,w,.137,.596)
                B(glass,0,0,1.732,w,.036,1.344)
                for z in (1.057,2.403):B(frame,0,0,z,w,.171,.092)
                for i in range(5):B(frame,(i-2)*(w-.083)/4,0,1.73,.081,.163,1.337)
        with at(2.833,0,a=90):
            sign('DISPATCH',0,0,2.727,2.087,.436)
            B(frame,-1.513,0,1.151,1.012,.09,2.302)
            B(mint,-1.513,-.061,1.104,.875,.052,2.208)
            B(navy,-1.513,-.096,1.587,.665,.021,.742)
            B(metal,-1.203,-.123,.99,.061,.084,.409)
        for y in (-.93,.88):
            table(1.552,y,.8,1.72)
            monitor(1.78,y,.75,a=-90)
            chair(.699,y,-90)
        plant(-1.668,1.311)
        plant(3.425,1.751,.97,0,teal)
def charge():
    with at(59.14,23.384,a=-90):
        for x in (-1.38,0,1.38):
            B(frame,x,0,.092,1.13,.854,.184)
            B(sun,x,0,.93,1.087,.773,1.492)
            B(navy,x,-.393,1.311,.861,.052,.465)
            B(led,x-.18,-.422,1.33,.346,.03,.16)
            for j in range(6):B(frame,x,-.413,.42+.084*j,.642,.071,.032)
            path=[(x+.27,-.45,1.26),(x+.528,-.524,.98),(x+.593,-.56,.41),(x+.46,-.6,.222),(x+.237,-.57,.282),(x+.147,-.5,.876),(x+.157,-.43,1.19)]
            for a,b in zip(path,path[1:]):rod(rubber,a,b,.049)
        sign('CHARGING',0,.725,2.741,3.711,.889,zones[1])

def operations():
    cabin()
    forklift()
    charge()
    for x,y,a,t in [(2,20,-5,'crate'),(4,15,15,'boxes'),(4.5,29.8,0,'film'),(6.14,23.23,0,'bins'),(6.4,19.12,0,'film'),(6.93,26.07,0,'boxes')]:
        with at(x,y,a=a):goods(t)
    for j in range(10):
        with at(54.553+1.69*(j%2)+uniform(0,.271),6.263+j//2*1.444,a=uniform(1,16)):
            goods(pick(['crate','boxes','film','bins']))
    for x,y,n in [(2,11,7),(3.35,11,5),(17,1.91,6),(19,1.91,3),(57,31,9),(55.52,31,6),(53.98,31,4),(6,32,4)]:
        for i in range(n):
            with at(x,y,i*.15,uniform(-4,4)):use('Skid '+str(i%3))
    bench(1.246,24,-270,'RETURNS')
    bench(58.62,16.2,-90,'PACK 01')
    bench(58.62,12.66,-90,'PACK 02')
    bench(24,1.4,180,'CHECK IN')
    for p in [(14.4,6.515,164,rose),(5.44,13.121,-41,sun),(54.62,14.58,-13,rose),(46.199,1.971,90,teal),(52.93,32.78,84,sun)]:
        jack(*p)


def exit_door():
    B(frame,0,-.221,1.232,1.533,.153,2.464)
    B(teal,0,-.318,1.179,1.319,.05,2.358)
    B(frame,0,-.36,1.724,.737,.055,.877)
    B(high,0,-.404,1.724,.612,.049,.727)
    B(metal,0,-.385,.989,1.134,.103,.094)
    B(metal,0,-.361,.162,1.23,.046,.253)
    sign('EXIT',0,-.133,2.799,1.292,.425,(12,135,86))
    B(light,0,-.16,3.13,.612,.17,.12)

def fittings():
    for x,y,a in [(0,5.233,90),(0,32.132,90),(60,35,-90),(60,3,-90),(26,40,0),(38,0,180)]:
        with at(x,y,a=a):exit_door()
    for x,y,a in [(0,14,90),(0,28.7,90),(60,28.544,-90),(60,8,-90),(16,40,0),(45,40,0),(34.5,0,180),(8,0,180),(52,0,180)]:
        with at(x,y,a=a):
            B(red,0,-.287,1.232,.838,.423,1.171)
            B(chalk,0,-.516,1.232,.717,.052,1.034)
            sign('FIRE',0,-.566,1.386,.668,.264,zones[0])
            B(frame,.231,-.567,1,.052,.083,.222)
            C(red,0,-.235,4.11,.078,4.63,10)
            B(red,0,-.269,2.459,.407,.383,.417)
            B(chalk,0,-.471,2.459,.235,.034,.223)
    for x,y,a,l in [(0,20,90,39.6),(60,20,-90,39.6),(30,40,0,59.6),(30,0,180,59.6)]:
        with at(x,y,a=a):
            B(red,0,-.24,6.41,l,.129,.137)
            for j in range(1,int(l/3)+1):
                B(frame,-l/2+j*3,-.185,6.364,.075,.21,.292)
    for x,y,a,txt,bg in [(0,19,90,'ATLAS',ink),(0,9,90,'WEST',zones[2]),(60,19,-90,'EAST',zones[1]),(60,32,-90,'ATLAS',ink),(24,40,0,'TRANSFER',zones[4]),(21.387,0,180,'INBOUND',zones[0]),(46,0,180,'OUTBOUND',zones[2])]:
        with at(x,y,a=a):
            sign(txt,0,-.135,4.902,5.72,1.469,bg)
    for x,y,a in [(0,3,90),(0,25,90),(60,26.5,-90),(60,6,-90),(11,40,0),(33,40,0),(50,40,0),(32.687,0,180),(54,0,180)]:
        with at(x,y,a=a):
            B(metal,0,-.333,4.485,2.95,.475,1.474)
            B(frame,0,-.584,4.485,2.71,.066,1.231)
            for j in range(9):B(metal,0,-.68,3.968+.129*j,2.64,.241,.041)
    for x,y,a in [(5,16.25,90),(5,27.25,90),(55,16.25,-90),(55,27.25,-90)]:
        with at(x,y,a=a):
            sign(('W' if x==5 else 'E')+('1' if y<20 else '2'),0,-.331,2.876,1.049,1.041,zones[1 if x==55 else 2])
            B(frame,0,-.351,1.891,.484,.212,.615)
            for j in range(3):B([red,sun,led][j],0,-.469,2.049-.16*j,.186,.049,.104)

def film_load(h,key):
    # The film rounds over the shoulders of the load.
    loops=[]
    for z,w,d,r in [(0,.55,.444,.066),(.083,.56,.458,.047),(h-.063,.55,.451,.046),(h,.498,.392,.039)]:
        loops.append([xyz(x,y,z) for x,y in [(-w+r,-d),(w-r,-d),(w,-d+r),(w,d-r),
            (w-r,d),(-w+r,d),(-w,d-r),(-w,-d+r)]])
    for i in range(8):
        j=(i+1)%8
        for k,(a,b) in enumerate(zip(loops,loops[1:])):
            if k==1 and i%2==0:quad(wrap,key,a[i],a[j],b[j],b[i])
            else:quad(wrap,'edge'+key[-1],a[i],a[j],b[j],b[i])
    for ring in (loops[0][::-1],loops[-1]):
        p=np.array(ring)
        uv=tiles['edge'+key[-1]]
        uv=uv.min(axis=0)+(uv.max(axis=0)-uv.min(axis=0))*(p[:,:2]-p[:,:2].min(axis=0))/np.ptp(p[:,:2],axis=0)
        parts[section][wrap].append((ring,uv))
    for f in (.112,.83):
        for s in signs:
            B(chalk if key!='film2' else metal,0,s*(.457-f*.007),h*f,1.024,.02,.033)

def textures():
    j,i=np.ogrid[:H,:W]
    x,y=(i+.5)/scale-1,41-(j+.5)/scale
    field=np.full((H,W,3),[171,176,173],'f')
    def rect(a,b,c,d,col=yellow):
        field[round((41-d)*scale):round((41-b)*scale),round((1+a)*scale):round((1+c)*scale)]=col
    for a in range(0,61,5):rect(a-.02,0,a+.02,40,(145,151,150))
    for b in range(0,41,5):rect(0,b-.02,60,b+.02,(145,151,150))
    rect(.34,4.45,7.235,5.872,(92,143,138))
    rect(.34,4.432,7.235,4.516,paper)
    rect(.34,5.812,7.235,5.896,paper)
    for a in (9,51):
        for s in signs:
            rect(a+s*1.32-.058,2,a+s*1.32+.058,38.99)
        for b in np.arange(3,38,2):rect(a-.051,b,a+.051,b+.7,paper)
    for a in (12,30,48):
        for s in signs:
            rect(a+s*2.03-.052,.32,a+s*2.03+.052,3.01)
            rect(a+s*2.03-.052,5.56,a+s*2.03+.052,7.654)
        rect(a-2,7.564,a+2,7.654)
    for b in (4,16.25,27.25,37.5):
        for s in signs:
            t=b+1.43*s
            rect(10.27,t-.056,49.73,t+.056)
        for a in np.arange(11,49,2):rect(a,b-.045,a+.83,b+.045,paper)
    for b in rows:
        for s in signs:rect(11.49,b+.88*s-.05,48.573,b+.88*s+.05,paper)
    for a,b,c,d,col in [(1.075,10.05,4.293,11.96,paper),(53,5,57.73,13.13,yellow),(52.82,19,59.5,25.8,yellow),(1,21.5,7.3,26.9,paper),(53,29.67,58.5,32,paper)]:
        for t in (a,c):rect(t,b,t+.09,d,col)
        for t in (b,d):rect(a,t,c+.09,t+.09,col)
    for b in (3,36.67):
        for a in np.arange(7.48,10.47,.441):rect(a,b,a+.214,b+1.73,paper)
    # Traffic arrows and striped clearance zones at dock approaches
    for a,b,direction in [(16,4,1),(39,4,1),(36,16.25,-1),(21,16.25,-1),(16,27.25,1),(34,27.25,1),(29,37.5,-1),(43,37.5,-1)]:
        dx=(x-a)*direction
        dy=abs(y-b-.68*direction)
        field[((dx>-.83)&(dx<.061)&(dy<.09))|((dx>0)&(dx<.61)&(dy<(.61-dx)*.66))]=paper
    for a in (12,30,48):
        field[(np.abs(x-a)<1.96)&(y>5.6)&(y<7.54)&((x+y)%.56<.122)]=yellow
    shade=1
    for r,strength,limit in ((2,.4,.24),(7,.33,.65),(18,.28,1.56)):
        a=blur(np.maximum(0,1-cover/limit),r)
        shade=shade*(1-strength*blur(a,r))
    # Broad trowel variation plus faint twin tyre paths
    noise=np.random.default_rng(42).normal(0,1.92,(H//16,W//16))[j//16,i//16]
    field+=blur(noise,6)[:,:,None]
    for b in (4,16.25,27.25,37.5):
        field-=np.maximum(0,1-abs(abs(y-b)-.551)/.33)[:,:,None]*7
    return [png(np.uint8(np.clip(field*shade[:,:,None],0,255))),png(atlas)]

def write():
    data=bytearray()
    doc=dict(asset={'version':'2.0','generator':'Atlas / make_warehouse.py'},scene=0,scenes=[dict(nodes=[])],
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
        if arr.dtype.char=='B' or (arr.dtype.char=='H' and arr.ndim==2):a['normalized']=True
        doc['accessors'].append(a)
        return len(doc['accessors'])-1
    for i,buf in enumerate(textures()):
        doc['images'].append(dict(bufferView=view(buf),mimeType='image/png'))
        doc['textures'].append(dict(source=i))
    count=0
    for name,group in parts.items():
        main=[]
        k=len(doc['meshes'])
        instances=templates.get(name,[None])
        for placement in instances:
            node=dict(name=name,mesh=k)
            if placement:
                x,y,z,c,s=placement
                node['matrix']=[c,0,-s,0,0,1,0,0,s,0,c,0,x,z,-y,1]
            doc['scenes'][0]['nodes'].append(len(doc['nodes']))
            doc['nodes'].append(node)
        doc['meshes'].append(dict(name=name,primitives=main))
        before=count
        for m,faces in group.items():
            verts=[];indices=[]
            uv=[]
            for f,t in faces:
                if t is not None:uv.extend(t)
                elif m==oak:uv.extend(tiles['wood0'])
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
            if m==floor:
                uv=(p[:,:2]+[1,-41])/[62,-42]
            if len(uv):
                assert len(uv)==len(p) and np.min(uv)>=0 and np.max(uv)<=1
                attrs['TEXCOORD_0']=acc(np.rint(np.array(uv)*65535).astype('<u2'))
            if name.startswith('Racking'):
                center=rows[int(name[-1])]
                assert np.max(np.abs(p[:,1]-center)) <= .65
            if name.startswith('Skid'):
                shade=np.interp(p[:,2],[0,.027,.105,.122,.15],[.73,.58,.47,.68,.83])
                attrs['COLOR_0']=acc(np.column_stack([shade*255]*3+[np.full(len(p),255)]).astype('u1'))
            if name not in templates and name!='roof' and m not in (floor,glass,light):
                z=p[:,2]
                shade=.58+.42*np.clip(z/.7,0,1)
                if name.startswith('Racking'):
                    # The shelf above shades tall cargo. The open top tier gets full light.
                    shade*=np.where(z<3.96,1-.31*np.clip((z%2-1.31)/.58,0,1),1)
                    shade*=.75+.25*np.clip((z%2-.13)/.36,0,1)
                    shade*=.8+.2*np.clip((abs(p[:,1]-rows[int(name[-1])]))/.49,0,1)
                elif name=='Hall':
                    shade*=1-.22*np.clip((z-6)/3,0,1)
                attrs['COLOR_0']=acc(np.column_stack([shade*255]*3+[np.full(len(p),255)]).astype('u1'))
            main.append(dict(attributes=attrs,indices=acc(idx.ravel()),material=list(materials).index(m),mode=4))
        print(name,count-before)
    while len(data)%4:data.append(0)
    doc['buffers']=[dict(byteLength=len(data))]
    header=json.dumps(doc,separators=(',',':')).encode()
    header+=b' '*(-len(header)%4)
    total=28+len(header)+len(data)
    (Path(__file__).resolve().parent.parent/'warehouse.glb').write_bytes(struct.pack('<4sIII4s',b'glTF',2,total,len(header),b'JSON')+header+
                                   struct.pack('<I4s',len(data),b'BIN\0')+data)
    print(count,'triangles;',total,'bytes')

# Loose things on the floor, with their front to local -Y.
def bin_(m,r=.15,h=.32):
    C(m,0,0,h/2,r*.85,h,12,r)
    C(black,0,0,h+.004,r*.92,.01,12)
def extinguisher():
    B(frame,0,0,.03,.3,.26,.06)
    C(red,0,0,.33,.085,.52,12)
    C(red,0,0,.62,.085,.07,12,.035)
    C(black,0,0,.69,.03,.07,8)
    B(black,.05,-.03,.735,.18,.03,.03)
    rod(black,(-.03,-.04,.69),(-.11,-.07,.36),.025)
    B(chalk,0,-.087,.36,.1,.012,.18)
def wet_floor():
    for t in signs:
        F_(sun,*[(x*t,-t*y,z) for x,y,z in ((-.15,.17,0),(.15,.17,0),(.1,.02,.62),(-.1,.02,.62))])
    for t in signs:
        rod(black,(0,-.135*1,.16),(0,-.075,.42),.03)
def F_(m,*points):
    points=[xyz(*p) for p in points]
    face(m,*points);face(m,*points[::-1])
def cone():
    B(black,0,0,.02,.36,.36,.04)
    C(rose,0,0,.36,.135,.66,10,.03)
    C(high,0,0,.42,.105,.12,10,.085)
def ladder():
    # A rolling platform ladder: 7 treads, handrails and castors.
    for s in signs:
        rod(sun,(.36*s,-1.0,.12),(.36*s,.55,1.85),.05)
        rod(sun,(.36*s,.55,1.85),(.36*s,.95,1.85),.05)
        rod(sun,(.36*s,.95,.12),(.36*s,.95,2.85),.05)
        rod(sun,(.36*s,-1.0,1.05),(.36*s,.5,2.85),.04);rod(sun,(.36*s,.5,2.85),(.36*s,.95,2.85),.04)
        rod(sun,(.36*s,-1.0,.12),(.36*s,-1.0,1.05),.04);rod(sun,(.36*s,-1.0,.14),(.36*s,.95,.14),.04)
        for y in (-.95,.9):wheel(.36*s,y,.07,.07,.05)
    for i in range(7):B(metal,0,-.84+.21*i,.32+.235*i,.7,.22,.035)
    B(metal,0,.75,1.86,.7,.44,.04)
    B(sun,0,.95,2.4,.7,.035,.035);B(sun,0,.95,.9,.7,.035,.035)
def trolley(col,n):
    # A picking trolley with three shelves of totes and parcels.
    for x in (-.55,.55):
        for y in (-.27,.27):
            wheel(x*.9,y*.9,.08,.08,.05);B(frame,x,y,.78,.04,.04,1.25)
    for z in (.2,.72,1.24):B(metal,0,0,z,1.16,.6,.035)
    rod(black,(-.68,-.25,1.05),(-.68,.25,1.05),.04)
    for s in signs:rod(frame,(-.55,.25*s,1.05),(-.68,.25*s,1.05),.03)
    for i in range(n):
        x,z=-.36+.36*(i%3),.22+.52*(i//3)
        if i%4==1:box(x,0,z,.3,.42,.26,i%6)
        else:
            B(col,x,0,z+.13,.32,.48,.26);B(frame,x,0,z+.265,.34,.5,.02)
            B(black,x,-.245,z+.17,.12,.01,.04)
def wheelie(col):
    C(col,0,0,.5,.24,.86,4,.33)
    B(col,0,0,.96,.56,.6,.07);B(col,0,.3,.93,.44,.08,.05)
    wheel(-.2,.24,.1,.1,.05);wheel(.2,.24,.1,.1,.05)
def hand_truck():
    for s in signs:
        rod(rose,(.17*s,0,.1),(.17*s,.3,1.3),.035)
        wheel(.24*s,.07,.13,.13,.06)
    for i in range(4):rod(rose,(-.17,.03+.07*i,.25+.28*i),(.17,.03+.07*i,.25+.28*i),.03)
    B(frame,0,-.14,.03,.42,.28,.025)
    box(0,-.13,.045,.36,.24,.32,2);box(0,-.1,.37,.33,.24,.24,4)
def scales():
    B(metal,0,0,.05,1.3,1.3,.1);B(sun,0,-.66,.05,1.3,.03,.1)
    B(frame,.0,.78,.6,.07,.07,1.2)
    B(frame,0,.75,1.24,.32,.1,.2);B(led,0,.695,1.26,.24,.01,.09)
    use('Skid 0')
    for i in range(3):box(-.25+.25*i,.05,.25,.24,.5,.3+.08*i,i)
def wrapper():
    # Turntable stretch wrapper with a loaded pallet.
    C(frame,0,0,.04,.85,.08,24);C(sun,0,0,.09,.82,.02,24)
    B(teal,1.15,0,1.25,.3,.42,2.5);B(frame,.7,0,.03,.9,.4,.06)
    B(frame,.93,0,1.2,.16,.34,.5);C(chalk,.84,0,1.2,.07,.5,12)
    B(black,1.15,-.22,1.5,.2,.02,.26);B(led,1.12,-.235,1.56,.06,.01,.06);B(red,1.2,-.235,1.42,.05,.02,.05)
    with at(z=.1):
        use('Skid 1')
        with at(z=.15):film_load(1.2,'film0')
def tools():
    B(rose,0,0,.5,.72,.48,.78);B(frame,0,0,.07,.7,.46,.08);B(black,0,0,.91,.76,.52,.04)
    for i in range(5):B(metal,0,-.25,.2+.15*i,.5,.02,.025)
    B(blue,0,.23,1.5,1.1,.03,.9)
    for i in range(6):
        x=-.42+.17*i;h=.2+.07*(i*5%4)
        B([metal,rose,sun][i%3],x,.205,1.75-h/2,.035,.02,h);B(metal,x,.2,1.75,.09,.03,.05)
def brooms():
    B(metal,0,.02,1.2,.7,.03,.05)
    for i,m in enumerate((rose,teal,sun)):
        x=-.22+.22*i
        rod(metal,(x,-.02,.12),(x,-.02,1.5),.028);B(m,x,-.03,.07,.2 if i else .3,.06,.12)
def spill():
    # A roll of strapping, its cart and offcuts.
    for s in signs:wheel(.18*s,.1,.1,.1,.05)
    B(blue,0,0,.35,.4,.3,.05);rod(blue,(0,.12,.35),(0,.3,1.05),.035);rod(black,(-.14,.3,1.05),(.14,.3,1.05),.035)
    C(teal,0,-.02,.47,.19,.18,20);C(panel,0,-.02,.47,.1,.19,14)

FURNITURE=[ # what, arguments, places (x, y, turned by)
    (cone,(),[(54.1,19.9,0),(57.9,20.6,0),(53.9,23.9,0),(57.2,24.4,0),(7.4,2.2,0),(7.5,9.6,0),(52.9,9.3,0)]),
    (ladder,(),[(24.4,10.75,90),(34.5,21.75,-90),(20.3,32.75,90)]),
    (trolley,(blue,9),[(17,10.8,4),(41.5,21.8,-3),(30.6,32.7,2)]),
    (trolley,(rose,7),[(37.8,10.7,-5),(15.6,21.7,3),(43.8,32.8,0)]),
    (wheelie,(navy,),[(.62,22,90),(59.4,27.2,-90),(20.4,.8,180)]),
    (wheelie,(teal,),[(.62,21.2,90),(59.4,29.9,-90),(21.15,.8,180)]),
    (hand_truck,(),[(4.3,13.0,150),(28.2,39.25,15),(53.9,17.9,40)]),
    (scales,(),[(26.9,1.8,180),(3.0,17.9,90)]),
    (wrapper,(),[(56.5,27.2,-90)]),
    (tools,(),[(59.45,19.35,-90),(35.8,39.45,0),(.55,16.6,90)]),
    (brooms,(),[(20.2,39.7,0),(59.7,10.2,-90),(.3,7.2,90)]),
    (extinguisher,(),[(5,15.75,0),(5,26.75,0),(55,16.75,180),(29.4,39.6,0)]),
    (wet_floor,(),[(35.6,1.6,10),(22.8,10.3,70)]),
    (spill,(),[(57.4,11.4,30),(21,2,0)]),
]
def furniture():
    for build,args,places in FURNITURE:
        for x,y,a in places:
            with at(x,y,a=a):build(*args)

if __name__=='__main__':
    designs()
    section='Hall'
    shell()
    section='Building services'
    fittings()
    section='Handling'
    operations()
    staging()
    for i in range(6):
        section='Racking '+str(i)
        rack(i)
    section='Furniture'
    furniture()
    section='roof'
    overhead()
    for i in range(3):
        section='Skid '+str(i)
        pallet(i)
    section='Deck'
    rack_deck(2.7)
    section='Short deck'
    rack_deck(.95)
    section='Upright'
    rack_frame()
    write()
