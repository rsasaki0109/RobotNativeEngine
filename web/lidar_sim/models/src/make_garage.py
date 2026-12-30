"""The parking garage's world model, ../garage.glb (see ../README.md), in simulator coordinates.

Modelled by Codex Astra from the parking garage brief, on the helpers of make_warehouse.py.
Dimensions in metres, yaw in degrees. Deterministic; needs numpy:

    python3 web/lidar_sim/models/src/make_garage.py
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

def face(m,*points):
    parts[section][m].append((points,None))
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
def quad(m,key,*points):
    parts[section][m].append((points,tiles[key]))
def decal(m,key,x,y,z,w,h):
    quad(m,key,*[xyz(x+i*w/2,y,z+j*h/2) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))])
def sign(txt,x,y,z,w,h,bg=ink):
    B(frame,x,y,z,w+.045,.074,h+.045)
    decal(printmat,graphic(txt,bg),x,y-.041,z,w,h)

# Repeated subassemblies use ordinary glTF nodes sharing mesh data.
templates=defaultdict(list)
def use(name):
    templates[name].append(origin)

def F(m,*points):
    face(m,*(xyz(*p) for p in points))

def tube(m,start,end,r,n=8,cap=True):
    a,b=map(np.asarray,(start,end))
    ax=(b-a)/np.linalg.norm(b-a)
    u=np.cross(ax,[0,0,1] if abs(ax[2])<.9 else [0,1,0])
    u/=np.linalg.norm(u)
    v=np.cross(ax,u)
    path=[r*(u*cos(i*2*pi/n)+v*sin(i*2*pi/n)) for i in range(n)]
    if cap:
        F(m,*(a+p for p in path[::-1]))
        F(m,*(b+p for p in path))
    for i,p in enumerate(path):
        q=path[i-1]
        F(m,a+q,a+p,b+p,b+q)

floors=[material('Trowelled concrete '+str(i+1),'ffffff',.3,.94,tex=i) for i in range(3)]
slab=material('Slab concrete','c5c4bd',.3)
cast=material('Cast concrete','b0b2ae',.3)
asphalt=material('Asphalt','626c74',.1)
curb=material('Stone','959da1',.3)
white=material('Ivory enamel','f2f0e6',.68)
line=material('White traffic paint','fffbe9',.6)
amber=material('Yellow traffic paint','ffb620',.6)
safety=material('Safety gold','ffab12',.52)
red=material('Fire red','db3827',.38)
rust=material('Sprinkler enamel','b73424',.32)
metal=material('Galvanised steel','a3b2bb',.44)
chrome=material('Brushed aluminium','deebee',.54,.65)
frame=material('Graphite steel','304251',.23)
black=material('Black ABS','172432',.11)
rubber=material('Tyres and rubber','111921',.05)
glass=material('Smoked automotive glass','284154',.08,.61)
facade=material('Low E glass','568099',.08,.69)
for m in (glass,facade): materials[m]['extras']['lidar']['transmissivity']=.9
light=material('Light diffuser','fff8e5',.74,glow=.94)
led=material('Status lamp','44ffc2',.51,glow=.76)
lamp=material('Headlamp','e0f6ff',.61,glow=.27)
tail=material('Tail lens','de2222',.25,glow=.18)
printmat=material('Reflective signs','ffffff',.55,tex=3,gain=100)
vinyl=material('Number plates','ffffff',.57,tex=3,gain=65)
zones=[(12,138,133),(227,79,35),(39,103,184)]
levels=[material('Level '+str(i+1)+' enamel',bytes(c).hex(),.46) for i,c in enumerate(zones)]
leaf=[material('Foliage '+str(i),c,.3) for i,c in enumerate(['397257','589564','84ad62','34634c'])]
bark=material('Bark','705442',.4)
paints=[material('Coachwork '+n,c,.4,.69) for n,c in [
    ('Pearl','f5f2e9'),('Sapphire','2764a1'),('Scarlet','c02d2d'),('Silver','bbc8ce'),
    ('Carbon','353f4b'),('Lagoon','2e969c'),('Mango','f9ab28'),('Burgundy','872c40'),
    ('Midnight','253758'),('Fern','779786'),('Sky','8ebdd9'),('Sand','debf94')]]
paint=paints[0]
def graphic(txt,bg=ink):
    key=(txt,bg)
    if key in tiles:return key
    w,h=(128,134) if len(txt)<=2 else (304,76)
    pic=np.full((h,w,3),bg,'u1')
    pic[-7:]=yellow
    lettering(pic,txt,w/2,h*.46,min(h*.56,(w-28)/(.88*len(txt))),paper,.155)
    return tile(key,pic)

glyph['.']='4041'
def designs():
    Y,X=np.ogrid[:90,:216]
    tile('hazard',np.where((((X+Y*.68)//36)%2==0)[:,:,None],yellow,ink))
    for i,txt in enumerate(['28-46','64-17','23-58','86-91','49-12','72-80']):
        pic=np.full((60,126,3),paper if i else yellow,'u1')
        lettering(pic,txt,63,35,25,ink,.17)
        lettering(pic,'A  530',63,10,8,ink)
        tile(i,pic)

# Contact maps use footprints in world coordinates. Paint, signs, car parts,
# drains and other range targets are actual geometry.
scale=28
H,W=38*scale,56*scale
contact=np.zeros((3,H,W),'f')
def shadow(x,y,w,d,strength=.42):
    x,y,z=xyz(x,y,0)
    l=round(z/3.2)
    if not 0<=l<=2:return
    u,v=(x+4)*scale,(34-y)*scale
    c,s=origin[3:]
    w,d=w*scale/2,d*scale/2
    a,b=abs(c)*w+abs(s)*d,abs(c)*d+abs(s)*w
    i,j=max(int(u-a),0),max(int(v-b),0)
    reg=contact[l,j:int(v+b+1),i:int(u+a+1)]
    Y,X=np.ogrid[:reg.shape[0],:reg.shape[1]]
    X,Y=X+i+.5-u,v-.5-j-Y
    np.maximum(reg,strength,out=reg,where=(abs(c*X+s*Y)<w)&(abs(c*Y-s*X)<d))

def textures():
    y,x=np.ogrid[:H,:W]
    x,y=(x+.5)/scale-4,34-(y+.5)/scale
    joint=np.minimum(abs((x+.5+4.125)%8.25-4.125),abs((y+3+3)%6-3))
    edge=np.minimum(27-abs(x-24),18-abs(y-15))
    aisle=np.minimum(abs(abs(y-15)-10),abs(abs(x-24)-19))
    for l,u in enumerate(contact):
        occ=.25*blur(u,2)+.38*blur(blur(u,5),5)+.37*blur(blur(u,13),13)
        field=176-21*np.clip(1-joint/.056,0,1)-30*np.exp(-np.maximum(edge,0)/.42)
        field-=8*np.exp(-((aisle-.77)/.25)**2)
        field+=2*np.sin(x*1.04+y*.57)+2*np.cos(y*1.91-x*.85)
        if l<2:
            field+=19*np.exp(-(aisle/1.65)**2)*(.6+.4*np.cos((x+.5)*pi/2.0625))
        else:field-=14
        arr=(field*(1-occ))[:,:,None]+[-4,0,1]
        yield png(np.uint8(np.clip(arr,0,255)))
    yield png(atlas)

# Body lengths, half-width, height, beltline, axle offset, rolling radius,
# lower cabin ends and each screen's horizontal rake.
fleet=[
 ('Kei',3.38,.736,1.68,.88,1.21,.281,-1.56,1.12,.16,.41),
 ('Hatch',4.06,.86,1.48,.86,1.28,.307,-1.89,1.18,.39,.73),
 ('Saloon',4.68,.909,1.45,.87,1.4,.325,-1.73,1.31,.77,.82),
 ('Minivan',4.62,.889,1.83,.97,1.427,.324,-2.19,1.64,.17,.74),
 ('SUV',4.49,.931,1.71,.98,1.353,.359,-2.09,1.32,.38,.65),
 ('Courier',4.39,.874,1.984,1.005,1.382,.318,-2.10,1.55,.085,.57)]

def wheel(x,y,r):
    # Cross-section from the inner sidewall, over the tread to the hub.
    def circle(k,offset):
        return [(x+k*r*cos(i*pi/8),y+offset,r+k*r*sin(i*pi/8)) for i in range(16)]
    path=[(1,.168),(1,.011),(.91,-.022),(.647,-.035),(.51,-.016)]
    rings=[circle(*p) for p in path]
    F(rubber,*rings[0][::-1])
    for k,(a,b) in enumerate(zip(rings,rings[1:])):
        for j in range(16):
            F(rubber if k<3 else chrome,a[j-1],a[j],b[j],b[j-1])
    F(frame,*rings[-1])
    for i in range(6):
        a=i*pi/3
        def pt(f,t):return (x+r*f*cos(t),y-.034,r+r*f*sin(t))
        F(chrome,pt(.12,a-.41),pt(.56,a-.13),pt(.56,a+.15),pt(.12,a+.41))
    tube(metal,(x,y-.015,r),(x,y-.044,r),.177*r,6)

def vehicle(index):
    name,L,w,H,b,A,R,back,front,rear_rake,rake=fleet[index]
    e=L/2
    base=.19 if index!=4 else .228
    arch=R+.045
    end=e-(.122 if index==0 else .197)
    # Both sides are built looking out towards local -Y. Flipping through
    # 180 degrees preserves all face windings.
    for s in signs:
        with at(a=90-90*s):
            for x in (-A,A):wheel(x,-w+.039,R)
            profile=[(-end,base)]
            for x in (-A,A):
                profile.extend([(x-arch,base)]+[(x-arch*cos(i*pi/10),R+arch*sin(i*pi/10)) for i in range(11)]+[(x+arch,base)])
            profile.append((end,base))
            for (x,z),(X,Z) in zip(profile,profile[1:]):
                a,c=(x,-w,z),(X,-w,Z)
                if x!=X:F(paint,a,c,(X,-w,b-.08),(x,-w,b-.08))
                else:
                    # The vertical arch returns butt into the solid rocker.
                    continue
                F(rubber,a,(x,-w+.23,z),(X,-w+.23,Z),c)
            for x in (-A,A):
                for t in signs:
                    u=x+t*arch
                    a=[(u,-w,base),(u,-w+.23,base),(u,-w+.23,R),(u,-w,R)]
                    F(rubber,*(a if t<0 else a[::-1]))
            B(black,0,-w+.014,base+.025,2*(A-arch-.025),.053,.069)
            # Rounded wheel opening lips. Keep inner points just outside
            # the sheet metal for a clean silhouette.
            for x in (-A,A):
                for j in range(10):
                    def rim(k,outer):
                        angle=k*pi/10
                        rad=arch+(.028 if outer else -.004)
                        return (x-rad*cos(angle),-w-(.003 if outer else .021),R+rad*sin(angle))
                    F(black if index==4 else paint,rim(j,False),rim(j+1,False),rim(j+1,True),rim(j,True))
            # Rounded ends and a rolled shoulder around the entire car.
            outline=[(-e,0),(-e,-w+.234),(-e+.046,-w+.096),(-end,-w),
                     (end,-w),(e-.046,-w+.096),(e,-w+.234),(e,0)]
            rings=[[(x*k,y*m,z) for x,y in outline] for k,m,z in
                   [(1,1,base),(1,1,b-.08),(.983,.964,b)]]
            for j,(a,c) in enumerate(zip(rings,rings[1:])):
                for k in range(1,len(a)):
                    if j or k!=4:F(paint,a[k-1],a[k],c[k],c[k-1])
            F(paint,*rings[-1])
            # Undertray ends at the arch liners.
            F(black,(-e,0,base),(-end,0,base),(-end,-w,base))
            F(black,(end,0,base),(e,0,base),(end,-w,base))
            F(black,*rings[0][:4][::-1])
            F(black,*rings[0][4:][::-1])
            F(black,(-end,0,base),(end,0,base),(end,-w+.23,base),(-end,-w+.23,base))
            # Tie the trim strip to the sill under each door.
            F(frame,(-A+arch,-w-.008,base+.115),(A-arch,-w-.008,base+.115),
              (A-arch,-w-.008,base+.141),(-A+arch,-w-.008,base+.141))
            if s==1:B(rubber,0,0,(base+R+arch)/2,2*end,2*(w-.227),R+arch-base-.012)
            # Door shut lines, handles and mirrors.
            pillar=(back+front)*.5+.09
            for x in (pillar,min(front-.138,A-arch-.05)):
                X=s*x
                F(frame,(X-.008,-w-.004,base+.055),(X+.008,-w-.004,base+.055),
                  (X+.008,-w-.004,b-.075),(X-.008,-w-.004,b-.075))
            for x in (pillar+.15,back+.44):
                if index==5 and x<0:continue
                B(frame,s*x,-w-.018,b-.143,.183,.047,.046)
            x=s*(front-.284)
            rod(black,(x,-w+.088,b+.045),(x-.055*s,-w-.114,b+.123),.048)
            rounded(paint,x,-w-.092,b+.143,.158,.197,.11,.055,1)
            B(glass,x-.081*s,-w-.091,b+.147,.018,.147,.075)
            # Front grille, lower intake and rear valance.
            nose=s==1
            B(black,e+.007,0,base+.087,.049,w*1.63,.122)
            for t in signs:
                with at(e-.074,t*(w-.121),base+.086,t*49):
                    B(frame,0,0,0,.074,.218,.108)
            B(metal,e+.036,0,base+.031,.028,w*1.33,.028)
            if nose:
                grille=[.76,.83,.92,.98,1.02,.96][index]
                B(black,e+.013,0,b-.184,.038,w*grille,.19)
                for j in range(2 if index in (1,2) else 3):
                    B(metal,e+.035,0,b-.238+j*.051,.014,w*grille*.95,.017)
                B(chrome,e+.045,0,b-.174,.021,.109,.071)
            else:
                B(chrome,e+.014,0,b-.149,.036,w*1.36,.034)
                B(frame,e+.038,0,b-.154,.025,.118,.075)
                if index==5:
                    B(frame,e+.006,0,(b+base)/2,.018,.016,b-base-.12)
                B(tail,e+.009,0,b-.091,.025,.337,.022)
            for t in signs:
                # Wrap the lamp lenses around the bumper chamfers.
                lens=lamp if nose else tail
                lo=b-(.237 if nose else .261)
                hi=b-.103
                for (u,v),(U,V) in zip([(e+.018,w-.509),(e+.018,w-.231),(e-.032,w-.082)],
                                      [(e+.018,w-.231),(e-.032,w-.082),(end,w-.008)]):
                    pts=[(u,t*v,lo),(U,t*V,lo+.014),(U,t*V,hi),(u,t*v,hi)]
                    F(lens,*(pts if t>0 else pts[::-1]))
                B(safety if nose else lamp,e+.022,t*(w-.285),b-.195,.026,.07,.041)
                if index in (0,3,4) and not nose:
                    B(tail,e-.046,t*(w-.153),b-.213,.112,.082,.379)
                if nose:
                    B(lamp,e+.03,t*w*.683,base+.099,.024,.121,.042)
            with at(e+.012,0,base+.237,90):
                B(frame,0,0,0,.378,.031,.166)
                decal(vinyl,index,0,-.019,0,.343,.145)
    # Eight-sided greenhouse. Corner posts are solid and side windows
    # are cut into separate panes with fixed B and C pillars.
    def cabin(t,z,k=1):
        l=back+t*rear_rake
        h=front-t*rake
        y=(.94-.137*t)*w*k
        return [(x,v,z) for x,v in [(l,-y+.124),(l+.116,-y),(h-.117,-y),
                (h,-y+.124),(h,y-.124),(h-.117,y),(l+.116,y),(l,y-.124)]]
    rings=[cabin(t,z,k) for t,z,k in [(0,b,1),(.085,b+.051,1),(.931,H-.106,1),(1,H-.045,.974),(1.04,H,.91)]]
    for j,(a,c) in enumerate(zip(rings,rings[1:])):
        for i in range(8):
            def pt(r,t):return tuple(u+t*(v-u) for u,v in zip(r[i-1],r[i]))
            div=[(0,paint),(1,None)]
            if j==1 and i%2==0:
                div=[(0,black),(.026,glass),(.974,black),(1,None)]
                if i in (2,6):
                    div=[(0,paint if index==5 else glass),(.47,black),(.514,glass),(1,None)]
                    if index in (3,4):div[1:1]=[(.21,black),(.24,glass)]
                    if i==6:div=[(1-div[k][0],div[k-1][1]) for k in range(len(div)-1,0,-1)]+[(1,None)]
            for (t,m),(v,_) in zip(div,div[1:]):
                if m==glass:
                    def edge(u,f):return tuple(x+(y-x)*f for x,y in zip(pt(a,u),pt(c,u)))
                    for low,high,mat in [(0,.071,black),(.071,.953,m),(.953,1,black)]:
                        F(mat,edge(t,low),edge(v,low),edge(v,high),edge(t,high))
                else:F(m,pt(a,t),pt(a,v),pt(c,v),pt(c,t))
    F(paint,*rings[-1])
    # Paired wipers follow the actual windscreen plane.
    low,high=rings[1],rings[2]
    for offset in (.054,.524):
        def wiper_point(u,t):
            a=np.array(low[3])*(1-u)+np.array(low[4])*u
            c=np.array(high[3])*(1-u)+np.array(high[4])*u
            return (1-t)*a+t*c+[.009,0,.006]
        rod(black,wiper_point(offset,.128),wiper_point(offset+.399,.074),.021,.017)
    # Slim spoiler and brake lamp above the back glass.
    if index!=2:
        B(paint,back+rear_rake-.023,0,H-.074,.153,1.376*w,.052)
        B(tail,back+rear_rake-.105,0,H-.082,.021,.401,.024)
    if index in (3,4):
        for s in signs:
            for x in (-1.21,.26):B(black,x,s*w*.624,H+.033,.12,.054,.07)
            B(metal,-.49,s*w*.624,H+.078,1.77,.052,.043)


def rectangle(m,x0,y0,x1,y1,z):
    F(m,(x0,y0,z),(x1,y0,z),(x1,y1,z),(x0,y1,z))

def stripe(m,x,y,w,d,z=.005):
    rectangle(m,x-w/2,y-d/2,x+w/2,y+d/2,z)

def arrow(x,y,yaw,size=1):
    with at(x,y,a=yaw):
        stripe(line,-.39*size,0,1.66*size,.224*size)
        F(line,*[(u*size,v*size,.005) for u,v in [(.44,-.5),(1.25,0),(.44,.5)]])

def paving(level):
    # Only exterior fascias. Leave the ends open where the sloping
    # concrete joins a landing, even on the underside.
    def patch(x0,y0,x1,y1):
        rectangle(floors[level],x0,y0,x1,y1,0)
        if level:rectangle(slab,x0,y1,x1,y0,-.3)
    if not level:
        patch(-3,-3,51,33)
        for rect in [(-41,-45,89,-3),(-41,33,89,75),(-41,-3,-3,33),(51,-3,89,33)]:
            rectangle(asphalt,*rect,0)
        rectangle(asphalt,-41,75,89,-45,-.1)
        border=[(-41,-45),(89,-45),(89,75),(-41,75)]
    else:
        for rect in [(-3,-3,51,11),(-3,19,51,33),(-3,11,14,19),(34,11,51,19)]:patch(*rect)
        border=[(-3,-3),(51,-3),(51,33),(-3,33)]
        for x,X,y in [(34,14,11),(14,34,19)]:
            F(cast,(x,y,-.3),(X,y,-.3),(X,y,0),(x,y,0))
        if level==2:
            for x,y,Y in [(14,11,15),(34,19,15)]:
                F(cast,(x,y,-.3),(x,Y,-.3),(x,Y,0),(x,y,0))
    for i,(x,y) in enumerate(border):
        X,Y=border[(i+1)%4]
        t=-.3 if level else -.1
        F(cast,(x,y,t),(X,Y,t),(X,Y,0),(x,y,0))

def perimeter(l):
    for x,y,w,a in [(24,-3,54,180),(24,33,54,0),(51,15,36,-90)]+(
        [(-3,15,36,90)] if l else [(-3,-.5,5,90),(-3,20.5,25,90)]):
        with at(x,y,a=a):
            shadow(0,0,w,.24)
            B(cast,0,.1,.522,w,.2,1.044)
            if l:B(frame,0,.1,-.143,w,.2,.286)
            B(frame,0,.1,1.072,w,.22,.056)
            B(levels[l],0,.204,.864,w,.018,.21)
            B(levels[l],0,-.004,.87,w,.016,.118)
            for t in np.arange(-w/2+3,w/2,6):
                B(white,t,.216,.865,.055,.015,.205)

def ramp(down=False):
    # Local x rises. Turning the second strip through 180 degrees
    # gives identical edges to the first, staggered across the median.
    def path(y,d,z,h,m,ends=True):
        a=[(u,v,.16*u+z) for u,v in [(0,y),(20,y),(20,y+d),(0,y+d)]]
        b=[(u,v,w+h) for u,v,w in a]
        F(m,*a[::-1]);F(m,*b)
        for i in range(4):
            if ends or i%2:F(m,a[i-1],a[i],b[i],b[i-1])
    path(0,4,-.3,.3,curb,False)
    for y in (0,3.85):
        path(y,.15,0,.94,slab)
        path(y,.15,.94,.06,safety)
        face_y=y+(.15 if not y else 0)
        path(face_y+(-.005 if not y else -.013),.018,.14,.165,frame)
        for x in np.arange(.65,20,1.56):
            with at(x,face_y,.16*x+.552,180 if not y else 0):
                B(frame,0,-.006,0,.45,.018,.223)
                decal(printmat,'hazard',0,-.018,0,.42,.2)
        t=.295 if not y else 3.59
        F(amber,*[(u,v,.16*u+.005) for u,v in [(0,t),(20,t),(20,t+.115),(0,t+.115)]])
    for x in (2,8,14):
        for y in (1.06,2.94):
            F(line,*[(u,v,.16*u+.006) for u,v in [(x,y-.185),(x+1.48,y-.185),(x+1.48,y+.185),(x,y+.185)]])
    for x in (5,11,17):
        for t in signs:
            d=-1 if down else 1
            pts=[(x,2),(x-.51*d,2+t*.77),(x-.84*d,2+t*.77),(x-.33*d,2)]
            F(line,*[(u,v,.16*u+.006) for u,v in (pts if t==d else pts[::-1])])

def pillar(x,y,d,l,label):
    with at(x,y):
        shadow(0,0,d+.26,d+.26,.53)
        B(cast,0,0,1.45,d,d,2.9)
        B(black,0,0,.083,d+.104,d+.104,.166)
        B(safety,0,0,.44,d+.087,d+.087,.548)
        B(levels[l],0,0,1.532,d+.014,d+.014,1.63)
        for a in (0,90,180,270):
            with at(a=a):
                decal(printmat,'hazard',0,-d/2-.046,.594,d+.081,.21)
                decal(printmat,graphic(str(l+1)+'F',zones[l]),0,-d/2-.011,1.76,d-.047,.576)
                if a%180==0:
                    decal(printmat,graphic(label),0,-d/2-.011,1.257,d-.048,.195)
                B(black,0,-d/2-.047,.272,d+.073,.015,.065)

def structure(l):
    paving(l)
    perimeter(l)
    if l:
        for y in (10.9,19.1):
            B(cast,24,y,.47,20,.2,.94)
            B(levels[l],24,y,.97,20,.2,.06)
            shadow(24,y,20,.42)
    if l==2:
        for x,y,a in [(13.9,13,-90),(34.1,17,90)]:
            with at(x,y,a=a):
                B(cast,0,0,.47,4,.2,.94)
                B(levels[l],0,0,.97,4,.2,.06)
                for i in signs:decal(printmat,'hazard',i*1.26,-.104,.68,1.26,.27)
                sign('KEEP OUT',0,-.136,.53,1.16,.28)
    else:
        with at(14,11):ramp()
        with at(34,19,a=180):ramp(True)
        for i in range(7):
            x=-.5+8.25*i
            for y,row in [(1.6,'A'),(28.4,'B')]:pillar(x,y,.6,l,row+'-0'+str(i+1))
            for y,Y in ([(-3,11),(19,33)] if 14<x<34 else [(-3,33)]):
                B(cast,x,(y+Y)/2,2.7,.4,Y-y,.4)
        for i,x in enumerate((14.4,24,33.6)):
            for y in (10.4,19.6):pillar(x,y,.5,l,'R-0'+str(i+1))

def bollard(x,y):
    with at(x,y):
        shadow(0,0,.29,.29)
        C(black,0,0,.046,.146,.092,8)
        C(safety,0,0,.5,.083,.816,10)
        for z in (.556,.772):C(rubber,0,0,z,.088,.086,10)
        C(frame,0,0,.927,.085,.039,10,.061)

def drain(x,y,a):
    with at(x,y,a=a):
        stripe(frame,0,0,1.09,.276,.004)
        for i in range(17):stripe(metal,(i-8)*.062,0,.025,.247,.008)

def lane(l):
    for y in (5,25):
        for x in (10.8,20,30.5,38.3):arrow(x,y,0 if y==5 else 180)
        for s in signs:
            for i in range(11):stripe(amber,8.5+i*3.1,y+2.39*s,2.2,.083)
        for x in (8.4,25.3,41):drain(x,y+(-2.07 if y==5 else 2.07),0)
    for x in (5,43):
        for y in (10,20):arrow(x,y,90 if x==43 else -90,.87)
        for s in signs:
            for i in range(5):stripe(amber,x+2.39*s,8.9+i*3.1,2.08,.083)
    for x in (10.45,37.6):
        for y in (13,17):
            if (x<24)==(y==13) and l==2:continue
            if (x>24)==(y==13) and not l:continue
            arrow(x,y,0)
    for x in (11.5,36.5):
        for i in range(6):stripe(amber,x+(i-2.5)*.78,15,.44,.112)


def stop():
    B(rubber,0,.823,.057,1.753,.185,.114)
    for i in (-1,0,1):B(amber,i*.61,.82,.08,.317,.216,.1)

def park(l):
    kind=pick([0,1,1,2,2,3,4,4,5])
    name,L,w,*_=fleet[kind]
    color=pick([0,0,1,2,3,3,4,5,6,7,8,9,10,11])
    # Keep the nearest tyre just clear of the chock.
    angle=pick([-90,90])
    # In the two bays alongside a column lean a few cm toward the
    # open side, leaving a full mirror's width at head height.
    x,y,z=xyz(0,4.6,0)
    column=(x+.5)%8.25-4.125
    offset=0
    if l<2 and abs(column)>2 and (y<2 or y>28):
        offset=(-.135 if column>0 else .135)*origin[3]
    yaw=angle+uniform(-1.55,1.55)
    with at(offset+uniform(-.046,.046),max(2.464,fleet[kind][5]+1.207)+uniform(.054,.22),a=yaw):
        use((name,color))
        shadow(0,0,L+.045,2*w+.03,.59)
        for t in signs:
            for u in signs:shadow(fleet[kind][5]*t,u*(w-.06),.417,.241,.84)

def row(l,n,rate):
    for i in range(n+1):stripe(line,(i-.5)*2.75,2.825,.092,4.85)
    for i in range(n):
        with at(i*2.75):
            stripe(line,0,5.204,2.647,.092)
            use('Wheel stop')
            shadow(0,.823,1.75,.22,.29)
            if rng.random()<rate:park(l)

def charge_bay(i):
    with at(2.75*i,0):
        stripe(levels[0],0,2.751,2.634,4.752,.002)
        # white lightning bolt at the mouth of the bay
        F(line,(-.347,4.793,.007),(.108,4.318,.007),(.025,4.793,.007))
        F(line,(-.025,4.657,.008),(.347,4.657,.008),(-.108,5.116,.008))

def bays(l):
    rate=[.79,.59,.416][l]
    with at(3.625,-3):row(l,17,rate)
    with at(42.125,33,a=180):row(l,16,rate)
    with at(51,5.375,a=90):row(l,7,rate)
    if l:
        with at(-3,24.625,a=-90):
            row(l,8,rate)
            if l==1:
                for i in (4,5):charge_bay(i)
    with at(51,5.375,a=90):
        for i in ((5,6) if l==0 else (3,4) if l==2 else ()):charge_bay(i)
    for y in (9.0,21.0):
        for x in (17.51,23.99,30.49):
            for t in signs:
                stripe(line,x+t*2.798,y,.089,2.359)
                stripe(line,x,y+t*1.135,5.502,.089)
            if rng.random()<rate:
                name=pick(fleet)
                with at(x+uniform(-.19,.19),y+uniform(-.049,.049),a=pick([0,180])+uniform(-1.6,1.6)):
                    use((name[0],pick(range(len(paints)))))
                    shadow(0,0,name[1],name[2]*2,.61)

def fixture():
    B(frame,0,0,2.637,1.63,.21,.084)
    B(light,0,0,2.569,1.55,.165,.052)
    for s in signs:B(metal,s*.624,0,2.786,.043,.076,.228)

def overhead():
    for y in (5,25):
        side=1 if y==5 else -1
        # Mains pass under beams. Feeders, luminaires and duct runs
        # between beams are supported separately.
        with at(24,y+1.52*side):
            tube(rust,(-26,0,2.419),(26,0,2.419),.056)
            for i in range(13):
                x=-24.75+i*4.125
                tube(red,(x-.071,0,2.419),(x+.071,0,2.419),.067)
                if i%2:
                    C(metal,x,0,2.369,.032,.105,7,.021)
                    C(rust,x,0,2.569,.036,.308,6)
                else:B(frame,x,0,2.484,.092,.077,.072)
        with at(24,y-1.59*side):
            for t in signs:B(metal,0,t*.183,2.415,51,.041,.128)
            for i in range(3):B(frame,0,(i-1)*.092,2.415,51,.066,.065)
            for x in np.arange(-24.75,25,1.65):B(metal,x,0,2.37,.075,.371,.036)
            for x in np.arange(-24.75,25,8.25):B(frame,x,0,2.489,.087,.44,.059)
        for i in range(12):
            with at(1.5625+i*4.125,y):use('Linear lamp')
    for x in (5,43):
        for i in range(5):
            with at(x,8.3+i*3.37,a=90):use('Linear lamp')
    for i in range(6):
        x=3.625+i*8.25
        for start,end in ([(-2.85,10.6),(19.4,32.85)] if 14<x<34 else [(-2.85,32.85)]):
            y=(start+end)*.5
            tube(rust,(x,start,2.724),(x,end,2.724),.035,6)
            for j in np.arange(start+.63,end,3.2):
                C(metal,x,j,2.81,.026,.18,6)
                C(red,x,j,2.65,.051,.117,6,.03)
            # Folded sheet metal trunk with flange bands and registers
            with at(x-.651,y):
                B(metal,0,0,2.727,.765,end-start,.27)
                for j in np.arange(start+.6,end,2.85):
                    B(frame,0,j-y,2.738,.811,.068,.324)
                for j in np.arange(start+1.98,end-.38,6):
                    B(frame,0,j-y,2.573,.572,.708,.04)
                    for t in range(6):B(metal,0,j-y+.106*(t-2.5),2.541,.53,.039,.025)

def suspended(x,y,angle,text,l):
    with at(x,y,a=-angle):
        sign(text,0,0,2.555,2.31,.415,zones[l])
        for s in signs:B(frame,s*.889,0,2.824,.033,.039,.152)
        with at(a=180):decal(printmat,graphic('SLOW'),0,-.041,2.555,2.31,.415)

def wayfinding(l):
    if l<2:
        overhead()
        for x,y,a,txt in [(12.681,5,90,'PARKING >'),(37.274,25,-90,'LIFT  <'),
                          (12.681,13,90,'UP   '+str(l+2)+'F'),(37.274,17,90,'EXIT  >' if not l else '2F  PARK'),
                          (41.5,5,90,'< STAIRS'),(6.94,25,-90,'< EXIT')]:
            suspended(x,y,a,txt,l)
        if l:suspended(12.681,17,90,'DOWN 1F',l)
    else:
        for x,y in [(11.55,15),(36.6,15)]:
            shadow(x,y,.58,.58)
            C(frame,x,y,.093,.27,.186,8)
            C(metal,x,y,1.317,.079,2.32)
            with at(x,y,a=-90 if x<24 else 90):
                sign('DOWN  2F' if x<24 else '3F  DECK',0,-.108,2.19,2.3,.507,zones[l])
                sign('SLOW',0,-.108,1.717,1.34,.31)
                for t in signs:bollard(.46*t,0)
        for x in (2.25,16,32.5,46.25):
            for y,t in [(-2.86,1),(32.86,-1)]:
                if x>45 and t<0:continue
                C(frame,x,y,2.24,.066,4.48,8)
                B(frame,x,y+t*.58,4.45,.155,1.31,.105)
                B(metal,x,y+t*1.25,4.38,.412,.884,.113)
                B(light,x,y+t*1.25,4.312,.361,.827,.035)


def door(l,lift):
    B(frame,0,-.044,1.112,1.68,.118,2.224)
    for t in signs:
        B(metal if lift else levels[l],t*.356,-.119,1.051,.691,.045,2.102)
        if not lift:
            B(black,t*.356,-.147,1.642,.31,.025,.449)
            B(facade,t*.356,-.164,1.642,.251,.016,.395)
            B(metal,t*.356,-.186,1.03,.593,.097,.065)
            B(metal,t*.356,-.15,.133,.671,.03,.21)
    sign('LIFT' if lift else 'STAIRS',0,-.1,2.385,1.643,.264,zones[l])
    B(frame,.962,-.032,1.17,.134,.079,.352)
    for t in signs:B(led if t>0 else chrome,.962,-.08,1.17+t*.073,.067,.02,.062)
    shadow(0,0,1.8,.48)

def cores(l):
    for x,y,w,d,h in [(-1.7,-1.6,2.6,2.8,3.6),(48.25,30.75,5.5,4.5,3)]:
        B(slab,x,y,h/2 if l==2 else 1.45,w,d,h if l==2 else 2.9)
        shadow(x,y,w+.31,d+.31)
        B(levels[l],x,y,1.659,w+.022,d+.024,.985)
        B(frame,x,y,.147,w+.08,d+.078,.294)
        if l==2:B(frame,x,y,h-.055,w+.213,d+.213,.146)
    with at(-.4,-1.585,a=90):door(l,True)
    with at(46.93,28.5):door(l,False)
    for x,y,a in [(-1.7,-.2,180),(45.5,30.75,-90),(48.25,33,180),(-3,-1.6,-90)]:
        with at(x,y,a=a):sign(str(l+1)+'F',0,-.046,1.804,1.391,1.441,zones[l])

def hose():
    B(red,0,0,1.06,.702,.35,1.022)
    B(white,0,-.188,1.012,.643,.034,.678)
    B(red,0,-.211,1.017,.58,.02,.614)
    B(frame,.221,-.239,1.04,.053,.042,.168)
    decal(printmat,graphic('FIRE',(185,36,27)),0,-.18,1.453,.519,.176)
    C(rust,.259,0,1.953,.052,.782,8)
    B(red,.259,.088,2.334,.155,.206,.128)
    C(black,-.2,0,.291,.072,.582,8)

def mirror():
    C(safety,0,0,1.198,.053,2.396,8)
    C(black,0,0,.099,.142,.198,8)
    tube(red,(0,-.119,2.07),(0,.038,2.07),.411,20)
    tube(safety,(0,-.142,2.07),(0,-.102,2.07),.392,20)
    def ring(r,y):return [(r*cos(i*pi/10),y,2.07+r*sin(i*pi/10)) for i in range(20)]
    outer=ring(.351,-.148)
    inner=ring(.209,-.226)
    for i in range(20):
        F(metal,outer[i-1],outer[i],inner[i],inner[i-1])
        F(chrome,inner[i-1],inner[i],(0,-.25,2.07))

def walkways(l):
    # Striped pedestrian crossings lead to the two cores.
    for j in range(7):
        stripe(line,46.84,23.76+.628*j,1.62,.328,.006)
        stripe(line,.643,-.25+.52*j,1.44,.251,.008)
    for x in (45.76,48.06):bollard(x,27.966)
    for x,y,a in [(45.351,30.1,-90),(-1.768,.008,180)]:
        with at(x,y,a=a):
            stripe(levels[l],0,-.747,2.55,1.34,.003)
            for i in range(5):
                u=i*.52-.898
                F(line,(u-.346,-1.301,.007),(u-.199,-1.301,.007),
                  (u+.157,-.239,.007),(u+.01,-.239,.007))
    # Largest, aisle-facing level code sits beside the stair doors.
    with at(50.062,28.458):
        sign(str(l+1)+'F',0,0,1.631,1.038,1.321,zones[l])
    # Close the two low-clearance undercrofts. On the deck these
    # positions have concrete end guards instead.
    if l!=1:
        for x,y,a in ([(13.75,17,-90),(34.25,13,90)] if not l else [(13.53,13,-90),(34.47,17,90)]):
            with at(x,y,a=a):
                if not l:
                    for t in (-1,0,1):bollard(1.56*t,0)
                    B(frame,0,0,.613,3.456,.183,.238)
                    for i in (-1,0,1):
                        decal(printmat,'hazard',i*1.139,-.096,.614,1.139,.204)
                for j in range(5):
                    u=j*.674-1.625
                    F(amber,(u,-1.836,.006),(u+.178,-1.836,.006),
                      (u+.665,-.257,.006),(u+.487,-.257,.006))
                if l:
                    B(frame,0,.327,1.492,.123,.123,1.015)
                    sign('3F',0,.23,1.81,.91,.787,zones[l])
                    sign('NO ENTRY',0,.23,1.25,1.422,.274,(186,38,34))

def equipment(l):
    walkways(l)
    for x,y,a in [(13.28,9.54,-57),(34.72,20.46,123)]:
        with at(x,y,a=a):use('Convex mirror')
        shadow(x,y,.3,.3)
    if l<2:
        for x,y,a in [(16,2.074,180),(32.5,27.925,0),(7.75,27.925,0)]:
            with at(x,y,a=a):use('Hose reel')
    for y in (23.25,20.5) if l==0 else ((10.875,13.625) if l==1 else (15,17.75)):
        with at(-2.738 if l==1 else 50.734,y+(-.024 if l==1 else .078),a=90 if l==1 else -90):
            use('Charging point')
            shadow(0,0,.58,.47)

def charger():
    B(frame,0,0,.084,.507,.411,.168)
    B(black,0,0,.829,.263,.265,1.4)
    rounded(white,0,0,1.335,.432,.335,.726,.053)
    B(black,0,-.166,1.375,.343,.04,.452)
    B(led,0,-.19,1.512,.273,.018,.045)
    decal(printmat,graphic('EV',(10,123,119)),0,-.191,1.294,.193,.207)
    path=[(.2,1.42),(.349,1.21),(.395,.521),(.32,.393),(.118,.382),(.04,.528),(.132,.919),(.25,1.018)]
    for (x,z),(u,v) in zip(path,path[1:]):tube(rubber,(x,-.124,z),(u,-.124,v),.028,6)
    B(frame,.231,-.095,1.008,.076,.19,.201)

def entrance():
    with at(-1.56,5,a=90):
        for t in signs:
            x=t*2.684
            rounded(cast,x,0,.081,.627,2.606,.162,.244)
            shadow(x,0,.717,2.683)
            for j in signs:bollard(x,j*.96)
            B(safety,x,0,.728,.437,.504,1.187)
            B(frame,x,0,1.258,.473,.543,.19)
            B(led,x,-.28,1.26,.278,.04,.064)
        B(white,0,0,1.112,5.368,.093,.144)
        for x in range(-4,5):B(red,x*.516,0,1.112,.227,.115,.155)
        for x in signs:B(black,2.24*x,.886,2.697,.029,.029,.406)
        B(safety,0,.886,2.433,4.91,.176,.177)
        for x in (-1.75,-1.05,1.05,1.75):B(black,x,.886,2.433,.297,.191,.19)
        for a in (0,180):
            with at(0,.886,a=a):sign('2.3 M',0,-.096,2.47,1.226,.246)
    with at(-1.45,10,a=-90):
        shadow(0,0,1.15,.96)
        B(frame,0,0,.093,1.118,.872,.186)
        rounded(safety,0,0,1.102,.956,.737,1.89,.11)
        B(frame,0,-.361,1.246,.826,.079,1.33)
        sign('PAY HERE',0,-.39,1.819,.773,.188)
        B(black,-.08,-.42,1.496,.49,.069,.339)
        B(facade,-.08,-.463,1.5,.437,.02,.248)
        for i in range(3):B(led,.264,-.429,1.39+.111*i,.073,.037,.042)
        B(metal,.165,-.437,1.153,.293,.105,.126)
        B(black,.165,-.494,1.153,.228,.018,.041)
        B(rubber,0,-.421,.886,.417,.071,.202)
        for t in signs:bollard(.863*t,-.26)
    for i in range(7):stripe(line,1.566,3.44+i*.522,1.63,.261)

def bike(motor):
    r=.309 if motor else .35
    a=.674 if motor else .524
    for x in (-a,a):
        for j in range(14):
            p=j*pi/7
            q=p+pi/7
            def pt(t,k):return x+k*cos(t),0,r+k*sin(t)
            rod(rubber,pt(p,r*.91),pt(q,r*.91),.148 if motor else .049,r*.22)
            rod(metal,pt(p,r*.787),pt(q,r*.787),.063 if motor else .023,.034)
            if j%2==0:rod(frame,(x,0,r),pt(p,r*.79),.036 if motor else .012)
    col=pick([safety,red,levels[0],levels[2]])
    for u,v in [((-a,r),(-.094,.31)),((-.094,.31),(-.232,.92)),((-.232,.836),(-a,r)),
                ((-.23,.779),(.343,.854)),((-.094,.31),(.343,.854)),((a,r),(.293,1.035))]:
        rod(col,(u[0],0,u[1]),(v[0],0,v[1]),.075 if motor else .037)
    rod(black,(.289,-.347,1.032),(.289,.347,1.032),.034)
    rounded(black,-.271,0,.936,.321,.218,.065,.081)
    rod(frame,(-.19,0,.337),(-.299,-.194,0),.029)
    if motor:
        rounded(frame,.032,0,.454,.624,.399,.382,.107)
        rounded(col,.159,0,.727,.523,.44,.286,.153)
        rounded(black,-.352,0,.889,.724,.415,.122,.129)
        rounded(col,-.471,0,.763,.551,.39,.184,.119)
        tube(lamp,(.396,0,.904),(.574,0,.904),.126,10)
        B(tail,-.751,0,.797,.06,.263,.095)
        tube(metal,(-.724,-.21,.338),(.121,-.21,.268),.072)
        for t in signs:
            rod(frame,(.29,t*.24,1.04),(.334,t*.378,1.209),.022)
            B(metal,.334,t*.379,1.209,.051,.134,.093)

def cycles():
    for i in range(10):
        y=12.48+i*1.39
        stripe(line,-.23,y-.68,4.7,.079)
        with at(.061,y,a=uniform(-6,6)):
            if i<5:
                for x in (-.73,.774):C(metal,x,.222,.374,.034,.748,6)
                rod(metal,(-.76,.222,.75),(.806,.222,.75),.064)
            if i in (2,7):continue
            use('Motorcycle' if i>=5 else 'Bicycle')
            shadow(0,0,1.976,.53,.46)
    for y,txt in [(14,'CYCLES'),(22,'MOTO')]:
        with at(-2.827,y,a=90):
            C(frame,0,0,1,.046,2)
            sign(txt,0,-.073,1.835,1.45,.416)


def district():
    buildings=[(20,-24,34,14,15,0.),(74,10,14,30,21,.05),(30,56,40,14,12,0.),
               (-30,26,16,26,9,-.08),(-28,-18,14,12,18,.2),(66,52,14,16,8,.3)]
    for k,(x,y,w,d,h,a) in enumerate(buildings):
        m=material('Cladding '+str(k),['c59677','caccce','e1d9c5','99a8a5','b99f90','ccc1a2'][k],.35)
        with at(x,y,a=a*180/pi):
            B(curb,0,0,.082,w+4,d+4,.164)
            B(facade,0,0,(h-.22)/2,w-.396,d-.396,h-.22)
            B(frame,0,0,h-.322,w+.172,d+.172,.147)
            B(m,0,0,h-.117,w,d,.234)
            count=round(h/3.4)
            for j in range(count):
                B(m,0,0,(j+.183)*h/count,w,d,.366*h/count)
            for i in range(4):
                span,depth=(w,d) if i%2==0 else (d,w)
                with at(a=i*90):
                    n=round(span/2.61)
                    for j in range(n+1):
                        b=.52 if j%3==0 or j==n else .189
                        B(m if b>.3 else frame,(j/n-.5)*(span-.52),-depth/2+.09,h/2,b,.268,h-.063)
                    if span>18:
                        with at(1,-depth/2):
                            B(frame,0,-.22,1.341,4.37,.61,2.493)
                            for t in signs:B(facade,t*.92,-.546,1.27,1.738,.064,2.245)
                            B(metal,0,-1.012,2.742,6.26,2.54,.196)
            for t in signs:B(frame,0,t*(d/2-.088),h+.152,w,.174,.304)
            for t in signs:B(frame,t*(w/2-.088),0,h+.152,.174,d-.35,.304)
            B(cast,-w*.214,0,h+.417,3.53,3.94,.834)
    for y in (-11,42):
        B(curb,24,y,.081,85,3.67,.162)
        for i in range(19):stripe(line,-15+4.5*i,y+(4.28 if y<0 else -4.28),2.44,.137)
    for x in (-13,59):
        for i in range(10):stripe(line,x,4.54*i-5, .137,2.29)
    for x,y,z,r,h in [
        (-8,-11.41,2.45,1.57,6.33),(-5,42.91,3.06,1.99,6.51),(3.41,-10.13,2.31,1.97,4.85),
        (6.41,42.93,2.42,1.89,5.52),(15.77,-10.64,2.76,1.61,6.48),(18.77,42.02,3.27,1.5,6.82),
        (27.1,-10.23,2.99,1.4,6.23),(30.1,42.92,2.86,1.94,7.22),(37.01,-10.05,2.3,1.48,5.54),
        (40.01,41.56,3.1,1.44,6.18),(46.85,-11.58,2.26,1.86,6.38),(49.85,42.74,2.41,1.33,6.73)]:
        with at(x,y):
            C(bark,0,0,(z+.56)/2,.183,z+.56,7,.12)
            C(frame,0,0,.166,.716,.019,10)
            for j in range(5):
                with at(a=j*137):
                    a=r*(.47 if j else 0)
                    b=z+(h-z)*(.38 if j else .66)
                    rod(bark,(0,0,z-.956),(a,0,b),.118)
                    radius=r*uniform(.51,.728)
                    m=pick(leaf)
                    for i,(s,t) in enumerate([(.28,.78),(.78,1),(1,.79),(.79,.23)]):
                        C(m,a,0,b+(i-1.5)*.18*(h-z),radius*s,.18*(h-z),7,radius*t)

def write():
    data=bytearray()
    doc=dict(asset={'version':'2.0','generator':'Atlas / make_garage.py'},scene=0,scenes=[dict(nodes=[])],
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
        before=count
        cars=name in [f[0] for f in fleet]
        variants=[key for key in templates if isinstance(key,tuple) and key[0]==name] if cars else [name]
        instances=[v for key in variants for v in templates.get(key,[None])]
        for m,faces in group.items():
            verts=[];indices=[]
            uv=[]
            for f,t in faces:
                if t is not None:uv.extend(t)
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
            np.add.at(normals,idx.ravel(),np.repeat(n/L[:,None],3,axis=0))
            normals/=np.linalg.norm(normals,axis=1)[:,None]
            if cars and m in (paint,rubber):
                # Average nearby normals around curved panels, keeping
                # angular seams, sills and wheel arches sharp.
                joins=defaultdict(list)
                for k,v in enumerate(np.round(p,5)):joins[tuple(v)].append(k)
                for ids in joins.values():
                    if len(ids)<2:continue
                    g=normals[ids]
                    smooth=((g@g.T)>.67)@g
                    normals[ids]=smooth/np.linalg.norm(smooth,axis=1)[:,None]
            def convert(v):return (v[:,[0,2,1]]*[1,1,-1]).astype('<f4')
            attrs=dict(POSITION=acc(convert(p),True),NORMAL=acc(convert(normals)))
            if len(uv):
                assert len(uv)==len(p) and np.min(uv)>=0 and np.max(uv)<=1
                attrs['TEXCOORD_0']=acc(np.rint(np.array(uv)*65535).astype('<u2'))

            if m in floors:
                uv=(p[:,:2]+[4,-34])/[56,-38]
                attrs['TEXCOORD_0']=acc(np.rint(uv*65535).astype('<u2'))
            elif m not in (light,led,printmat,vinyl,line,amber,asphalt) and name!='District':
                z=p[:,2]
                if name.startswith('Level'):
                    z-=int(name[-1])*3.2
                shade=.63+.37*np.clip(z/.65,0,1)
                if cars:
                    shade=.49+.51*np.clip(z/.85,0,1)
                    if m==glass: shade=.44+.56*np.clip((z-.88)/.57,0,1)
                attrs['COLOR_0']=acc(np.column_stack([shade*255]*3+[np.full(len(p),255)]).astype('u1'))
            main.append(dict(attributes=attrs,indices=acc(idx.ravel()),material=list(materials).index(m),mode=4))

        # glTF binds paint at primitive level. Share the complete geometry
        # of each car type and change only its material table references.
        for key in variants:
            k=len(doc['meshes'])
            prim=main
            if cars:
                prim=[dict(g,material=list(materials).index(paints[key[1]])) if
                      g['material']==list(materials).index(paint) else g for g in main]
            for placement in templates.get(key,[None]):
                node=dict(name=name,mesh=k)
                if placement:
                    x,y,z,c,s=placement
                    node['matrix']=[c,0,-s,0,0,1,0,0,s,0,c,0,x,z,-y,1]
                doc['scenes'][0]['nodes'].append(len(doc['nodes']))
                doc['nodes'].append(node)
            doc['meshes'].append(dict(name=name,primitives=prim))
        print(name,len(instances),count-before)
    while len(data)%4:data.append(0)
    doc['buffers']=[dict(byteLength=len(data))]
    header=json.dumps(doc,separators=(',',':')).encode()
    header+=b' '*(-len(header)%4)
    total=28+len(header)+len(data)
    (Path(__file__).resolve().parent.parent/'garage.glb').write_bytes(struct.pack('<4sIII4s',b'glTF',2,total,len(header),b'JSON')+header+
                                   struct.pack('<I4s',len(data),b'BIN\0')+data)
    print(count,'triangles;',total,'bytes')

if __name__=='__main__':
    designs()
    for section,build in [('Wheel stop',stop),('Linear lamp',fixture),('Convex mirror',mirror),
                          ('Hose reel',hose),('Charging point',charger),
                          ('Bicycle',lambda:bike(False)),('Motorcycle',lambda:bike(True))]:
        build()
    for i,spec in enumerate(fleet):
        section=spec[0]
        vehicle(i)
    for l in range(3):
        section='Level '+str(l)
        with at(z=3.2*l):
            structure(l)
            cores(l)
            lane(l)
            bays(l)
            wayfinding(l)
            equipment(l)
            if not l:
                entrance()
                cycles()
    section='District'
    district()
    write()
