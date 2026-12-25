"""The office floor's world model, ../office.glb (see ../README.md), in simulator coordinates.

Modelled by Codex Astra from the office brief. Deterministic; needs numpy:

    python3 web/lidar_sim/models/src/make_office.py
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

carpet=material('Carpet tiles','ffffff',.15,.98,tex=0)
vinyl=material('Pantry linoleum','ffffff',.35,tex=0)
plaster=material('Painted drywall','fff9eb',.7)
chalk=material('Chalk enamel','f2f1e9',.65)
roof=material('Acoustic tile','fdfbf5',.74,glow=.14)
frame=material('Graphite extrusion','35444c',.21)
black=material('ABS charcoal','252e37',.11)
rubber=material('Rubber','151e27',.05)
metal=material('Satin aluminium','b4c1c1',.48,.68)
trim=material('Warm stone','d1cdc1',.52)
oak=material('White oak desks','edc38e',.45,tex=1)
walnut=material('Smoked oak','ad7954',.38,tex=1)
teal=material('Deep ocean paint','206068',.32)
mint=material('Eucalyptus laminate','8fb6a9',.42)
navy=material('Midnight blue paint','294156',.2)
clay=material('Sienna paint','c06549',.36)
sun=material('Saffron','efa940',.52)
cream=material('Ivory paper','fff6e1',.76)
kraf=material('Kraft paper','bc9670',.45)
blue=material('Pool blue','6a9dae',.38)
rose=material('Peach','ef9c78',.5)
pine=material('Bottle green felt','22585a',.19)
lagoon=material('Lagoon wool','428c8c',.27)
rust=material('Cinnamon wool','cf7052',.28)
wool=material('Oatmeal weave','d8c5a9',.37)
mesh=material('Petrol mesh','3c5766',.18)
soil=material('Potting soil','503933',.12)
leaves=[material('Leaf '+str(i),s,.3) for i,s in enumerate(('245446','387659','78a663','4c9267'))]
glass=material('Glass','83cade',.08,.57,glass=True)
frost=material('Etched decal','d3ebe5',.57)
screen=material('Display','172b40',.09,.58,.16)
light=material('Opal diffuser','fff7e1',.77,glow=.86)
exitgreen=material('Exit sign','12845e',.54,glow=.38,gain=80)
led=material('Indicator','83ecdb',.45,glow=.6)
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
scale=64
H,W=30*scale,42*scale
cover=np.ones((H,W),dtype=np.float32)*2
def shadow(x,y,z,w,d):
    if z>1.2 or z<-.01:return
    X,Y=(x+1)*scale,(29-y)*scale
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
    parts[section][m].append(points)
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
            for a,b in zip(path,path[1:]):rod(m,a,b,max(.012,h*.105)*.75,max(.012,h*.108))
        xx+=width*h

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

def door(x,y,a,hinge=-1,outer=False,leaf=True):
    with at(x,y,a=a):
        for s in signs:
            B(frame,s*.612,0,1.05,.074,.245,2.1)
        B(frame,0,0,2.114,1.30,.25,.075)
        if leaf:
            with at(hinge*.56,.12,a=90):
                B(walnut,.556,0,1.038,1.112,.062,2.046)
                for s in signs:
                    B(oak,.54,.035*s,1.12,1.025,.012,1.79)
                    B(metal,.97,.05*s,1,.054,.026,.23)
                    B(frame,.91,.088*s,1,.17,.035,.033)
                    B(metal,.97,.069*s,1,.03,.04,.035)
                    B(metal,.55,.035*s,.11,1.05,.013,.143)
        if outer:
            # Two original openings abut columns. Place their sign on the pier.
            shift=.5 if (x,y)==(34,28) else 0
            with at(-shift,.5 if shift or not leaf else 0):
                B(exitgreen,0,.137,2.353,.66,.075,.211)
                with at(0,.178,2.353,180):label('EXIT',0,0,0,.13)

def wall(x,y,a,length,doors,panes=(),internal=False,paint=plaster):
    # Runs follow the original builder, with identical lintel and jamb coordinates.
    with at(x,y,a=a):
        stop=0
        for l,r,kind in sorted([(d-.6,d+.6,'door') for d in doors]+[(l,r,'glass') for l,r in panes]+[(length,length,'end')]):
            if l>stop+.001:
                mid=(l+stop)/2
                B(paint,mid,0,1.5,l-stop,.2,3)
                for s in signs:
                    if internal or s>0:
                        B(frame,mid,s*.112,.062,l-stop,.024,.124)
                        B(trim,mid,s*.109,2.94,l-stop,.018,.11)
            if kind=='door':B(paint,(l+r)/2,0,2.55,r-l,.2,.9)
            if kind=='glass':
                w=r-l
                B(paint,(l+r)/2,0,2.71,w,.2,.58)
                for z in (.075,2.355):B(frame,(l+r)/2,0,z,w,.2,.15 if z<1 else .13)
                n=round(w/1.48)
                for i in range(n+1):
                    t=l+.033+(w-.066)*i/n
                    B(frame,t,0,1.22,.066,.2,2.14)
                    if i<n:
                        step=(w-.066)/n
                        B(glass,t+step/2,0,1.22,step-.066,.036,2.14)
                        for z,h in ((1.09,.115),(1.205,.026)):
                            B(frost,t+step/2,0,z,step-.066,.044,h)
                        for j in range(4):
                            B(frost,t+.15+.09*j,0,1.305,.04,.046,.087)
            stop=r

def building():
    # A continuous slab with a separate kitchen finish.
    for x,y,w,d,m in ((12.5,14,27,30,carpet),(33.5,2,15,6,carpet),
                      (33.5,22.75,15,12.5,carpet),(38,10.75,6,11.5,carpet),(30.5,10.75,9,11.5,vinyl)):
        B(m,x,y,-.05,w,d,.1)
    wall(0,0,0,40,[9,21,33])
    wall(40,0,90,28,[8,19])
    wall(40,28,180,40,[6,17,29])
    wall(0,28,-90,28,[14])
    for x,y,a in [(i,0,0) for i in (9,21,33)]+[(i,28,180) for i in (34,23,11)]+[(40,8,90),(40,19,90),(0,14,-90)]:
        with at(x,y,a=a):
            B(teal,0,-1,1.5,2.2,.2,3)
            for s in signs:B(plaster,s*.995,-.5,1.5,.18,.8,3)
        door(x,y,a,1 if x in (0,34,40) else -1,True,leaf=(y!=8))
    for x,y in ([(i,.35) for i in range(4,38,7)]+[(i+2.5,27.65) for i in range(4,38,7)]
                +[(.35,i) for i in (5,13,21)]+[(39.65,i) for i in (8,17)]):
        B(trim,x,y,1.5,.5,.5,3)
        B(frame,x,y,.104,.527,.527,.208)
        B(oak,x,y,2.229,.517,.517,.09)
    wall(5,5,0,30,[4,12,22],[(.42,3.17),(4.9,9.4)],True)
    wall(35,5,90,18,[6],internal=True)
    wall(35,23,180,30,[7,18,25],[(20.5,24.1),(25.86,29.5)],True)
    wall(5,23,-90,18,[9],[(10.1,17.46)],True)
    wall(15,5,90,18,[4,12],internal=True)
    wall(26,5,90,18,[9],internal=True)
    wall(5,14,0,10,[5],internal=True)
    for x,y,a,s in [(9,5,0,1),(17,5,0,1),(27,5,0,-1),(35,11,90,1),
                    (28,23,180,1),(17,23,180,1),(10,23,180,-1),
                    (5,14,90,-1),(15,9,90,-1),(15,17,90,-1),(26,14,90,-1),(10,14,0,-1)]:
        door(x,y,a,s)
    # Pantry / reprographics divider with a wide cased opening
    for x,w in ((27.85,3.5),(33.35,3.1)):
        B(teal,x,16.5,1.5,w,.14,3)
        B(frame,x,16.5,.063,w,.175,.126)
    B(teal,30.7,16.5,2.62,2.2,.14,.76)

def mug(x,y,z,m=None):
    m=m or pick([teal,clay,sun,chalk])
    C(m,x,y,z+.057,.045,.114,10)
    C(soil,x,y,z+.115,.038,.01,10)
    for h in (.028,.088):B(m,x+.059,y,z+h,.038,.015,.015)
    B(m,x+.078,y,z+.058,.015,.015,.072)

def papers(x,y,z,a=0):
    with at(x,y,z,a):
        B(pick([clay,teal,navy,kraf]),0,0,.016,.24,.31,.032)
        B(cream,0,-.006,.039,.21,.28,.014)
        for j in range(4):B(blue if j==0 else trim,-.016,.097-.044*j,.051,.142,.014,.01)

def carton(x,y,z,w,d,h):
    m=pick([kraf,trim,wool])
    B(m,x,y,z+h*.46,w,d,h*.92)
    B(walnut if m==kraf else chalk,x,y,z+h*.95,w+.018,d+.018,.1*h)
    B(frame,x,y-d/2-.008,z+h*.61,.115,.016,.033)
    B(cream,x,y-d/2-.008,z+h*.32,.14,.016,.075)

def shelf(x,y,a=0,w=1.8,d=.47,h=1.9,archive=False,pier=False):
    with at(x,y,a=a):
        # Carve out the back of the west bookcase for the structural column.
        if pier:
            for side in signs:
                B(walnut,side*.45,.09,h/2,.3,.42,h)
            d=.18
        cy=(d-.6)/2 if pier else 0
        with at(y=cy):
            B(frame,0,0,.05,w-.06,d-.04,.10)
            B(walnut,0,d/2-.016,(h+.1)/2,w-.012,.032,h-.1)
            n=round((h-.1)/.365)
            pitch=(h-.132)/n
            bays=max(1,round(w/.88))
            for i in range(bays+1):
                B(oak,-w/2+.019+i*(w-.038)/bays,-.017,(h+.1)/2,.038,d-.03,h-.1)
            for i in range(n+1):
                for j in range(bays):
                    span=(w-.038)/bays
                    B(oak,(j+.5-bays/2)*span,-.016,.116+pitch*i,span-.038,d-.032,.032)
            for i in range(n):
                for j in range(bays):
                    span=(w-.038)/bays
                    cx=-w/2+.019+(j+.5)*span
                    base=.132+pitch*i
                    if archive or (i==0 and not pier):
                        for s in signs:carton(cx+s*span*.227,-.026,base,span*.42,d*.78,pitch*.79)
                    else:
                        start=cx-span*.5+.056
                        theme=pick([teal,navy,clay,lagoon,trim])
                        count=int((span-.08)/.082)
                        for k in range(rng.randint(max(2,count-4),count)):
                            col=pick([theme,theme,theme,frame,cream,blue,sun])
                            px=start+k*.082
                            depth=min(d-.06,.288)
                            y0=-d/2+uniform(.012,.048)
                            ht=min(.303,pitch-.054)-uniform(0,.033)
                            B(col,px,y0+depth/2,base+ht/2,.077,depth,ht)
                            B(cream if col!=cream else clay,px,y0-.006,base+.68*ht,.048,.012,.091)
                            B(black,px,y0-.006,base+.054,.025,.012,.022)

def filing(x,y,a,w,d,h,bays=2,rows=3,m=chalk,z=0):
    with at(x,y,z,a):
        B(frame,0,0,.048,w-.085,d-.086,.096)
        B(m,0,.023,(h+.052)/2,w,d-.046,h-.14)
        B(oak,0,0,h-.022,w,d,.044)
        step=(h-.17)/rows
        for i in range(bays):
            for j in range(rows):
                xx=(i+.5)*w/bays-w/2
                zz=.111+(j+.5)*step
                B(m,xx,-d/2+.022,zz,w/bays-.023,.046,step-.018)
                B(frame,xx,-d/2-.014,zz+.19*step,min(.21,w/bays*.5),.03,.028)
                if h>1:
                    B(metal,xx,-d/2-.009,zz-.16*step,.129,.018,.055)
                    B(cream,xx,-d/2-.023,zz-.16*step,.105,.011,.036)

def printer(x,y,a=0):
    with at(x,y,a=a):
        filing(0,0,0,.9,.7,.525,1,2,trim)
        B(chalk,0,.012,.64,.84,.642,.23)
        B(black,0,-.02,.778,.77,.58,.045)
        B(chalk,.304,0,.854,.19,.63,.198)
        B(frame,-.08,.225,.844,.57,.135,.175)
        B(cream,-.092,-.025,.821,.37,.382,.046)
        B(black,0,.01,.947,.874,.66,.063)
        B(chalk,0,.011,1.005,.852,.636,.054)
        B(trim,-.085,.04,1.065,.61,.39,.066)
        B(black,-.04,-.3,.983,.33,.158,.057)
        B(blue,-.078,-.304,1.016,.18,.105,.012)
        B(led,.068,-.342,1.016,.045,.035,.014)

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

def table(x,y,w,d,h=.75,m=oak):
    rounded(m,x,y,h-.026,w,d,.052,.06)
    for i in signs:
        xx=x+i*(w/2-.12)
        B(frame,xx,y,h-.083,.071,d-.126,.062)
        for j in signs:
            B(frame,xx,y+j*(d/2-.101),(h-.088)/2,.068,.068,h-.088)
    B(frame,x,y,h-.087,w-.26,.079,.063)

def station(x,y,a,col,wide=False):
    with at(x,y,a=a):
        w=2.16 if wide else 1.68
        table(0,0,w,.84)
        if wide or rng.random()<.6:
            filing(.74 if wide else .446,-.018,0,.412,.576,.62,1,3)
        monitor(-.235,.202,.75,rng.random()<.78,uniform(-6,6))
        if wide or rng.random()<.35:monitor(.413,.15,.75,False,-14)
        elif rng.random()<.58:plant(.563,.19,.27,.75,clay)
        else:
            B(black,.57,.187,.895,.155,.19,.29)
            B(metal,.57,.083,.94,.108,.021,.027)
        B(frame,-.115,-.172,.772,.456,.154,.044)
        for j in range(4):
            B(black,-.137,-.221+.033*j,.798,.363,.022,.011)
        rounded(trim,.248,-.184,.769,.205,.234,.038,.032,1)
        rounded(black,.25,-.18,.803,.071,.12,.042,.032,1)
        if rng.random()<.82:papers(-.621,-.157,.75,uniform(-13,13))
        if rng.random()<.8:mug(.529,-.22,.75)
        chair(uniform(-.19,.125),uniform(-.985,-.767),uniform(-18,18)+180,col)

def sofa(x,y,a,w,col):
    with at(x,y,a=a):
        for i in signs:
            for j in signs:B(frame,i*(w/2-.155),j*.302,.106,.067,.063,.212)
        rounded(col,0,0,.293,w,.85,.2,.092)
        n=round(w/.8)
        for j in range(n):
            step=(w-.32)/n
            cx=(j+.5-n/2)*step
            rounded(col,cx,-.103,.46,step-.016,.658,.155,.061)
            rounded(col,cx,.303,.68,step-.017,.233,.61,.07)
        for s in signs:
            rounded(col,s*(w/2-.083),0,.527,.166,.84,.446,.07)
        rounded(pick([wool,sun,lagoon]),-w/2+.398,.067,.729,.402,.174,.389,.076)

def cafe(x,y,r=.54,h=.74):
    C(frame,x,y,.025,.276,.05,16)
    C(frame,x,y,h/2,.062,h-.074)
    C(walnut,x,y,h-.047,r-.014,.04,24)
    C(oak,x,y,h-.018,r,.036,24)

def stool(x,y,a,col,tall=False):
    with at(x,y,a=a):
        h=.7 if tall else .46
        for s in signs:
            for t in signs:rod(walnut,(s*.215,t*.21,.01),(s*.149,t*.148,h),.039)
            if tall:B(frame,0,.188*s,.225,.373,.032,.033)
        rounded(col,0,0,h,.46,.44,.071,.087)
        rounded(col,0,.197,h+.139,.452,.067,.232 if tall else .345,.03)

# Wall fittings are located at the finished face, looking towards local -Y.
def art(x,y,a,w=1.24,h=1.46,style=0,z=1.61):
    with at(x,y,z,a):
        B(walnut,0,-.034,0,w,.068,h)
        B(cream,0,-.076,0,w-.06,.018,h-.06)
        # Relief print: layered coastal ridges and a disc
        sky,far,mid,near,orb=[(wool,rose,clay,navy,sun),(mint,blue,teal,navy,cream),
                               (rose,clay,navy,teal,cream),(blue,wool,sun,clay,cream)][style%4]
        B(sky,0,-.093,0,w*.837,.016,h*.86)
        cx,cz=(.151 if style%2 else -.157)*w,.168*h
        def relief(m,y,pts):
            # Each outline is convex and counterclockwise in x,z.
            p,q=[[(xyz(i,Y,j)) for i,j in pts] for Y in (y,y+.016)]
            face(m,*p);face(m,*q[::-1])
            for j in range(len(p)):face(m,p[j],q[j],q[j-1],p[j-1])
        r=min(w,h)*.142
        relief(orb,-.116,[(cx+r*cos(i*pi/12),cz+r*sin(i*pi/12)) for i in range(24)])
        for i,(m,e,f) in enumerate(((far,.118,-.182),(mid,-.283,.055),(near,-.145,-.323))):
            if style%2:e,f=f,e
            relief(m,-.135-.016*i,[(-.418*w,-.429*h),(.418*w,-.429*h),(.418*w,f*h),(-.418*w,e*h)])

def board(x,y,a,w=2.4,white=False):
    with at(x,y,1.56,a):
        B(frame,0,-.04,0,w,.08,1.23)
        B(chalk if white else kraf,0,-.086,0,w-.066,.015,1.164)
        if white:
            B(metal,0,-.134,-.605,w-.14,.108,.038)
            for i in range(3):B((teal,clay,black)[i],.12+i*.213,-.161,-.567,.166,.027,.038)
            for i in range(1,4):B(trim,(i-2)*w/4,-.102,.03,.015,.013,1)
        for i in range(int(w/.34)):
            for j in range(2):
                if rng.random()<.17:continue
                px=-w/2+.24+i*.335
                pz=.236-j*.482+uniform(-.05,.05)
                m=pick([sun,mint,rose,cream,cream])
                if white:
                    for k in signs:
                        B(m,px+k*.075,-.114,pz,.122,.016,.131)
                else:
                    B(m,px,-.109,pz,.249,.032,.339)
                    for k in range(4):B(frame if k==0 else blue,px,-.131,pz+.083-.048*k,.174,.013,.019)
                    B(clay,px,-.137,pz+.14,.029,.023,.036)

def panel(x,y,a,w,name,color=teal):
    with at(x,y,a=a):
        B(color,0,-.016,1.494,w,.032,2.988)
        for i in range(int(.22*w/.084)):
            B(oak,-w/2+.055+.084*i,-.065,1.5,.049,.066,2.97)
        label(name,.1*w,-.043,1.606,min(.32,.76*w/(len(name)*.92)))
        B(sun,.1*w,-.05,1.236,w*.29,.036,.041)

def plaque(x,y,a,num,name):
    with at(x,y,1.565,a):
        B(navy,0,-.032,0,.88,.064,.28)
        B(clay,-.307,-.071,0,.239,.026,.254)
        label(num,-.307,-.101,0,.105)
        label(name,.122,-.079,0,.083)

def conference():
    # Equipment wall and presentation screen along the east side
    with at(14.9,11.71,a=-90):
        B(teal,0,-.024,1.5,3.97,.048,2.99)
        B(black,0,-.113,1.66,2.366,.139,1.34)
        B(screen,0,-.19,1.66,2.297,.018,1.266)
        label('ATLAS',-.464,-.211,1.854,.203)
        B(sun,-.686,-.217,1.595,.325,.023,.026)
        for j in range(6):
            h=(.32,.47,.4,.68,.773,.86)[j]
            B((teal,blue,mint,blue,rose,sun)[j],.158+j*.157,-.21,1.244+h/2,.116,.02,h)
        B(black,0,-.117,.887,.924,.127,.096)
        filing(0,-.343,0,3.35,.535,.671,4,1,navy)
        plant(-1.36,-.357,.468,.671)
    board(7.428,13.9,0,3.2,True)
    for i in range(2):art(11.96+1.5*i,13.9,0,1.31,1.56,i)
    plant(6.02,12.924,1.076,0,clay)
    plant(13.965,6.13,1.21)
    rounded(oak,9.76,9.59,.738,5.07,1.733,.079,.626,5)
    rounded(walnut,9.76,9.59,.686,4.96,1.625,.041,.57,4)
    for x in [8.02,11.5]:
        rounded(frame,x,9.59,.335,.41,1.066,.67,.135,3)
        rounded(black,x,9.59,.031,.55,1.18,.062,.155)
        rounded(frame,x,9.59,.784,.53,.161,.021,.036)
    for s in signs:
        chair(9.76+3.02*s,9.59,-90*s,pine)
        for i in range(5):
            x=7.86+i*.957
            chair(x,9.59+s*uniform(1.242,1.427),(0 if s>0 else 180)+uniform(-9,9),mesh)
            if rng.random()<.53:papers(x,9.59+s*.521,.778,uniform(-12,12))
            if rng.random()<.46:mug(x+.292,9.59+s*.444,.778)
    C(black,9.76,9.59,.814,.18,.074,16)
    C(led,9.76,9.59,.858,.12,.016,16)

def office():
    shelf(7.184,14.387,180,3.078,.48,2.128)
    art(6.797,22.9,0,1.55,1.76,2)
    panel(5.1,18.36,90,4.489,'ATLAS',navy)
    filing(5.46,18.338,90,3.34,.531,.913,4,2,teal)
    plant(5.44,17.037,.528,.913)
    papers(5.474,19.46,.913)
    station(8.457,18.775,-90,pine,True)
    for s in signs:stool(9.802,18.775+s*.584,-90-s*9,rust)
    plant(5.725,20.936,.973)
    sofa(14.18,20.265,-90,2.95,lagoon)
    art(14.9,20.3,-90,1.95,1.21,0,1.814)
    cafe(12.57,20.3,.638,.441)
    papers(12.446,20.339,.441,-31);mug(12.85,20.2,.441)
    sofa(12.31,18.631,167,1.225,rust)
    plant(13.997,22.257,.928,0,clay)
    board(12.43,14.1,180,3.102,True)
    filing(12.75,14.456,180,2.838,.556,.817,3,2)
    carton(13.56,14.512,.817,.477,.42,.303)

def studio():
    for j,y in enumerate([10.492,17.576]):
        for i,x in enumerate([18.763,22.998]):
            for s in signs:
                for t in signs:
                    station(x+t*.854,y+s*.429,180 if s>0 else 0,[mesh,pine,lagoon,mesh][i+j*2])
            B(mint if j else blue,x,y,1,3.276,.03,.511)
            for t in signs:B(frame,x+t*1.533,y,1,.036,.068,.53)
    for y in (6.25,21.712):
        plant(24.967,y,1.183,0,clay)
    panel(21.546,22.9,0,6.317,'STUDIO')
    filing(21.038,22.482,0,4.658,.586,.932,5,2)
    plant(19.312,22.417,.574,.932)
    papers(21.965,22.407,.932)
    shelf(20.68,5.432,180,3.764,.507,1.903)
    printer(23.597,5.535,180)
    board(15.1,13.53,90,3.9,True)
    filing(15.51,13.53,90,3.443,.547,.913,4,2,teal)
    for i in range(3):
        art(25.9,8.127+i*1.564,-90,1.317,1.616,i)
    board(25.9,19.352,-90,3.17)
    plant(15.96,21.459,.944)
    # Central project table
    table(20.872,14.06,3.268,1.01,.978)
    for i in range(3):
        x=19.78+i*1.123
        stool(x,13.236,180,rust,True)
        papers(x,14.097,.978,uniform(-18,18))
    plant(22.109,14.25,.365,.978)

def kitchenette():
    # Cabinets and appliances run down the east wall, with fronts facing west
    with at(34.9,8.063,a=-90):
        B(mint,0,-.018,1.5,5.8,.036,2.99)
        for i in range(8):
            x=-2.274+i*.572
            B(teal,x,-.376,.484,.565,.649,.842)
            B(frame,x,-.356,.056,.536,.613,.112)
            B(metal,x,-.715,.809,.231,.037,.03)
            if i>0:
                B(oak,x,-.229,1.995,.562,.372,.776)
                B(walnut,x-.202,-.429,1.779,.023,.036,.18)
        B(cream,-.273,-.397,.938,4.683,.742,.066)
        B(metal,-1.565,-.428,.983,.735,.471,.026)
        B(frame,-1.565,-.43,.999,.646,.383,.012)
        B(metal,-1.565,-.152,1.139,.047,.047,.342)
        B(metal,-1.565,-.262,1.303,.047,.259,.036)
        B(metal,-1.565,-.367,1.257,.041,.045,.08)
        B(black,.956,-.347,1.206,.449,.479,.47)
        B(metal,.956,-.597,1.349,.414,.057,.144)
        B(blue,.956,-.633,1.357,.159,.02,.067)
        B(metal,.956,-.656,1.004,.423,.182,.062)
        mug(.917,-.676,1.035,chalk)
        plant(-.38,-.29,.343,.971)
        for i in range(3):mug(.123+i*.17,-.373,.971)
        B(metal,2.456,-.429,1.026,.724,.771,2.052)
        for z,h in ((.711,1.377),(1.736,.622)):
            B(trim,2.456,-.851,z,.703,.087,h)
            B(frame,2.173,-.928,z,.028,.072,h*.61)
    panel(31.206,5.1,180,4.845,'PANTRY',clay)
    filing(31.219,5.534,180,4.295,.684,.95,5,2,teal)
    plant(29.529,5.546,.464,.95)
    B(black,32.554,5.559,1.137,.694,.462,.374)
    B(frame,32.554,5.798,1.137,.534,.035,.256)
    for i in range(3):C(chalk,30.67,5.552,.971+.044*i,.148,.042,14)
    table(31.196,8.708,1.126,3.56,1.015)
    filing(31.191,8.708,90,2.936,.773,.89,4,2,teal)
    for i in range(3):
        stool(30.237,7.641+i*1.071,-90,rust,True)
        mug(30.955,7.668+i*1.026,1.015)
    plant(31.245,9.391,.44,1.015)
    for i in range(2):
        x=28.659+i*4.278
        cafe(x,13.839,.766)
        for j in range(4):
            with at(x,13.839,a=j*90+8):
                stool(0,1.091,0,[rust,pine,lagoon,rust][j])
                if j!=1:mug(0,.502,.74)
        plant(x,13.839,.279,.74,clay)
    for i in range(2):art(26.1,9.061+i*1.923,90,1.671,1.752,3-i)
    plant(34.217,15.721,.893)
    board(28.002,16.43,0,2.578)
    panel(33.35,16.43,0,2.922,'CAFE',teal)
    for i in range(2):art(34.9,12.811+i*1.473,-90,1.205,1.692,2*i)
    shelf(32.076,22.597,0,3.33,.5,2.225,True)
    shelf(26.459,19.464,90,4.242,.575,2.151,True)
    filing(34.514,19.798,-90,2.847,.587,1.36,3,4,teal)
    printer(28.092,16.968,180)
    printer(29.15,16.968,180)
    shelf(33.41,16.905,180,2.524,.544,1.885)
    table(30.4,19.818,3.055,1.315,.971)
    carton(29.585,19.938,.971,.627,.57,.423)
    papers(30.427,19.767,.971,24)
    plant(33.532,17.944,.756,0,clay)
    plaque(30.061,22.9,0,'05','PRINT')
    with at(32.935,16.58,2.307,180):label('SUPPLIES',0,0,0,.199)
    with at(28.295,16.58,2.402,180):label('PRINT',0,0,0,.222)
    board(28.56,16.57,180,1.92)
    # Packing station with document trays and stored parcels.
    for i in range(2):
        carton(30.94+i*.442,19.978,0,.397,.45,.415)
    for j in range(3):
        B(frame,31.366,19.757,.988+.094*j,.361,.45,.028)
        for v in signs:B(frame,31.366+.171*v,19.757,1.035+.094*j,.019,.449,.066)
        B(cream,31.366,19.78,1.018+.094*j,.26,.37,.031)


def clock(x,y,a):
    with at(x,y,1.79,a):
        for r,depth,m in ((.50,-.031,frame),(.453,-.057,cream)):
            loop=[(r*cos(i*pi/24),r*sin(i*pi/24)) for i in range(48)]
            back=[xyz(i,depth+.03,j) for i,j in loop]
            front=[xyz(i,depth-.03,j) for i,j in loop]
            face(m,*front);face(m,*back[::-1])
            for i in range(48):face(m,front[i],back[i],back[i-1],front[i-1])
        for i in range(12):
            c,s=cos(i*pi/6),sin(i*pi/6)
            rod(frame,(.347*c,-.096,.347*s),(.416*c,-.096,.416*s),.024)
        rod(navy,(0,-.112,0),(-.192,-.112,.134),.039)
        rod(clay,(0,-.145,0),(.281,-.145,.155),.027)

def hall():
    for x in (4.4,35.6):
        for y in (4.4,23.6):plant(x,y,1.024,0,clay if x<10 else chalk)
    shelf(13,.6,180,1.8,.5,1.9)
    printer(27,.5,180)
    filing(39.4,13.5,-90,1.6,.6,1.4,2,4,trim)
    filing(18,27.5,0,2.4,.6,.9,3,2,teal)
    shelf(.5,21,90,1.2,.6,1.9,pier=True)
    # South: reception, mail and announcements
    panel(6.455,.1,180,3.858,'ATLAS')
    filing(6.38,.557,180,3.24,.626,.921,4,2,teal)
    plant(5.063,.478,.366,.921)
    papers(7.009,.549,.921)
    board(15.926,.1,180,2.917)
    sofa(15.696,4.266,0,3.236,lagoon)
    plant(13.425,4.275,.821)
    panel(20.808,4.9,0,5.388,'STUDIO',navy)
    rounded(walnut,21,3.731,.507,4.184,.736,1.014,.31,5)
    rounded(oak,21,3.731,1.05,4.302,.843,.08,.366,5)
    for j in range(33):B(oak,19.425+.098*j,3.348,.531,.053,.047,.91)
    monitor(20.416,3.713,1.09,True,180)
    papers(21.686,3.766,1.09,19)
    plant(22.591,3.696,.463,1.09)
    plant(24.224,4.11,1.353)
    for j in range(3):art(22.533+1.47*j,.1,180,1.235,1.54,2+j)
    filing(29.53,.512,180,3.657,.63,1.076,5,3)
    carton(30.375,.47,1.076,.516,.461,.298)
    shelf(30.033,4.596,0,2.857,.436,1.88)
    panel(33.132,4.9,0,2.908,'CAFE',clay)
    sofa(35.685,.826,180,2.617,rust)
    art(35.665,.1,180,1.97,1.239,1,1.811)
    plant(38.759,.95,1.34)
    # East: gallery bench, lockers, recycling
    for j in range(3):art(39.9,3.458+j*1.46,-90,1.268,1.614,j)
    with at(39.19,5.034,a=-90):
        for i in signs:B(frame,1.447*i,0,.215,.137,.51,.43)
        for i in range(5):B(oak,0,-.295+i*.148,.461,3.713,.128,.065)
    for i in range(7):
        with at(35.474,5.754+i*.641,a=90):
            B(navy,0,0,1.03,.635,.62,2.06)
            for j in range(2):
                B([mint,teal,blue,teal][(j+i)%4],0,-.335,.561+.989*j,.597,.054,.963)
                B(frame,-.196,-.382,.525+.989*j,.041,.054,.171)
                for k in range(3):B(frame,0,-.37,.888+.989*j-.05*k,.257,.018,.02)
    board(39.9,10.85,-90,2.818)
    plant(39.083,15.58,1.111)
    panel(35.1,14.532,90,4.1,'PANTRY')
    for j in range(3):
        with at(35.632,13.897+.661*j,a=90):
            rounded([navy,teal,trim][j],0,0,.401,.593,.611,.802,.058)
            rounded(frame,0,0,.84,.61,.63,.08,.057)
            rounded(rubber,0,0,.887,.343,.196,.019,.067)
            B(cream,0,-.318,.67,.224,.026,.084)
    shelf(35.444,19.729,90,2.938,.578,2.14,True)
    sofa(39.234,22.966,-90,3.461,lagoon)
    art(39.9,23,-90,2.524,1.383,3,1.839)
    plant(39,26.917,1.424,0,clay)
    # North: informal seating bays and display storage
    for x in (30.904,26.102,8.804):
        sofa(x,27.135,0,2.724,rust if x>30 else pine)
        art(x,27.9,0,1.856,1.214,int(x),1.825)
    plant(29.054,27.107,.895)
    board(31.91,23.1,180,3.21,True)
    filing(32.019,23.558,180,3.689,.646,.879,4,2,teal)
    plant(33.385,23.59,.511,.879)
    for x in (25.938,20.164):plant(x,23.926,1.143)
    shelf(23.069,23.424,180,3.368,.493,1.584)
    panel(18.039,27.9,0,4.45,'ATLAS',clay)
    plant(17.239,27.462,.596,.9)
    papers(18.451,27.455,.9)
    sofa(13.991,23.796,180,2.883,lagoon)
    for i in range(3):art(1.764+1.591*i,27.9,0,1.35,1.637,i+1)
    plant(1.016,27.015,1.326)
    # Low planter at the quiet end of the north hall
    rounded(teal,6.978,23.688,.221,2.833,.624,.442,.108)
    rounded(oak,6.978,23.688,.448,2.865,.663,.085,.127)
    for i,size in enumerate((.57,.813,.486,.68,.548)):
        plant(5.884+i*.547,23.688,size,.491,trim)
    # West: library and focus seats
    panel(.1,23.977,90,4.699,'LIBRARY',navy)
    filing(.513,23.703,90,3.542,.58,.875,4,2,teal)
    plant(.513,24.734,.667,.875,clay)
    shelf(.445,17.545,90,4.145,.535,2.237)
    for j in range(3):
        sofa(4.235,17.165+2.082*j,-90,1.257,[rust,pine,lagoon][j])
        art(4.9,17.165+2.082*j,-90,1.171,1.39,j,1.817)
    for j in range(2):
        cafe(4.12,18.185+j*2.082,.325,.539)
        mug(4.112,18.185+j*2.082,.539)
    board(.1,10.364,90,2.824)
    sofa(.822,7.285,90,2.858,rust)
    art(.1,7.328,90,1.857,1.32,1,1.843)
    plant(.937,4,1.035)
    panel(.1,2.071,90,3.603,'01',clay)
    # End-wall landmarks, visible through the length of the hall
    panel(37.57,27.9,0,3.795,'NORTH',navy)
    panel(1.978,.1,180,3.202,'SOUTH',teal)
    clock(39.9,1.855,-90)
    clock(14.9,6.963,-90)
    clock(34.9,20.136,-90)
    for args in [(7.877,4.9,0,'01','MEET'),(18.088,4.9,0,'03','WORK'),
                 (26.014,4.9,0,'04','CAFE'),(11.112,23.1,180,'02','SUITE'),
                 (29.167,23.1,180,'05','PRINT'),(35.1,12.041,90,'04','CAFE')]:
        plaque(*args)

def overhead():
    B(roof,20,14,3.05,42,30,.1)
    for x,y,a,title,back in ((10.95,2.5,90,'MEET  >','<  STUDIO'),(37.5,8.75,180,'CAFE  >','<  CAFE'),
                             (27.76,25.5,-90,'SUITE  >','<  PRINT'),(2.5,15.41,0,'<  BOOKS','<  MEET')):
        with at(x,y,a=a):
            for s in signs:B(frame,.714*s,0,2.838,.025,.027,.324)
            B(navy,0,0,2.648,1.926,.091,.259)
            B(sun,0,0,2.533,1.934,.097,.029)
            label(title,0,-.051,2.661,.158)
            with at(a=180):label(back,0,-.051,2.661,.158)
    # Recessed panel lights with a stepped reveal. Fine suspended grid.
    for x in range(41):B(trim,x,14,2.993,.021,29.9,.014)
    for y in range(29):B(trim,20,y,2.99,41.94,.019,.02)
    def lamp(x,y,a=0):
        with at(x,y,a=a):
            B(metal,0,0,2.976,1.62,.631,.047)
            B(light,0,0,2.951,1.515,.519,.028)
            for s in signs:B(chalk,0,.286*s,2.941,1.619,.058,.048)
    def vent(x,y):
        B(chalk,x,y,2.972,.725,.726,.056)
        B(frame,x,y,2.939,.641,.61,.018)
        for i in range(8):B(metal,x,y-.269+i*.077,2.923,.631,.046,.029)
    def head(x,y):
        C(metal,x,y,2.961,.098,.078,10)
        C(clay,x,y,2.892,.031,.064,8)
        C(chalk,x,y,2.853,.065,.021,8)
    for y in (2.5,25.5):
        for x in range(2,39,3):
            if abs(x-(10.95 if y<4 else 27.76))>1:lamp(x,y)
        for x in range(4,38,6):vent(x+.5,y+(1 if y==2.5 else -1))
        for x in range(7,38,6):head(x+.5,y+1)
    for x in (2.5,37.5):
        for y in range(5,24,3):
            if abs(y+.5-(15.41 if x<3 else 8.75))>1:lamp(x,y+.5,90)
        for y in (7,15,21):vent(x-1,y+.5);head(x+1,y+.5)
    for x in (7,10,13,17,20,24,28,31,33.8):
        for y in (6.5,9.5,12.5,15.5,18.5,21.5):
            if x==31 and y<12:continue
            lamp(x,y)
    for x in (8.5,12.5,18.5,22.5,29.5,32.5):
        for y in (8.5,13.5,17.5,20.5):
            vent(x,y)
            head(x-.81,y-.45)
    for y in (7.618,8.708,9.798):
        C(frame,31.196,y,2.687,.013,.626,6)
        C(clay,31.196,y,2.289,.254,.244,18,.075)
        C(light,31.196,y,2.159,.213,.024,16)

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

def textures():
    rand=np.random.default_rng(104)
    j,i=np.ogrid[:H,:W]
    x,y=(i+.5)/scale-1,29-(j+.5)/scale
    carpetfield=np.full((H,W,3),[153,162,159],dtype=np.uint8)
    def rect(a,b,c,d,rgb):carpetfield[(x>=a)&(x<c)&(y>=b)&(y<d)]=rgb
    rect(5,5,35,23,[127,143,148])
    rect(5,14,15,23,[174,158,136])
    rect(26,5,35,16.5,[213,195,161])
    # Inlaid borders and wool accent rectangles
    for a,b,c,d,rgb in [(6,7,13.5,12,[83,116,122]),(10.75,17.5,14.5,22.5,[91,130,129]),
                        (16.5,8.5,25,12.5,[95,122,131]),(16.5,15.5,25,19.5,[95,122,131])]:
        rect(a,b,c,d,rgb)
        for edge in (b+.15,d-.19):rect(a+.16,edge,c-.16,edge+.04,[194,173,139])
    for width,rgb in ((.5,[97,123,128]),(.61,[220,175,108])):
        t=.047 if width>.5 else .085
        for b in [width,28-width,5-width,23+width]:
            a=width if b<2 or b>26 else 5-width
            rect(a,b-t,40-a,b+t,rgb)
        for a in [width,40-width,5-width,35+width]:
            b=width if a<2 or a>38 else 5-width
            rect(a-t,b,a+t,28-b,rgb)
    v=rand.normal(0,3.35,(H,W))+rand.normal(0,3.2,(H//32,W//32))[j//32,i//32]
    v+=np.where((j//32+i//32)%2,rand.normal(0,2,(H,1)),rand.normal(0,2,(1,W)))
    v-=np.where((j%32==0)|(i%32==0),4,0)
    shade=1
    for r,strength,limit in ((3,.36,.23),(12,.31,.55),(28,.28,1.42)):
        a=blur(np.maximum(0,1-cover/limit),r)
        shade=shade*(1-strength*blur(a,r))
    floor=np.clip((carpetfield+np.rint(v/2)[:,:,None]*2)*shade[:,:,None],0,255)
    # Half resolution: the noise hardly compresses, and at full size it was a third of the file.
    floor=np.rint(floor.reshape(H//2,2,W//2,2,3).mean(axis=(1,3))).astype('u1')
    y,x=np.ogrid[:256,:512]
    v=238+6*np.sin(y*.4+np.sin(x*.033+y*.071))+rand.normal(0,4,(256,1))+rand.normal(0,2.1,(256,512))
    return [png(floor),png(np.repeat(np.clip(v,0,255).astype('u1')[:,:,None],3,axis=2))]

def write():
    data=bytearray()
    doc=dict(asset={'version':'2.0','generator':'Atlas / make_office.py'},scene=0,scenes=[dict(nodes=[])],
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
        k=len(doc['nodes'])
        doc['scenes'][0]['nodes'].append(k)
        doc['nodes'].append(dict(name=name,mesh=k))
        doc['meshes'].append(dict(name=name,primitives=main))
        before=count
        for m,faces in group.items():
            verts=[];indices=[]
            for f in faces:
                base=len(verts)
                verts.extend(f)
                indices.extend((base,base+i-1,base+i) for i in range(2,len(f)))
            count+=len(indices)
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
            if m in (carpet,vinyl):
                attrs['TEXCOORD_0']=acc(((p[:,:2]+[1,-29])/[42,-30]).astype('<f4'))
            elif m in (oak,walnut):
                u=np.where(abs(normals[:,0])>.7,p[:,1],p[:,0])
                v=np.where(abs(normals[:,2])>.7,p[:,1],p[:,2])
                attrs['TEXCOORD_0']=acc(np.stack((u/1.62,v/.81),axis=1).astype('<f4'))
            if name!='ceiling' and m not in (carpet,vinyl,glass):
                shade=.61+.39*np.clip(p[:,2]/.63,0,1)
                if m in (plaster,teal,trim):shade*=1-.19*np.clip((p[:,2]-2.32)/.68,0,1)
                attrs['COLOR_0']=acc(np.column_stack([shade*255]*3+[np.full(len(p),255)]).astype('u1'))
            main.append(dict(attributes=attrs,indices=acc(idx.ravel()),material=list(materials).index(m),mode=4))
        print(name,count-before)
    while len(data)%4:data.append(0)
    doc['buffers']=[dict(byteLength=len(data))]
    header=json.dumps(doc,separators=(',',':')).encode()
    header+=b' '*(-len(header)%4)
    total=28+len(header)+len(data)
    (Path(__file__).resolve().parent.parent/'office.glb').write_bytes(struct.pack('<4sIII4s',b'glTF',2,total,len(header),b'JSON')+header+
                                   struct.pack('<I4s',len(data),b'BIN\0')+data)
    print(count,'triangles;',total,'bytes')

# Loose things on the floor, with their front to local -Y.
def bin_(m,r=.15,h=.32):
    C(m,0,0,h/2,r*.85,h,12,r)
    C(black,0,0,h+.004,r*.92,.01,12)
def extinguisher():
    B(frame,0,0,.03,.3,.26,.06)
    C(clay,0,0,.33,.085,.52,12)
    C(clay,0,0,.62,.085,.07,12,.035)
    C(black,0,0,.69,.03,.07,8)
    B(black,.05,-.03,.735,.18,.03,.03)
    rod(black,(-.03,-.04,.69),(-.11,-.07,.36),.025)
    B(cream,0,-.087,.36,.1,.012,.18)
def wet_floor():
    for t in signs:
        F_(sun,*[(x*t,-t*y,z) for x,y,z in ((-.15,.17,0),(.15,.17,0),(.1,.02,.62),(-.1,.02,.62))])
    for t in signs:
        rod(black,(0,-.135*1,.16),(0,-.075,.42),.03)
def F_(m,*points):
    points=[xyz(*p) for p in points]
    face(m,*points);face(m,*points[::-1])
def cooler():
    rounded(chalk,0,0,.5,.33,.34,1.0,.04)
    B(frame,0,-.165,.74,.24,.03,.22)
    for x,m in ((-.05,clay),(.05,blue)):B(m,x,-.19,.8,.03,.04,.04)
    C(glass,0,0,1.06,.07,.12,12)
    C(glass,0,0,1.28,.135,.34,16)
    B(cream,.2,0,.82,.07,.07,.3)
def coats():
    C(walnut,0,0,.03,.22,.06,14)
    C(walnut,0,0,.92,.025,1.74,8)
    for i in range(6):
        with at(a=60*i):rod(walnut,(0,0,1.6+.1*(i%2)),(.17,0,1.74+.1*(i%2)),.025)
    for a,m,w in ((20,navy,.2),(200,clay,.17)):
        with at(a=a):
            rounded(m,.17,0,1.22,w,.36,.8,.07)
            for s in signs:rod(m,(.17,s*.2,1.55),(.19,s*.23,.95),.1)
def umbrellas():
    C(metal,0,0,.25,.12,.5,14)
    for i,m in enumerate((navy,clay,teal)):
        with at(a=120*i):
            C(m,.05,0,.5,.028,.5,8,.018)
            rod(walnut,(.05,0,.74),(.05,0,.84),.022);rod(walnut,(.05,0,.84),(.1,0,.84),.022)
def easel():
    for s in signs:rod(metal,(.36*s,-.12,0),(.3*s,.02,1.86),.03)
    rod(metal,(0,.42,0),(0,.05,1.8),.03)
    B(frame,0,-.02,1.32,.72,.03,1.02)
    B(cream,0,-.045,1.3,.66,.02,.94)
    for i,(x,z,w,m) in enumerate(((-.1,1.6,.4,navy),(-.05,1.48,.46,blue),(0,1.36,.52,blue),(-.12,1.24,.3,clay))):B(m,x,-.058,z,w,.008,.025)
    B(frame,0,-.08,.8,.68,.09,.03)
    for x,m in ((-.2,clay),(-.1,navy),(0,teal)):B(m,x,-.08,.825,.08,.02,.02)
def cleaner():
    B(frame,0,0,.16,.95,.5,.06)
    for x in (-.4,.4):
        for y in (-.2,.2):C(rubber,x,y,.065,.06,.13,10)
    B(sun,-.27,0,.55,.36,.44,.7)
    B(sun,-.27,0,.91,.4,.48,.04)
    for z in (.42,.72):B(metal,.2,0,z,.5,.46,.03)
    for x in (-.02,.44):
        for y in signs:B(metal,x,.22*y,.55,.03,.03,.76)
    for i,m in enumerate((blue,cream,teal,rose)):C(m,.05+.12*i,-.08,.83,.035,.2,8,.02)
    for i in range(3):C(cream,.06+.15*i,.1,.79,.06,.12,10)
    C(blue,.24,-.02,.54,.15,.22,12)
    rod(walnut,(.52,.1,.25),(.52,.16,1.5),.028)
    C(wool,.52,.1,.22,.08,.24,8,.03)
def floor_lamp():
    C(frame,0,0,.02,.16,.04,16)
    C(frame,0,0,.8,.014,1.56,8)
    C(cream,0,0,1.6,.2,.3,18,.14)
def plotter():
    for s in signs:
        B(frame,.55*s,0,.4,.06,.1,.72);B(frame,.55*s,0,.03,.08,.6,.06)
    rounded(chalk,0,0,.88,1.32,.42,.28,.06)
    B(black,0,-.2,.86,1.02,.05,.07)
    B(screen,.48,-.16,1.03,.2,.14,.02)
    F_(cream,(-.45,-.21,.84),(.45,-.21,.84),(.45,-.3,.34),(-.45,-.3,.34))
def parcels():
    for x,y,z,w,d,h in ((0,0,0,.6,.44,.38),(.04,.02,.38,.48,.38,.3),(-.05,0,.68,.34,.28,.2),(.55,.05,0,.38,.4,.3)):
        B(kraf,x,y,z+h/2,w,d,h)
        B(oak,x,y,z+h+.002,.05,d+.004,.006);B(oak,x,y-d/2,z+h-.06,.05,.006,.12)
        B(cream,x+.12,y-d/2,z+h*.5,.11,.008,.08)
def desk_things(seed):
    # On and under a desk of station(), where it has nothing.
    r=random.Random(seed)
    B(frame,-.62,.08,.24,.19,.42,.42)
    B(led,-.62,-.135,.4,.02,.01,.02)
    k=r.randrange(3)
    if k==0:
        C(frame,-.72,.26,.765,.075,.03,12)
        rod(metal,(-.72,.26,.77),(-.66,.32,1.08),.018);rod(metal,(-.66,.32,1.08),(-.56,.14,1.2),.018)
        C(clay,-.55,.12,1.17,.07,.07,10,.03)
    elif k==1:
        C(blue,-.73,.25,.86,.034,.22,10);C(frame,-.73,.25,.985,.022,.035,8)
        B(sun,-.62,.3,.765,.09,.09,.03)
    else:
        for i,m in enumerate((teal,cream,clay)[:r.randint(2,3)]):B(m,-.71+.01*i,.24,.768+.036*i,.17,.24,.034)
    if r.random()<.6:
        B(black,.72,-.24,.775,.16,.2,.05)
        rod(black,(.67,-.33,.815),(.67,-.15,.815),.04)
        B(blue,.74,-.2,.803,.07,.05,.008)
    else:
        C(teal,.74,-.3,.8,.036,.1,8)
        for i,m in enumerate((navy,clay,sun)):rod(m,(.74,-.3,.8),(.74+.02*(i-1),-.3+.015*(i%2),.93),.01)
    for i in range(r.randint(1,3)):B((sun,rose,mint)[i],-.42+.09*i,.36,.79,.07,.01,.07)

FURNITURE=[ # what, arguments, places (x, y, turned by)
    (bin_,(frame,),[(20.86,16.85,0),(20.86,18.4,0),(20.86,9.8,0),(20.86,11.35,0),(8.3,20.2,0),(5.6,11.6,0),(33.9,11.9,0),(30.1,17.0,0),(38.9,8.4,0)]),
    (extinguisher,(),[(18.7,.34,180),(6,27.66,0),(21.05,27.66,0),(39.66,18.6,-90),(.34,13.85,90)]),
    (wet_floor,(),[(23.9,26.75,20),(28.3,17.9,-40)]),
    (cleaner,(),[(22.6,27.3,0)]),
    (cooler,(),[(17.4,.5,180),(39.55,12.1,-90),(15.35,8.0,90)]),
    (coats,(),[(12.2,4.35,0),(6.3,22.2,0),(25.5,16.3,0)]),
    (umbrellas,(),[(12.75,4.55,0),(39.6,9.1,0)]),
    (easel,(),[(7.6,6.0,150),(13.1,11.7,-60),(18.2,14.4,60)]),
    (floor_lamp,(),[(10.75,27.2,0),(.75,9.3,0),(39.4,20.95,0),(11.9,23.6,0)]),
    (plotter,(),[(28.6,22.4,0)]),
    (parcels,(),[(27.7,18.9,90),(33.4,.6,180)]),
]
desks=[(x+t*.854,y+s*.429,180 if s>0 else 0) for y in (10.492,17.576) for x in (18.763,22.998) for s in signs for t in signs]
def furniture():
    for build,args,places in FURNITURE:
        for x,y,a in places:
            with at(x,y,a=a):build(*args)
    for i,(x,y,a) in enumerate(desks):
        with at(x,y,a=a):desk_things(i)

if __name__=='__main__':
    for section,build in [('Shell',building),('Forum',conference),('Suite',office),('Studio',studio),
                          ('Pantry and print',kitchenette),('Promenade',hall),('Furniture',furniture),('ceiling',overhead)]:
        build()
    write()
