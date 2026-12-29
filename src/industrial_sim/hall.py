"""Architectural kit, safety markings, mobile carts and storage."""
from math import pi
from .builder import Builder

def hall(root,cfg,quality):
    w,d,h=cfg['size']
    x,y=w/2,d/2
    s=Builder(root,'R01',quality=quality)
    s.box((0,0,-.08),(w,d,.16),'concrete','floor',collide=True,friction=[.84,.004,.0001])
    for i in range(-int(x)+1,int(x),3):
        s.box((i,0,.00012),(.004,d,.00022),'steel',detail=2)
    for j in range(-int(y)+1,int(y),3):
        s.box((0,j,.00012),(w,.004,.00022),'steel',detail=2)
    for side in (-1,1):
        s.box((side*(cfg['aisle']/2+.033),0,.00044),(.065,d,.0004),'yellow')
        for sign in (-1,1):
            s.box((side*(x+1.24)/2,sign*1.48,.00044),(x-1.24,.047,.0004),'yellow')
    for j in [-5,0,4.9]:
        s.box((0,j,.00051),(.085,.51,.0005),'white')
        for a in [-1,1]:
            s.box((a*.113,j+.185,.00051),(.075,.335,.0005),'white',euler=(0,0,a*.81))
    for sign in [-1,1]:
        a=sign*x
        for z,dz in [(.48,.96),(1.69,1.46),(h-.36,.72)]:
            s.box((a,0,z),(.12,d,dz),'grey' if z<1 else 'ivory',collide=True)
        s.box((a,0,(h+1.7)/2),(.035,d,h-3.14),'pane',collide=True)
        for z in [2.43,3.20,4,h-.72]:
            s.box((a-sign*.06,0,z),(.11,d,.055),'steel')
        for j in range(-int(y),int(y)+1):
            s.box((a-sign*.06,j,3.56),(.086,.052,2.34),'steel')
            s.box((a-sign*.061,j,1.63),(.045,.012,1.39),'silver',detail=2)
        for j in [-6,-2,2,6]:
            s.box((a-sign*.17,j,h/2),(.24,.22,h),'steel',collide=True)
            s.box((a-sign*.17,j,.13),(.32,.32,.26),'dark',collide=True)
            for k in range(4):
                s.box((a-sign*.17,j,.36+.19*k),(.26,.23,.093),'yellow',detail=2)
        b=sign*y
        s.box((0,b,h/2),(w,.14,h),'ivory',collide=True)
        s.box((0,b-sign*.077,.43),(w,.03,.86),'grey')
        for i in range(-int(x),int(x)):
            s.box((i,b-sign*.08,h/2),(.019,.018,h),'silver',detail=2)
        s.box((0,b-sign*.11,1.92),(3.4,.06,3.84),'steel')
        for j in range(35):
            s.box((0,b-sign*.144,.12+j*.107),(3.38,.02,.012),'grey',detail=2)
        for i in (-1.81,1.81):
            s.box((i,b-sign*.12,1.99),(.17,.23,3.98),'dark')
            s.cyl((i,b-sign*.54,.5),.067,1,'yellow',collide=True)
            s.cyl((i,b-sign*.54,.78),.069,.13,'black')
            s.cyl((i,b-sign*.54,.025),.117,.05,'steel')
        s.box((0,b-sign*.13,3.98),(3.86,.36,.29),'silver')
        s.box((4.7,b-sign*.13,1.12),(1.1,.12,2.24),'steel')
        s.box((4.7,b-sign*.201,1.58),(.68,.025,.6),'pane')
        s.box((4.7,b-sign*.19,2.49),(.6,.05,.22),'green')
        s.label('EXIT',(4.7,b-sign*.218,2.49),.43,.14,'white',0 if sign>0 else pi)
        s.cyl((3.37,b-sign*.21,.56),.096,.7,'red')
        s.cyl((3.37,b-sign*.21,.945),.035,.09,'steel')
        s.box((3.37,b-sign*.21,1.02),(.18,.045,.045),'black')
        s.rod((3.36,b-sign*.21,.97),(3.2,b-sign*.29,.53),.013,'rubber')
    roof=Builder(root,'ROOF',quality=quality)
    roof.box((0,0,h+.045),(w,d,.09),'grey')
    for j in range(-6,7,3):
        for dz in [.15,.52]:
            roof.box((0,j,h-dz),(w,.16,.066),'steel')
        for i in range(-8,9):
            roof.rod((i-.5,j,h-.15),(i,j,h-.52),.026,'silver',detail=2)
            roof.rod((i+.5,j,h-.15),(i,j,h-.52),.026,'silver',detail=2)
        roof.rod((-x,j+.28,h-.65),(x,j+.28,h-.65),.043,'red')
    for i in [-7.2,-3.65,0,3.65,7.2]:
        roof.box((i,0,h-.06),(.09,d,.12),'silver')
        roof.rod((i+.59,-y,h-.72),(i+.59,y,h-.72),.028,'red')
        roof.box((i-.51,0,h-.65),(.24,d,.075),'steel')
        if abs(i)>3:
            roof.rod((i-.91,-y,h-.86),(i-.91,y,h-.86),.165,'silver')
        for j in [-5,-2.5,0,2.5,5]:
            for k in [-.61,.61]:
                roof.rod((i,j+k,h-.11),(i,j+k,h-1.06),.009,'steel')
            roof.box((i,j,h-1.03),(.36,1.64,.085),'white')
            roof.box((i,j,h-1.083),(.295,1.58,.026),'led')
            roof.rod((i-.51,j,h-.059),(i-.51,j,h-.61),.015,'steel')
            if abs(i)>3:
                roof.rod((i-.91,j,h-.1),(i-.91,j,h-.7),.013,'dark')
                roof.cyl((i-.91,j,h-.86),.172,.03,'steel',euler=(pi/2,0,0),detail=2)
    for g in roof.node.iter('geom'): g.set('group','4')

def dock(s,xy,yaw):
    t=s.body('dock',[*xy,0],yaw)
    for i in [-1,1]:
        for j in [-1,1]:
            t.box((.398*i,.315*j,.001),(.22,.026,.00045),'white')
            t.box((.49*i,.237*j,.001),(.035,.18,.00045),'white')

def tote(s,x,y,z,mat='blue',w=.54,d=.38,h=.245,divided=False):
    """Five physical panels keep the internal volume usable."""
    s.box((x,y,z+.009),(w,d,.018),mat,collide=True)
    for a in (-1,1):
        s.box((x+a*(w-.014)/2,y,z+h/2),(.014,d,h),mat,collide=True)
        s.box((x,y+a*(d-.014)/2,z+h/2),(w-.028,.014,h),mat,collide=True)
        s.box((x+a*w/2,y,z+h-.013),(.034,d+.04,.028),mat)
        s.box((x,y+a*d/2,z+h-.013),(w+.04,.032,.028),mat)
        s.box((x,y+a*(d/2+.007),z+h-.052),(.123,.022,.035),'dark',detail=2)
        s.box((x,y+a*(d/2+.021),z+h-.031),(.153,.013,.023),mat,detail=2)
        for u in (-.435,-.27,.27,.435):
            s.box((x+u*w,y+a*d/2,z+h*.50),(.011,.023,h*.91),mat,detail=2)
    if divided:
        for offset in [-w/6,w/6]:
            s.box((x+offset,y,z+h/2),(.009,d-.028,h*.87),mat,collide=True)
        s.box((x,y,z+h/2),(w-.028,.01,h*.87),mat,collide=True)

def rack(s,seed):
    for i in (-1,1):
        for j in (-1,1):
            x,y=i*1.305,j*.43
            s.box((x,y,1.52),(.08,.08,3.04),'blue',collide=True)
            s.box((x,y,.026),(.15,.14,.052),'steel')
            for k in range(19):
                s.box((x,y-.041,.16+k*.15),(.019,.004,.047),'dark',detail=2)
        for k in range(4):
            s.rod((i*1.31,-.43*(-1)**k,.12+k*.69),(i*1.31,.43*(-1)**k,.81+k*.69),.025,'steel')
    for n in range(4):
        h=.18+.73*n
        s.box((0,0,h-.042),(2.55,.82,.084),'steel',collide=True)
        for j in [-1,1]:
            s.box((0,j*.429,h-.05),(2.58,.07,.106),'orange',collide=True)
        s.box((0,-.471,h-.05),(.30,.012,.083),'white')
        s.label(f'{s.id}-{n+1}',(0,-.478,h-.05),.259,.058)
        for j in (-1,1):
            x=j*.625
            kind=['wood','wood','blue','silver'][n]
            for k in [-.48,0,.48]:
                s.box((x+k,0,h+.043),(.115,.74,.086),kind,collide=True)
            s.box((x,0,h+.101),(1.16,.758,.03),kind,collide=True)
            for k in [-1,1]:
                u=x+k*.277
                if (n+seed+j)%3==0:
                    s.box((u,0,h+.293),(.49,.56,.354),'paper',collide=True)
                    s.box((u,-.282,h+.293),(.049,.004,.354),'wood',detail=2)
                    s.box((u+.12,-.285,h+.32),(.139,.005,.085),'white',detail=2)
                else:
                    tote(s,u,-.07,h+.116,'blue' if j==1 or n%2 else 'grey',.49,.46,.31)
def reject(s):
    s.box((0,0,.663),(1.5,.8,.074),'silver','platform',collide=True)
    for i in [-1,1]:
        for j in [-1,1]:s.box((.69*i,.345*j,.314),(.062,.062,.628),'steel',collide=True)
    tote(s,-.35,0,.70,'blue',.61,.52,.12,True)
    tote(s,.35,0,.70,'red',.6,.52,.29)
    s.box((0,-.411,.667),(.29,.02,.10),'white')
    s.label("E02",(0,-.423,.667),.19,.071)
def cart(s):
    for i in [-1,1]:
        for j in [-1,1]:
            s.cyl((i*.51,j*.26,.069),.069,.041,'rubber',collide=True,euler=(pi/2,0,0))
            s.box((i*.51,j*.26,.508),(.045,.042,.792),'silver',collide=True)
    for z in [.18,.86]:s.box((0,0,z),(1.14,.67,.052),'steel',collide=True)
    s.rod((-.51,-.26,.88),(-.51,-.26,1.089),.019,'silver')
    s.rod((-.51,.26,.88),(-.51,.26,1.089),.019,'silver')
    s.rod((-.51,-.26,1.089),(-.51,.26,1.089),.019,'rubber')
    tote(s,0,0,.886,'blue',.83,.48,.19,True)
    tote(s,0,0,.206,'grey',.83,.48,.26)
