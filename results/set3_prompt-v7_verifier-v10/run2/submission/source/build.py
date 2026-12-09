import math

import benchcad as cad
from benchcad import *
from layout import CAR, FLASK, FUNNEL, PICK, RACK, SCALE, STAGE, SHOULDER
from motion import base


RAIL='frame/2020_extrusion_400mm'; BEAKER='labware/beaker_100mL_PP_EISCO'
SERVO='actuators/FlashHobby_M45CHW'; HORN='actuators/disc_horn_25T_aluminium'
foot_x=abs(base('pourer')[0,3]); rim_radius=28.75
left_foot=base('transfer')[0,3]


def instance(name,shape,origin,up=UP):
    printed(name,shape,up);return place(name,name,transform(*origin))


def frame():
    for index,start in enumerate([-400,0]):place(f'spine{index}',RAIL,transform(start,371,10))
    for index,rail_x in enumerate([left_foot,0.,79.,foot_x]):
        place(f'runner{index}',RAIL,transform(rail_x,-39,10,90))
    for index,rail_x in enumerate([left_foot,0.,0.,79.,foot_x]):
        sign=-1 if index in [0,1,4] else 1
        origin=rail_x+sign*10
        name=f'elbow{index}';matrix=transform(origin,361,0) if sign==1 else transform(origin,361,20,rot=np.diag([-1,1,-1]))
        place(name,'frame/2020_inside_corner_bracket',matrix)
        tnut(name+'a',5,8,[origin+sign*3,349,10],[sign,0,0],3,[name],[0,1,0]);tnut(name+'b',5,8,[origin+sign*12,358,10],[0,-1,0],3,[name],[1,0,0])
    for index,xx in enumerate([-300,282]):place('clamp'+str(index),'hardware/BESSEY_CM34DR_C-clamp',transform(xx,405,0),(0,-1,0))


def feet():
    holes=[(19.635,49.782),(19.635,-49.782)]
    body=plate(-32,-68,66,68,0,6)
    xx,yy=holes[1];boss=box(xx-5.5,yy-4.1,5.8,11,5.95,2.6)
    body=subtract(unite(body,boss),*[hole(0,yy,2.75) for yy in [-61,61]],*[hole(xx,yy,1.7) for xx,yy in holes],hexagon(*holes[0],-.2,5.66,3.2),cylinder(xx,yy,-.1,3.12,6.9))
    printed('footplate',body)
    for arm in ['pourer','transfer']:
        origin=base(arm);matrix=origin.copy();matrix[2,3]=20.;name=arm+'_foot';cad.scope=name+'_unit';place(name,'footplate',matrix)
        step('arm:'+arm)
        for index,(xx,yy) in enumerate(holes):
            point=matrix@np.array([xx,yy,24.,1]);bolt=arm+'pin'+str(index)
            if index==0:nutted(bolt,3,25,point[:3],UP,21.,[name,'arm:'+arm]);
            else:
                place(bolt+'_N',keypart('hex_nut_ISO4032_M3'),transform(*point[:3]));point[2]=26.8
                screw(bolt,3,20,point[:3],[0,0,-1],bolt+'_N','nut',[name,'arm:'+arm],'driver')
        cad.scope='bench';mount(name+'_unit')
        for index,yy in enumerate([-61,61]):
            point=matrix@np.array([0,yy,6,1]);tnut(arm+'hold'+str(index),5,12,point[:3],UP,6,[name],[0,1,0])


def cassette(kind,xy):
    name=kind+'_cassette';xx,yy=xy;cad.scope=kind+'_drive'
    bearing_floor=46.6
    slab=box(-53,-53,0,106,106,4)
    corners=[box(ax,ay,3,12,12,bearing_floor-3) for ax in [-50,38] for ay in [-50,38]]
    shelf=subtract(box(-53,-53,bearing_floor-4,106,106,4),hole(0,0,40))
    lip=subtract(box(-53.5,-53.5,bearing_floor,107,107,5),box(-51.25,-51.25,bearing_floor-1,102.5,102.5,7))
    mounts=[(-34.3,-4.95),(14.3,4.95)]
    ledges=[box(ax,-10.8,4,10.2,21.6,27.3) for ax in [-40.6,10.4]]
    if kind=='carousel':tabs=[(-64,-24),(64,-24)];along=(1,0,0)
    else:tabs=[(0,-64),(0,64)];along=(0,1,0)
    flanges=[box(ax-9 if kind=='carousel' and ax<0 else min(0,ax)-9,ay-9 if kind=='stage' and ay<0 else min(0,ay)-9,0,abs(ax)+18,abs(ay)+18,4.2) for ax,ay in tabs]
    shape=unite(slab,*corners,shelf,lip,*ledges,*flanges)
    shape=subtract(shape,box(-30.2,-10.2,3.99,40.4,20.4,27.6),*[hole(ax,ay,2.75) for ax,ay in tabs],*[cylinder(ax,ay,18,1.7,14) for ax,ay in mounts],*[hexagon(ax,ay,21.1,5.68,4.2) for ax,ay in mounts],*[box(ax-3.28,ay if ay>0 else -11,21.1,6.56,11-abs(ay),4.2) for ax,ay in mounts])
    instance(name,shape,(xx,yy,20))
    place(kind+'_motor',SERVO,transform(xx,yy,24))
    for index,(ax,ay) in enumerate(mounts):nutted(kind+'ear'+str(index),3,16,[xx+ax,yy+ay,55.3],UP,10,[kind+'_motor',name],True)
    place(kind+'_horn',HORN,transform(xx-.012,yy,65.5));place(kind+'_bearing','hardware/lazy_susan_4in',transform(xx,yy,66.6));held(kind+'_bearing',name)
    cad.scope='bench';mount(kind+'_drive')
    for index,(ax,ay) in enumerate(tabs):tnut(kind+'tab'+str(index),5,10,[xx+ax,yy+ay,24.2],UP,4.2,[name],along)


def ring(ax,ay,z,outer,inner,height):return subtract(cylinder(ax,ay,z,outer,height),cylinder(ax,ay,z-1,inner,height+2))


def cup_seat(ax,ay,start,heading):
    beams=[box(-17,offset,start,34,6,9) for offset in [-24.5,18.5]];bosses=[]
    for angle in [49,131,229,311]:
        radians=math.radians(angle);bosses.append(cylinder(32.4*math.cos(radians),32.4*math.sin(radians),start,3.6,13.2))
    supports=unite(*beams,*bosses);supports.rotate(V(),V(0,0,1),heading);supports.translate(V(ax,ay,0));return supports


def rotors(kind,xy):
    xx,yy=xy
    if kind=='carousel':
        pockets=[(55,0),(-55,0),(0,55),(0,-55)]
        heading=math.degrees(math.atan2(PICK[1]-185,PICK[0]-SHOULDER['transfer'][0]));shape=unite(cylinder(0,0,6,89,6),*[cup_seat(ax,ay,12,heading+90+math.degrees(math.atan2(ay,ax))) for ax,ay in pockets],cylinder(0,0,0,16,7));name='wheel'
    else:
        radius=STAGE[1]-FLASK[1];deck=unite(cylinder(0,0,6,48,10),box(-21,-radius,6,42,radius,10),cylinder(0,0,0,24,6.5))
        deck=subtract(deck,hole(0,-radius,40));bowl=unite(cylinder(0,-radius,-48,47,5),ring(0,-radius,-43,47,43.2,10))
        outer=ring(0,-radius,-34,47,43.2,46);bridge=outer.common(box(-16,-radius+38,-35,32,14,49));shape=unite(deck,bowl,bridge)
        for ax in [-36,36]:
            socket=box(ax-10,-radius+24,-48,20,23,16);shape=subtract(unite(shape,socket),box(ax-6.4,-radius+29.6,-38,12.8,11.8,56))
        shape=subtract(shape,cylinder(0,-radius,-43,43.2,70))
        name='swing'
    points=[(sx*7/math.sqrt(2),sy*7/math.sqrt(2)) for sx in [-1,1] for sy in [-1,1]]
    seat_depth=10 if kind=='stage' else 6
    build_normal=np.array([8.,-1.,7.])/math.sqrt(114.) if kind=='stage' else UP
    shape=subtract(shape,*[hole(ax,ay,1.7) for ax,ay in points],*[cylinder(ax,ay,seat_depth,3.05,16) for ax,ay in points]);instance(name,shape,(xx,yy,70),build_normal)
    bolts=[]
    for index,(ax,ay) in enumerate(points):
        bolt=kind+'disc'+str(index);screw(bolt,3,seat_depth+2,[xx+ax,yy+ay,70+seat_depth],UP,kind+'_horn','tapped',[name]);bolts.append(bolt)
    moving=[name,kind+'_horn',*bolts]
    if kind=='stage':
        stalks=[box(ax-6,-5.5,0,12,11,145.) for ax in [-36,36]]
        roof=unite(box(-42,-5.5,144,84,11,7),box(-21,-36,144,42,36,7),cylinder(0,-35.5,144,24,7))
        radius=10+(183.0-FUNNEL[2]-33.)*41/71
        roof=subtract(roof,hole(0,-35.5,radius));instance('funnel_yoke',unite(*stalks,roof),(FLASK[0],FLASK[1]+35.5,32.),(0,1,0));held('funnel_yoke','swing','slot');moving.append('funnel_yoke')
    drive(kind,kind+'_cassette',[xx,yy,70],UP,moving)


def scale():
    xx,yy,top=SCALE;cellbase=49.3;celltop=62.;nutx=12.5
    feet=box(-22,32,0,44,48,4.2);column=box(-21,36,4,42,28,cellbase-24);saddle=box(-21,36,cellbase-20,42,27,9.2)
    shape=subtract(unite(feet,column,saddle),box(-6.55,35,cellbase-20,13.1,31,14),*[hole(0,ay,2.25) for ay in [37,74]],*[cylinder(0,ay,2.4,5.3,42) for ay in [37,74]])
    for ax in [-nutx,nutx]:
        shape=subtract(shape,cylinder(ax,51,28,1.7,15),hexagon(ax,51,31.,5.66,4),box(ax if ax>0 else -22,48.14,31,22-abs(ax),5.72,4))
    shape=unite(shape,box(-5.8,-16,18.5,5.5,64,3.5),box(-5.8,-16,21,5.5,2.65,13.8),box(-5.8,63.35,23,5.5,3,11.8),box(-5.8,57,20,5.5,9.35,3.8));shape=subtract(shape,*[cylinder(0,ay,2.4,5.3,65) for ay in [37,74]]);instance('scale_tower',shape,(xx,yy,20));
    for index,ay in enumerate([37,74]):tnut('scalefoot'+str(index),4,8,[xx,yy+ay,22.4],UP,2.4,['scale_tower'],[0,1,0])
    bar='scale_bar';place(bar,'hardware/load_cell_1kg_bar',transform(xx,yy+25,cellbase,90));held(bar,'scale_tower','slot')
    cap=subtract(box(-20,-11,0,40,22,4.9),*[hole(ax,0,1.7) for ax in [-nutx,nutx]])
    instance('scale_cap',cap,(xx,yy+51,celltop))
    for index,ax in enumerate([-nutx,nutx]):nutted('scalecap'+str(index),3,16,[xx+ax,yy+51,66.9],UP,11.9,['scale_cap','scale_tower'],True)
    toe=box(-20,-12.4,0,40,25,4.3);lands=[box(ax,-12.4,4.3,13.35,25,9.2) for ax in [-20,6.65]]
    toe=subtract(unite(toe,*lands),*[hole(ax,0,1.7) for ax in [-nutx,nutx]],*[hexagon(ax,0,-.1,5.66,6.1) for ax in [-nutx,nutx]])
    toe=unite(toe,box(18,-12.4,0,8.5,6,4),box(23,-12.4,0,4,81.5,5),box(2.1,65,0,24.6,4.1,8.5),box(2.1,63.45,4.5,3.3,3,4),box(2.1,-16.5,0,24.6,4.2,4),box(2.1,-16.5,3,3.3,3.55,5.5));instance('live_shoe',toe,(xx,yy,45));held('live_shoe',bar,'slot')
    pan=unite(box(-20,-12.4,0,40,25,10),cylinder(0,0,8,37,5),cup_seat(0,0,13,0));pan=subtract(pan,*[hole(ax,0,1.7) for ax in [-nutx,nutx]],*[cylinder(ax,0,5,3.1,24) for ax in [-nutx,nutx]])
    instance('pan',pan,(xx,yy,62))
    for index,ax in enumerate([-nutx,nutx]):nutted('liveshoe'+str(index),3,20,[xx+ax,yy,67],UP,16,['pan','live_shoe'],True)


def rack():
    root=RACK[0];centres=[(seat[0]-root[0],seat[1]-root[1]) for seat in RACK];tabs=[(-14,-32),(65,-32)]
    spine=[(-13,2),(8,-16),(173,129),(151,152)]
    slab=unite(polygon(spine,44,6),*[cylinder(ax,ay,44,33,6) for ax,ay in centres]);bottom=plate(-23,-39,74,36,0,4.2)
    supports=[box(4,0,4,18,14,41),box(36,22,4,18,14,41),polygon([(8,0),(12,-3),(164,134),(160,137)],32,13)]
    shape=unite(slab,*[cup_seat(ax,ay,50,math.degrees(math.atan2(root[1]+ay-185,root[0]+ax-300))) for ax,ay in centres],*supports,bottom,*[cylinder(ax,ay,4.1,7.4,2.3) for ax,ay in tabs]);shape=subtract(shape,*[hole(ax,ay,2.25) for ax,ay in tabs],*[cylinder(ax,ay,6.4,4.6,68) for ax,ay in tabs]);instance('rack',shape,(root[0],root[1],20))
    for index,(ax,ay) in enumerate(tabs):tnut('racktab'+str(index),4,12,[root[0]+ax,root[1]+ay,26.4],UP,6.4,['rack'],[0,1,0])


def electronics():
    xx,yy=left_foot-217.165,-8
    tray=unite(box(-3,-3,0,206,96,4),subtract(box(-3,-3,4,206,96,9),box(-.65,-.65,3,201.3,91.3,12)))
    for index,ay in enumerate([12,78]):
        tray=unite(tray,box(188,ay-7,0,38,14,4));tray=subtract(tray,hole(left_foot-xx,ay,2.25))
    instance('electronics_tray',tray,(xx,yy,20));place('controller','hardware/EL-02_electronics_box_ABS',transform(xx,yy,24));held('controller','electronics_tray')
    for index,ay in enumerate([12,78]):tnut('traytab'+str(index),4,8,[left_foot,yy+ay,24],UP,4,['electronics_tray'],[0,1,0])


def vessels():
    for name,(ax,ay) in zip(['cup1','cup2','cup3','cup4'],[(55,0),(-55,0),(0,55),(0,-55)]):place(name,BEAKER,transform(CAR[0]+ax,CAR[1]+ay,PICK[2]));held(name,'wheel',travel='removed')
    for name,seat in zip(['dev','water','soap'],RACK):place(name,BEAKER,transform(*seat));held(name,'rack',travel='removed')
    place('flask','labware/erlenmeyer_250mL_glass',transform(*FLASK));held('flask','swing',travel='removed')
    place('funnel','labware/funnel_EISCO_4in_PP',transform(*FUNNEL));held('funnel','funnel_yoke','ring','removed')


if __name__=='__main__':
    from effector import fingers,feeder
    frame();feet();cassette('carousel',CAR);rack();scale();electronics();rotors('carousel',CAR);cassette('stage',STAGE);rotors('stage',STAGE);feeder();fingers();vessels()
    from sequence import reorder
    reorder();save()
