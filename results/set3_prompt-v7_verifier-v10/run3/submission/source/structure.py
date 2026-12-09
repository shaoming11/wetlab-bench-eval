from cadbase import *
from layout import bases,scale,rack,carousel,stage,fill,funnel_z,pick,near_direction


def hexvoid(x,y,z,height,flats=5.65):
    radius=flats/np.sqrt(3); angles=np.arange(6)*np.pi/3
    return prism([(x+radius*np.cos(a),y+radius*np.sin(a)) for a in angles],z,z+height)


def fork_seat(x,y,base_z,bearings):
    fence=join(ring(33,28.65,0,15.2),ring(30,24,0,12))
    for degrees in bearings:fence=fence.cut(transform(block(0,38,-15,15,-1,19),pose(yaw=degrees)))
    return [transform(solid,pose(x,y,base_z)) for solid in fence.Solids]+[cylinder(9,base_z,base_z+12,x,y)]


def approach_angle(arm,station):
    direction=near_direction(arm,station);return np.degrees(np.arctan2(direction[1],direction[0]))


def rail_mount(ident,points,length,scope=None):
    nuts,screws=rail_bolts(ident,points,length)
    step('Seat channel nuts for '+ident,nuts,dirs={nut:[0,-1,0] for nut in nuts})
    step('Install '+ident+' and torque rail screws',screws if scope else [ident,*screws],mount=scope)


def frame():
    for label,x in [('left',-180),('spine',0),('right',233)]:
        rail=label+'_rail'; clamp=label+'_clamp'
        add(rail,'frame/2020_extrusion_400mm',pose(x,-19,10,90));add(clamp,'hardware/BESSEY_CM34DR_C-clamp',pose(x,345.1,0));step('Land '+rail,[rail]);step('Engage rear edge clamp',[clamp],dirs={clamp:[0,-1,0]})


def turn_drive(name,centre,servo_z,rail_points,rail_x):
    cx,cy=centre[:2]; base=name+'_stand'; servo=name+'_servo'; horn=name+'_horn'; bearing=name+'_race'
    turn=name=='carousel'; rotor='turntable' if turn else 'swing_plate'; origin=pose(cx,cy,0); h=servo_z
    bearing_floor=h+41.3; deck=bearing_floor+9.4
    housing=block(-54,54,-54,54,h,bearing_floor).cut(block(-39,20,-12,12,h-1,bearing_floor+1))
    housing=housing.cut(cylinder(34,h+32,bearing_floor+1)); housing=housing.cut(block(-44,25,-17,17,h+27.3,bearing_floor+1))
    for ex in [-34.3,14.3]:
        for ey in [-4.95,4.95]:
            ledge=block(ex-7,ex+7,ey-7,ey+7,h+19.3,h+27.3);ledge=ledge.cut(hexvoid(ex,ey,h+19.2,4.1)).cut(cylinder(1.75,h+19,h+28,ex,ey));housing=join(housing,ledge)
    housing=housing.cut(block(-30.4,10.4,-10.35,10.35,h-.2,h+40.7));housing=join(housing,block(-40,21,-15,15,h-4,h+.1))
    for ex in [-1,1]:
        for ey in [-1,1]:
            housing=join(housing,block(min(ex*50.99,ex*54),max(ex*50.99,ex*54),ey*44-5,ey*44+5,bearing_floor-.1,bearing_floor+1.8),block(ex*44-5,ex*44+5,min(ey*50.99,ey*54),max(ey*50.99,ey*54),bearing_floor-.1,bearing_floor+1.8))
    lx=rail_x-cx; ly=[p[1]-cy for p in rail_points]; basefoot=block(min(-5,lx-11),max(5,lx+11),min(-10,min(ly)-7),max(10,max(ly)+7),20,29)
    housing=join(housing,basefoot).cut(block(lx-10.15,lx+10.15,-19-cy,410-cy,-1,20))
    housing=housing.cut(block(-38,18,-11,11,h,h+19.3)).cut(block(-30.4,10.4,-10.35,10.35,h,h+40.7));housing=screwcuts(housing,rail_points,8,(cx,cy,0))
    for ex,ey in [(-34.3,-4.95),(14.3,4.95)]:
        housing=housing.cut(hexvoid(ex,ey,h+19.2,4.1)).cut(cylinder(1.75,h+18,h+33,ex,ey));xmin,xmax=(-55,ex) if ex<0 else (ex,55);housing=housing.cut(block(xmin,xmax,ey-2.82,ey+2.82,h+19.16,h+23.3))
    made(base,housing,origin);step('Prepare '+name+' stationary carrier',[base],name)
    add(servo,'actuators/FlashHobby_M45CHW',pose(cx,cy,h));locate(servo,base,transport='restrained'); nuts=[]; screws=[]
    for ii,(ex,ey) in enumerate([(-34.3,-4.95),(14.3,4.95)]):
        ident=f'{name}_ear_{ii+1}'; nut=ident+'_lock';nuts.append(add(nut,'fasteners/nyloc_nut_DIN985_M3',pose(cx+ex,cy+ey,h+23.3)@rotation([1,0,0],180)));screws.append(fasten(ident,3,12,pose(cx+ex,cy+ey,h+31.3),nut,'nyloc',[servo,base],'pocket'))
    step('Slide captive nuts into side galleries, drop in servo and clamp ears',nuts+[servo]+screws,name,dirs={nuts[0]:[1,0,0],nuts[1]:[-1,0,0]})
    rail_mount(base,rail_points,8,name)
    add(bearing,'hardware/lazy_susan_4in',pose(cx,cy,bearing_floor));locate(bearing,base,'pocket','restrained')
    add(horn,'actuators/disc_horn_25T_aluminium',pose(cx,cy,h+41.5));step('Seat bearing and splined hub',[bearing,horn])
    rotor_solid=cylinder(88 if turn else 52,deck,deck+6)
    rotor_solid=join(rotor_solid,cylinder(14,h+46,deck+.1));holes=[]
    for ex in [-4.949747,4.949747]:
        for ey in [-4.949747,4.949747]:
            rotor_solid=rotor_solid.cut(cylinder(1.7,h+45,deck+8,ex,ey)).cut(cylinder(3.15,h+56,deck+8,ex,ey));holes.append((ex,ey))
    if turn:
        for ex,ey in [(54,0),(0,54),(-54,0),(0,-54)]:rotor_solid=join(rotor_solid,*fork_seat(ex,ey,deck+6,[approach_angle('transfer',pick)-90+np.degrees(np.arctan2(ey,ex))]))
    else:
        rotor_solid=join(rotor_solid,block(-43,43,0,70,deck,deck+6),cylinder(49,deck,deck+6,0,70),ring(48.2,43.10,deck+6,deck+19,0,70));
        for ex in [-58,58]:
            rotor_solid=join(rotor_solid,block(ex-10,ex+10,52,88,deck,deck+15),block(min(0,ex),max(0,ex),53,87,deck,deck+6));rotor_solid=rotor_solid.cut(block(ex-6.3,ex+6.3,58.7,81.3,deck+5,deck+16))
    for ex,ey in holes:rotor_solid=rotor_solid.cut(cylinder(1.7,h+45,deck+8,ex,ey)).cut(cylinder(3.15,h+56,deck+8,ex,ey))
    made(rotor,rotor_solid,origin);drive_screws=[fasten(name+'_hub_'+str(i+1),3,12,pose(cx+ex,cy+ey,h+56),horn,'tapped',[rotor]) for i,(ex,ey) in enumerate(holes)]
    step('Couple '+rotor+' to the output disc',[rotor,*drive_screws]);
    register_drive(name,base,[rotor,horn,*drive_screws],(cx,cy,deck))


def labware():
    for ident,(dx,dy) in [('P1',(54,0)),('P2',(-54,0)),('reserve_A',(0,54)),('reserve_B',(0,-54))]:
        add(ident,'labware/beaker_100mL_PP_EISCO',pose(carousel[0]+dx,carousel[1]+dy,pick[2]));locate(ident,'turntable');step('Seat '+ident,[ident])
    add('flask','labware/erlenmeyer_250mL_glass',pose(*fill));locate('flask','swing_plate','ring');step('Lower flask into swing collar',['flask'])
    top=funnel_z-104+60; frame=ring(35,25.61,top-7,top,0,70)
    for ex in [-58,58]:
        frame=join(frame,block(min(ex,0),max(ex,0),62,78,top-7,top).cut(cylinder(25.61,top-8,top+1,0,70)),block(ex-8,ex+8,55,85,73,top),block(ex-6,ex+6,59,81,63,74));
    made('funnel_bridge',frame,pose(*stage),up=(0,1,0));locate('funnel_bridge','swing_plate','slot','removed');mechanisms['stage']['moving'].append('funnel_bridge');step('Lower fork into keyed stage sockets',['funnel_bridge'])
    add('funnel','labware/funnel_EISCO_4in_PP',pose(fill[0],fill[1],funnel_z-104));locate('funnel','funnel_bridge','ring');step('Seat funnel on bridge annulus',['funnel'])


def rack_and_box():
    points=[(233,5),(233,127)]; origin=pose(233,70,0); shape=block(-84,153,-83,69,28,35)
    for _,wy in points:shape=join(shape,block(-10,10,wy-70-7,wy-70+7,20,29))
    for point in rack:shape=join(shape,*fork_seat(point[0]-233,point[1]-70,35,[approach_angle('pourer',point)]))
    made('rack',screwcuts(shape,points,8,(233,70,0)),origin);rail_mount('rack',points,8)
    for ident,xyz in zip(['developer','soap_dye','warm_water'],rack):
        add(ident,'labware/beaker_100mL_PP_EISCO',pose(*xyz));locate(ident,'rack');step('Seat '+ident,[ident])
    points=[(0,223),(0,278)];support=join(block(-50,50,-5,205,32.5,38),block(-50,50,-5,205,38,49).cut(block(-45.5,45.5,-.5,200.5,37,50)),block(-10,10,-4,71,20,33),block(-47,-41,-4,205,22,33),block(41,47,-4,205,22,33))
    made('box_cradle',screwcuts(support,points,12,(0,213,0)),pose(0,213,0));rail_mount('box_cradle',points,12)
    add('controller','hardware/EL-02_electronics_box_ABS',pose(45,213,38,90));locate('controller','box_cradle','pocket','removed');step('Lower electronics enclosure',['controller'])


def scale_mount():
    x,y,_=scale; points=[(0,77),(0,156)]; tol=.15; h=44; centre=-25
    foot=join(block(-62,10,-44,49,20,26),block(-64,-39,-12,12,25,h));foot=join(foot,block(-64,-39,-11,11,h,h+12.7).cut(block(-63,0,-6.35-tol,6.35+tol,h-.1,h+13)))
    foot=join(foot,block(-64,-62.65,-11,11,h,h+12.7),block(-61,17,-4,4,32,37),block(13.1,17,-2,2,36,53),block(-54,-42,-17,17,38,h+12.7).cut(block(-55,-41,-6.5,6.5,h,h+14))).cut(block(-65,-62.58,-4.3,4.3,50,h+14))
    strap=block(-54,-42,-17,17,h+12.7,h+16.7);nuts=[];screws=[]
    for index,side in enumerate([-1,1]):
        by=side*12;nut_top=h+16.7-16+4;foot=foot.cut(cylinder(1.7,37,h+13,-48,by)).cut(hexvoid(-48,by,37,nut_top-37)).cut(block(-64.5,-48,by-2.82,by+2.82,nut_top-4.2,nut_top));strap=strap.cut(cylinder(1.7,h+12,h+18,-48,by));ident='scale_lock_'+str(index+1);nut=ident+'_nut';nuts.append(add(nut,'fasteners/nyloc_nut_DIN985_M3',pose(x-48,y+by,nut_top)@rotation([1,0,0],180)));screws.append(fasten(ident,3,16,pose(x-48,y+by,h+16.7),nut,'nyloc',['scale_strap','scale_base'],'pocket'))
    made('scale_base',screwcuts(foot,points,8,(x,y,0)),pose(x,y));made('scale_strap',strap,pose(x,y));rail_mount('scale_base',points,8)
    add('load_cell','hardware/load_cell_1kg_bar',pose(x+centre,y,h));locate('load_cell','scale_base','slot','removed');step('Seat fixed end of bar in saddle',['load_cell'])
    step('Clamp the dead end of the load cell',nuts+['scale_strap']+screws,dirs={nut:[1,0,0] for nut in nuts})
    pan=join(cylinder(33,h+16,h+20.7),*fork_seat(0,0,h+20.7,[approach_angle(arm,scale) for arm in bases]),block(-10,14,-11,11,h+12.7,h+16.1),block(-10,14,-11,-6.5,h+1,h+13),block(-10,14,6.5,11,h+1,h+13),block(12.65,14,-11,11,h+1,h+13),block(-66,-20,-3.5,3.5,63.8,69),block(-66,-62.9,-3.5,3.5,51,65)).cut(block(12.6,18,-3.7,3.7,40,54.8)); made('pan',pan,pose(x,y));locate('pan','load_cell','slot','removed');step('Fit pan only over live end of beam',['pan'])
