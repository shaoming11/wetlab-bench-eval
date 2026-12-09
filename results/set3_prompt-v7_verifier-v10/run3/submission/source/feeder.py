from structure import *


def flight():
    pitch=21; active_length=64; z0=4.; core=6.6; radius=13.4
    helix=Part.makeHelix(pitch,active_length,core)
    vertices=[V(core-.65,0,-2.25),V(radius,0,-1.35),V(radius,0,1.35),V(core-.65,0,2.25)]
    profile=Part.Wire(Part.makePolygon(vertices+vertices[:1]).Edges)
    blade=Part.Wire(helix.Edges).makePipeShell([profile],True,True);blade.translate(V(0,0,z0))
    shaft=join(cylinder(core,-13,active_length+8),blade,hexvoid(0,0,-14,12,21.5)); return shaft


def auger_drive():
    origin=pose(-432,42,186); along=rotation([0,1,0],90); drive_pose=origin@along
    points=[(-180,145),(-180,183)];foot=join(block(-389,-168,133,193,4,15),block(-389,-358,16,149,4,15),block(-389,-354,14,70,14,161),block(-390,-350,12,72,158,164),block(-191,-169,133,193,14,27))
    foot=join(foot,block(-391,-152,130,194,0,39),block(-391,-352,15,151,0,47),block(-391,-355,37,68,40,153))
    foot=foot.cut(block(-190.3,-169.7,-20,390,-2,20));
    for wx in [-383,-357]:foot=foot.cut(block(wx-4.25,wx+4.25,22.75,61.25,153.5,165));
    made('feeder_pedestal',screwcuts(foot,points,20),pose(),up=(0,1,0));rail_mount('feeder_pedestal',points,20)
    shell=block(74,146,-20,20,-18,18)
    shell=shell.cut(transform(cylinder(14.1,54.9,147),along)).cut(block(77,115,-10,10,0,30)).cut(block(131,145,-10,10,-30,1))
    def funnel_shell(width,depth,outset):
        sections=[]
        for z,stretch in [(10,0),(61,22)]:
            cx=96;lx=width/2+stretch+outset;ly=depth/2+stretch+outset;points=[V(cx-lx,-ly,z),V(cx+lx,-ly,z),V(cx+lx,ly,z),V(cx-lx,ly,z)];sections.append(Part.Wire(Part.makePolygon(points+points[:1]).Edges))
        return Part.makeLoft(sections,True)
    throat=funnel_shell(36,18,3).cut(funnel_shell(36,18,0)); shell=join(shell,throat)
    shell=shell.cut(block(78,114,-9,9,0,61)); shell=join(shell,block(128,147,-13,13,-24,-15).cut(block(130,145,-10,10,-25,-14)))
    shell=join(shell,block(-4,81,-23,23,-22,-19),block(73,83,-23,23,-21,-16),block(-4,42,-21,21,-20,-10),block(-4,0,-16,16,-11,19),block(40.6,43,-15,15,-11,-7))
    for side in [-1,1]:
        shell=join(shell,block(-4,42,side*15.7-5.5,side*15.7+5.5,-16,9),block(3,19,side*17-5,side*17+5,-13,29.98));
        shell=shell.cut(cylinder(1.75,18.7,34,11,side*17)).cut(hexvoid(11,side*17,18.9,4.1)).cut(block(-5,11,side*17-2.82,side*17+2.82,18.85,23))
    shell=shell.cut(block(27.15,31.45,-9.65,9.65,-18,32));
    for off in [49,75]:shell=join(shell,block(off-4,off+4,-19,19,-32,-20.5))
    for side in [-1,1]:
        shell=join(shell,block(137.5,146,side*20-6,side*20+6,-9,9));through=transform(cylinder(1.75,137,147,0,side*21),along);gallery=transform(hexvoid(0,side*21,137.4,4.6),along);shell=shell.cut(through).cut(gallery)
    made('feeder_body',shell,origin,up=(0,1,0));step('Present empty feeder housing',['feeder_body'],'feeder')
    add('feeder_servo','actuators/Feetech_FB5311M-360',drive_pose);locate('feeder_servo','feeder_body','slot','restrained')
    add('feeder_horn','actuators/disc_horn_25T_aluminium',drive_pose@pose(z=41.5));
    boss=join(cylinder(18,46,52),cylinder(18,52,66.5).cut(hexvoid(0,0,51.9,23,22)))
    screws=[]
    for ii,(ex,ey) in enumerate([(v,w) for v in (-4.949747,4.949747) for w in (-4.949747,4.949747)]):
        boss=boss.cut(cylinder(1.7,45,53,ex,ey));screws.append(fasten('auger_disc_'+str(ii+1),3,8,drive_pose@pose(ex,ey,52),'feeder_horn','tapped',['feed_coupling']))
    made('feed_coupling',boss,drive_pose);step('Bolt empty female socket to disc',['feeder_horn','feed_coupling',*screws],'feed_head',dirs={ident:[-1,0,0] for ident in ['feeder_horn','feed_coupling',*screws]});step('Align spline and drop in gearmotor',['feeder_servo'],'feed_motor',mount='feed_head',dirs={'feeder_servo':[1,0,0]});step('Lower motor and hub into open saddle',scope='feeder',mount='feed_motor')
    strap=block(4,18,-22,22,30,35);nuts=[];bolts=[]
    for index,side in enumerate([-1,1]):
        ident='feeder_ear_'+str(index+1);nut=ident+'_lock';strap=strap.cut(cylinder(1.7,29,36,11,side*17));nuts.append(add(nut,'fasteners/nyloc_nut_DIN985_M3',origin@pose(11,side*17,23)@rotation([1,0,0],180)));bolts.append(fasten(ident,3,16,origin@pose(11,side*17,35),nut,'nyloc',['feeder_strap','feeder_body'],'pocket'))
    made('feeder_strap',strap,origin);step('Slide locknuts into galleries and fasten bridge',nuts+['feeder_strap']+bolts,'feeder',dirs={nut:[1,0,0] for nut in nuts})
    made('feed_screw',flight(),drive_pose@pose(z=70),up=(1,0,0),fill=100);step('Engage hex on feed screw',['feed_screw'],'feeder',dirs={'feed_screw':[-1,0,0]});cap=join(block(146,150,-26,26,-8,8),transform(cylinder(8,142.7,146.1),along));nuts=[];bolts=[]
    for index,side in enumerate([-1,1]):
        ident='nose_bolt_'+str(index+1);nut=ident+'_nut';cap=cap.cut(transform(cylinder(1.75,145,151,0,side*21),along));nuts.append(add(nut,'fasteners/hex_nut_ISO4032_M3',drive_pose@pose(0,side*21,142)@rotation([1,0,0],180)));bolts.append(fasten(ident,3,12,drive_pose@pose(0,side*21,150),nut,'nut',['feed_cap','feeder_body'],'pocket'))
    made('feed_cap',cap,origin);step('Fit thrust stop after inserting rotor',nuts+['feed_cap']+bolts,'feeder',dirs={**{nut:[1,0,0] for nut in nuts},**{ident:[-1,0,0] for ident in ['feed_cap',*bolts]}});locate('feeder_body','feeder_pedestal','slot','removed');step('Dock feeder in twin mortises',mount='feeder')
    register_drive('auger','feeder_body',['feed_screw','feed_coupling','feeder_horn',*screws],origin[:3,3],(1,0,0))
