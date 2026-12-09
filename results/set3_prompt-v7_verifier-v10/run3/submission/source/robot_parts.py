from structure import *


def arm_plates():
    for name,base_pose in bases.items():
        world_x,world_y,world_z=base_pose[:3,3]; channel=-180 if name=='transfer' else 233; points=[(channel,274),(channel,248)]
        deck=block(world_x-58,world_x+58,world_y-67,world_y+24,world_z-8,world_z-2.4)
        rib=block(min(channel-12,world_x-14),max(channel+12,world_x+14),240,318,20,world_z-2.4);deck=join(deck,rib); deck=deck.cut(block(channel-10,channel+10,292.8,394,19.9,30.35))
        nut_ids=[]; bolt_ids=[]; plate=name+'_shoe'; arm='arm:'+name; bow=name+'_foot_bridge'
        hand=-1 if name=='transfer' else 1;strap=join(block(-38,-33,-41,41,15.11,19.0),block(-34,-9,min(hand*27,hand*37),max(hand*27,hand*37),15.11,19.0),block(-34,1.3,min(hand*-41,hand*-32),max(hand*-41,hand*-32),15.11,19.0));
        for ii,(ax,ay,length) in enumerate([(-13.8647,31.75,25),(-3.398,-36.276,20)]):
            ay*=hand;wx,wy=(base_pose@np.array([ax,ay,0,1]))[:2];ident=name+'_foot_'+str(ii+1);nut=ident+'_nut';nut_top=world_z+15.6-length+2.4
            if length==20:deck=join(deck,transform(block(ax-5,ax+5,ay-1.65,ay+1.65,-3,0),base_pose))
            nut_ids.append(add(nut,'fasteners/hex_nut_ISO4032_M3',pose(wx,wy,nut_top)@rotation([1,0,0],180)));bolt_ids.append(fasten(ident,3,length,pose(wx,wy,world_z+15.6),nut,'nut',[bow,arm,plate],'pocket'));deck=deck.cut(cylinder(1.7,0,110,wx,wy)).cut(hexvoid(wx,wy,0,nut_top));strap=strap.cut(cylinder(1.7,11,20,ax,ay)).cut(cylinder(3.1,15.6,21,ax,ay))
        made(plate,screwcuts(deck,points,10),pose());made(bow,strap,base_pose);step('Load captive shoe nuts; seat arm and diagonal bridge',[plate,*nut_ids,arm,bow,*bolt_ids],name,dirs={nut:[0,0,1] for nut in nut_ids});rail_mount(plate,points,10,name)


def jaws():
    cup_frame=pose(0,0,-107);cup_frame[:3,:3]=np.array([[-np.sin(.5),0,np.cos(.5)],[0,-1,0],[np.cos(.5),0,np.sin(.5)]]); jaw_pair=[]
    def strut(first,last,radius):
        first=np.asarray(first);offset=np.asarray(last)-first;return Part.makeCylinder(radius,np.linalg.norm(offset),V(*first),V(*offset))
    for side,label in [(-1,'stationary'),(1,'hinged')]:
        name=label+'_finger'
        if side<0:
            pad=transform(join(block(18.5,49,-6.0,6.0,-53,-48),block(42,49,-6.0,6.0,-52,-10)),cup_frame);rail=strut([-31,0,-31],(cup_frame@np.array([45.5,0,-14,1]))[:3],4.6)
            hub=cylinder(12,-8,0);hub=hub.cut(cylinder(2.8,-10,1));
            for ax in [-4.95,4.95]:
                for ay in [-4.95,4.95]:hub=hub.cut(cylinder(1.7,-10,1,ax,ay))
            yoke=join(hub,block(-34,5,-8,8,-10,-6),block(-34,-24,-8,8,-35,-6),block(-34,27,-23,-19.65,-36,-7),block(-34,-20,-23,4,-35,-28),block(-16,27,-23,-8,-41,-36),block(-16,27,-23,-19.65,-41,-35));solid=join(yoke,rail,pad);link_transform=np.eye(4)
        else:
            pad=transform(block(16,46,-7.5,7.5,26,32),cup_frame);rail=strut([32.7,0,-40],(cup_frame@np.array([42,0,29.5,1]))[:3],4.2)
            hinge=pose(20.2,18.8,-23.4)@rotation([1,0,0],90);hub=ring(10,2,0,4.7)
            for ax in [-4.95,4.95]:
                for ay in [-4.95,4.95]:hub=hub.cut(cylinder(1.7,-1,6,ax,ay))
            hub=transform(hub,hinge@pose(z=-5.4));yoke=join(hub,block(19,34,19.5,24.2,-35,-26),block(30.5,35,-5,24.2,-45,-30));solid=join(yoke,rail,pad);link_transform=np.linalg.inv(hinge)
        part(name,solid,up=(0,1,0),fill=100);jaw_pair.append(dict(part=name,link='gripper' if side<0 else 'moving_jaw',transform=link_transform.round(9).tolist()))
    for name,base in bases.items():arms[name]=dict(base_transform=base.tolist(),jaws=jaw_pair)
