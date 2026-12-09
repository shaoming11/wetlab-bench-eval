exec(open(__file__.replace('driver_depth_probe.py','nut_probe.py')).read().split('results=[]')[0])
records=[]
for sid in ['feed_ear_0','feed_ear_1']:
 sg=joints.screw_geo(I[sid]);nut=I[rows[sid]['receiver']];key,tool=access.driver_for(lib,float(nut.info['across_flats']));keyshape=shape(LIB/tool['files'][0]);p,z,lo,hi=joints.receiver_axis(nut);a,b=p+lo*z,p+hi*z;face=a if (a-sg['seat'])@sg['dir']<(b-sg['seat'])@sg['dir'] else b
 samples=[]
 for pull in [.3,.5,1.,1.5,2.,2.5,3.,3.5,3.9]:
  pose=geom.frame_from_z(face+sg['dir']*pull,sg['dir']);worldtool=tf(keyshape,pose);samples.append(dict(pull_mm=pull,nominal_nut_body_covered_mm=max(0,hi-lo-pull),overlap_mm3={bid:common(worldtool,world(bid)) for bid in ['feeder_shell','feed_screw']}))
 records.append(dict(screw=sid,samples=samples))
(OUT/'driver_depth_probe.json').write_text(json.dumps(records,indent=2)+'\n');print(json.dumps(records,indent=2))
