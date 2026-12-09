exec(open(__file__.replace('nut_rotation_probe.py','nut_probe.py')).read().split('results=[]')[0])
records=[]
for sid in ['feed_ear_0','feed_ear_1']:
 nut=I[rows[sid]['receiver']];others=[o for o in obs(sid) if o.id not in (nut.id,sid) and getattr(o,'category','')!='screw'];p,z,lo,hi=joints.receiver_axis(nut);near=[o for o in others if geom.aabb_gap(o.bounds,nut.bounds)<=1]
 samples=[]
 for angle in np.arange(0,361,15):
  T=geom.translation(p)@geom.rot_axis(z,math.radians(angle))@geom.translation(-p);m=geom.transformed(nut.mesh,T);obj=geom.fcl_obj(geom.fcl_bvh(m));measure=[]
  for o in near:
   if o.id not in I:continue
   distance=float(geom.fcl_distance(obj,o.obj)[0]);v=common(tf(world(nut.id),T),world(o.id));measure.append(dict(part=o.id,gap_mm=distance,exact_step_common_mm3=v))
  samples.append(dict(rotation_deg=float(angle),parts=measure))
 records.append(dict(screw=sid,near=[o.id for o in near],angles=samples,max_exact_overlap_mm3=max(v['exact_step_common_mm3'] for t in samples for v in t['parts'])))
assert all(abs(r['max_exact_overlap_mm3'])<1e-8 for r in records)
(OUT/'nut_rotation_probe.json').write_text(json.dumps(records,indent=2)+'\n');print(json.dumps(records,indent=2))
