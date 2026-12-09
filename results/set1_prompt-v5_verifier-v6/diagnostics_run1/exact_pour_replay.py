exec(open(__file__.replace('exact_pour_replay.py','setup.py')).read())
# Run the real replay state machine. Disable collision work only, preserving pour computation and lands_on.
rp.pieces={a:[] for a in arms.names}
rp.lo0[:]=1e12;rp.hi0[:]=1e12+1
origtime=rp.timeline;origmeasure=rp.pour_measure;rows=[]
def timeline(dt):
 for s,t,q in origtime(dt):
  rp.current=(s,t)
  yield s,t,q
def measure(oid,delta,target):
 mrg,tilt=origmeasure(oid,delta,target)
 if tilt<=80+1e-9:
  rows.append(dict(step=rp.current[0],t=rp.current[1],object=oid,target=target,margin=mrg,tilt=tilt))
 return mrg,tilt
rp.timeline=timeline;rp.pour_measure=measure
out=rp.run(clearance=False,dt=.02)
result=dict(pours=out['pour'],negative_samples=[r for r in rows if r['margin']<0],per_pour=[dict(step=s,object=o,first=next(r for r in rows if r['step']==s and r['object']==o),worst=min((r for r in rows if r['step']==s and r['object']==o),key=lambda r:r['margin']),after_1degree_min=min(r['margin'] for r in rows if r['step']==s and r['object']==o and r['tilt']>=1)) for s,o in [('s3','developer'),('s4','P1'),('s6','warm_water'),('s7','P2')]])
print(json.dumps(result,indent=2,default=float));(Path(__file__).parent/'exact_pour_replay.json').write_text(json.dumps(result,indent=2,default=float))
