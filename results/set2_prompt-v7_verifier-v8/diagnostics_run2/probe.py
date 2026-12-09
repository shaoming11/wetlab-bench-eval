"""Read-only replay of the exact graded assembly and isolated insertion/connectivity checks."""
import sys,json,math
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];PIPE=ROOT/'pipeline';sys.path.insert(0,str(PIPE))
from wetlab_verify import geom,schema,arm,stage1,stage2,stage3
from wetlab_verify.world import Order
D=Path(__file__).parent;SUB=ROOT/'final_evaluation_v2/run2/workspace/submission'
lib=schema.Library(PIPE/'task/library',D/'cache');sub=schema.load_submission(SUB,lib,D/'cache');arms=arm.Arms(sub);order=Order(sub,extra_ids=['arm:'+x for x in arms.names])
I=sub.instances;strap=I['sense_strap'];foot=I['scale_foot'];d=order.insert_dir['sense_strap'];before=order.before('sense_strap')[0]
res=stage2.insertion_test(strap,d,[I[x] for x in before if x in I and I[x].category!='labware']);print('INSERT',json.dumps(res));assert res['blocker']=='scale_foot' and not res['passed']
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Trsf,gp_Vec
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
# verifier uses tessellated booleans; independent exact STEP common volume for reported pose
# transform geometry with world matrices via local helper
from OCP.gp import gp_Mat,gp_XYZ

def world_shape(i,shift=np.zeros(3)):
 s=geom.read_step(SUB/'parts'/f'{i.part}.step');t=gp_Trsf();a=i.T.copy();a[:3,3]+=shift;t.SetValues(*a[:3,:4].ravel());return BRepBuilderAPI_Transform(s,t,True).Shape()
volumes={}
for off in [0,1,2,5,10]:
 c=BRepAlgoAPI_Common(world_shape(strap,-d*off),world_shape(foot)).Shape();g=GProp_GProps();BRepGProp.VolumeProperties_s(c,g);volumes[str(off)]=g.Mass()
print('EXACT_INSERT_VOLUMES',json.dumps(volumes));assert volumes['5']>500
G=stage3.build_graph(sub,arms)['G'];graph={}
for n in ['pan','sense_strap','weigh_cell','scale_foot','fixed_strap']:
 import networkx as nx
 graph[n]={'neighbors':list(G.neighbors(n)),'component':sorted(nx.node_connected_component(G,n))}
print('GRAPH',json.dumps(graph));assert 'table' not in graph['pan']['component']
# Reconstruct only necessary event timeline through target sample, preserving pre-release sample.
traj=stage1.load_traj(sub,[]);rp=stage1.Replay(sub,arms,traj);timeline=rp.timeline(.02);needed=set()
for e in sub.process['events']:
 for t in [e['t'],max(0,e['t']-.02)]:needed.add((e['step'],round(t,2)))
needed.add(('s6',5.3));needed.add(('s6',5.28))
rp.timeline=lambda dt=.02:[x for x in timeline if (x[0],round(x[1],2)) in needed and (x[0]<'s6' or x[0]=='s6' and x[1]<=5.300001)]
res=rp.run(pairs=True);print('TARGET_CLEARANCE',json.dumps({k:res[k] for k in ['min_clear','min_pair','min_at','contacts']}));print('PAIR',res['pairs'].get('pourer:moving_jaw_so101_v1 x developer'))
(D/'probe_results.json').write_text(json.dumps(dict(insertion=res if False else stage2.insertion_test(strap,d,[foot]),exact_volumes=volumes,graph=graph,clearance={k:res[k] for k in ['min_clear','min_pair','min_at','contacts']},developer_pair=res['pairs'].get('pourer:moving_jaw_so101_v1 x developer')),indent=2,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)))
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
cellshape=geom.read_step(lib.root/next(f for f in I['weigh_cell'].info['files'] if f.endswith('.step')));t=gp_Trsf();t.SetValues(*I['weigh_cell'].T[:3,:4].ravel());cellshape=BRepBuilderAPI_Transform(cellshape,t,True).Shape()
for n in ['pan','sense_strap']:
 dist=BRepExtrema_DistShapeShape(world_shape(I[n]),cellshape);dist.Perform();print('EXACT_CELL_CONTACT',n,dist.Value())
