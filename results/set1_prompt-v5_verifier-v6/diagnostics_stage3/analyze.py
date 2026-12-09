"""Read-only diagnostic probes; in-memory variants are not official regrades."""
from pathlib import Path
import sys,json,copy
import numpy as np
import networkx as nx
sys.path.insert(0,str(Path('resources/pipeline').resolve()))
from wetlab_verify import schema,stage3,geom,arm
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
ROOT=Path('resources/final_evaluation/diagnostics_stage3')
LIB=schema.Library(Path('resources/pipeline/task/library'),ROOT/'cache')
RIDS=['v6 run 1','v6 run 2','v6 run 3']
results={}
for rid in RIDS:
 p=Path('resources/pipeline/work/rollouts')/rid/'workspace/submission'
 sub=schema.load_submission(p,LIB,ROOT/'cache');arms=arm.Arms(sub)
 gb=stage3.build_graph(sub,arms);original=stage3.run(sub,arms).to_dict()
 after=stage3.run(sub,arms).to_dict()
 assert original==after,'stage3 replay nondeterministic'
 entry={'repeat_identical':True,'original':original,'bolted_located':[],'endpoint_counterfactuals':[],'translation_probes':[]}
 for row in sub.located:
  n=gb['nfast'].get(row['part'],0)
  if n>=2:entry['bolted_located'].append({'part':row['part'],'fasteners':n,'direction':row['lift_out_direction']})
 orig_located=sub.located
 sub.located=[row for row in sub.located if gb['nfast'].get(row['part'],0)<2]
 entry['without_redundant_bolted_located_rows']=[{'id':c['id'],'passed':c['passed'],'measured':c['measured'],'detail':c['detail']} for c in stage3.run(sub,arms).to_dict()['checks']]
 sub.located=orig_located
 # Add only the omitted endpoint(s) to a copy of the connectivity graph.
 G=gb['G'].copy()
 for row in sub.located:
  part,holder=row['part'],row['locating_part']
  if holder.startswith('arm:') or (holder in sub.instances and sub.instances[holder].category=='labware'):
   G.add_node(holder);G.add_edge(part,holder,kind='diagnostic_located')
   if holder in sub.instances and holder in gb['located']:
    G.add_edge(holder,gb['located'][holder]['lp'],kind='diagnostic_located')
   entry['endpoint_counterfactuals'].append({'part':part,'holder':holder,'table_connected_with_endpoint_edge':nx.has_path(G,part,'table')})
 def exact_shape(key):
  i=sub.instances[key]
  path=p/'parts'/f'{i.part}.step' if i.category=='printed' else LIB.root/next(x for x in i.info['files'] if x.endswith('.step'))
  return geom.shape_transformed(geom.read_step(path),i.T)
 pairs={RIDS[0]:[('feed_screw','feed_end',[1,0,0]),('feed_screw','feed_bridge',[1,0,0])],RIDS[1]:[('auger_flight','auger_barrel',[1,0,0]),('auger_flight','auger_pedestal',[1,0,0])],RIDS[2]:[('electronics','end_gate',[1,0,0]),('electronics','box_slide',[1,0,0])]}[rid]
 for moving,obstacle,d in pairs:
  a,b=exact_shape(moving),exact_shape(obstacle);samples=[]
  for off in [0,.25,.5,1,2,4,8,16]:
   aa=geom.shape_transformed(a,geom.translation(np.array(d)*off));common=BRepAlgoAPI_Common(aa,b);common.Build();v=geom.shape_volume(common.Shape())
   samples.append({'translation_mm':off,'common_volume_mm3':round(v,6)})
  entry['translation_probes'].append({'moving':moving,'obstacle':obstacle,'direction':d,'samples':samples})
 results[rid]=entry
 print(rid,json.dumps({k:v for k,v in entry.items() if k!='original'}),flush=True)
(ROOT/'analysis.json').write_text(json.dumps(results,indent=2)+'\n')
