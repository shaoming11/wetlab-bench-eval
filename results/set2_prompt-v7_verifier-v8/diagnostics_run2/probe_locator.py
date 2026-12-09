import sys,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];PIPE=ROOT/'pipeline';sys.path.insert(0,str(PIPE))
from wetlab_verify import schema,arm,stage3
D=Path(__file__).parent;S=ROOT/'final_evaluation_v2/run2/workspace/submission';L=schema.Library(PIPE/'task/library',D/'cache');s=schema.load_submission(S,L,D/'cache');a=arm.Arms(s)
# diagnostic only: the submitted CSV is never changed
s.located.append(dict(part='pan',locating_part='weigh_cell',feature='slot',lift_out_direction='0 0 1',transport='restrained'))
r=stage3.run(s,a).to_dict()
for c in r['checks']:
 print(c['id'],c['passed'],c['measured'],c['detail'])
 if c['id']=='3.2':print('PAN',next(x for x in c['items'] if x['id']=='pan'))
(D/'locator_probe.json').write_text(json.dumps(r,indent=2))
