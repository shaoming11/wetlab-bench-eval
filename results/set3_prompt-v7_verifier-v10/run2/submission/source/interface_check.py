import json
from pathlib import Path

import FreeCAD as App
import Part
import numpy as np

from layout import LIB,OUT

assembly=json.loads((OUT/'assembly.json').read_text());lookup={entry['id']:entry for entry in assembly['instances']};checks={}
for mechanism in ['carousel','stage','auger']:
    pair=[]
    for component in ['motor','horn']:
        item=lookup[mechanism+'_'+component];shape=Part.read(str(LIB/(item['part']+'.step')));matrix=App.Matrix();matrix.A=np.array(item['transform']).ravel().tolist();shape.Placement=App.Placement(matrix).multiply(shape.Placement);pair.append(shape)
    overlap=pair[0].common(pair[1]);checks[mechanism]=dict(common_volume_mm3=overlap.Volume,mean_thickness_mm=2*overlap.Volume/overlap.Area)
print(checks);Path('/tmp/bench/interfaces.json').write_text(json.dumps(checks,indent=1))
