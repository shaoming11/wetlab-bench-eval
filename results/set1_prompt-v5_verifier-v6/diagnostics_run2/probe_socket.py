"""Independent OCP recheck of supplied M3 socket vs manifest key rotational envelope."""
import sys,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'pipeline'))
from wetlab_verify import geom
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2,gp_Pnt,gp_Dir
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
lib=ROOT/'pipeline/work/rollouts/run2/workspace/library';man=json.loads((lib/'library_manifest.json').read_text())['parts'];out=[]
for key in ['fasteners/SHCS_ISO4762_M3x8','fasteners/SHCS_ISO4762_M3x16','fasteners/SHCS_ISO4762_M3x20','fasteners/SHCS_ISO4762_M3x25','fasteners/SHCS_ISO4762_M4x20']:
 e=man[key];r=e['hex_key']/math.sqrt(3);z=e['head_h']-e['socket_depth']+.001;h=e['socket_depth']-.002
 envelope=BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0,0,z),gp_Dir(0,0,1)),r,h).Shape();screw=geom.read_step(lib/(key+'.step'));dist=BRepExtrema_DistShapeShape(screw,envelope);dist.Perform();common=BRepAlgoAPI_Common(screw,envelope).Shape();g=GProp_GProps();BRepGProp.VolumeProperties_s(common,g)
 out.append(dict(key=key,AF=e['hex_key'],envelope_radius_mm=r,envelope_to_metal_mm=dist.Value(),common_mm3=g.Mass()))
print(json.dumps(out,indent=2));assert min(x['envelope_to_metal_mm'] for x in out[:4])>.65
