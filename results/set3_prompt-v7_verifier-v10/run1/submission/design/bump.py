import json
import os
import subprocess
import meshio
import numpy as np
from layout import OUT
from stall import WORK

def run(key):
    meshpath=WORK/(key+'_bump.msh');step=OUT/'parts'/(key+'.step')
    subprocess.run(['gmsh',str(step),'-3','-format','msh2','-clmax','4','-clmin','1','-o',str(meshpath),'-v','1'],check=True)
    mesh=meshio.read(meshpath);nodes=mesh.points;tets=mesh.cells_dict['tetra'];z=nodes[:,2]
    holes=[(-7,27),(14,27)] if key=='feeder_shell' else [(-18,-58),(18,-58)]
    bottom=z.min();top=z.max();fixed=np.flatnonzero((z<bottom+1.e-3)&(np.min([np.linalg.norm(nodes[:,:2]-off,axis=1) for off in holes],axis=0)<5.5));loaded=np.flatnonzero(z>top-.1)
    result={};assert len(fixed)>3 and len(loaded)>3,(key,len(fixed),len(loaded))
    for axis_index in [1,2]:
        job=key+'_side_'+str(axis_index)
        with (WORK/(job+'.inp')).open('w') as output:
            output.write('*Heading\n100 N distributed bump; N, mm\n*Node\n')
            for idx,point in enumerate(nodes,1):output.write('%d,%.10g,%.10g,%.10g\n'%(idx,*point))
            output.write('*Element,type=C3D4,elset=SOLID\n')
            for idx,vertices in enumerate(tets,1):output.write('%d,%d,%d,%d,%d\n'%(idx,*(vertices+1)))
            output.write('*Material,name=PLA\n*Elastic\n3000,.35\n*Solid Section,elset=SOLID,material=PLA\n*Boundary\n')
            for idx in fixed:output.write(f'{idx+1},1,3,0.\n')
            output.write('*Step\n*Static\n*Cload\n')
            for idx in loaded:output.write(f'{idx+1},{axis_index},{100./len(loaded):.10g}\n')
            output.write('*El Print,elset=SOLID\nS\n*End Step\n')
        with (WORK/(job+'.log')).open('w') as log:
            subprocess.run(['ccx',job],cwd=WORK,stdout=log,stderr=subprocess.STDOUT,check=True,env={**os.environ,'OMP_NUM_THREADS':'1'})
        xx,yy,zz,xy,xz,yz=np.loadtxt(WORK/(job+'.dat'),skiprows=3,usecols=range(2,8)).T
        vm=np.sqrt(.5*((xx-yy)**2+(yy-zz)**2+(zz-xx)**2)+3*(xy**2+xz**2+yz**2));result['xy'[axis_index-1]]=float(vm.max())
    return dict(peak_von_mises_MPa=result,factored_force_N=100,tetrahedra=len(tets),fixed_nodes=len(fixed),loaded_nodes=len(loaded))

if __name__=='__main__':
    results={key:run(key) for key in ['funnel_bridge','feeder_shell']};(OUT/'bump_report.json').write_text(json.dumps(results,indent=2)+'\n');print(results)
