import json
import os
from pathlib import Path
import re
import subprocess
import meshio
import numpy as np
from layout import OUT

WORK=Path('/tmp/wetlab-scratch/fea')

def run(key,torque):
    WORK.mkdir(exist_ok=True,parents=True)
    meshpath=WORK/(key+'.msh');step=OUT/'parts'/(key+'.step')
    subprocess.run(['gmsh',str(step),'-3','-format','msh2','-clmax','3','-clmin','.7','-o',str(meshpath),'-v','1'],check=True)
    mesh=meshio.read(meshpath);nodes=mesh.points;tets=mesh.cells_dict['tetra'];xy=nodes[:,:2];z=nodes[:,2];rx=np.linalg.norm(xy,axis=1)
    hole_r=np.min(np.stack([np.linalg.norm(xy-np.array([dx,dy]),axis=1) for dx in [-4.95,4.95] for dy in [-4.95,4.95]]),axis=0)
    fixed=np.flatnonzero((abs(hole_r-1.7)<.02)&(z<=6.01))
    if key=='wheel':loaded=np.flatnonzero((rx>84)&(z>14))
    elif key=='swing':loaded=np.flatnonzero((nodes[:,1]<-93)&(z>12))
    else:loaded=np.flatnonzero((z>109)&(rx>9))
    assert len(fixed)>5 and len(loaded)>5
    centre=xy[loaded].mean(0);directions=xy[loaded]-centre;forces=np.column_stack((-directions[:,1],directions[:,0]))*torque/np.sum(directions**2)
    deck=WORK/(key+'.inp')
    with deck.open('w') as output:
        output.write('*Heading\nBench stall screening, N and mm\n*Node\n')
        for idx,point in enumerate(nodes,1): output.write('%d,%.10g,%.10g,%.10g\n'%(idx,*point))
        output.write('*Element,type=C3D4,elset=SOLID\n')
        for idx,vertices in enumerate(tets,1): output.write('%d,%d,%d,%d,%d\n'%(idx,*(vertices+1)))
        output.write('*Material,name=PLA\n*Elastic\n3000,.35\n*Solid Section,elset=SOLID,material=PLA\n*Boundary\n')
        for idx in fixed:output.write(f'{idx+1},1,3,0.\n')
        output.write('*Step\n*Static\n*Cload\n')
        for idx,(fx,fy) in zip(loaded,forces):output.write(f'{idx+1},1,{fx:.10g}\n{idx+1},2,{fy:.10g}\n')
        output.write('*El Print,elset=SOLID\nS\n*End Step\n')
    with (WORK/(key+'.ccxlog')).open('w') as logfile:
        subprocess.run(['ccx',key],cwd=WORK,stdout=logfile,stderr=subprocess.STDOUT,check=True,env={**os.environ,'OMP_NUM_THREADS':'1'})
    stress=np.loadtxt(WORK/(key+'.dat'),skiprows=3,usecols=range(2,8));xx,yy,zz,xy_s,xz,yz=stress.T
    vm=np.sqrt(.5*((xx-yy)**2+(yy-zz)**2+(zz-xx)**2)+3*(xy_s**2+xz**2+yz**2));idx=int(np.argmax(vm));area=torque/(4*7*(3*min(6,10)))
    return dict(torque_Nmm=torque,nodes=len(nodes),tetrahedra=len(tets),fixed_nodes=len(fixed),loaded_nodes=len(loaded),maximum_von_mises_MPa=float(vm[idx]),peak_position_mm=nodes[tets[idx]].mean(0).tolist(),nominal_flange_bearing_MPa=area)

if __name__=='__main__':
    values={key:run(key,torque) for key,torque in [('wheel',4410),('swing',4410),('feed_screw',760)]}
    (OUT/'stall_report.json').write_text(json.dumps(values,indent=2)+'\n');print(values)
