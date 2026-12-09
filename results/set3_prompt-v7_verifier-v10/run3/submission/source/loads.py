import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
import meshio
import numpy as np


root=Path(__file__).resolve().parents[2];out=root/'submission';work=Path(tempfile.gettempdir())/'wetbench_elastic';work.mkdir(exist_ok=True)


def solve(ident,torque,mesh_size,bump_axis=None):
    folder=work/(ident if bump_axis is None else ident+'_'+str(bump_axis));folder.mkdir(exist_ok=True);report=dict(check_torque_Nmm=torque,nominal_mesh_mm=mesh_size)
    with (folder/'mesh.log').open('w') as log:
        command=['gmsh',str(out/'parts'/f'{ident}.step'),'-3','-clmax',str(mesh_size),'-clmin','.45','-order','1','-format','msh2','-o','model.msh'];mesh_result=subprocess.run(command,cwd=folder,stdout=log,stderr=log,timeout=150)
    if mesh_result.returncode:report['error']='tetrahedral mesh failed';return report
    body=meshio.read(folder/'model.msh');coordinates=body.points;cells=body.cells_dict.get('tetra',np.empty((0,4),dtype=int));
    if len(cells)==0:report['error']='empty tetrahedral mesh';return report
    horizontal=coordinates[:,:2];heights=coordinates[:,2];radius=np.linalg.norm(horizontal,axis=1);fixed=np.zeros(len(coordinates),dtype=bool);center_height={'turntable':55.3,'swing_plate':53.3,'feed_coupling':46}.get(ident)
    if bump_axis is not None:
        loaded=heights>heights.max()-.05
        if ident=='funnel_bridge':fixed=heights<72.9
        elif ident=='feeder_pedestal':
            for bore_y in [145,183]:fixed|=(np.linalg.norm(horizontal-[-180,bore_y],axis=1)<2.81)&(heights>=19.99)&(heights<=34.42)
    elif ident=='feed_screw':
        fixed=(heights<=-2.01)&(radius>10);loaded=(heights>54)&(radius>11.5)
    else:
        for centre_x in [-4.949747,4.949747]:
            for centre_y in [-4.949747,4.949747]:
                bore=np.linalg.norm(horizontal-[centre_x,centre_y],axis=1);fixed|=(bore<1.77)&(heights>=center_height-.02)&(heights<=center_height+(10 if ident!='feed_coupling' else 6)+.02)
        if ident=='turntable':loaded=(np.linalg.norm(horizontal-[54,0],axis=1)<30)&(heights>67)&(horizontal[:,1]>12)
        elif ident=='swing_plate':loaded=(np.linalg.norm(horizontal-[0,70],axis=1)<45)&(heights>65)&(horizontal[:,0]<-16)
        else:loaded=(heights>56)&(heights<70)&(radius<13.1)
    fixed_indices=np.flatnonzero(fixed);loaded_indices=np.flatnonzero(loaded)
    report.update(tetrahedra=len(cells),nodes=len(coordinates),restrained_nodes=len(fixed_indices),load_nodes=len(loaded_indices));
    if min(len(fixed_indices),len(loaded_indices))<3:report['error']='empty boundary set';return report
    force=np.column_stack([-horizontal[loaded,1],horizontal[loaded,0]])*torque/np.sum(radius[loaded]**2)
    if bump_axis is not None:
        force[:]=0;force[:,bump_axis]=100/len(loaded_indices);report.update(lateral_design_load_N=100,load_direction=['X','Y'][bump_axis]);report.pop('check_torque_Nmm')
    with (folder/'case.inp').open('w') as stream:
        stream.write('*HEADING\nDrive static EL analysis, mm N MPa\n*NODE\n');np.savetxt(stream,np.column_stack([np.arange(1,len(coordinates)+1),coordinates]),fmt=['%d','%.8f','%.8f','%.8f'],delimiter=',');stream.write('*ELEMENT,TYPE=C3D4,ELSET=DRIVE\n');np.savetxt(stream,np.column_stack([np.arange(1,len(cells)+1),cells+1]),fmt='%d',delimiter=',');stream.write('*MATERIAL,NAME=PLA\n*ELASTIC\n3000.,0.35\n*SOLID SECTION,ELSET=DRIVE,MATERIAL=PLA\n*BOUNDARY\n');
        for node in fixed_indices:stream.write(f'{node+1},1,3,0.\n')
        stream.write('*STEP\n*STATIC\n*CLOAD\n')
        for node,pair in zip(loaded_indices,force):
            for axis,component in enumerate(pair,1):stream.write(f'{node+1},{axis},{component:.9g}\n')
        stream.write('*EL PRINT,ELSET=DRIVE\nS\n*END STEP\n')
    with (folder/'solve.log').open('w') as log:
        calculation=subprocess.run(['ccx','case'],cwd=folder,stdout=log,stderr=log,env={**os.environ,'OMP_NUM_THREADS':'2'},timeout=180)
    if calculation.returncode:report['error']='linear solve failed';return report
    stress=[]
    for line in (folder/'case.dat').read_text().splitlines():
        fields=line.split()
        if len(fields)>=8 and fields[0].isdigit() and fields[1].isdigit():stress.append([float(value) for value in fields[2:8]])
    values=np.array(stress);normal_x,normal_y,normal_z,shear_xy,shear_xz,shear_yz=values.T;equiv=np.sqrt(.5*((normal_x-normal_y)**2+(normal_y-normal_z)**2+(normal_z-normal_x)**2)+3*(shear_xy**2+shear_xz**2+shear_yz**2));report.update(max_von_mises_MPa=float(equiv.max()),p99_von_mises_MPa=float(np.quantile(equiv,.99)),max_component_shear_MPa=float(abs(values[:,3:]).max()));return report


def main():
    results={}
    for ident,torque,pitch in [('turntable',4410,4),('swing_plate',4410,4),('feed_coupling',760,1.3),('feed_screw',760,1.8)]:
        try:results[ident]=solve(ident,torque,pitch)
        except Exception as exc:results[ident]=dict(error=repr(exc))
        print(ident,results[ident],flush=True);(out/'evidence/loads.json').write_text(json.dumps(results,indent=2))


def bump_checks():
    results={}
    for ident in ['funnel_bridge','feeder_pedestal']:
        for axis in [0,1]:
            results[f'{ident}_{axis}']=solve(ident,0,3.5,axis)
    (out/'evidence/bump.json').write_text(json.dumps(results,indent=2))


if __name__=='__main__':
    if sys.argv[1:]==['bump']:bump_checks()
    else:main()
