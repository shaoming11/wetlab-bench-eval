import json
import math
import subprocess
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from layout import OUT

scratch=Path('/tmp/bench')


def tetmesh(name):
    path=scratch/f'{name}.msh'
    subprocess.run(['gmsh',str(OUT/'parts'/f'{name}.step'),'-3','-format','msh2','-clmin','1.4','-clmax','4','-o',str(path),'-nt','1','-v','1'],check=True)
    text=path.read_text().splitlines();start=text.index('$Nodes');vertices=np.array([[float(value) for value in row.split()[1:4]] for row in text[start+2:start+2+int(text[start+1])]])
    start=text.index('$Elements');cells=[]
    for line in text[start+2:start+2+int(text[start+1])]:
        row=[int(value) for value in line.split()]
        if row[1]==4:cells.append(row[-4:])
    return vertices,np.array(cells)-1


def solve(name):
    vertices,cells=tetmesh(name);nodes=len(vertices);coordinates=vertices[cells];homogeneous=np.pad(coordinates,((0,0),(0,0),(1,0)),constant_values=1.);volume=abs(np.linalg.det(homogeneous))/6;grad=np.linalg.inv(homogeneous)[:,1:,:];strain=np.zeros((len(cells),6,12))
    for axis in range(3):strain[:,axis,axis::3]=grad[:,axis]
    for shear,(first,second) in enumerate([(0,1),(1,2),(0,2)]):strain[:,3+shear,first::3]=grad[:,second];strain[:,3+shear,second::3]=grad[:,first]
    modulus,poisson=3000.,.35;mu=modulus/(2*(1+poisson));lam=modulus*poisson/((1+poisson)*(1-2*poisson));elastic=np.zeros((6,6));elastic[:3,:3]=lam;elastic+=np.diag([2*mu]*3+[mu]*3);stressop=elastic@strain
    local=(strain.transpose(0,2,1)@stressop)*volume[:,None,None];dofs=(3*cells[...,None]+np.arange(3)).reshape(-1,12);rows=np.broadcast_to(dofs[:,:,None],local.shape);cols=np.broadcast_to(dofs[:,None,:],local.shape);stiff=coo_matrix((local.ravel(),(rows.ravel(),cols.ravel())),shape=(3*nodes,3*nodes)).tocsr();force=np.zeros((nodes,3));radius=np.linalg.norm(vertices[:,:2],axis=1)
    holes=np.array([[sx*7/math.sqrt(2),sy*7/math.sqrt(2)] for sx in [-1,1] for sy in [-1,1]])
    fixed=np.any(abs(np.linalg.norm(vertices[:,:2,None]-holes.T[None,:,:],axis=1)-1.7)<.05,axis=1)&(vertices[:,2]>=-.01)&(vertices[:,2]<(10.01 if name=='swing' else 6.01))
    if name=='meter_screw':fixed=(vertices[:,2]<9.9)&(radius>12)&(radius<14.1)
    if name=='wheel':loaded=(np.linalg.norm(vertices[:,:2]-[55,0],axis=1)<33)&(vertices[:,0]>76)&(vertices[:,2]>12);torque=4410.
    if name=='swing':loaded=(vertices[:,1]<-125)&(vertices[:,2]<-37);torque=4410.
    if name=='meter_screw':loaded=(vertices[:,2]>83)&(radius>10);torque=760.
    force[loaded,0]=-vertices[loaded,1];force[loaded,1]=vertices[loaded,0];force*=torque/(vertices[:,0]@force[:,1]-vertices[:,1]@force[:,0]);allowed=np.repeat(~fixed,3);displacement=np.zeros(3*nodes);displacement[allowed]=spsolve(stiff[allowed][:,allowed],force.ravel()[allowed]);stress=(stressop@displacement[dofs][...,None])[...,0];tensor=np.zeros((len(cells),3,3))
    for index,(xx,yy) in enumerate([(0,0),(1,1),(2,2),(0,1),(1,2),(0,2)]):tensor[:,xx,yy]=tensor[:,yy,xx]=stress[:,index]
    eigen=np.linalg.eigvalsh(tensor);maxprincipal=abs(eigen).max();shear=(eigen[:,-1]-eigen[:,0]).max()/2
    normal=np.array(json.loads((OUT/'assembly.json').read_text())['printed_parts'][name]['print_up']);layer_stress=abs(np.einsum('i,kij,j->k',normal,tensor,normal)).max()
    return dict(tets=len(cells),fixed_nodes=int(fixed.sum()),loaded_nodes=int(loaded.sum()),torque_Nm=torque/1000,peak_principal_MPa=maxprincipal,peak_shear_MPa=shear,peak_layer_normal_MPa=layer_stress,peak_xyz_normal_MPa=abs(stress[:,:3]).max(axis=0).tolist(),max_displacement_mm=np.linalg.norm(displacement.reshape(-1,3),axis=1).max())


if __name__=='__main__':
    report={}
    for name in ['wheel','swing','meter_screw']:
        report[name]=solve(name);print(name,report[name],flush=True)
    (scratch/'loads.json').write_text(json.dumps(report,indent=2))
