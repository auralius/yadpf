"""Independent DP-table reconstruction for regression (NOT MATLAB runtime data)."""
from pathlib import Path
import argparse
import numpy as np
from scipy.io import savemat
from scipy.ndimage import map_coordinates
from yadpf_certify import from_mat

def build(m,n):
    axes=[np.linspace(float(l),float(h),n) if l<h else np.array([float(l)]) for l,h in zip(m.lo,m.hi)]
    shape=tuple(len(a) for a in axes)
    X=np.stack([z.ravel(order='F') for z in np.meshgrid(*axes,indexing='ij')])
    def state_cost(terms):
        return sum((t.floats(np.array(t.h,float)@X) for t in terms),np.zeros(X.shape[1]))
    C=state_cost(m.stage);V=state_cost(m.terminal).reshape(shape,order='F')
    base=np.asarray(m.A,float)@X+np.asarray(m.c,float)[:,None];B=np.asarray(m.B,float)
    coords=[];bad=[]
    for u in m.actions:
        Y=base+(B@np.array(u,float))[:,None]
        c=np.vstack([np.clip((Y[i]-a[0])/(a[1]-a[0]),0,len(a)-1) if len(a)>1 else np.zeros(Y.shape[1]) for i,a in enumerate(axes)])
        coords.append(c);bad.append(np.any((Y<np.array(m.lo,float)[:,None]-1e-12)|(Y>np.array(m.hi,float)[:,None]+1e-12),axis=0))
    table=np.empty((m.N,X.shape[1]),dtype=np.uint32)
    for k in range(m.N-1,-1,-1):
        best=np.full(X.shape[1],np.inf);ids=np.zeros(X.shape[1],np.uint32)
        for i,u in enumerate(m.actions):
            q=C+float(m.input_cost(u))+map_coordinates(V,coords[i],order=1,mode='nearest',prefilter=False)+1e10*bad[i]
            choose=q<best;best[choose]=q[choose];ids[choose]=i+1
        table[k]=ids;V=best.reshape(shape,order='F')
    cuts=[a[:-1]/2+a[1:]/2 for a in axes]
    return cuts,table

def main():
    p=argparse.ArgumentParser();p.add_argument('--mat',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--nodes',type=int,required=True);p.add_argument('--radius',type=float,default=1/64)
    a=p.parse_args();m=from_mat(a.mat);cut,table=build(m,a.nodes)
    x=np.array(m.x0,float);lo=np.maximum(x-a.radius,np.array(m.lo,float));hi=np.minimum(x+a.radius,np.array(m.hi,float))
    savemat(a.out,dict(schema_version=1,region_lo=lo,region_hi=hi,cell_lo=lo[None,:],cell_hi=hi[None,:],
            cut_counts=[len(c) for c in cut],cuts=np.concatenate(cut),action_ids=table),do_compression=True)
    print(a.out,'policy table',table.shape,flush=True)
if __name__=='__main__':main()
