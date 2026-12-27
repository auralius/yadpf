"""Regional sampled-model certificate for an initial-cell action-sequence policy.

The policy selects a fixed sequence once, based on the initial cell; it does
NOT implement the YADPF online greedy feedback policy. All closed cells are
checked for coverage, exact sampled feasibility, and uniform suboptimality.
The LP is only a candidate generator. Witness validation needs no LP.
"""
from dataclasses import replace
from fractions import Fraction as F
from itertools import product
from pathlib import Path
from hashlib import sha256
from time import perf_counter
import argparse
import json
import numpy as np
from scipy.io import loadmat
from yadpf_certify import (arr, vec, mat, from_mat, rat, dot, mv, add, transpose,
    proj_range, floor_dyadic, ceil_dyadic, certify, verify_supports, hill_polynomial,
    prove_nonnegative, outward_float, decimal_bound)


def validate_partition(m,region_lo,region_hi,cells):
    """Check exact closed Cartesian tiling (no missing/overlapping interiors).
    Degenerate axes are allowed only if represented by a single singleton.
    """
    n=m.n
    if len(region_lo)!=n or len(region_hi)!=n or not all(a<=l<=h<=b for a,l,h,b in zip(m.lo,region_lo,region_hi,m.hi)):
        raise ValueError('invalid region or region outside sampled hard box')
    if not cells: raise ValueError('empty partition')
    axes=[]
    for i in range(n):
        intervals=sorted(set((l[i],h[i]) for l,h in cells))
        if region_lo[i]==region_hi[i]:
            if intervals!=[(region_lo[i],region_hi[i])]: raise ValueError('invalid singleton axis')
        else:
            if (intervals[0][0]!=region_lo[i] or intervals[-1][1]!=region_hi[i] or
                any(l>=h for l,h in intervals) or
                any(a[1]!=b[0] for a,b in zip(intervals,intervals[1:]))):
                raise ValueError('partition gap, overlap, or invalid interval')
        axes.append(intervals)
    # Every combination must occur exactly once. Avoid materializing the
    # Cartesian product if an incomplete/malicious partition is supplied.
    count=1
    for axis in axes: count*=len(axis)
    keys=[tuple(zip(l,h)) for l,h in cells]
    if count!=len(cells) or len(set(keys))!=len(keys):
        raise ValueError('partition is not a complete Cartesian tiling')
    return tuple(cells)


def load_region(path,m):
    d=loadmat(path)
    allowed={'schema_version','region_lo','region_hi','cell_lo','cell_hi','traces'}
    if {k for k in d if not k.startswith('__')}!=allowed: raise ValueError('regional MAT schema mismatch')
    if arr(d['schema_version'].reshape(-1),(1,),'schema_version')[0]!=1: raise ValueError('unsupported regional schema')
    n=m.n; nu=len(m.u_ref)
    lo=vec(d['region_lo'],n,'region_lo'); hi=vec(d['region_hi'],n,'region_hi')
    C=d['cell_lo'].shape[0]
    lows=mat(d['cell_lo'],(C,n),'cell_lo'); highs=mat(d['cell_hi'],(C,n),'cell_hi')
    cells=validate_partition(m,lo,hi,list(zip(lows,highs)))
    a=d['traces']
    if C==1 and a.shape==(m.N,nu): a=a[:,:,None]
    a=arr(a,(m.N,nu,C),'traces')
    traces=[mat(a[:,:,i],(m.N,nu),'trace') for i in range(C)]
    if any(u not in set(m.actions) for tr in traces for u in tr): raise ValueError('trace contains illegal joint action')
    return lo,hi,cells,traces


def fixed_terms(m,lo,hi):
    """Exact x_k=P_k*x_initial+v_k for a fixed input sequence.
    Row range check is exact over the initial box: no wrapping or samples.
    Return scalar state cost terms and their initial-state projections.
    """
    if len(m.trace)!=m.N or any(u not in set(m.actions) for u in m.trace):
        raise ValueError('invalid fixed sequence')
    n=m.n
    P=tuple(tuple(F(i==j) for j in range(n)) for i in range(n))
    v=(F(0),)*n; terms=[]; margin=None
    for k in range(m.N+1):
        for i,row in enumerate(P):
            l,h=proj_range(row,lo,hi);l+=v[i];h+=v[i]
            slacks=(l-m.lo[i],m.hi[i]-h)
            margin=min(slacks) if margin is None else min(margin,*slacks)
            if min(slacks)<0:
                raise ValueError(f'fixed sequence infeasible somewhere in cell: stage {k}, state {i+1}')
        for t in (m.terminal if k==m.N else m.stage):
            hrow=mv(transpose(P),t.h); off=dot(t.h,v)
            l,h=proj_range(hrow,lo,hi);l+=off;h+=off
            terms.append((t,hrow,off,l,h))
        if k<m.N:
            P=tuple(tuple(dot(row,col) for col in transpose(P)) for row in m.A)
            v=add(mv(m.A,v),mv(m.B,m.trace[k]),m.c)
    input_cost=sum((m.input_cost(u) for u in m.trace),F(0))
    return terms,input_cost,margin


def support_domain(t,l,h):
    # Hill interval compression avoids very large exact exponentiation
    # denominators from a long affine trajectory. Still an outward enclosure.
    if t.kind=='hill': return max(F(0),floor_dyadic(l)),ceil_dyadic(h)
    return l,h


def check_majorant(t,a,b,l,h):
    if l==h: return a*l+b>=t.scalar(l),0
    if t.kind=='quadratic':
        # Convex quadratic minus affine: maximum at endpoints.
        return min(a*l+b-t.scalar(l),a*h+b-t.scalar(h))>=0,0
    # The rational Hill denominator is positive, so reverse polynomial sign.
    if min(a*l+b,a*h+b)>=max(t.scalar(l),t.scalar(h)): return True,0
    return prove_nonnegative(tuple(-q for q in hill_polynomial(t,a,b)),l,h)


def majorant(t,l,h):
    if l==h: return F(0),t.scalar(l),False
    if t.kind=='quadratic':
        a=(t.scalar(h)-t.scalar(l))/(h-l)
        return a,t.scalar(l)-a*l,False
    # Secant slope and sampled intercept are only proposals.
    # Verified by exact Bernstein checking on the entire interval.
    try:
        ll,hh=float(l),float(h)
        a=rat(float((t.scalar(h)-t.scalar(l))/(h-l)))
        z=np.linspace(ll,hh,129)
        guess=float(np.max(t.floats(z)-float(a)*z))
        margin=1e-11*max(1.,abs(guess),abs(float(a)),float(t.weight))
        for _ in range(12):
            b=rat(guess+margin)
            if check_majorant(t,a,b,l,h)[0]: return a,b,False
            margin*=10
    except (ValueError,ArithmeticError,OverflowError):
        pass
    # Monotonic Hill output on z>=0; squared deviation max at either endpoint.
    return F(0),max(t.scalar(l),t.scalar(h)),True


def upper_bounds(m,lo,hi,p,c,prior=None):
    """Return exact bounds on max J_sequence, max(J_sequence-B0), and margin.
    For pure quadratic objectives with <=10 varying axes, maximize convex
    quadratic-minus-affine exactly at box vertices; no numerical sampling.
    Otherwise sum verified scalar affine majorants and maximize analytically.
    """
    terms,ucost,margin=fixed_terms(m,lo,hi)
    varying=sum(l!=h for l,h in zip(lo,hi))
    quadratic=all(t.kind=='quadratic' for t,*_ in terms)
    method='quadratic_vertices' if quadratic and varying<=10 else 'affine_majorants'
    if prior is not None and prior['method']!=method: raise ValueError('upper witness method mismatch')
    if method=='quadratic_vertices':
        vals=[]
        for x in product(*[(l,) if l==h else (l,h) for l,h in zip(lo,hi)]):
            J=ucost+sum((t.scalar(dot(row,x)+off) for t,row,off,_,_ in terms),F(0))
            vals.append((J,J-dot(p,x)-c))
        upper=max(v[0] for v in vals); gap=min(upper,max(v[1] for v in vals))
        if prior is not None and prior.get('supports')!=[]: raise ValueError('unexpected quadratic witness')
        return upper,gap,margin,dict(method=method,supports=[],vertices=len(vals),bernstein_boxes=0,fallbacks=0)
    w=[];q=(F(0),)*m.n;d=ucost;boxes=fallbacks=0
    if prior is not None and len(prior['supports'])!=len(terms): raise ValueError('upper witness length mismatch')
    for i,(t,row,off,l,h) in enumerate(terms):
        l,h=support_domain(t,l,h)
        if prior is None:
            a,b,fb=majorant(t,l,h);fallbacks+=int(fb)
        else:
            a,b=map(F,prior['supports'][i])
        ok,count=check_majorant(t,a,b,l,h);boxes+=count
        if not ok: raise ValueError(f'upper support {i} not proved')
        w.append([str(a),str(b)])
        q=add(q,tuple(a*v for v in row));d+=a*off+b
    upper=proj_range(q,lo,hi)[1]+d
    diff=proj_range(tuple(a-b for a,b in zip(q,p)),lo,hi)[1]+d-c
    return upper,min(upper,diff),margin,dict(method=method,supports=w,vertices=0,bernstein_boxes=boxes,fallbacks=fallbacks)


def certify_cell(base,lo,hi,trace,mode='reachable',samples=1025,prior=None):
    start=perf_counter()
    # Candidate LP objective evaluated at exact midpoint; proof covers cell.
    m=replace(base,x0=tuple((l+h)/2 for l,h in zip(lo,hi)),trace=trace)
    ibox=(lo,hi)
    if prior is None:
        _,hist,meta=certify(m,mode,samples,initial_box=ibox)
    else:
        _,hist,boxes=verify_supports(m,mode,prior['lower_witness'],initial_box=ibox)
        meta=dict(witness=prior['lower_witness'],lp_candidate=None,lp_status='witness_reverified',
                  bernstein_boxes=boxes,fallbacks=None)
    p,c=hist[0]
    lower=max(F(0),proj_range(p,lo,hi)[0]+c)
    upper,gap,margin,upper_witness=upper_bounds(m,lo,hi,p,c,None if prior is None else prior['upper_witness'])
    if gap<0 or upper<lower: raise ArithmeticError('inconsistent regional bounds')
    # No relative gap based on a single nominal objective: uniform absolute gap.
    row=dict(mode=mode,lower_witness=meta['witness'],upper_witness=upper_witness,
             lp_candidate=meta['lp_candidate'],lp_status=meta['lp_status'],
             lower_bernstein_boxes=meta['bernstein_boxes'],lower_fallbacks=meta['fallbacks'],
             lower_bound=outward_float(lower,False),upper_bound=outward_float(upper,True),
             gap_upper=outward_float(gap,True),lower_decimal=decimal_bound(lower,False),
             upper_decimal=decimal_bound(upper,True),gap_decimal=decimal_bound(gap,True),
             min_sampled_slack=outward_float(margin,False),seconds=perf_counter()-start)
    return row,(lower,upper,gap,margin)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mat',type=Path,required=True)
    p.add_argument('--region',type=Path,required=True)
    p.add_argument('--json',type=Path,required=True)
    p.add_argument('--samples',type=int,default=1025)
    p.add_argument('--mode',choices=['reachable','box'],default='reachable')
    p.add_argument('--verify-witness',type=Path)
    a=p.parse_args()
    if a.json.exists(): p.error('output already exists; use a fresh path')
    if a.samples<2:p.error('samples must be at least 2')
    digest=sha256(a.mat.read_bytes()).hexdigest(); rdigest=sha256(a.region.read_bytes()).hexdigest()
    m=from_mat(a.mat)
    lo,hi,cells,traces=load_region(a.region,m)
    prior=None
    if a.verify_witness:
        prior=json.loads(a.verify_witness.read_text())
        if prior['model_sha256']!=digest or prior['region_sha256']!=rdigest:
            raise ValueError('witness model/region hash mismatch')
        if len(prior['cells'])!=len(cells): raise ValueError('witness cell count mismatch')
    rows=[];bounds=[];t0=perf_counter()
    for i,((l,h),tr) in enumerate(zip(cells,traces)):
        try:
            old=None if prior is None else prior['cells'][i]
            row,b=certify_cell(m,l,h,tr,a.mode if old is None else old['mode'],a.samples,old)
        except (ValueError,ArithmeticError) as e:
            raise ValueError(f'cell {i+1}: {e}; no regional certificate issued') from e
        rows.append(row);bounds.append(b)
        print(f"cell {i+1}/{len(cells)}: uniform gap <= {row['gap_decimal']}; {row['seconds']:.3f} s",flush=True)
    lower=min(b[0] for b in bounds);upper=max(b[1] for b in bounds)
    gap=max(b[2] for b in bounds);margin=min(b[3] for b in bounds)
    # Region-wide pointwise gap bound, not difference of global cost extrema.
    result=dict(schema_version=1,certified=True,policy_type='initial_box_fixed_sequence',
                scope='exact sampled model; initial-cell sequence selection, NOT online feedback',
                model_sha256=digest,region_sha256=rdigest,n_cells=len(cells),n_states=m.n,N=m.N,
                lower_bound=outward_float(lower,False),upper_bound=outward_float(upper,True),
                gap_upper=outward_float(gap,True),min_sampled_slack=outward_float(margin,False),
                lower_decimal=decimal_bound(lower,False),upper_decimal=decimal_bound(upper,True),
                gap_decimal=decimal_bound(gap,True),seconds=perf_counter()-t0,cells=rows)
    a.json.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(f'Regional uniform absolute gap <= {result["gap_decimal"]}; {len(cells)} cells; {result["seconds"]:.3f} s')
    print('Verified all initial states in declared box; fixed sequences, not DP feedback or neural policy.')

if __name__=='__main__':main()
