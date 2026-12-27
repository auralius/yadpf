"""Regional certificate for a finite quantized online feedback policy.

The plant is NEVER snapped. A finite table chooses an action at each stage
from threshold comparisons on the current real state. Exact rational box
propagation/merging and Bellman residual bounds certify the declared sampled
model, not arbitrary callback equality or finite-precision plant arithmetic.
"""
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, replace
from fractions import Fraction as F
from itertools import product
from pathlib import Path
from hashlib import sha256
from time import perf_counter
import argparse
import json
import numpy as np
from scipy.io import loadmat
from yadpf_certify import (arr, vec, mat, from_mat, dot, mv, add, proj_range,
    floor_dyadic, ceil_dyadic, certify, verify_supports, term_data,
    hill_polynomial, bernstein, outward_float, decimal_bound)
from yadpf_certify_region import validate_partition


@dataclass(frozen=True)
class Lookup:
    cuts: tuple    # one tuple of STRICT interior cut points per axis
    table: np.ndarray   # (N, prod(len(cuts)+1)); ZERO-based action IDs

    @property
    def shape(self): return tuple(len(c)+1 for c in self.cuts)

    def index(self, cell):
        # MATLAB ndgrid ordering: first state varies fastest.
        i=0; stride=1
        for j,n in zip(cell,self.shape):
            i+=j*stride; stride*=n
        return i

    def cell(self,x): return tuple(bisect_right(c,v) for c,v in zip(self.cuts,x))
    def action(self,k,x): return int(self.table[k,self.index(self.cell(x))])


def validate_lookup(m,lookup):
    if len(lookup.cuts)!=m.n: raise ValueError('wrong policy dimension')
    for c,l,h in zip(lookup.cuts,m.lo,m.hi):
        if any(not l<v<h for v in c) or any(a>=b for a,b in zip(c,c[1:])):
            raise ValueError('policy thresholds must increase strictly inside hard box')
    count=1
    for n in lookup.shape: count*=n
    t=arr(lookup.table,(m.N,count),'policy action table')
    if np.any(t!=np.floor(t)) or np.any(t<0) or np.any(t>=len(m.actions)):
        raise ValueError('policy table contains illegal action ID')
    return Lookup(lookup.cuts,t.astype(np.int64))


def load_feedback(path,m):
    d=loadmat(path)
    expected={'schema_version','region_lo','region_hi','cell_lo','cell_hi',
              'cut_counts','cuts','action_ids'}
    if {k for k in d if not k.startswith('__')}!=expected:
        raise ValueError('feedback MAT schema mismatch')
    if vec(d['schema_version'],1,'schema_version')!=(F(1),):
        raise ValueError('unsupported feedback schema')
    counts=vec(d['cut_counts'],m.n,'cut_counts')
    if any(v<0 or v.denominator!=1 for v in counts): raise ValueError('invalid cut counts')
    counts=tuple(map(int,counts))
    flat=vec(d['cuts'],sum(counts),'cuts')
    cuts=[];offset=0
    for n in counts: cuts.append(flat[offset:offset+n]);offset+=n
    count=1
    for n in counts: count*=n+1
    ids=arr(d['action_ids'],(m.N,count),'action_ids')
    lookup=validate_lookup(m,Lookup(tuple(cuts),ids-1))
    lo=vec(d['region_lo'],m.n,'region_lo');hi=vec(d['region_hi'],m.n,'region_hi')
    C=d['cell_lo'].shape[0]
    cells=validate_partition(m,lo,hi,list(zip(mat(d['cell_lo'],(C,m.n),'cell_lo'),
                                              mat(d['cell_hi'],(C,m.n),'cell_hi'))))
    return lookup,cells


def intersect_cells(m,lookup,lo,hi):
    """Cover a closed box by quantizer cells. Right-tie rule.
    Left cells are closed for enclosure only; a singleton at the upper cut
    is NOT assigned to the left cell. Other boundary closures are harmless
    overapproximations. No state is snapped to a representative.
    """
    indices=[range(bisect_right(c,l),bisect_right(c,h)+1)
             for c,l,h in zip(lookup.cuts,lo,hi)]
    for key in product(*indices):
        l=tuple(max(v,c[j-1]) if j else v for v,c,j in zip(lo,lookup.cuts,key))
        h=tuple(min(v,c[j]) if j<len(c) else v for v,c,j in zip(hi,lookup.cuts,key))
        if all(a<=b for a,b in zip(l,h)): yield key,l,h


def scalar_upper(t,a,b,l,h,subdivisions=1):
    """Upper bound on t(z)-a*z-b over [l,h].
    Quadratic: convex -> endpoints. Hill: exact rational Bernstein ratio
    enclosure. Numerator and positive denominator are degree-elevated to
    the same degree, so their ratio is a convex combination of coefficient
    ratios. Subdivision tightens the enclosure; it is not point sampling.
    """
    if l==h or t.kind=='quadratic':
        return max(t.scalar(l)-a*l-b,t.scalar(h)-a*h-b)
    if l<0: raise ArithmeticError('Hill bound outside nonnegative domain')
    p=hill_polynomial(t,a,b)
    den=(F(1),F(0),F(0),F(2),F(0),F(0),F(1),F(0))
    best=None
    for i in range(subdivisions):
        left=l+(h-l)*i/subdivisions; right=l+(h-l)*(i+1)/subdivisions
        pn=bernstein(p,left,right);pd=bernstein(den,left,right)
        if min(pd)<=0: raise ArithmeticError('nonpositive Bernstein denominator')
        q=max(x/y for x,y in zip(pn,pd))
        best=q if best is None else max(best,q)
    return best


def state_upper(terms,lo,hi,subdivisions,coeffs=None):
    """Bound state cost or cost minus its verified affine scalar supports."""
    if coeffs is None: coeffs=[(F(0),F(0))]*len(terms)
    s=F(0)
    for t,(a,b) in zip(terms,coeffs):
        l,h=proj_range(t.h,lo,hi)
        # Keep denominators modest for Hill; round out the projection only.
        if t.kind=='hill' and l!=h:
            l=max(F(0),floor_dyadic(l,40));h=ceil_dyadic(h,40)
        s+=ceil_dyadic(scalar_upper(t,a,b,l,h,subdivisions),40)
    return s


def exact_feedback_replay(m,lookup):
    """Exact rational trajectory for a single start (potentially slow Hill).
    The exported lookup, not the original continuous-greedy tracer, is run."""
    x=m.x0;J=F(0);margin=min(*(v-l for l,v in zip(m.lo,x)),*(h-v for h,v in zip(m.hi,x)))
    ids=[]
    for k in range(m.N):
        a=lookup.action(k,x);u=m.actions[a];ids.append(a+1)
        J+=m.state_cost(x,k)+m.input_cost(u)
        x=m.step(x,u)
        margin=min(margin,*(v-l for l,v in zip(m.lo,x)),*(h-v for h,v in zip(m.hi,x)))
        if margin<0: raise ValueError(f'exact feedback violates hard box at stage {k+1}')
    return J+m.state_cost(x,m.N),margin,ids


def hull_merge(dst,key,lo,hi,gap,cost):
    if key in dst:
        a,b,g,j=dst[key]
        lo=tuple(min(x,y) for x,y in zip(a,lo));hi=tuple(max(x,y) for x,y in zip(b,hi))
        gap=max(g,gap);cost=max(j,cost)
    dst[key]=(lo,hi,gap,cost)


def feedback_upper(m,lookup,lo,hi,history,witness,*,max_boxes=20000,bits=32,subdivisions=1):
    """Propagate state boxes plus upper accumulated residual and cost.
    Merge only within a current quantizer cell by componentwise hull and max
    of accumulated upper bounds. Overapproximation can fail to prove safety
    or yield a loose gap. It can never remove a real reachable state.
    """
    if lo==hi:
        J,margin,ids=exact_feedback_replay(replace(m,x0=lo),lookup)
        p,c=history[0];gap=J-max(F(0),dot(p,lo)+c)
        return J,gap,margin,dict(method='exact_point_replay',stage_boxes=[1]*(m.N+1),
                                  total_boxes=m.N+1,peak_boxes=1,action_ids=ids)
    # Separate stage and terminal cost support coefficients in original order.
    support_by_stage=[[] for _ in range(m.N+1)]
    for (k,_t,_l,_h),(a,b) in zip(term_data(m,'box'),witness):
        support_by_stage[k].append((F(a),F(b)))
    action_offsets=[add(mv(m.B,u),m.c) for u in m.actions]
    input_cost=[m.input_cost(u) for u in m.actions]
    current={}
    for key,l,h in intersect_cells(m,lookup,lo,hi):
        hull_merge(current,key,l,h,F(0),F(0))
        if len(current)>max_boxes: raise ValueError('initial reachability budget exceeded')
    margin=min(*(v-l for l,v in zip(m.lo,lo)),*(h-v for h,v in zip(m.hi,hi)))
    counts=[]
    for k in range(m.N):
        counts.append(len(current));nxt={}
        p,_=history[k+1]
        a_cost=[v+dot(p,d) for v,d in zip(input_cost,action_offsets)]
        best=min(a_cost)
        for key,(l,h,g,j) in current.items():
            aid=int(lookup.table[k,lookup.index(key)])
            offset=action_offsets[aid]
            # r_k = state cost - state support + action disadvantage
            # from the exact Bellman lower recursion (including drift).
            g1=ceil_dyadic(g+state_upper(m.stage,l,h,subdivisions,support_by_stage[k])+a_cost[aid]-best,40)
            j1=ceil_dyadic(j+state_upper(m.stage,l,h,subdivisions)+input_cost[aid],40)
            ranges=[proj_range(row,l,h) for row in m.A]
            rawlo=tuple(a+d for (a,_),d in zip(ranges,offset))
            rawhi=tuple(b+d for (_,b),d in zip(ranges,offset))
            slack=min(*(v-a for a,v in zip(m.lo,rawlo)),*(b-v for b,v in zip(m.hi,rawhi)))
            if slack<0:
                raise ValueError(f'cannot prove sampled safety at stage {k+1}; reachable enclosure crosses hard box')
            margin=min(margin,slack)
            # Once exact box inclusion is proved, intersect outward-rounded
            # enclosure with hard bounds. This is NOT physical state clipping.
            l1=tuple(max(a,floor_dyadic(v,bits)) for a,v in zip(m.lo,rawlo))
            h1=tuple(min(b,ceil_dyadic(v,bits)) for b,v in zip(m.hi,rawhi))
            if k==m.N-1:
                # Terminal states need not be split by an action quantizer.
                # Keep predecessor cells separate until terminal evaluation.
                g2=g1+state_upper(m.terminal,l1,h1,subdivisions,support_by_stage[-1])
                j2=j1+state_upper(m.terminal,l1,h1,subdivisions)
                hull_merge(nxt,(),l1,h1,g2,j2)
            else:
                for cell,l2,h2 in intersect_cells(m,lookup,l1,h1):
                    hull_merge(nxt,cell,l2,h2,g1,j1)
                    if len(nxt)>max_boxes:
                        raise ValueError(f'reachable-cell budget exceeded at stage {k+1}; no certificate')
        if not nxt: raise ArithmeticError('empty feedback enclosure')
        current=nxt
    counts.append(len(current))
    upper=max(v[3] for v in current.values())
    gap=min(upper,max(v[2] for v in current.values()))
    return upper,gap,margin,dict(method='cell_box_residual',stage_boxes=counts,
                                 total_boxes=sum(counts),peak_boxes=max(counts))


def certify_cell(m,lookup,lo,hi,*,mode='reachable',samples=1025,lower=None,
                 max_boxes=20000,bits=32,subdivisions=1):
    start=perf_counter()
    m=replace(m,x0=tuple((a+b)/2 for a,b in zip(lo,hi)))
    ibox=(lo,hi)
    if lower is None:
        _,history,meta=certify(m,mode,samples,initial_box=ibox)
        witness=meta['witness'];status=meta['lp_status']
    else:
        # Recheck the lower inequalities on this actual OCP and initial box;
        # this need not trust a previously reported number or use the LP.
        witness=lower['lower_witness'];mode=lower['mode']
        _,history,_=verify_supports(m,mode,witness,initial_box=ibox)
        status='lower_witness_reverified'
    lower_seconds=perf_counter()-start
    p,c=history[0];low=max(F(0),proj_range(p,lo,hi)[0]+c)
    upper,gap,margin,diagnostics=feedback_upper(m,lookup,lo,hi,history,witness,
                            max_boxes=max_boxes,bits=bits,subdivisions=subdivisions)
    # Both the residual sum and the difference of extrema are valid; take min.
    gap=min(gap,upper-low)
    if gap<0 or upper<low: raise ArithmeticError('inconsistent bounds')
    row=dict(mode=mode,lower_witness=witness,lp_status=status,
         lower_bound=outward_float(low,False),upper_bound=outward_float(upper,True),
         gap_upper=outward_float(gap,True),lower_decimal=decimal_bound(low,False),
         upper_decimal=decimal_bound(upper,True),gap_decimal=decimal_bound(gap,True),
         min_sampled_slack=outward_float(margin,False),lower_seconds=lower_seconds,
         upper_seconds=perf_counter()-start-lower_seconds,seconds=perf_counter()-start,**diagnostics)
    return row,(low,upper,gap,margin)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mat',type=Path,required=True)
    p.add_argument('--feedback',type=Path,required=True)
    p.add_argument('--json',type=Path,required=True)
    p.add_argument('--mode',choices=['reachable','box'],default='reachable')
    p.add_argument('--samples',type=int,default=1025)
    p.add_argument('--max-boxes',type=int,default=20000)
    p.add_argument('--state-bits',type=int,default=32)
    p.add_argument('--hill-subdivisions',type=int,default=1)
    p.add_argument('--reuse-lower',type=Path,help='regional v0.2/v0.3 JSON with same initial cell ordering; supports reverified')
    p.add_argument('--verify-witness',type=Path,help='v0.3 JSON: check hashes, recompute lower/upper without LP')
    a=p.parse_args()
    if a.json.exists():p.error('output exists; choose a fresh path')
    if a.samples<2 or a.max_boxes<1 or not 16<=a.state_bits<=52 or not 1<=a.hill_subdivisions<=32:
        p.error('invalid verifier settings')
    if a.reuse_lower and a.verify_witness:p.error('choose one witness option')
    mh=sha256(a.mat.read_bytes()).hexdigest();ph=sha256(a.feedback.read_bytes()).hexdigest()
    m=from_mat(a.mat); lookup,cells=load_feedback(a.feedback,m)
    prior=None
    if a.reuse_lower:prior=json.loads(a.reuse_lower.read_text())
    if a.verify_witness:
        prior=json.loads(a.verify_witness.read_text())
        if prior['model_sha256']!=mh or prior['feedback_sha256']!=ph:
            raise ValueError('feedback witness hash mismatch')
        a.state_bits=int(prior['state_bits']);a.hill_subdivisions=int(prior['hill_subdivisions'])
        if not 16<=a.state_bits<=52 or not 1<=a.hill_subdivisions<=32:
            raise ValueError('invalid witness settings')
    if prior is not None and len(prior['cells'])!=len(cells):
        raise ValueError('lower witness cell count mismatch')
    t0=perf_counter();rows=[];bounds=[]
    for i,(lo,hi) in enumerate(cells):
        old=None if prior is None else prior['cells'][i]
        row,b=certify_cell(m,lookup,lo,hi,mode=a.mode,samples=a.samples,lower=old,
                          max_boxes=a.max_boxes,bits=a.state_bits,subdivisions=a.hill_subdivisions)
        rows.append(row);bounds.append(b)
        print(f"cell {i+1}/{len(cells)}: gap <= {row['gap_decimal']}; peak {row['peak_boxes']} boxes; {row['seconds']:.3f} s",flush=True)
    low=min(v[0] for v in bounds);up=max(v[1] for v in bounds);gap=max(v[2] for v in bounds);slack=min(v[3] for v in bounds)
    result=dict(schema_version=1,certified=True,policy_type='quantized_online_feedback_lookup',
        scope='exact declared sampled model, closed initial region, actual exported lookup table; no MCU or arbitrary callback equivalence',
        model_sha256=mh,feedback_sha256=ph,N=m.N,n_initial_cells=len(cells),
        state_bits=a.state_bits,hill_subdivisions=a.hill_subdivisions,
        lower_bound=outward_float(low,False),upper_bound=outward_float(up,True),
        gap_upper=outward_float(gap,True),min_sampled_slack=outward_float(slack,False),
        lower_decimal=decimal_bound(low,False),upper_decimal=decimal_bound(up,True),
        gap_decimal=decimal_bound(gap,True),peak_boxes=max(r['peak_boxes'] for r in rows),
        total_boxes=sum(r['total_boxes'] for r in rows),
        lower_seconds=sum(r['lower_seconds'] for r in rows),upper_seconds=sum(r['upper_seconds'] for r in rows),
        seconds=perf_counter()-t0,cells=rows)
    a.json.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(f"Uniform online feedback gap <= {result['gap_decimal']}; {result['seconds']:.3f} s")
    print('Exact sampled model and exported quantized online feedback table only.')

if __name__=='__main__':main()
