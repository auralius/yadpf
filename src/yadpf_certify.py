"""Grid-free nominal OCP certification for the explicitly declared sampled model.

All accepted input coefficients are binary64 numbers interpreted as exact rationals.
SciPy's LP and numerical roots propose supports; they do not prove any inequality.
The proof uses Fraction arithmetic; no value-table or verification tensor grid.
"""
from __future__ import annotations
import argparse
from dataclasses import dataclass
from fractions import Fraction as F
from hashlib import sha256
from math import comb, isfinite, nextafter, inf
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from scipy.io import loadmat
from scipy.optimize import linprog
from scipy.sparse import lil_matrix


def rat(v):
    return v if isinstance(v, F) else F(float(v))


def arr(v, shape, name):
    a = np.asarray(v)
    if a.shape != shape or a.dtype.kind not in 'fiu' or not np.all(np.isfinite(a)):
        raise ValueError(f'{name} must be a finite real numeric array of shape {shape}')
    return np.asarray(a, dtype=np.float64)


def vec(v, n, name):
    return tuple(map(rat, arr(np.asarray(v).reshape(-1), (n,), name)))


def mat(v, shape, name):
    return tuple(tuple(map(rat, row)) for row in arr(v, shape, name))


def dot(a,b):
    return sum((x*y for x,y in zip(a,b)), F(0))


def mv(A,x):
    return tuple(dot(row,x) for row in A)


def transpose(A):
    return tuple(zip(*A))


def add(*vectors):
    return tuple(sum(v, F(0)) for v in zip(*vectors))


def proj_range(h, lo, hi):
    return (sum((v*(l if v>=0 else r) for v,l,r in zip(h,lo,hi)),F(0)),
            sum((v*(r if v>=0 else l) for v,l,r in zip(h,lo,hi)),F(0)))


def floor_dyadic(x,bits=32):
    s=1<<bits
    return F((x*s).__floor__(),s)


def ceil_dyadic(x,bits=32):
    s=1<<bits
    return F((x*s).__ceil__(),s)


def psd_terms(Q):
    """Exact LDL-style rank-one decomposition Q = sum w h h^T.
    Zero pivots are permitted only with zero residual row, as required for PSD.
    A nonsymmetric/indefinite (even nearly PSD) binary64 matrix is rejected.
    """
    n=len(Q)
    if Q != transpose(Q): raise ValueError('quadratic matrix must be exactly symmetric')
    M=[list(row) for row in Q]; terms=[]
    for k in range(n):
        w=M[k][k]
        if w<0 or (w==0 and any(M[k][j]!=0 for j in range(k+1,n))):
            raise ValueError('quadratic matrix must be positive semidefinite (exact check)')
        if w==0: continue
        h=tuple([F(0)]*k+[M[k][j]/w for j in range(k,n)])
        terms.append((w,h))
        for i in range(k+1,n):
            for j in range(k+1,n):
                M[i][j]-=w*h[i]*h[j]
    return tuple(terms)


@dataclass(frozen=True)
class Term:
    h: tuple
    weight: F
    target: F
    kind: str
    def scalar(self,z):
        y=z if self.kind=='quadratic' else z**3/(1+z**3)
        return self.weight*(y-self.target)**2
    def cost(self,x):
        return self.scalar(dot(self.h,x))
    def floats(self,z):
        z=np.asarray(z,dtype=float)
        y=z if self.kind=='quadratic' else z**3/(1+z**3)
        return float(self.weight)*(y-float(self.target))**2


@dataclass(frozen=True)
class Model:
    A: tuple
    B: tuple
    c: tuple
    lo: tuple
    hi: tuple
    actions: tuple  # each element is a complete joint input vector
    x0: tuple
    trace: tuple
    stage: tuple
    terminal: tuple
    R: tuple
    u_ref: tuple
    @property
    def n(self): return len(self.x0)
    @property
    def N(self): return len(self.trace)
    def step(self,x,u):
        return add(mv(self.A,x),mv(self.B,u),self.c)
    def input_cost(self,u):
        du=tuple(x-y for x,y in zip(u,self.u_ref))
        return dot(du,mv(self.R,du))
    def state_cost(self,x,k):
        return sum((t.cost(x) for t in (self.terminal if k==self.N else self.stage)),F(0))


def make_model(A,B,lo,hi,actions,x0,trace,R,*,c=None,u_ref=None,
               cost_type='quadratic',Q=None,Qf=None,x_ref=None,
               H=None,target=.5,weight=1,terminal_weight=10):
    """Public model constructor. actions: K×m; trace: N×m (rows are inputs).
    A, B and costs are already discretized at ONE OCP stage, not T_dyn.
    """
    A=np.asarray(A); B=np.asarray(B)
    if A.ndim!=2 or A.shape[0]!=A.shape[1] or B.ndim!=2 or B.shape[0]!=A.shape[0]:
        raise ValueError('A must be square; B must be n×m')
    n,m=B.shape
    if n<1 or m<1: raise ValueError('state and input dimensions must be positive')
    actions=np.asarray(actions); trace=np.asarray(trace)
    if actions.ndim!=2 or actions.shape[1]!=m or not len(actions) or trace.ndim!=2 or trace.shape[1]!=m or not len(trace):
        raise ValueError('actions K×m and trace N×m must be nonempty')
    A=mat(A,(n,n),'A'); B=mat(B,(n,m),'B')
    c=vec(np.zeros(n) if c is None else c,n,'c')
    lo=vec(lo,n,'lo'); hi=vec(hi,n,'hi'); x0=vec(x0,n,'x0')
    if any(l>h or not l<=x<=h for l,h,x in zip(lo,hi,x0)):
        raise ValueError('invalid box or initial state outside box')
    acts=mat(actions,actions.shape,'actions')
    tr=mat(trace,trace.shape,'trace')
    if len(set(acts))!=len(acts): raise ValueError('duplicate joint actions')
    if any(u not in set(acts) for u in tr): raise ValueError('trace action outside finite set')
    R=mat(R,(m,m),'R'); psd_terms(R)
    ur=vec(np.zeros(m) if u_ref is None else u_ref,m,'u_ref')
    if cost_type=='quadratic':
        xr=vec(np.zeros(n) if x_ref is None else x_ref,n,'x_ref')
        def terms(M,name):
            return tuple(Term(h,w,dot(h,xr),'quadratic') for w,h in psd_terms(mat(M,(n,n),name)))
        stage=terms(Q,'Q'); terminal=terms(Qf,'Qf')
    elif cost_type=='hill':
        h=vec(H,n,'H')
        t,w,wf=(rat(arr(np.asarray(s).reshape(-1),(1,),name)[0])
                for s,name in [(target,'target'),(weight,'weight'),(terminal_weight,'terminal_weight')])
        if not 0<=t<=1 or min(w,wf)<0 or proj_range(h,lo,hi)[0]<0:
            raise ValueError('Hill requires 0<=target<=1, nonnegative weights and H*x>=0 over hard box')
        stage=(Term(h,w,t,'hill'),) if w else ()
        terminal=(Term(h,wf,t,'hill'),) if wf else ()
    else: raise ValueError('unsupported cost_type (quadratic or hill only)')
    return Model(A,B,c,lo,hi,acts,x0,tr,stage,terminal,R,ur)


def from_mat(path):
    """Strict generic export schema (MAT v7, no squeezed singleton dimensions)."""
    d=loadmat(path)
    def require(name):
        if name not in d: raise ValueError(f'missing MAT field {name}')
        return d[name]
    def string(name):
        return ''.join(np.asarray(require(name)).ravel().astype(str)).strip()
    def scalar(name):
        return arr(np.asarray(require(name)).reshape(-1),(1,),name)[0]
    if scalar('schema_version')!=1: raise ValueError('unsupported MAT schema version')
    cost_type=string('cost_type')
    common={'schema_version','A','B','c','lo','hi','actions','x0','trace','R','u_ref','N','cost_type'}
    allowed=common | ({'Q','Qf','x_ref'} if cost_type=='quadratic' else
                      {'H','target','weight','terminal_weight'} if cost_type=='hill' else set())
    unknown={k for k in d if not k.startswith('__')} - allowed
    if unknown: raise ValueError(f'unsupported MAT fields: {sorted(unknown)}')
    kw=dict(c=require('c'),u_ref=require('u_ref'),cost_type=cost_type)
    if cost_type=='quadratic':
        kw.update(Q=require('Q'),Qf=require('Qf'),x_ref=require('x_ref'))
    elif cost_type=='hill':
        kw.update(H=require('H'),target=scalar('target'),weight=scalar('weight'),
                  terminal_weight=scalar('terminal_weight'))
    m=make_model(*(require(k) for k in ('A','B','lo','hi','actions','x0','trace','R')),**kw)
    if scalar('N')!=m.N: raise ValueError('trace length does not match N')
    return m


def replay(m, trace=None):
    """Check exact feasibility and evaluate the complete discrete sequence."""
    tr=m.trace if trace is None else trace
    if len(tr)!=m.N or any(u not in set(m.actions) for u in tr):
        raise ValueError('wrong horizon or illegal action')
    x=m.x0; xs=[x]; J=F(0)
    for k,u in enumerate(tr):
        J+=m.state_cost(x,k)+m.input_cost(u)
        x=m.step(x,u)
        if not all(l<=v<=h for l,v,h in zip(m.lo,x,m.hi)):
            raise ValueError(f'exact replay violates sampled hard box at stage {k+1}; no feasible upper bound')
        xs.append(x)
    return J+m.state_cost(x,m.N),tuple(xs)


def state_boxes(m,mode,initial_box=None):
    # Default preserves the original nominal certificate. For a regional
    # proof, propagate all feasible starts in the supplied closed box.
    lo,hi=(m.x0,m.x0) if initial_box is None else initial_box
    if len(lo)!=m.n or len(hi)!=m.n or not all(a<=l<=x<=h<=b for a,l,x,h,b in zip(m.lo,lo,m.x0,hi,m.hi)):
        raise ValueError('invalid initial box or LP candidate point outside it')
    if mode=='box': return [(m.lo,m.hi)]*(m.N+1)
    if mode!='reachable': raise ValueError('mode must be box or reachable')
    boxes=[(lo,hi)]
    Bu=[mv(m.B,u) for u in m.actions]
    ou=tuple(zip(*Bu))
    amin=tuple(min(r) for r in ou); amax=tuple(max(r) for r in ou)
    for _ in range(m.N):
        bounds=[proj_range(row,lo,hi) for row in m.A]
        lo=tuple(max(l,floor_dyadic(a+b+c)) for l,(a,_),b,c in zip(m.lo,bounds,amin,m.c))
        hi=tuple(min(h,ceil_dyadic(a+b+c)) for h,(_,a),b,c in zip(m.hi,bounds,amax,m.c))
        if any(l>h for l,h in zip(lo,hi)): raise ValueError('reachable feasible box is empty')
        boxes.append((lo,hi))
    return boxes


def term_data(m,mode,initial_box=None):
    boxes=state_boxes(m,mode,initial_box)
    return [(k,t,*proj_range(t.h,*boxes[k])) for k in range(m.N+1)
            for t in (m.terminal if k==m.N else m.stage)]


def candidate_slopes(m,terms,samples):
    """Untrusted LP. d_k represents min_u {input cost + p_(k+1)^T B u}.
    The drift c is included in the zero-input forward trajectory.
    """
    L=len(terms); N=m.N; na=len(m.actions)
    if not L: return (),None,'no_state_terms'
    A=np.asarray(m.A,float); B=np.asarray(m.B,float); c=np.asarray(m.c,float)
    U=np.asarray(m.actions,float); costs=np.array([float(m.input_cost(u)) for u in m.actions])
    M=lil_matrix((L*samples+N*na,2*L+N)); rhs=np.empty(M.shape[0])
    hs=[np.array(t.h,float) for _,t,_,_ in terms]
    row=0
    for j,(_,t,l,h) in enumerate(terms):
        z=np.linspace(float(l),float(h),samples)
        M[row:row+samples,j]=z.reshape(-1,1)
        M[row:row+samples,L+j]=1
        rhs[row:row+samples]=t.floats(z); row+=samples
    # sensitivity for later state-cost supports to each earlier joint action
    powers=[B]
    for k in range(1,N): powers.append(A@powers[-1])
    for k in range(N):
        for j,(s,_,_,_) in enumerate(terms):
            if s>k:
                M[row:row+na,j]=-(U@(hs[j]@powers[s-k-1])).reshape(-1,1)
        M[row:row+na,2*L+k]=1; rhs[row:row+na]=costs; row+=na
    x=np.asarray(m.x0,float); z0=[x]
    for k in range(N): z0.append(A@z0[-1]+c)
    obj=np.r_[-np.array([hs[j]@z0[k] for j,(k,_,_,_) in enumerate(terms)]),-np.ones(L+N)]
    try:
        result=linprog(obj,A_ub=M.tocsr(),b_ub=rhs,
                       bounds=[(-100,100)]*L+[(None,None)]*(L+N),method='highs')
        if not result.success or not np.all(np.isfinite(result.x)):
            return (F(0),)*L,None,'LP_failed_zero_slope'
        return tuple(map(rat,result.x[:L])),float(-result.fun),'LP_candidate_only'
    except (ValueError,ArithmeticError):
        return (F(0),)*L,None,'LP_failed_zero_slope'


def bernstein(p,l,h):
    n=len(p)-1
    d=[sum((p[i]*comb(i,j)*l**(i-j)*(h-l)**j for i in range(j,n+1)),F(0))
       for j in range(n+1)]
    return tuple(sum((d[j]*F(comb(i,j),comb(n,j)) for j in range(i+1)),F(0))
                 for i in range(n+1))


def split(b):
    left=[b[0]];right=[b[-1]]
    while len(b)>1:
        b=tuple((u+v)/2 for u,v in zip(b,b[1:]))
        left.append(b[0]);right.append(b[-1])
    return tuple(left),tuple(reversed(right))


def prove_nonnegative(p,l,h,max_depth=32,max_boxes=20000):
    if l==h: return sum((v*l**i for i,v in enumerate(p)),F(0))>=0,1
    stack=[(bernstein(p,l,h),0)];count=0
    while stack:
        b,depth=stack.pop();count+=1
        if min(b)>=0: continue
        if b[0]<0 or b[-1]<0 or max(b)<0 or depth>=max_depth or count>=max_boxes:
            return False,count
        left,right=split(b);stack.extend([(left,depth+1),(right,depth+1)])
    return True,count


def hill_polynomial(t,a,b):
    # (1+z^3)^2 * [w*(z^3/(1+z^3)-target)^2 - a*z - b]
    w,y=t.weight,t.target
    p=[F(0)]*8
    p[0]=w*y*y; p[3]=-2*w*y*(1-y);p[6]=w*(1-y)**2
    for i,v in [(0,1),(3,2),(6,1)]:
        p[i]-=b*v;p[i+1]-=a*v
    return p


def quadratic_min(t,a,l,h):
    z=max(l,min(h,t.target+a/(2*t.weight)))
    return t.scalar(z)-a*z


def check_support(t,a,b,l,h):
    if l==h: return b<=t.scalar(l)-a*l,0
    if t.kind=='quadratic': return b<=quadratic_min(t,a,l,h),0
    # Trivial nonnegative-cost support: no Bernstein recursion required.
    if max(a*l+b,a*h+b)<=0: return True,0
    return prove_nonnegative(hill_polynomial(t,a,b),l,h)


def support(t,a,l,h):
    if l==h: return t.scalar(l)-a*l,0,False
    if t.kind=='quadratic': return quadratic_min(t,a,l,h),0,False
    af,w,y=float(a),float(t.weight),float(t.target)
    ll,hh=float(l),float(h); count=0
    # Numerical stationary points and samples only propose the intercept.
    p=np.zeros(10); p[[0,3,6,9]]=-af*np.array([1,3,3,1])
    p[2]-=6*w*y;p[5]+=6*w*(1-y)
    points=np.linspace(ll,hh,257)
    try:
        roots=np.polynomial.polynomial.polyroots(np.trim_zeros(p,trim='b'))
        points=np.r_[points,[v.real for v in roots if abs(v.imag)<1e-7 and ll<=v.real<=hh]]
        guess=float(np.min(t.floats(points)-af*points))
        margin=1e-11*max(1.,abs(guess),w,abs(af))
        for _ in range(12):
            b=rat(guess-margin)
            ok,n=check_support(t,a,b,l,h);count+=n
            if ok: return b,count,False
            margin*=10
    except (ValueError,ArithmeticError,np.linalg.LinAlgError):
        pass
    return min(-a*l,-a*h),count,True


def verify_supports(m,mode,witness,initial_box=None):
    """Independent exact verification of candidate (slope, intercept) pairs.
    Reconstructs the lower function and enumerates ALL joint actions. No LP.
    """
    terms=term_data(m,mode,initial_box)
    if len(witness)!=len(terms): raise ValueError('witness length mismatch')
    ps=[[F(0)]*m.n for _ in range(m.N+1)]
    cs=[F(0)]*(m.N+1); boxes=0
    for (k,t,l,h),(a,b) in zip(terms,witness):
        a,b=F(a),F(b)
        ok,n=check_support(t,a,b,l,h); boxes+=n
        if not ok: raise ValueError(f'affine support not proved at stage {k}')
        ps[k]=list(add(ps[k],tuple(a*v for v in t.h)))
        cs[k]+=b
    p=tuple(ps[-1]);c=cs[-1]; history=[(p,c)]
    AT=transpose(m.A)
    Bu=[mv(m.B,u) for u in m.actions]; Ucost=[m.input_cost(u) for u in m.actions]
    for k in range(m.N-1,-1,-1):
        c+=cs[k]+dot(p,m.c)+min(s+dot(p,b) for s,b in zip(Ucost,Bu))
        p=add(ps[k],mv(AT,p));history.append((p,c))
    return max(F(0),dot(p,m.x0)+c),tuple(reversed(history)),boxes


def certify(m,mode='reachable',samples=1025,initial_box=None):
    if not isinstance(samples,int) or samples<2: raise ValueError('samples must be integer >=2')
    data=term_data(m,mode,initial_box)
    slopes,lp,status=candidate_slopes(m,data,samples)
    witness=[];boxes=fallbacks=0
    for (_,t,l,h),a in zip(data,slopes):
        b,n,fb=support(t,a,l,h);boxes+=n;fallbacks+=int(fb)
        witness.append((str(a),str(b)))
    low,history,proof_boxes=verify_supports(m,mode,witness,initial_box)
    return low,history,dict(mode=mode,lp_candidate=lp,lp_status=status,bernstein_boxes=proof_boxes,
                            candidate_bernstein_boxes=boxes,fallbacks=fallbacks,
                            lp_samples_per_term=samples,witness=witness)


def outward_float(x,upper):
    f=float(x)
    if not isfinite(f): raise ArithmeticError('bound outside binary64 output range')
    if (upper and F(f)<x) or (not upper and F(f)>x):
        f=nextafter(f,inf if upper else -inf)
    if not isfinite(f): raise ArithmeticError('bound outside binary64 output range')
    return f


def decimal_bound(x,upper,digits=12):
    s=10**digits; n=(x*s).__ceil__() if upper else (x*s).__floor__()
    sign='-' if n<0 else ''; n=abs(n)
    return f'{sign}{n//s}.{n%s:0{digits}d}'


def result_row(m,mode,samples,upper,witness=None):
    start=perf_counter()
    if witness is None: low,_,meta=certify(m,mode,samples)
    else:
        low,_,boxes=verify_supports(m,mode,witness)
        meta=dict(mode=mode,lp_status='witness_reverified',lp_candidate=None,
                  bernstein_boxes=boxes,candidate_bernstein_boxes=0,fallbacks=None,
                  lp_samples_per_term=None,witness=witness)
    gap=upper-low
    if gap<0: raise ArithmeticError('negative gap: inconsistent certificate')
    rel=gap/abs(upper)*100 if upper else None
    return dict(**meta,lower_bound=outward_float(low,False),upper_bound=outward_float(upper,True),
                gap_upper=outward_float(gap,True),relative_gap_pct=None if rel is None else outward_float(rel,True),
                lower_decimal=decimal_bound(low,False),upper_decimal=decimal_bound(upper,True),
                gap_decimal=decimal_bound(gap,True),seconds=perf_counter()-start)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mat',required=True,type=Path)
    p.add_argument('--json',required=True,type=Path)
    p.add_argument('--mode',choices=['box','reachable','both'],default='reachable')
    p.add_argument('--samples',type=int,default=1025)
    p.add_argument('--verify-witness',type=Path,help='recheck a previously generated JSON, no LP')
    a=p.parse_args()
    # Refuse to overwrite the input or claim success after an invalid replay.
    if a.mat.resolve()==a.json.resolve() or (a.verify_witness and a.verify_witness.resolve()==a.json.resolve()):
        p.error('input and output must differ')
    if a.json.exists(): p.error('output already exists; choose a fresh JSON path')
    digest=sha256(a.mat.read_bytes()).hexdigest()
    m=from_mat(a.mat); upper,_=replay(m)
    modes=['box','reachable'] if a.mode=='both' else [a.mode]
    if a.verify_witness:
        prior=json.loads(a.verify_witness.read_text())
        if prior['model_sha256']!=digest: raise ValueError('witness model file hash mismatch')
        # Verify all support inequalities and recompute; ignore prior reported bounds.
        rows=[result_row(m,r['mode'],a.samples,upper,r['witness']) for r in prior['results']]
    else:
        rows=[result_row(m,mode,a.samples,upper) for mode in modes]
    # choose using directed reported lower bound; ties are harmless
    best=max(rows,key=lambda r:r['lower_bound'])
    out=dict(schema_version=1,certified=True,model_sha256=digest,n_states=m.n,
             n_inputs=len(m.u_ref),n_actions=len(m.actions),N=m.N,
             scope='exact exported sampled model; nominal x0 and feasible prescribed action sequence',
             reference='nonnegative hard-box constrained finite-action OCP',
             results=rows,best=best)
    a.json.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    for r in rows:
        print(f"{r['mode']}: lower {r['lower_decimal']}, upper {r['upper_decimal']}, gap <= {r['gap_decimal']}; {r['seconds']:.3f} s")
    print('Sampled hard-box feasibility and nominal gap only; no ODE/intersample/region or arbitrary callback proof.')

if __name__=='__main__': main()
