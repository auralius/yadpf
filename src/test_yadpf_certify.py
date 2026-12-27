"""Regression and exact small-horizon checks; not a formal software audit."""
import itertools
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from fractions import Fraction as F
import numpy as np
from scipy.io import savemat
from yadpf_certify import (make_model, replay, certify, verify_supports, state_boxes,
                           dot, term_data, check_support, result_row, from_mat,
                           psd_terms, decimal_bound, outward_float)

def signed_model(trace=None):
    return make_model([[.5,-.25],[.125,.5]], [[.25,-.125],[0,.25]],
                      [-1,-1], [1,1], [[a,b] for a,b in itertools.product([-1,0,1],[-.5,.5])],
                      [.25,-.125], [[0,.5]]*3 if trace is None else trace,
                      [[.125,.0625],[.0625,.25]],c=[.125,-.0625],u_ref=[0,.25],
                      Q=[[1,.5],[.5,1]],Qf=[[2,-1],[-1,2]],x_ref=[.5,-.25])

def mat_payload(m,**fields):
    return dict(schema_version=1,A=np.array(m.A,float),B=np.array(m.B,float),
                c=np.array(m.c,float),lo=np.array(m.lo,float),hi=np.array(m.hi,float),
                actions=np.array(m.actions,float),x0=np.array(m.x0,float),
                trace=np.array(m.trace,float),R=np.array(m.R,float),
                u_ref=np.array(m.u_ref,float),N=m.N,**fields)

def exhaustive(m):
    feasible=[]
    for us in itertools.product(m.actions,repeat=m.N):
        try: J,xs=replay(m,us)
        except ValueError: continue
        feasible.append((J,xs,us))
    return feasible

class Tests(unittest.TestCase):
    def check_all(self,m):
        fs=exhaustive(m)
        self.assertTrue(fs)
        opt=min(v[0] for v in fs)
        for mode in ['box','reachable']:
            lower,H,meta=certify(m,mode,65)
            lower2,H2,_=verify_supports(m,mode,meta['witness'])
            self.assertEqual((lower,H),(lower2,H2))
            self.assertLessEqual(lower,opt)
            self.assertLessEqual(opt,replay(m)[0])
            boxes=state_boxes(m,mode)
            for J,xs,us in fs:
                sum_r=F(0)
                for k,x in enumerate(xs):
                    l,h=boxes[k]
                    self.assertTrue(all(a<=b<=c for a,b,c in zip(l,x,h)))
                    p,b=H[k];val=dot(p,x)+b
                    if k==m.N: self.assertLessEqual(val,m.state_cost(x,k))
                    else:
                        pn,bn=H[k+1]
                        self.assertLessEqual(val,m.state_cost(x,k)+m.input_cost(us[k])+dot(pn,xs[k+1])+bn)
            # each witness must hold on all of its declared projection interval
            for (_,t,l,h),(a,b) in zip(term_data(m,mode),meta['witness']):
                self.assertTrue(check_support(t,F(a),F(b),l,h)[0])
        return len(fs)

    def test_signed_multi_input_full_psd(self):
        m=signed_model()
        self.assertEqual(self.check_all(m),216)
        print('Signed affine drift + 2 inputs + non-diagonal Q/R/Qf: 216 exact feasible sequences, both modes')

    def test_active_box(self):
        m=make_model([[1]],[[1]],[-1],[1],[[-1],[0],[1]],[0],[[1],[-1],[0]],[[.125]],
                     Q=[[1]],Qf=[[2]],x_ref=[.5])
        count=self.check_all(m)
        self.assertLess(count,27)
        with self.assertRaisesRegex(ValueError,'violates sampled hard box'):
            replay(m,((F(1),),(F(1),),(F(1),)))
        print(f'Active sampled box: {count}/27 feasible sequences, infeasible replay rejected')

    def test_hill_nonconvex(self):
        m=make_model([[.5,.125],[.25,.5]],[[.5],[.125]],[0,0],[2,2],[[0],[.5],[1]],
                     [.125,.25],[[1],[.5],[0]],[[.01]],cost_type='hill',H=[.5,.5],
                     target=.375,weight=2,terminal_weight=5)
        self.assertEqual(self.check_all(m),27)
        print('Non-default Hill projection, target, weights: 27 feasible sequences, both modes')

    def test_zero_state_cost(self):
        m=make_model([[.5]],[[.25]],[-1],[1],[[-1],[0],[1]],[0],[[0],[0]],[[0]],
                     Q=[[0]],Qf=[[0]])
        self.assertEqual(self.check_all(m),9)
        row=result_row(m,'reachable',17,F(0))
        self.assertIsNone(row['relative_gap_pct'])
        self.assertEqual(row['gap_upper'],0)

    def test_invalid_models(self):
        for bad in [((F(1),F(2)),(F(2),F(1))),((F(0),F(1)),(F(1),F(0))),
                    ((F(1),F(1)),(F(0),F(1)))]:
            with self.assertRaises(ValueError): psd_terms(bad)
        m=signed_model(); _,_,meta=certify(m,samples=33)
        w=meta['witness'].copy();w[0]=('0','10000')
        with self.assertRaisesRegex(ValueError,'not proved'): verify_supports(m,'reachable',w)
        with self.assertRaises(ValueError):
            make_model([[1]],[[1]],[-1],[1],[[0]],[0],[[0]],[[0]],
                       cost_type='hill',H=[1])

    def test_decomposition(self):
        M=((F(1),F(1,3),F(2)),(F(1,3),F(2),F(2,3)),(F(2),F(2,3),F(4)))
        ts=psd_terms(M)
        self.assertEqual(tuple(tuple(sum(w*h[i]*h[j] for w,h in ts)
                                     for j in range(3)) for i in range(3)),M)

    def test_directed_output(self):
        for x in [F(-1,3),F(0),F(1,3),F(999999999999,999999999991)]:
            self.assertLessEqual(F(decimal_bound(x,False)),x)
            self.assertGreaterEqual(F(decimal_bound(x,True)),x)
            self.assertLessEqual(F(outward_float(x,False)),x)
            self.assertGreaterEqual(F(outward_float(x,True)),x)

    def test_mat_cli_and_witness(self):
        # MATLAB uses numeric columns/rows; singleton matrix shapes must survive.
        m=make_model([[.5]],[[.25]],[-1],[1],[[-1],[0],[1]],[.125],[[1],[0]],[[.125]],
                     Q=[[1]],Qf=[[2]],x_ref=[.5])
        with tempfile.TemporaryDirectory() as d:
            d=Path(d); path=d/'ocp.mat'; out=d/'certificate.json'; check=d/'checked.json'
            savemat(path,mat_payload(m,cost_type='quadratic',Q=[[1]],Qf=[[2]],x_ref=[.5]),oned_as='column')
            self.assertEqual(m,from_mat(path))
            script=Path(__file__).with_name('yadpf_certify.py')
            base=[sys.executable,str(script),'--mat',str(path)]
            subprocess.run(base+['--json',str(out),'--mode','both','--samples','33'],check=True,capture_output=True)
            subprocess.run(base+['--json',str(check),'--verify-witness',str(out)],check=True,capture_output=True)
            a,b=json.loads(out.read_text()),json.loads(check.read_text())
            self.assertEqual(a['best']['gap_decimal'],b['best']['gap_decimal'])
            self.assertEqual(b['best']['lp_status'],'witness_reverified')
            a['results'][0]['witness'][0]=['0','9999']; out.write_text(json.dumps(a))
            res=subprocess.run(base+['--json',str(d/'bad.json'),'--verify-witness',str(out)],capture_output=True)
            self.assertNotEqual(res.returncode,0)
            self.assertFalse((d/'bad.json').exists())
            # Also reject export with illegal traced action.
            p=mat_payload(m,cost_type='quadratic',Q=[[1]],Qf=[[2]],x_ref=[.5])
            p['trace'][0,0]=.25; savemat(path,p,oned_as='column')
            with self.assertRaisesRegex(ValueError,'outside finite set'): from_mat(path)

if __name__=='__main__': unittest.main(verbosity=2)
