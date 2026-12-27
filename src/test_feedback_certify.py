"""Exact small-model feedback tests and witness/fixture regressions."""
from dataclasses import replace
from fractions import Fraction as F
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import subprocess
import sys
import unittest
import numpy as np
from scipy.io import savemat
from yadpf_certify import make_model, from_mat, Term, dot, verify_supports
from yadpf_certify_feedback import (Lookup, validate_lookup, intersect_cells,
    scalar_upper, exact_feedback_replay, certify_cell, load_feedback)
from test_yadpf_certify import exhaustive, mat_payload
BASE=Path(__file__).resolve().parent
BENCH=BASE/'benchmarks'

class FeedbackTests(unittest.TestCase):
    def toy(self):
        # Policy switches at0; action influences next state, so subsequent
        # decisions cannot in general be selected from x0 alone.
        m=make_model([[.5]],[[.25]],[-1],[1],[[-1],[0],[1]],[0],[[0],[0],[0]],[[.03125]],
                     Q=[[1]],Qf=[[2]],x_ref=[.25])
        p=validate_lookup(m,Lookup(((F(0),),),np.array([[2,0],[2,0],[2,0]])))
        return m,p

    def test_right_tie_and_online_change(self):
        m,p=self.toy()
        self.assertEqual(p.action(0,(F(0),)),0)
        self.assertEqual(list(intersect_cells(m,p,(F(0),),(F(0),)))[0][0],(1,))
        self.assertEqual(len(list(intersect_cells(m,p,(F(-1,8),),(F(0),)))),2)
        _,_,ids=exact_feedback_replay(m,p)
        self.assertEqual(ids,[1,3,1])
        m=replace(m,x0=(F(-1,8),))
        self.assertNotEqual(exact_feedback_replay(m,p)[2],ids)

    def test_region_against_exhaustive(self):
        m,p=self.toy();lo=(F(-1,4),);hi=(F(1,4),)
        row,b=certify_cell(m,p,lo,hi,samples=33)
        _,b2=certify_cell(m,p,lo,hi,lower=row)
        self.assertEqual(b,b2)
        self.assertGreater(row['peak_boxes'],1)
        _,hist,_=verify_supports(m,'reachable',row['lower_witness'],(lo,hi))
        for i in range(-32,33):
            x=(F(i,128),);q=replace(m,x0=x)
            J,margin,_=exact_feedback_replay(q,p)
            opt=min(v[0] for v in exhaustive(q))
            self.assertGreaterEqual(margin,b[3])
            self.assertLessEqual(dot(hist[0][0],x)+hist[0][1],opt)
            self.assertLessEqual(J,b[1]);self.assertLessEqual(J-opt,b[2])
        row['lower_witness'][0]=['0','100000']
        with self.assertRaisesRegex(ValueError,'not proved'):
            certify_cell(m,p,lo,hi,lower=row)

    def test_policy_independent_lower_reuse(self):
        m,p=self.toy();lo=(F(-1,4),);hi=(F(1,4),)
        row,b=certify_cell(m,p,lo,hi,samples=33)
        other=validate_lookup(m,Lookup(p.cuts,np.ones_like(p.table)))
        row2,b2=certify_cell(m,other,lo,hi,lower=row)
        self.assertEqual(b[0],b2[0])
        self.assertEqual(row2['lp_status'],'lower_witness_reverified')
        self.assertNotEqual(b[1:3],b2[1:3])
        for x in [lo,hi,(F(0),)]:
            q=replace(m,x0=x);J,_,_=exact_feedback_replay(q,other)
            opt=min(v[0] for v in exhaustive(q))
            self.assertLessEqual(J-opt,b2[2])

    def test_active_sampled_box_and_rejection(self):
        # State constraint is active: not every legal action is safe.
        m=make_model([[1]],[[1]],[-1],[1],[[-1],[0],[1]],[0],[[0],[0]],[[.125]],
                     Q=[[1]],Qf=[[1]])
        p=validate_lookup(m,Lookup(((F(0),),),np.array([[2,0],[2,0]])))
        _,b=certify_cell(m,p,(F(-1),),(F(1),),samples=33)
        self.assertGreaterEqual(b[3],0)
        bad=validate_lookup(m,Lookup(((F(0),),),np.full((2,2),2)))
        with self.assertRaisesRegex(ValueError,'cannot prove sampled safety'):
            certify_cell(m,bad,(F(-1,4),),(F(1,4),),samples=33)
        with self.assertRaisesRegex(ValueError,'exact feedback violates'):
            exact_feedback_replay(replace(m,x0=(F(1,4),)),bad)
        with self.assertRaisesRegex(ValueError,'budget exceeded'):
            certify_cell(m,p,(F(-1),),(F(1),),samples=33,max_boxes=1)

    def test_hill_rational_bernstein_ratio(self):
        t=Term((F(1),),F(3),F(2,5),'hill')
        for l,h,a,b in [(F(0),F(2),F(3,7),F(1,8)),
                         (F(9,10),F(11,10),F(-2,9),F(-1,8)),
                         (F(0),F(0),F(1),F(0))]:
            upper=scalar_upper(t,a,b,l,h,4)
            for j in range(101):
                z=l+(h-l)*F(j,100)
                self.assertLessEqual(t.scalar(z)-a*z-b,upper)

    def test_invalid_lookup(self):
        m,p=self.toy()
        for cuts,table in [(((F(0),F(0)),),np.zeros((3,3))),
                           (((F(1),),),p.table), (p.cuts,p.table+100),
                           (p.cuts,p.table+.5), (p.cuts,np.zeros((2,2)))]:
            with self.assertRaises(ValueError):validate_lookup(m,Lookup(cuts,table))

    def test_mat_cli_and_hash(self):
        m,p=self.toy()
        with TemporaryDirectory() as td:
            d=Path(td);mp=d/'m.mat';fp=d/'f.mat';out=d/'out.json';out2=d/'recheck.json'
            savemat(mp,mat_payload(m,cost_type='quadratic',Q=[[1]],Qf=[[2]],x_ref=[.25]),oned_as='column')
            payload=dict(schema_version=1,region_lo=[-.25],region_hi=[.25],cell_lo=[[-.25]],cell_hi=[[.25]],
                         cut_counts=[1],cuts=[0],action_ids=p.table+1)
            savemat(fp,payload)
            base=[sys.executable,str(BASE/'yadpf_certify_feedback.py'),'--mat',str(mp),'--feedback',str(fp)]
            subprocess.run(base+['--json',str(out),'--samples','33'],check=True,capture_output=True)
            subprocess.run(base+['--json',str(out2),'--verify-witness',str(out)],check=True,capture_output=True)
            a,b=json.loads(out.read_text()),json.loads(out2.read_text())
            self.assertEqual(a['gap_decimal'],b['gap_decimal'])
            self.assertEqual(a['peak_boxes'],b['peak_boxes'])
            payload['action_ids']=np.zeros((3,2));savemat(fp,payload)
            r=subprocess.run(base+['--json',str(d/'bad.json')],capture_output=True)
            self.assertNotEqual(r.returncode,0);self.assertFalse((d/'bad.json').exists())
            payload['action_ids']=np.ones((3,2));savemat(fp,payload)
            r=subprocess.run(base+['--json',str(d/'bad.json'),'--verify-witness',str(out)],capture_output=True)
            self.assertNotEqual(r.returncode,0);self.assertFalse((d/'bad.json').exists())

    def test_benchmark_witnesses(self):
        for name,model in [('pk2d','pk2d'),('affine','affine_region_model'),('pk4d','pk4d')]:
            m=from_mat(BENCH/f'{model}.mat')
            lookup,cells=load_feedback(BENCH/f'{name}_feedback.mat',m)
            prior=json.loads((BENCH/f'{name}_feedback_certificate.json').read_text())
            for (l,h),old in zip(cells,prior['cells']):
                row,b=certify_cell(m,lookup,l,h,lower=old)
                self.assertEqual(row['gap_decimal'],old['gap_decimal'])
                # Exact policy replay at region endpoints: independent check,
                # not needed by the regional proof itself.
                for x in [l,h]:
                    J,margin,_=exact_feedback_replay(replace(m,x0=x),lookup)
                    self.assertLessEqual(J,b[1]);self.assertGreaterEqual(margin,b[3])
            print(name,'rechecked gap',prior['gap_decimal'],flush=True)

if __name__=='__main__':unittest.main(verbosity=2)
