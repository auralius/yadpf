"""Regional exact arithmetic, coverage, feasibility and witness regression checks."""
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
from yadpf_certify import make_model,replay,verify_supports,dot,from_mat
from yadpf_certify_region import (certify_cell,validate_partition,load_region,
                                  upper_bounds)
from test_yadpf_certify import signed_model,exhaustive,mat_payload


def centers_opt(m,l,h):
    center=tuple((a+b)/2 for a,b in zip(l,h))
    q=replace(m,x0=center)
    return min(exhaustive(q),key=lambda v:v[0])[2]


class RegionalTests(unittest.TestCase):
    def check_points(self,m,l,h,tr,gap,row):
        center=tuple((a+b)/2 for a,b in zip(l,h))
        q=replace(m,x0=center,trace=tr)
        _,hist,_=verify_supports(q,'reachable',row['lower_witness'],(l,h))
        p,c=hist[0]
        points=product(*[(a,(a+b)/2,b) for a,b in zip(l,h)])
        for x in points:
            model=replace(m,x0=x,trace=tr)
            J,_=replay(model)
            opt=min(s[0] for s in exhaustive(model))
            self.assertLessEqual(dot(p,x)+c,opt)
            self.assertLessEqual(J-opt,gap)
            self.assertLessEqual(J,F(row['upper_decimal']))

    def test_signed_atlas(self):
        m=signed_model();x=m.x0
        lo=tuple(v-F(1,32) for v in x); hi=tuple(v+F(1,32) for v in x)
        axes=[list(zip([l,v],[v,h])) for l,v,h in zip(lo,x,hi)]
        cells=[tuple(zip(*pair)) for pair in product(*axes)]
        validate_partition(m,lo,hi,cells)
        for l,h in cells:
            tr=centers_opt(m,l,h)
            row,b=certify_cell(m,l,h,tr,samples=65)
            row2,b2=certify_cell(m,l,h,tr,prior=row)
            self.assertEqual(b,b2)
            self.assertEqual(row['upper_witness']['method'],'quadratic_vertices')
            self.assertEqual(row['upper_witness']['vertices'],4)
            self.check_points(m,l,h,tr,b[2],row)
        print('4-cell signed two-input atlas: exact feasibility, 36 initial-state points x 216 sequences, witness recheck')

    def test_partition_rejections(self):
        m=signed_model();l=(F(-1),F(-1));h=(F(1),F(1));mid=F(0)
        cells=[(l,(mid,h[1])),((mid,l[1]),h)]
        self.assertEqual(len(validate_partition(m,l,h,cells)),2)
        for bad in [cells[:1],cells+cells[:1],[(l,(F(-1,8),h[1])),cells[1]],
                    [(l,(F(1,8),h[1])),cells[1]]]:
            with self.assertRaises(ValueError):validate_partition(m,l,h,bad)

    def test_reject_unsafe_cell(self):
        # Action 1 is feasible from center -0.5, not from whole [-1,0.25].
        m=make_model([[1]],[[1]],[-1],[1],[[0],[1]],[-.5],[[1]],[[0]],Q=[[1]],Qf=[[1]])
        with self.assertRaisesRegex(ValueError,'infeasible somewhere'):
            certify_cell(m,(F(-1),),(F(1,4),),m.trace,samples=33)

    def test_hill_upper_and_tamper(self):
        m=make_model([[.5,.125],[.25,.5]],[[.5],[.125]],[0,0],[2,2],[[0],[.5],[1]],
            [.125,.25],[[1],[.5],[0]],[[.01]],cost_type='hill',H=[.5,.5],
            target=.375,weight=2,terminal_weight=5)
        l=(F(0),F(1,8));h=(F(1,4),F(3,8));tr=m.trace
        row,b=certify_cell(m,l,h,tr,samples=65)
        self.assertEqual(row['upper_witness']['method'],'affine_majorants')
        self.check_points(m,l,h,tr,b[2],row)
        _,b2=certify_cell(m,l,h,tr,prior=row)
        self.assertEqual(b,b2)
        row['upper_witness']['supports'][0]=['0','-10000']
        with self.assertRaisesRegex(ValueError,'upper support'):certify_cell(m,l,h,tr,prior=row)

    def test_singleton_nominal(self):
        m=signed_model()
        row,b=certify_cell(m,m.x0,m.x0,m.trace,samples=65)
        J,_=replay(m)
        self.assertEqual(b[1],J)
        self.assertEqual(row['upper_witness']['vertices'],1)

    def test_mat_cli(self):
        m=make_model([[.5]],[[.25]],[-1],[1],[[-1],[0],[1]],[0],[[0],[0]],[[.125]],
                     Q=[[1]],Qf=[[2]],x_ref=[.5])
        with TemporaryDirectory() as temp:
            d=Path(temp);mp=d/'ocp.mat';rp=d/'region.mat';out=d/'result.json';out2=d/'recheck.json'
            savemat(mp,mat_payload(m,cost_type='quadratic',Q=[[1]],Qf=[[2]],x_ref=[.5]),oned_as='column')
            rg=dict(schema_version=1,region_lo=[-.125],region_hi=[.125],
                    cell_lo=[[-.125],[0]],cell_hi=[[0],[.125]],traces=np.zeros((2,1,2)))
            savemat(rp,rg,oned_as='row')
            base=[sys.executable,str(Path(__file__).with_name('yadpf_certify_region.py')),'--mat',str(mp),'--region',str(rp)]
            subprocess.run(base+['--json',str(out),'--samples','33'],check=True,capture_output=True)
            subprocess.run(base+['--json',str(out2),'--verify-witness',str(out)],check=True,capture_output=True)
            a,b=json.loads(out.read_text()),json.loads(out2.read_text())
            self.assertEqual(a['gap_decimal'],b['gap_decimal'])
            self.assertEqual(a['n_cells'],2)
            rg['cell_lo'][1][0]=.0625; savemat(rp,rg,oned_as='row')
            r=subprocess.run(base+['--json',str(d/'bad.json')],capture_output=True)
            self.assertNotEqual(r.returncode,0);self.assertFalse((d/'bad.json').exists())
            r=subprocess.run(base+['--json',str(d/'bad2.json'),'--verify-witness',str(out)],capture_output=True)
            self.assertNotEqual(r.returncode,0);self.assertFalse((d/'bad2.json').exists())
            # Single cell and scalar input with singleton third dimension.
            rg.update(cell_lo=[[-.125]],cell_hi=[[.125]],traces=np.zeros((2,1)))
            savemat(rp,rg,oned_as='row')
            self.assertEqual(len(load_region(rp,m)[2]),1)

if __name__=='__main__':unittest.main(verbosity=2)
