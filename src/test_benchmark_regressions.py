"""Recompute the prior independent nominal benchmark fixtures; no legacy code."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import subprocess
import sys
from yadpf_certify import from_mat, replay, result_row

BASE=Path(__file__).resolve().parent
expected={
    'pk2d':(3.339700333749,3.338442239063,.001258094686),
    'pk4d':(1.099160010598,1.097275345544,.001884665054),
}
for name,(upper,lower,gap) in expected.items():
    path=BASE/'benchmarks'/f'{name}.mat'
    m=from_mat(path); J,_=replay(m)
    for mode in ['box','reachable']:
        row=result_row(m,mode,1025,J)
        print(name,mode,row['lower_decimal'],row['upper_decimal'],row['gap_decimal'],
              f"{row['seconds']:.3f} s",flush=True)
        if mode=='reachable':
            for key,target in [('upper_bound',upper),('lower_bound',lower),('gap_upper',gap)]:
                # Numerical regression tolerates minor LP candidate differences;
                # exact verification (not this tolerance) is the proof.
                assert abs(row[key]-target)<2e-8,(name,key,row[key],target)
    with TemporaryDirectory() as td:
        out=Path(td)/'rechecked.json'
        subprocess.run([sys.executable,str(BASE/'yadpf_certify.py'),'--mat',str(path),
                        '--json',str(out),'--verify-witness',
                        str(BASE/'benchmarks'/f'{name}_certificate.json')],check=True)
        verified=json.loads(out.read_text())
        assert abs(verified['best']['gap_upper']-gap)<2e-8
print('Both previous nominal benchmark regressions and saved witness rechecks PASS.')
