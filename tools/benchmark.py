"""Cold versus warm CLI proxy, with identical outputs required. Private data stays local."""
from pathlib import Path
import json
import subprocess as sp
import sys
import time

root = Path(__file__).resolve().parents[1]


def run(args):
    t = time.perf_counter()
    data = sp.check_output([sys.executable,'-B',root/'tools/ftc.py',*args],cwd=root)
    return json.loads(data),round(1000*(time.perf_counter()-t)),len(data)


for args in ['context flywheel','analyze latest','compare V10.3.8 V10.3.9',
             'context HomeShotRoutine','context resume','simulate flywheel']:
    a, cold, size = run([*args.split(),'--fresh'])
    b, warm, compact = run(args.split())
    field = next(k for k in ['reparsed','parsed','cached'] if k in a)
    work = [a.pop(field),b.pop(field)]
    assert a==b and work[0]!=work[1],args
    print(args,cold,warm,size,compact,field,work)
