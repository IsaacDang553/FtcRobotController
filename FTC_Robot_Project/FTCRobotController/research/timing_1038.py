"""Reproduce the V10.3.8 baseline from the frozen Lab ZIP. Standard library only."""
import csv
from collections import Counter
import hashlib
import io
import json
import math
from pathlib import Path
import re
from statistics import correlation, mean, quantiles
import sys
import zipfile

DIGEST = '9cf949317a0aa280c359e4a3c648409946641353d7760c90c7ad5e16fa1e1c89'
path = Path(sys.argv[1]) if len(sys.argv)>1 else Path.home()/'Documents/FTC-V1038-9cf94931.zip'
if hashlib.sha256(path.read_bytes()).hexdigest()!=DIGEST:
    raise ValueError('Use the unchanged frozen snapshot '+DIGEST)
files = {}
with zipfile.ZipFile(path) as z:
    if z.testzip(): raise ValueError('CRC failure')
    for m in json.loads(z.read('manifest.json')):
        b = z.read(m['path'])
        if hashlib.sha256(b).hexdigest()!=m['sha256']:raise ValueError(m['path'])
        name = m['name']
        if name.endswith('.csv') and '1038-' in name:
            if name in files:raise ValueError('Ambiguous revision '+name)
            files[name]=list(csv.DictReader(io.StringIO(b.decode('utf-8-sig'),newline='')))
observations = {r['sample_file']:r for name,rows in files.items() if 'Observation-' in name for r in rows}
times, ready, pulses, recovery, cap_errors, peaks = [],[],[],[],[],[]
for name,rows in sorted(files.items()):
    if not re.fullmatch(r'FlywheelLab-Cal1038-\d+\.csv',name):continue
    obs = observations[name]
    events = files[name[:-4]+'-events.csv']
    timing = files[name[:-4]+'-timing.csv']
    times.extend(timing)
    valid = [r for r in rows if math.isfinite(float(r['dt_s']))]
    peaks.append(max(float(r['rpm']) for r in rows))
    ready.extend(r for r in valid if r['ready']=='true')
    starts = {e['pulse']:float(e['call_return_s']) for e in events if e['event']=='ON'}
    print(name,obs['shutdown'],obs['observed_exits'],obs['operator_confirmed'],len(starts),'ON',len(timing),'cycles')
    if obs['shutdown']=='TIMING_FAULT':print(timing[-1])
    for e in events:
        if e['event'] not in ('OFF','OFF_CLEANUP'):continue
        off = float(e['call_return_s'])
        duration = (off-starts[e['pulse']])*1000
        pulses.append(duration)
        if 'Cap reached' in e['status']:cap_errors.append(duration-float(obs['pulse_setting_ms']))
        next_on = min((t for t in starts.values() if t>off),default=math.inf)
        first = next((float(r['t_s']) for r in valid if off<float(r['t_s'])<next_on and r['ready']=='true'),None)
        if first is not None:recovery.append(first-off)
print(len(files),'files',len(times),'cycles',Counter(o['shutdown'] for o in observations.values()))
print('Confirmed exits',sum(int(o['observed_exits']) for o in observations.values() if o['operator_confirmed']=='true'))
print('Peaks',peaks,'ready rows',len(ready),'mean raw',mean(float(r['rpm']) for r in ready),
      'filtered RMSE',math.sqrt(mean((float(r['filtered_rpm'])-2250)**2 for r in ready)))
print('Transfer ms', [round(d,3) for d in pulses],'cap overshoot ms',list(map(lambda v:round(v,3),cap_errors)))
print('Recovery',len(recovery),'mean seconds',mean(recovery),'censored',len(pulses)-len(recovery))

def report(label,values):
    q=quantiles(values,n=100,method='inclusive')
    print(f'{label:24} n={len(values)} mean={mean(values):.3f} p95={q[94]:.3f} p99={q[98]:.3f} max={max(values):.3f}')

report('interval_ms',[float(r['dt_s'])*1000 for r in times])
for k in times[0]:
    if k.endswith('_ms'):
        values=[float(r[k]) for r in times if math.isfinite(float(r[k]))]
        if values:report(k,values)
print('Pearson aux vs age',correlation([float(r['aux_ms']) for r in times],[float(r['age_ms']) for r in times]))
# Counterfactual only. Keep the recorded work unchanged and vary the following wait.
# Drop terminal cycles (their work includes cleanup) and ignore feed-specific early wakes.
work=[float(r['cycle_ms']) for r in times if r['status']=='OK']
report('fixed 45 simulation',[x+45 for x in work])
report('fixed 10 simulation',[x+10 for x in work])
report('paced 65 simulation',[x+max(1,min(45,math.ceil(65-x))) for x in work])
