"""Temporary fixtures only. Exercise invalidation, deduplication and refusal paths."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import tempfile
import traceback
import zipfile

# Surface the failing fixture line without dumping the environment or a full path.
def annotate(kind, value, tb):
    lines = [f for f in traceback.extract_tb(tb) if f.filename == __file__]
    if lines:
        line = lines[-1].lineno
        caller = lines[-2].lineno if len(lines)>1 else line
        code = getattr(value, 'errno', None)
        category = str(value).split(':', 1)[0]
        if not category.isidentifier() or not category.endswith('Error'):
            category = kind.__name__
        print(f'::error file=tools/test_tools.py,line={line}::{category} in fixture line {caller} (errno {code})', flush=True)
    sys.__excepthook__(kind, value, tb)

if os.environ.get('GITHUB_ACTIONS') == 'true':
    sys.excepthook = annotate

root = Path(__file__).resolve().parents[1]
rel = Path('FTC_Robot_Project/FTCRobotController')
with tempfile.TemporaryDirectory(dir=os.environ.get('RUNNER_TEMP')) as t:
    tmp = Path(t)
    app = tmp/rel
    for p in ('tools/ftc.py',rel/'research/studio/registry.json',rel/'research/studio/analysis.py',
              rel/'research/HARDWARE_CHARACTERIZATION.md'):
        (tmp/p).parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(root/p,tmp/p)
    java = app/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Example.java'
    java.parent.mkdir(parents=True)
    java.write_text('class Example {\n public void first() {}\n}')
    def run(*args, fail=False):
        r=subprocess.run([sys.executable,'-I','-B','-X','utf8',tmp/'tools/ftc.py',*args],
                         cwd=tmp, capture_output=True, text=True, encoding='utf8')
        if fail:
            assert r.returncode and 'hash mismatch' in r.stderr, r.stderr
        else:
            assert not r.returncode,r.stderr
            return json.loads(r.stdout)
    assert run('context','Example')['reparsed']==1
    assert run('context','Example')['reparsed']==0
    java.write_text('class Example {\n public void replaced() {}\n}')
    assert 'replaced' in run('context','Example')['methods']
    def make(data, bad=False):
        name='FlywheelLab-Cal1039-123.csv'
        m=dict(path='raw/'+name,name=name,device='fake',version='V10.3.9',modified_utc='2026-01-01T00:00:00Z',
               sha256='wrong' if bad else hashlib.sha256(data).hexdigest(),bytes=len(data))
        with zipfile.ZipFile(tmp/'data.zip','w') as z:
            z.writestr(m['path'],data)
            z.writestr('manifest.json',json.dumps([m,m]))
    args=['analyze','latest','--archive',tmp/'data.zip']
    make(b't_s,rpm\n0,120\n')
    a=run(*args)
    assert a['parsed']==1 and a['latest']['hardware']=='unknown'
    assert run(*args)['parsed']==0
    with sqlite3.connect(tmp/'.ftc-local/index.sqlite') as db:
        db.execute("update cache set payload='invalid'")
    db.close()
    assert run(*args)['latest']==a['latest']
    make(b't_s,rpm\n0,125\n')
    assert run(*args)['latest']['peak']==125
    with (app/'research/studio/registry.json').open('a') as f:
        f.write('\n')
    assert run(*args)['parsed']==1
    make(b't_s,rpm\n0,125\n',True)
    run(*args,fail=True)
print('Source refresh, deduplication, private profile, corruption, data and model invalidation passed')
