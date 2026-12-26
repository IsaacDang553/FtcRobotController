"""Compact, offline repository queries. Cache only disposable derived records."""
import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import platform
import re
import sqlite3
import statistics
import subprocess as sp
import sys
import time
import zipfile
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT/'FTC_Robot_Project/FTCRobotController'
JAVA = APP/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
R = APP/'research'
REG = R/'studio/registry.json'
CACHE = ROOT/'.ftc-local'
HOLD = 'Transfer changed. Replacement unverified. Block powered use and calibration reuse.'
TOPICS = {
    'flywheel': ('advanced/HomeLabVoltageController', 'offline/README.md', 'PI controls the physical baseline. Fit is offline. Two previously examined replay runs.'),
    'motion': ('FieldOdometry', 'v10311/README.md', 'Single coupled magnitude. Check signs, pose origin and independent ground truth.'),
    'research': ('lab/ShadowBank', 'v10312/README.md', 'Weak separation, unreliable fast attribution, no bin-aware gain. V10.3.15 partial.'),
    'resume': ('lab/LabRunner', 'laboratory/CHECKLIST.md', 'Paused. Compiled only. Missing adapter and registered OpMode. Next gate is fault testing.'),
    'blocks': ('OdometryBlocks', 'ARCHITECTURE.md', 'Check exported method signatures, aliases and per-OpMode pose ownership.'),
    'experiment': ('HomeShotLab', 'TESTING_PROTOCOL.md', '20.5 s session, 100 ms age, 250 ms loop. Standstill and confirmed cooldown.'),
    'diagnostics': ('advanced/HomeWatch', 'V10_3_9.md', 'Separate timing, electrical, operator and normal expiration. Retain failures.'),
    'simulation': ('lab/ShadowBank', 'v10315/README.md', 'PI baseline. Pair seeds and retain guard stops. No hardware authority.'),
    'hardware': ('advanced/AdvancedSettings', 'HARDWARE_CHARACTERIZATION.md', HOLD),
}
FROZEN = '31552803c9225b5401cce58d153337552df34309b9c8f5a28197f25f468cf27e'


def git(*args):
    return sp.check_output(['git', *args], cwd=ROOT, encoding='utf8').strip()


def digest(data):
    return hashlib.sha256(data).hexdigest()


def encode(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':'))


def stored(db, key, compute):
    found = db.execute('select payload, checksum from cache where id=?', (key,)).fetchone()
    if found and digest(found[0].encode()) == found[1]:
        return json.loads(found[0]), True
    result = compute()
    raw = encode(result)
    db.execute('insert or replace into cache values(?,?,?)', (key, raw, digest(raw.encode())))
    return result, False


def fingerprint(files):
    h = hashlib.sha256()
    for p in sorted(set(files) | {Path(__file__), REG, R/'HARDWARE_CHARACTERIZATION.md'}):
        h.update(p.relative_to(ROOT).as_posix().encode()+b'\0'+hashlib.sha256(p.read_bytes()).digest())
    h.update(sys.version.encode())
    return h.hexdigest()


def context(db, query, fresh=False):
    files = sorted(JAVA.rglob('*.java'))
    names = {p.stem for p in files}
    schema = digest(Path(__file__).read_bytes()+encode(sorted(names)).encode())
    index = {}
    changed = 0
    for path in files:
        st = path.stat()
        name = path.relative_to(JAVA).as_posix()
        key = schema+str((st.st_mtime_ns,st.st_ctime_ns,st.st_size,st.st_ino))
        old = db.execute('select stamp, item, sha from symbols where path=?',(name,)).fetchone()
        if not fresh and old and old[0] == key and digest(old[1].encode()) == old[2]:
            index[name] = json.loads(old[1])
            continue
        src = path.read_text(encoding='utf-8-sig')
        methods = {m[1]:src.count('\n',0,m.start())+1 for m in re.finditer(
            r'(?m)^[ \t]*(?:(?:public|protected|private|static|final|synchronized|abstract|native)\s+)*[\w.$<>\[\],?]+\s+(\w+)\s*\([^;{}]*?\)\s*(?:throws [^{;]+)?\{',src) if m[1] not in ('if','switch','while','for','catch')}
        deps = sorted((set(re.findall(r'\b[A-Z]\w+',src)) & names)-{path.stem})
        mapping = sorted(set(re.findall(r'(?:hardwareMap|map)\.(?:get|tryGet)\([^,]+,\s*([^)\n]+)',src)))
        index[name] = dict(methods=methods, refs=deps, hardware=mapping)
        raw = encode(index[name])
        db.execute('insert or replace into symbols values(?,?,?,?)',(name,key,raw,digest(raw.encode())))
        changed += 1
    for (obsolete,) in db.execute('select path from symbols').fetchall():
        if obsolete not in index:
            db.execute('delete from symbols where path=?',(obsolete,))
    target, doc, hint = TOPICS.get(query.lower(),(query,'ARCHITECTURE.md','Lexical candidates only. Check use sites.'))
    hits = [n for n,v in index.items() if target.lower() in n.lower() or target in v['methods']]
    hits.sort(key=lambda n:(n != target+'.java', Path(n).stem != target,len(n)))
    if not hits:
        raise ValueError('No matches. Try '+', '.join(TOPICS))
    name = hits[0]
    entry = index[name]
    result = dict(source=name, methods=entry['methods'], uses=entry['refs'], hardware=entry['hardware'],
                  callers=[n for n,v in index.items() if Path(name).stem in v['refs']][:8],
                  other_hits=hits[1:5], reference='research/'+doc, finding=hint,
                  classes_scanned=len(index), reparsed=changed)
    if query.lower()=='flywheel':
        result['offline_fit']=json.loads(REG.read_text(encoding='utf8'))['models']['local-10312']
        result['controller_lines']=[l.strip() for l in (JAVA/name).read_text().splitlines()
                                    if any(token in l for token in ('TARGET=', 'correction=', 'integral+', 'softCap='))]
    if query.lower() in ('resume','research','hardware'):
        result['decision_index']='research/DECISION_LOG.md'
        result['priorities']='ROADMAP.md'
        result['registry']='research/studio/registry.json'
    return result


def summary(meta, data, known):
    from analysis import analyze
    info, _ = analyze(meta, data, known)
    m = json.loads(info['detail'])
    rows = list(csv.DictReader(io.StringIO(data.decode('utf-8-sig'))))
    def numbers(k):
        for r in rows:
            if r.get(k) and math.isfinite(float(r[k])):
                yield float(r[k])
    rpm = list(numbers('rpm'))
    age = list(numbers('age_ms'))
    dt = [t*1000 for t in numbers('dt_s') if t>0]
    return dict(name=meta['name'], utc=meta['modified_utc'], version=info['controller'],
                device=meta['device'], hardware=info['hardware'], evidence=info['evidence'],
                rows=len(rows), quality=info['quality'], end=m.get('status'), flag=m.get('last_flag'),
                peak=max(rpm,default=None), ready_raw_rmse=m.get('ready_rmse'),
                mean_interval_ms=statistics.mean(dt) if dt else None, max_age_ms=max(age,default=None))


def archive(db, path, versions):
    sys.path.insert(0,str(R/'studio'))
    deps = fingerprint([R/'studio/analysis.py'])
    parsed = 0
    sessions = []
    seen = set()
    with path.open('rb') as stream:
        sha = hashlib.file_digest(stream,'sha256').hexdigest()
        stream.seek(0)
        with zipfile.ZipFile(stream) as z:
            if len(z.namelist()) != len(set(z.namelist())):
                raise ValueError('Duplicate ZIP paths')
            for item in json.loads(z.read('manifest.json')):
                name = item['name']
                if not re.fullmatch(r'FlywheelLab-Cal103[89]-\d+(-timing)?\.csv',name):
                    continue
                if Path(item['path']).name != name:
                    raise ValueError('Manifest name mismatch')
                stamp = datetime.fromisoformat(item['modified_utc'])
                if not stamp.tzinfo:
                    raise ValueError('Missing time zone')
                identity = (item['device'],name,item['sha256'])
                if identity in seen:
                    continue
                seen.add(identity)
                body = None
                def compute():
                    nonlocal body
                    if body is None:
                        body = z.read(item['path'])
                    if digest(body) != item['sha256']:
                        raise ValueError('CSV hash mismatch')
                    return summary(item,body,sha==FROZEN)
                # Verify a new container before reusing content from a different archive.
                key = digest((deps+encode(item)+str(sha==FROZEN)).encode())
                valid = db.execute('select 1 from verified where container=? and entry=?',(sha,key)).fetchone()
                if not valid:
                    body = z.read(item['path'])
                    if digest(body) != item['sha256']:
                        raise ValueError('CSV hash mismatch')
                    db.execute('insert into verified values(?,?)',(sha,key))
                row, hit = stored(db,key,compute)
                parsed += int(not hit)
                sessions.append(row)
        stream.seek(0)
        if hashlib.file_digest(stream,'sha256').hexdigest()!=sha:
            raise ValueError('Archive changed during read')
    pairs = {(x['device'],x['name']):x for x in sessions}
    if len(pairs)!=len(sessions):
        raise ValueError('Multiple revisions of one recording. Select an immutable snapshot.')
    samples = [x.copy() for x in sessions if '-timing' not in x['name']]
    if not samples or len({x['device'] for x in samples})!=1:
        raise ValueError('Need a single device with Cal1038/1039 sessions')
    for x in samples:
        timing = pairs.get((x.pop('device'),x['name'][:-4]+'-timing.csv'))
        if timing and timing['version']!=x['version']:
            raise ValueError('Version mismatch')
        x['timing'] = {k:timing[k] for k in ('max_age_ms','mean_interval_ms','flag','rows')} if timing else None
    samples.sort(key=lambda x: datetime.fromisoformat(x['utc']),reverse=True)
    result = dict(archive=sha,parsed=parsed,eligible_files=len(sessions),scope='Cal1038/1039 only, file modification UTC')
    if versions:
        if sha!=FROZEN:
            raise ValueError('Compare requires the verified historical Core Hex archive')
        result['sessions']={}
        for version in versions:
            group=[x for x in samples if x['version']==version]
            if not group:
                raise ValueError('Missing '+version)
            result['sessions'][version]=group
    else:
        if len(samples)>1 and datetime.fromisoformat(samples[0]['utc'])==datetime.fromisoformat(samples[1]['utc']):
            raise ValueError('Ambiguous latest timestamp')
        result['latest']=samples[0]
    return result


def simulate(db, seed):
    import numpy as np
    sys.path.insert(0,str(R/'offline'))
    import control
    from twin import Plant
    from importlib.metadata import version
    cfg = json.loads(REG.read_text(encoding='utf8'))['models']['local-10312']
    p = [cfg[k] for k in ('K_rpm_per_v','V0_v','tau_s')]
    spec = dict(seed=seed,dt_s=.065,v=12.4,shock_rpm=300,model=p,numpy=np.__version__,
                scipy=version('scipy'),platform=platform.platform(),revision=git('rev-parse','HEAD'))
    key = digest((fingerprint([*(R/'offline').glob('*.py'),*JAVA.rglob('*.java')])+encode(spec)).encode())
    def compute():
        scores = {}
        for policy in control.POLICIES:
            a, stop, _ = control.trial(policy, Plant(*p), Plant(p[0]*.96,p[1],p[2]*1.08),
                                       spec['dt_s'],spec['v'],spec['shock_rpm'],seed)
            scores[policy] = None if stop else float(control.rms(a[a[:,0]>=7,1]-control.TARGET))
        return scores
    scores, hit = stored(db,key,compute)
    return dict(synthetic=True, cached=hit, case=spec, stop_is_null=True, rmse_after7_rpm=scores)


def changes(base):
    base = git('rev-parse','--verify','--end-of-options',base+'^{commit}')
    names = git('diff','--name-only',base,'--').splitlines()
    names += git('ls-files','--others','--exclude-standard').splitlines()
    return sorted(set(names))


def execute(command, args):
    path = CACHE/(command+'-'+str(time.time_ns())+'.log')
    with path.open('wb') as log:
        for cwd, cmd in args:
            result = sp.run(cmd,cwd=cwd,stdout=log,stderr=sp.STDOUT)
            if result.returncode:
                raise RuntimeError('Failed. Inspect '+str(path))
    return dict(passed=len(args), log=path.name)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command',choices='status context analyze compare diagnose report simulate validate build release'.split())
    parser.add_argument('values',nargs='*')
    parser.add_argument('--archive',type=Path,default=os.environ.get('FTC_ARCHIVE'))
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--base',default='HEAD')
    parser.add_argument('--fresh',action='store_true')
    parser.add_argument('--offline',action='store_true')
    a = parser.parse_args()
    cmd, args = a.command,a.values
    CACHE.mkdir(exist_ok=True)
    db = sqlite3.connect(CACHE/'index.sqlite',timeout=30)
    db.executescript('''create table if not exists symbols(path text primary key,stamp,item,sha);
        create table if not exists cache(id text primary key,payload,checksum);
        create table if not exists verified(container,entry,primary key(container,entry));''')
    with db:
        if a.fresh and cmd in ('analyze','compare','report','simulate','diagnose'):
            db.executescript('delete from cache; delete from verified;')
        if cmd=='context' and len(args)==1:
            out = context(db,args[0],a.fresh)
        elif cmd=='status' and not args:
            diff = changes(a.base)
            out = dict(head=git('rev-parse','--short','HEAD'),branch=git('branch','--show-current'),
                       changed=len(diff),paths=diff[:6],reference='V10.3.9',handoff='research/laboratory/CHECKLIST.md')
        elif cmd in ('analyze','compare','report','diagnose'):
            if not a.archive:
                raise ValueError('Set FTC_ARCHIVE or pass --archive PATH')
            if (cmd=='compare' and len(args)!=2) or (cmd!='compare' and args not in ([],['latest'])):
                raise ValueError('Use compare VERSION VERSION or analyze latest')
            out = archive(db,a.archive,args if cmd=='compare' else [])
            if cmd=='diagnose':
                out['inspect']='HomeWatch and timing sidecar. A high age alone cannot establish fault cause.'
            if cmd=='report':
                target=CACHE/('report-'+str(time.time_ns())+'.json')
                target.write_text(json.dumps(dict(out,hold=HOLD),indent=2),encoding='utf8')
                out['report']=target.name
        elif cmd=='simulate' and args==['flywheel']:
            out = simulate(db,a.seed)
        elif cmd in ('build','release','validate'):
            py = [sys.executable,'-B']
            utilities = (ROOT,py+['tools/test_tools.py'])
            check = (ROOT,py+['tools/check.py'])
            docs = (ROOT,py+['tools/docs.py'])
            build = (APP,['cmd.exe','/d','/c','gradlew.bat',':TeamCode:assembleDebug']+['--offline']*a.offline)
            if cmd=='build' and not args:
                jobs=[build]
            elif cmd=='release' and args==['prepare']:
                jobs=[docs,utilities,check,(ROOT,py+['tools/release.py']+['--offline']*a.offline)]
            elif cmd=='validate' and args in (['changed'],['all']):
                diff=changes(a.base)
                minimal=args==['changed'] and diff and all(n.endswith('.md') for n in diff)
                jobs=[docs] if minimal else [docs,utilities,check,build]
            else:
                raise ValueError('Use build, validate changed|all or release prepare')
            out=execute(cmd,jobs)
        else:
            parser.error('Check arguments')
        print(encode(dict(out,hold=HOLD)))


if __name__=='__main__':
    try:
        main()
    except Exception as e:
        import traceback
        CACHE.mkdir(exist_ok=True)
        log=CACHE/('error-'+str(time.time_ns())+'.log')
        log.write_text(traceback.format_exc(),encoding='utf8')
        sys.exit(f'{type(e).__name__}: {str(e)[:180]} | {log.name}')
