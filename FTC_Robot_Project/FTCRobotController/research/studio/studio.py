"""Offline reader of the completed FTC Lab publication. No Android or ADB API."""
from __future__ import annotations
import argparse, csv, datetime, io, json, math, os, sqlite3, statistics, subprocess, tempfile, time, webbrowser, zipfile
from collections import Counter, defaultdict
from pathlib import Path, PurePosixPath
from analysis import analyze, sha, HERE, REGISTRY, UNKNOWN, number

FROZEN='31552803c9225b5401cce58d153337552df34309b9c8f5a28197f25f468cf27e'
LAB=Path.home()/'Documents/FTC-Lab'
LOCAL=HERE/'local'
FROZEN_PATH=Path.home()/'Documents/FTC-CoreHex-31552803.zip'
SCHEMA=1
CHANNELS=('t_s rpm target_rpm filtered_rpm twin_rpm residual_rpm predicted_rpm single_predicted_rpm split_predicted_rpm '
          'slow_rpm fast_rpm predictive_sd flywheel_duty transfer_power ready flywheel_a transfer_a sum_motor_a volts '
          'x_in y_in ref_x_in ref_y_in yaw_deg ref_yaw_deg vx_ips vy_ips omega_dps body_ips twin_ips twin_dps path_error_in '
          'heading_error_deg dt_s age_ms observer_us log_us loop_ms fl_amps bl_amps br_amps fr_amps saturation').split()


def utc():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')


def save(path,blob):
    with tempfile.TemporaryDirectory(dir=path.parent) as td:
        temp=Path(td)/path.name
        temp.write_bytes(blob)
        temp.replace(path)


def verify(raw):
    with zipfile.ZipFile(io.BytesIO(raw)) as z:
        if len(z.namelist())!=len(set(z.namelist())) or z.testzip():
            raise ValueError('Duplicate member or bad CRC')
        manifest=json.loads(z.read('manifest.json'))
        if not isinstance(manifest,list) or not manifest:
            raise ValueError('Empty manifest')
        entries={}
        for m in manifest:
            path=m['path']
            p=PurePosixPath(path)
            if p.parts!=('raw',m['device'],m['sha256'],m['name']) or path!=str(p) or '\\' in path or ':' in path or '..' in p.parts or path in entries:
                raise ValueError('Unexpected path or duplicate manifest entry')
            b=z.read(path)
            if len(b)!=m['bytes'] or sha(b)!=m['sha256']:
                raise ValueError('Integrity failure '+path)
            entries[path]=b
        if set(entries)!={n for n in z.namelist() if n.startswith('raw/')}:
            raise ValueError('Raw inventory mismatch')
        return manifest,entries


def connect(folder):
    folder.mkdir(parents=True,exist_ok=True)
    db=sqlite3.connect(folder/'Experiments.sqlite',timeout=10)
    db.row_factory=sqlite3.Row
    if db.execute('PRAGMA user_version').fetchone()[0] not in (0,SCHEMA):
        db.close()
        raise ValueError('Unknown database schema')
    db.executescript((HERE/'schema.sql').read_text(encoding='utf8'))
    return db


def ingest(db,blob,frozen):
    manifest,entries=verify(blob)
    digest=sha(blob)
    count=0
    registry=(HERE/'registry.json').read_bytes()
    with db:
        db.execute('INSERT OR IGNORE INTO registry VALUES (?,?)',(sha(registry),registry.decode('utf8')))
        db.execute('INSERT OR IGNORE INTO archive VALUES (?,?,?)',(digest,utc(),json.dumps(manifest)))
        for m in manifest:
            path=m['path']
            revision=sha(path.encode())
            old=db.execute('SELECT digest FROM source WHERE revision=?',(revision,)).fetchone()
            if old and old[0]!=m['sha256']:
                raise ValueError('Revision collision')
            if not old:
                src,records=analyze(m,entries[path],path in frozen)
                columns=','.join(src)
                db.execute('INSERT INTO source ('+columns+') VALUES ('+','.join(':'+k for k in src)+')',src)
                db.executemany('INSERT INTO record VALUES (?,?,?,?,?,?,?,?,?)',records)
                count+=1
            db.execute('INSERT OR IGNORE INTO membership VALUES (?,?)',(digest,revision))
        if db.execute('PRAGMA foreign_key_check').fetchone() or db.execute('PRAGMA integrity_check').fetchone()[0]!='ok':
            raise ValueError('Database integrity failure')
    return digest,manifest,entries,count


def snapshot(db,digest):
    runs=[]; plots={}; groups=defaultdict(list)
    for r in db.execute('SELECT s.* FROM source s JOIN membership m USING(revision) WHERE m.archive=? ORDER BY modified_utc DESC,name',(digest,)):
        item=dict(r)
        item.update(json.loads(item.pop('detail')))
        runs.append(item)
    repeats=Counter((r['device'],r['name']) for r in runs)
    hashes=Counter(r['digest'] for r in runs)
    for r in runs:
        r['revisions']=repeats[r['device'],r['name']]
        r['identical']=hashes[r['digest']]
        if r['kind']!='csv':
            continue
        same=(r['experiment'],r['trial'])
        if r['hardware']!=UNKNOWN and r['quality']=='indexed' and r['evidence'] in ('archived','trial log') and r['revisions']==1 and r['identical']==1:
            key=tuple(str(r[k]) for k in ('hardware','calibration','model','software','controller','suite'))
            groups[key].append(r)
        series=defaultdict(list)
        marks=[]
        for rec in db.execute('SELECT * FROM record WHERE revision=? ORDER BY seq',(r['revision'],)):
            point=json.loads(rec['row_json'])|json.loads(rec['derived_json'])
            for ch in CHANNELS:
                x=number(point,ch)
                if x is None and point.get(ch,'').lower() in ('true','false'):
                    x=int(point[ch].lower()=='true')
                series[ch].append(round(x,6) if x is not None else None)
            if rec['fault_flag'] or rec['observation']:
                marks.append([rec['seq'],rec['state'],rec['observation']])
        plots[r['revision']]=dict(series={k:v for k,v in series.items() if any(x is not None for x in v)},marks=marks[:20])
    comparison=[]
    for key,files in groups.items():
        for metric in ('spin_rmse','ready_rmse','split_predicted_rpm_rmse','single_predicted_rpm_rmse','path_error_in_rms','yaw_rmse_dps','age_ms_p95'):
            xs=[r[metric] for r in files if metric in r]
            if xs:
                comparison.append(dict(zip(('hardware','calibration','model','software','controller','suite'),key))|
                                  dict(metric=metric,n=len(xs),mean=statistics.mean(xs),sd=statistics.stdev(xs) if len(xs)>1 else None,
                                       worst=max(xs)))
    return runs,plots,comparison


def dump(x):
    return json.dumps(x,separators=(',',':'),allow_nan=False,ensure_ascii=True).replace('<',r'\u003c')


def csv_bytes(rows):
    stream=io.StringIO(newline='')
    out=csv.DictWriter(stream,sorted({k for r in rows for k in r}))
    out.writeheader()
    for row in rows:
        # Raw measurements remain unmodified. Avoid interpreting text as spreadsheet formulas.
        out.writerow({k:"'"+v if isinstance(v,str) and v.lstrip().startswith(('=','+','-','@')) else v for k,v in row.items()})
    return stream.getvalue().encode('utf8')


def process(source,folder=LOCAL,frozen=FROZEN_PATH,lab=LAB):
    start=time.perf_counter()
    blob=source.read_bytes()
    known={}
    if sha(blob)==FROZEN:
        known=verify(blob)[1]
    elif frozen.is_file():
        baseline=frozen.read_bytes()
        if sha(baseline)!=FROZEN:
            raise ValueError('Frozen archive changed')
        known=verify(baseline)[1]
    db=connect(folder)
    try:
        digest,m,entries,count=ingest(db,blob,known)
        runs,plots,comparison=snapshot(db,digest)
        total=db.execute('SELECT COUNT(*) FROM record').fetchone()[0]
    finally:db.close()
    csvs=[r for r in runs if r['kind']=='csv']
    issues=[r for r in csvs if r['quality']!='indexed']
    summary=['FTC Research Studio • derived report',utc(),'Source SHA-256 '+digest,
             f'{len(runs)} verified files, {len(csvs)} CSVs, {sum(r["records"] for r in csvs)} parsed records',
             f'{len(issues)} files to review, including empty, flagged or censored files. Flags are not fault counts.',
             'Do not combine incompatible profiles or infer exits from commands. Raw archives and duplicate paths are not independent trials.',
             'Review the following records before any additional experiment. No trial is scheduled by this report.']
    for r in issues:
        summary.append(f'{r["name"]} | {r["quality"]} | {r.get("last_flag") or r.get("status","")}')
    summary+=['','Comparable groups, equal file weights. Only indexed, unambiguous content. Descriptive SD only.']
    for c in comparison:
        summary.append(' | '.join(str(x) for x in c.values()))
    metadata={'generated':utc(),'source':digest,'lab':lab.as_uri(),'files':len(runs),'rows':sum(r['records'] for r in csvs),
              'review':len(issues),'database_rows':total}
    page=(HERE/'template.html').read_text(encoding='utf8').replace('DATA_HERE',dump([metadata,csvs,plots,comparison]))
    outputs={'Studio.html':page.encode('utf8'),'Report.txt':'\n'.join(summary).encode('utf8'),
             'Summary.csv':csv_bytes(runs),'Comparisons.csv':csv_bytes(comparison),
             'registry.json':(HERE/'registry.json').read_bytes()}
    with tempfile.TemporaryDirectory(dir=folder) as td:
        target=folder/'FTC-Studio-Analysis.zip'
        temp=Path(td)/target.name
        with zipfile.ZipFile(temp,'x',zipfile.ZIP_DEFLATED) as z:
            z.writestr('manifest.json',json.dumps(m,indent=2))
            for name,b in (entries|outputs).items():z.writestr(name,b)
            for name in ('studio.py','analysis.py','schema.sql','template.html','README.md','registry.json'):
                if (HERE/name).exists():z.write(HERE/name,'reproduce/'+name)
            z.writestr('derived.json',dump({'source':digest,'hashes':{k:sha(v) for k,v in outputs.items()}}))
        if verify(temp.read_bytes())[1]!=entries:raise ValueError('Export verification failed')
        with zipfile.ZipFile(temp) as z:
            if any(z.read(k)!=v for k,v in outputs.items()):raise ValueError('Derived output mismatch')
        temp.replace(target)
    for name,b in outputs.items():save(folder/name,b)
    print('Studio verified',len(m),'sources,',count,'new,',total,'indexed rows in',round(time.perf_counter()-start,2),'s',flush=True)
    return metadata


def status(lab,folder):
    try:
        raw=json.loads((lab/'status.json').read_text(encoding='utf8'))
        out={k:raw.get(k) for k in ('last_verified_utc','transport','hub_files','new_or_updated')}
    except (OSError,ValueError):
        out={}
    folder.mkdir(exist_ok=True,parents=True)
    save(folder/'status.js',('window.syncSnapshot='+dump(out)).encode('ascii'))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--sync',action='store_true',help='Run the existing Windows Lab Sync launcher')
    p.add_argument('--open',action='store_true')
    p.add_argument('--source',type=Path,default=LAB/'FTC-Analysis.zip')
    p.add_argument('--out',type=Path,default=LOCAL)
    args=p.parse_args()
    if args.sync and args.source!=LAB/'FTC-Analysis.zip':
        p.error('Use default source for live sync')
    if args.sync:
        sync=subprocess.Popen(['cmd.exe','/d','/c','call "Start FTC Lab.cmd" --no-browser'],cwd=LAB)
    previous=last_status=None; opened=False
    while True:
        try:
            ended=args.sync and sync.poll() is not None
            current=args.source.stat()
            stamp=(current.st_size,current.st_mtime_ns)
            if previous!=stamp:
                process(args.source,args.out)
                previous=stamp
            statusfile=LAB/'status.json'
            version=statusfile.stat().st_mtime_ns if statusfile.exists() else 0
            if version!=last_status:
                status(LAB,args.out)
                last_status=version
            if args.open and not opened:
                webbrowser.open((args.out/'Studio.html').resolve().as_uri())
                opened=True
            if not args.sync:break
            if ended:raise SystemExit(sync.returncode)
        except (OSError,ValueError,sqlite3.Error,zipfile.BadZipFile,KeyError,csv.Error) as err:
            if not args.sync or sync.poll() is not None:raise
            print('Studio waiting for valid publication:',err,flush=True)
        time.sleep(4)


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
