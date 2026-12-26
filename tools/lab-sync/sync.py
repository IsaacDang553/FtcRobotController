"""FTC Lab Sync, isolated Windows edition. Python 3.10+ standard library."""
import csv, datetime, hashlib, json, os, re, shutil, subprocess, sys, tempfile, time, webbrowser, zipfile
from pathlib import Path
from collections import defaultdict

ROOT=Path(__file__).resolve().parent
RAW=ROOT/'raw'
ZIP=ROOT/'FTC-Analysis.zip'
HTML=ROOT/'Dashboard.html'
REMOTE='/sdcard/FIRST/data'
from wireless import HUB as SERIAL, WIFI, Monitor, adb, connect, devices
sha=lambda b:hashlib.sha256(b).hexdigest()
md5=lambda b:hashlib.md5(b,usedforsecurity=False).hexdigest()
utc=lambda t:datetime.datetime.fromtimestamp(t,datetime.timezone.utc).isoformat(timespec='seconds')


def inventory(endpoint,guard,full=True):
    # One stat and one md5sum process instead of two shell utilities per file.
    cmd="""cd /sdcard/FIRST/data || exit 1
set --
for f in ./* ./.[!.]* ./..?*; do
 [ -f "$f" ] || continue
 case "$f" in *.[cC][sS][vV]|*.[zZ][iI][pP]) set -- "$@" "$f";; esac
done
[ "$#" -gt 0 ] || exit 3
stat -c '%s,%Y,%n' "$@" || exit 4"""
    if full:cmd+='\nmd5sum "$@" || exit 5'
    lines=adb('-s',endpoint,'shell',cmd,guard=guard,timeout=120).splitlines()
    if not lines or (full and len(lines)%2):raise ValueError('Incomplete Hub inventory')
    count=len(lines)//2 if full else len(lines)
    found={}
    for i,line in enumerate(lines[:count]):
        size,stamp,path=line.split(',',2)
        name=path[2:]
        if not path.startswith('./') or not name or name in found or re.search(r'[\\/:*?"<>|\x00-\x1f]',name) or (os.path.isreserved(name) if hasattr(os.path,'isreserved') else Path(name).is_reserved()):
            raise ValueError('Invalid or duplicate Hub filename '+repr(name))
        digest=None
        if full:
            result=re.fullmatch(r'([a-fA-F0-9]{32})\s+(.+)',lines[i+count])
            if not result or result[2]!=path:raise ValueError('Incomplete checksum list')
            digest=result[1].lower()
        found[name]=(int(size),int(stamp),digest)
    return found


def save(serial,name,b,stamp):
    dest=RAW/sha(serial.encode())[:16]/sha(b)/name
    dest.parent.mkdir(parents=True,exist_ok=True)
    if dest.exists():
        if dest.read_bytes()!=b: raise ValueError('Local integrity error '+str(dest))
        return
    with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
        p=Path(tmp)/name
        p.write_bytes(b)
        os.utime(p,(stamp,stamp))
        if p.read_bytes()!=b: raise IOError('Local write failed')
        p.rename(dest)

def verified():
    for p in sorted(RAW.glob('*/*/*')):
        b=p.read_bytes()
        if sha(b)!=p.parent.name: raise ValueError('Raw data changed: '+str(p))
        yield p,b

class Deferred(Exception):
    pass


def transfer(endpoint,guard,before):
    known={(p.name,len(b),md5(b)) for p,b in verified() if p.parents[1].name==sha(SERIAL.encode())[:16]}
    pending=[n for n,(size,stamp,h) in before.items() if (n,size,h) not in known]
    print(len(before),'Hub files |',len(pending),'new or updated',flush=True)
    if not pending:return []
    with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
        for i in range(0,len(pending),16):
            names=pending[i:i+16]
            if len({n.casefold() for n in names})!=len(names):raise ValueError('Windows case collision')
            adb('-s',endpoint,'pull','-a',*[REMOTE+'/'+n for n in names],tmp+os.sep,timeout=120,guard=guard)
        time.sleep(2)
        after=inventory(endpoint,guard)
        for n in pending:
            guard()
            b=(Path(tmp)/n).read_bytes()
            size,stamp,h=before[n]
            if before[n]!=after.get(n) or len(b)!=size or md5(b)!=h:
                raise Deferred('Changed during copy or checksum mismatch: '+n)
        for n in pending:
            save(SERIAL,n,(Path(tmp)/n).read_bytes(),before[n][1])
        return pending


def seed(folder):
    rows=list(csv.DictReader((folder/'verification.csv').open(encoding='utf-8-sig')))
    if len(rows)!=378:raise ValueError('Recovery manifest incomplete')
    for r in rows:
        p=folder/'data'/r['Name']
        b=p.read_bytes()
        if sha(b)!=r['SHA256'].lower():raise ValueError(p.name)
        save(SERIAL,p.name,b,p.stat().st_mtime)
    print('Verified recovered inputs:',len(rows))

import io,math,msvcrt
channels=['t_s call_begin_s','rpm actual_rpm flywheel_rpm','filtered_rpm','target_rpm','volts battery_v','flywheel_duty duty_applied','flywheel_a amps flywheel_amps','transfer_a','transfer_power','observed_exits']
def num(s):
    try:
        v=float(s)
        return v if math.isfinite(v) else None
    except (ValueError,TypeError):return None

def describe(p,b):
    meta=dict(path=p.relative_to(ROOT).as_posix(),name=p.name,device=p.parents[1].name,
              sha256=sha(b),bytes=len(b),modified_utc=utc(p.stat().st_mtime),version='Unknown',source='none')
    if p.suffix.lower()!='.csv':return meta,None
    try: rows=list(csv.DictReader(io.StringIO(b.decode('utf-8-sig',errors='replace'),newline='')))
    except csv.Error as err:rows=[];meta['parse_error']=str(err)
    versions=sorted({r['controller_version'] for r in rows if r.get('controller_version')})
    tag=re.search(r'FlywheelLab-([a-zA-Z]+)(\d+)-',p.name)
    if versions:meta.update(version=', '.join(versions),source='controller_version')
    elif tag:
        code=tag[2]
        meta.update(version=tag[1]+' '+('V10.3.7' if code=='1037' else code),source='filename')
    meta['rows']=len(rows)
    keys=rows[0] if rows else {}
    cols=[next((k for k in group.split() if k in keys),None) for group in channels]
    points=[]; events=[]; last=None
    for i,r in enumerate(rows):
        pt=[num(r.get(k)) if k else None for k in cols]
        if pt[-1]!=None and pt[-1]<0:pt[-1]=None
        points.append(pt)
        msg=' · '.join(str(r[k]) for k in ('event','state','status','result','shot_outcome') if r.get(k))
        fault=bool(re.search(r'\b(fault\w*|abort\w*|fail\w*|guard|deadline|timeout|error|blocked|stop requested)\b',msg,re.I) or r.get('controller_ok')=='false' or r.get('issue')=='true')
        if msg and (msg!=last or cols[0]=='call_begin_s' or not cols[0]):events.append([pt[0],msg,fault])
        last=msg
    return meta,dict(**meta,points=points,events=events,info=rows[0] if rows else {},obs=[])

def publish(force=False):
    entries=list(verified())
    if not entries:raise ValueError('No verified records')
    files=[ROOT/n for n in ['sync.py','wireless.py','template.html','README.md','Start FTC Lab.cmd']]
    signature=sha(json.dumps([(str(p),p.stat().st_mtime) for p,b in entries]+[sha(f.read_bytes()) for f in files]).encode())
    state=ROOT/'published.txt'
    if not force and state.exists() and ZIP.exists() and HTML.exists() and state.read_text()==signature+sha(ZIP.read_bytes())+sha(HTML.read_bytes()):return
    manifest=[]; runs=[]; byname=defaultdict(list)
    for p,b in entries:
        m,r=describe(p,b);manifest.append(m)
        if r:
            runs.append(r);byname[r['device'],r['name']].append(r)
    for r in runs:
        ref=r['info'].get('sample_file')
        if ref and len(byname[r['device'],ref])==1:
            byname[r['device'],ref][0]['obs'].append(r['info'])
        side=byname[r['device'],r['name'][:-4]+'-events.csv']
        if len(side)==1 and len(byname[r['device'],r['name']])==1:
            r['events']+=side[0]['events']
            r['events'].sort(key=lambda e:e[0] if e[0]!=None else 1e20)
    runs.sort(key=lambda r:r['modified_utc'],reverse=True)
    payload=json.dumps(runs,allow_nan=False,separators=(',',':')).replace('<',r'\u003c')
    page=(ROOT/'template.html').read_text(encoding='utf-8-sig').replace('__RUNS__',payload)
    with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
        zpath=Path(tmp)/ZIP.name
        with zipfile.ZipFile(zpath,'x',zipfile.ZIP_DEFLATED) as z:
            for p,b in entries:z.writestr(p.relative_to(ROOT).as_posix(),b)
            z.writestr('manifest.json',json.dumps(manifest,indent=2))
            for f in files:z.write(f,'tools/'+f.name)
            z.writestr(HTML.name,page)
        with zipfile.ZipFile(zpath) as z:
            if z.testzip() or any(sha(z.read(m['path']))!=m['sha256'] for m in manifest):raise IOError('ZIP validation failed')
        hp=Path(tmp)/HTML.name
        hp.write_bytes(page.encode('utf8'))
        zpath.replace(ZIP);hp.replace(HTML)
        state.write_text(signature+sha(ZIP.read_bytes())+sha(HTML.read_bytes()))
    print('Verified archive:',len(entries),'files,',len(runs),'CSVs',flush=True)


def session(once):
    endpoint=connect()
    print(('USB' if endpoint==SERIAL else 'Wi-Fi')+' connected | '+endpoint+' | Hub '+SERIAL,flush=True)
    monitor=Monitor(endpoint)
    try:
        previous=None
        scanned=None
        fingerprint=None
        next_scan=full_scan=heartbeat=0
        last_pid_check=time.monotonic()+60
        paused=False
        while True:
            now=time.monotonic()
            if not once and msvcrt.kbhit():
                key=msvcrt.getwch().lower()
                if key=='p':
                    paused=not paused
                    next_scan=full_scan=0
                elif key=='s' and monitor.status() in ('unknown','ending'):
                    monitor.manual=True
                    next_scan=full_scan=0
                elif key=='q':return
            if paused:
                if previous!='paused':print('Paused. P resumes.',flush=True)
                previous='paused'
                time.sleep(.5)
                continue
            if now>=heartbeat:
                available=devices()
                if endpoint not in available or (endpoint==WIFI and SERIAL in available):
                    raise RuntimeError('Transport changed')
                heartbeat=now+4
            state=monitor.status()
            if state!=previous:
                print({'active':'OpMode active. File transfers suspended.',
                       'idle':'Idle indication. Checking experiments.',
                       'paused':'Paused. P resumes.',
                       'unknown':'Stop unknown. Press S only after confirming STOP.',
                       'ending':'Waiting for idle. Press S only after confirming STOP.',
                       'settling':'Waiting for final records...'}[state],flush=True)
                previous=state
            if state not in ('idle','settling') and once:
                raise Deferred('No verified idle indication. Run after STOP.')
            if state=='idle' and (monitor.epoch!=scanned or now>=next_scan):
                if monitor.process_id()!=monitor.pid:raise RuntimeError('Controller process changed')
                monitor.refresh()
                generation=monitor.epoch
                def guard():
                    if monitor.epoch!=generation or monitor.status()!='idle':
                        raise Deferred('Controller state changed')
                try:
                    guard()
                    full=now>=full_scan or generation!=scanned
                    listing=inventory(endpoint,guard,full)
                    if not full and listing!=fingerprint:
                        full=True
                        listing=inventory(endpoint,guard)
                    if full:
                        changes=transfer(endpoint,guard,listing)
                        guard()
                        if monitor.process_id()!=monitor.pid:raise RuntimeError('Controller restarted')
                        publish()
                        stamp=utc(time.time())
                        status={'last_verified_utc':stamp,'transport':endpoint,'hub_files':len(listing),
                                'new_or_updated':changes}
                        temp=ROOT/'status.tmp'
                        temp.write_text(json.dumps(status,indent=2),encoding='utf8')
                        temp.replace(ROOT/'status.json')
                        print(stamp,'| Last verified sync |',len(changes),'new/updated | Ctrl+R refreshes dashboard',flush=True)
                        for name in changes[:12]:print('  +',name,flush=True)
                        if len(changes)>12:print('Full list in status.json',flush=True)
                        monitor.manual=False
                        fingerprint={n:(s,t,None) for n,(s,t,h) in listing.items()}
                        full_scan=now+600
                    scanned=generation
                    next_scan=now+60
                    if once:return
                except Deferred as e:
                    if once:raise
                    print('Deferred:',e,flush=True)
                    time.sleep(2)
            elif now>=last_pid_check and state not in ('idle','settling'):
                if monitor.process_id()!=monitor.pid:raise RuntimeError('Controller restarted')
                monitor.refresh()
                last_pid_check=now+60
            time.sleep(.5)
    finally:monitor.close()


def main():
    lock=(ROOT/'sync.lock').open('a+b')
    lock.seek(0)
    msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
    once='--once' in sys.argv
    print('FTC Lab | P pause/resume | Q quit | automatic USB / paired Hub Wi-Fi',flush=True)
    last=ROOT/'status.json'
    if last.exists():
        try:print('Last verified sync:',json.loads(last.read_text(encoding='utf8'))['last_verified_utc'],flush=True)
        except (OSError,ValueError,KeyError):print('Previous sync status unavailable')
    if not once and HTML.exists() and '--no-browser' not in sys.argv:webbrowser.open(HTML.as_uri())
    retries=0
    while True:
        try:
            session(once)
            return
        except Exception as err:
            print('Sync waiting:',err,flush=True)
            retries+=1
            if once and (retries>=3 or isinstance(err,Deferred)):raise SystemExit(1)
            print('Rechecking USB and wireless in 8 seconds. Ctrl+C stops.',flush=True)
            time.sleep(8)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('Stopped.')
