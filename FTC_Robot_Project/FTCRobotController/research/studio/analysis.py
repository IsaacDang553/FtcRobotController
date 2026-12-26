"""Local post-session analytics. Never import the device or synchronization stack."""
from __future__ import annotations
import csv, io, hashlib, json, math, re, statistics
from pathlib import Path

HERE = Path(__file__).resolve().parent
REGISTRY = json.loads((HERE/'registry.json').read_text(encoding='utf8'))
CORE = 'CoreHex-1039'
UNKNOWN = 'unknown'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def number(row, *names):
    for key in names:
        try:
            value = float(row.get(key))
            if math.isfinite(value):
                return value
        except (ValueError, TypeError):
            pass


def rms(x):
    return math.sqrt(statistics.mean(v*v for v in x)) if x else None


def values(rows, *keys):
    return [x for r in rows if (x := number(r, *keys)) is not None]


def residuals(rows, predictions, key, pred):
    out = []
    for row, derived in zip(rows, predictions):
        y, p = number(row,key), number(derived,pred)
        if p is None:
            p = number(row,pred)
        if y is not None and p is not None:
            out.append(y-p)
    return out


def spin(rows, derived, metrics):
    """Replay only pre-transfer spin-ups. Estimate candidate K by conditional least squares."""
    model = REGISTRY['models']['local-10312']
    k,v0,tau = (model[x] for x in ('K_rpm_per_v','V0_v','tau_s'))
    end = next((i for i,r in enumerate(rows) if (number(r,'transfer_power') or 0)>0 or r.get('event')=='end'),len(rows)-1)
    xs,ys,errs = [],[],[]
    last = None
    for r,d in zip(rows[:end],derived):
        t,y = number(r,'t_s'),number(r,'rpm')
        if t is None or y is None or t>8:
            break
        if last is None:
            base, x = y,0.
        else:
            duty,volts = number(r,'prior_flywheel_duty'),number(r,'volts')
            u = number(r,'applied_v')
            if u is None and duty is not None and volts is not None:
                u=duty*volts
            if u is None or t<=last:
                break
            a=math.exp(-(t-last)/tau)
            base*=a
            x=a*x+(1-a)*max(0,u-v0)
        last=t
        d['twin_rpm']=base+x*k
        d['residual_rpm']=y-d['twin_rpm']
        xs.append(x)
        ys.append(y-base)
        errs.append(d['residual_rpm'])
    metrics['spin_n']=len(xs)
    if len(xs)<20 or max(values(rows[:len(xs)],'rpm'),default=0)<2100:
        metrics['spin_status']='insufficient pre-transfer excitation'
        return
    ss=sum(x*x for x in xs)
    metrics.update(spin_rmse=rms(errs),spin_bias=statistics.mean(errs),spin_max_abs=max(map(abs,errs)),
                   spin_status='qualified',twin='local-10312')
    if ss>1e-9:
        candidate=sum(x*y for x,y in zip(xs,ys))/ss
        metrics.update(candidate_K=candidate,candidate_training_rmse=rms([y-candidate*x for x,y in zip(xs,ys)]))


def pulse(rows, derived, metrics):
    """Historical pulse semantics only. Compare velocities in body frame."""
    mode=rows[0].get('mode')
    if mode not in ('TRANSLATION_PULSE','ROTATION_PULSE','COUPLED_PULSE'):
        return
    active=[(r,d) for r,d in zip(rows,derived) if r.get('event')=='active']
    if not active:
        return
    a=[r for r,_ in active]
    t0=number(rows[0],'t_s')
    if t0 is None or number(a[0],'angle_deg') not in (0,90):
        return
    model=REGISTRY['models']['roll-10311']
    for i,axis in enumerate(('forward','left','cw','ccw')):
        cmd=values(a,('cmd_x','cmd_y','cmd_turn','cmd_turn')[i])
        if not cmd or abs(statistics.mean(cmd))<1e-6:
            continue
        u=statistics.mean(cmd)
        if u<0 and axis!='cw' or u>=0 and axis=='cw':
            continue
        if axis=='forward':
            v=values(a,'volts')
            if not v:
                continue
            u*=statistics.mean(v)/13
        gain,b,tau,delay=model[axis]
        if mode=='COUPLED_PULSE' and i>=2:
            b=0.
        for r,d in active:
            t=number(r,'t_s')
            if t is None:
                continue
            pred=math.copysign(gain*max(0,abs(u)-b),u)*(-math.expm1(-max(0,t-t0-delay)/tau))
            if i>=2:
                d['twin_dps']=pred
            else:
                yaw,x,y=(number(r,k) for k in ('yaw_deg','vx_ips','vy_ips'))
                if None not in (yaw,x,y):
                    h=math.radians(yaw)
                    d['body_ips']=x*math.cos(h)+y*math.sin(h) if i==0 else y*math.cos(h)-x*math.sin(h)
                    d['twin_ips']=pred
    metrics['drive_rmse_ips']=rms(residuals(derived,derived,'body_ips','twin_ips'))
    metrics['yaw_rmse_dps']=rms(residuals(rows,derived,'omega_dps','twin_dps'))
    metrics['twin']='roll-10311'


def derive(rows, physical, eligible):
    derived=[{} for _ in rows]
    m={}
    if not rows:
        return derived,m
    if physical and eligible:
        if 'prior_flywheel_duty' in rows[0] and 'rpm' in rows[0]:
            spin(rows,derived,m)
        pulse(rows,derived,m)
    for r,d in zip(rows,derived):
        x,y,rx,ry,h,rh=(number(r,k) for k in ('x_in','y_in','ref_x_in','ref_y_in','yaw_deg','ref_yaw_deg'))
        if None not in (x,y,rx,ry):
            d['path_error_in']=math.hypot(x-rx,y-ry)
        if None not in (h,rh):
            d['heading_error_deg']=(h-rh+180)%360-180
    for k in ('path_error_in','heading_error_deg'):
        e=values(derived,k)
        if e:
            m[k+'_rms']=rms(e)
            m[k+'_last_valid']=e[-1]
    for k in ('predicted_rpm','single_predicted_rpm','split_predicted_rpm'):
        e=residuals(rows,derived,'rpm',k)
        if e:
            m[k+'_rmse']=rms(e)
            m[k+'_n']=len(e)
    for name,keys,scale in [('interval_ms',['dt_s'],1000),('volts',['volts','battery_v'],1),
                            ('rpm',['rpm'],1),('age_ms',['age_ms'],1),('log_us',['log_us'],1),
                            ('observer_us',['observer_us'],1),('current_a',['sum_motor_a'],1),('loop_ms',['loop_ms'],1)]:
        x=sorted(v*scale for v in values(rows,*keys))
        if x:
            m.update({name+'_min':x[0],name+'_mean':statistics.mean(x),name+'_p95':x[math.ceil(.95*len(x))-1],name+'_max':x[-1]})
    ready=[r for r in rows if r.get('ready','').lower() in ('true','1')]
    m['ready_rmse']=rms(residuals(ready,[{}]*len(ready),'rpm','target_rpm'))
    if ready:
        m['first_ready_s']=number(ready[0],'t_s')
    m['status']=rows[-1].get('shutdown') or rows[-1].get('state') or rows[-1].get('status') or rows[-1].get('event','')
    return derived,{k:v for k,v in m.items() if v is not None}


def classify(row):
    state=' | '.join(str(row[k]) for k in ('state','shutdown','status','fault','result') if row.get(k))
    flag=bool(re.search(r'fault|stale i/o|overspeed|watchdog|deadline|safety limit|overcurrent|timing limit',state,re.I)
              or row.get('controller_ok')=='false')
    observation=None
    if any(k in row for k in ('operator_confirmed','outcome','shot_outcome','observation')):
        confirmed=row.get('operator_confirmed','').lower()=='true'
        exits=number(row,'observed_exits')
        observation=json.dumps(dict(confirmed=confirmed,exits=exits if confirmed and exits is not None and exits>=0 else None,
                                    outcome=row.get('outcome') or row.get('shot_outcome') or row.get('observation') or UNKNOWN,
                                    sample=row.get('sample_file')))
    return state,observation,int(flag)


def analyze(meta,b,known):
    name,device=meta['name'],meta['device']
    rev=sha(meta['path'].encode())
    prefix=sha((device+'\0'+name).encode())
    kind='csv' if name.lower().endswith('.csv') else 'archive'
    rows=[]; issue=''
    if kind=='csv':
        try:
            reader=csv.DictReader(io.StringIO(b.decode('utf-8-sig'),newline=''),strict=True)
            header=reader.fieldnames or []
            if len(header)!=len(set(header)) or '' in header:
                raise ValueError('duplicate or empty column')
            rows=list(reader)
            if any(None in r or None in r.values() for r in rows):
                raise ValueError('ragged row')
        except (ValueError,csv.Error) as exc:
            issue='quarantine: '+str(exc)
            rows=[]
    head=rows[0] if rows else {}
    unified=name.startswith('UnifiedLab-')
    if unified and rows:
        fields=('schema_version','experiment_id','trial_id','hardware_id','suite','software_version',
                'git_commit','model_version','calibration_version','controller_version')
        if any(not head.get(k) or any(r.get(k)!=head[k] for r in rows) for k in fields):
            issue='inconsistent identifiers'
        elif rows[-1].get('event')!='end':
            issue='censored: missing end'
    times=[number(r,'t_s') for r in rows]
    if 't_s' in head and (None in times or any(t1<t0 for t0,t1 in zip(times,times[1:]))):
        issue=issue or 'missing or reversed time'
    hardware=head.get('hardware_id') or (CORE if known else UNKNOWN)
    simulation='VirtualShot' in name or 'simulated_rpm' in head or 'simulated_ready' in head or str(head.get('evidence','')).lower() in ('simulated','synthetic','hypothetical')
    evidence=('container' if kind=='archive' else 'simulation' if simulation else 'operator record' if 'operator_confirmed' in head
              else 'archived' if known else 'trial log' if unified else 'unclassified')
    eligible=hardware==CORE and (known or unified and head.get('calibration_version')==CORE and head.get('model_version')=='local-10312')
    if unified and not eligible:
        issue=issue or 'blocked profile'
    derived,m=derive(rows,evidence in ('archived','trial log') and not issue,eligible)
    records=[]
    for i,(row,d) in enumerate(zip(rows,derived)):
        state,obs,flag=classify(row)
        records.append((rev,i,number(row,'t_s','call_begin_s'),row.get('event'),state,obs,flag,json.dumps(row),json.dumps(d)))
    flags=[r[4] for r in records if r[6]]
    if flags:
        m['last_flag']=flags[-1]
    m['flagged_rows']=len(flags)
    m['records']=len(rows)
    m['origin']='frozen' if known else 'sync'
    m['version_source']=meta.get('source')
    if rows and 'operator_confirmed' in head:
        m['observation']=json.loads(records[-1][5])
    quality=issue or ('empty' if kind=='csv' and not rows else 'review' if flags else 'indexed')
    info=dict(revision=rev,experiment=head.get('experiment_id') or prefix,trial=head.get('trial_id') or prefix,
              path=meta['path'],digest=meta['sha256'],name=name,device=device,modified_utc=meta.get('modified_utc'),
              kind=kind,hardware=hardware,software=head.get('software_version') or meta.get('version',UNKNOWN),
              git_commit=head.get('git_commit') or UNKNOWN,controller=head.get('controller_version') or meta.get('version',UNKNOWN),
              model=head.get('model_version') or m.get('twin',UNKNOWN),calibration=head.get('calibration_version') or UNKNOWN,
              suite=head.get('suite') or head.get('mode') or ('timing' if '-timing.csv' in name else 'events' if '-events.csv' in name else name.split('-')[0]),
              schema_version=head.get('schema_version') or 'legacy',evidence=evidence,quality=quality,detail=json.dumps(m,allow_nan=False))
    return info,records
