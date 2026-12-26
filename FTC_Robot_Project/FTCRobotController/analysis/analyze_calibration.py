"""Read a LabExport ZIP and report per-pulse measurements. No dependencies or writes to robot."""
import csv, io, json, math, statistics, sys, zipfile
from pathlib import PurePosixPath

def number(r,k):
    try: return float(r[k])
    except (KeyError,ValueError,TypeError): return math.nan

def vals(rows,k): return [v for r in rows if math.isfinite(v:=number(r,k))]
def avg(a): return statistics.mean(a) if a else None
def low(a): return min(a) if a else None
def high(a): return max(a) if a else None
def sd(a): return statistics.stdev(a) if len(a)>1 else None

def recovery(rows, off, tol):
    start=None; prev=None
    for r in rows:
        t=number(r,'t_s'); raw=number(r,'rpm'); filt=number(r,'filtered_rpm')
        if not math.isfinite(t) or t<off: continue
        if prev is not None and t-prev>.25: start=None
        prev=t
        if abs(raw-2250)<=100 and abs(filt-2250)<=tol:
            if start is None: start=t
            if t-start>=.5: return t-off
        else: start=None
    return None

def summarize(rows,events,observation):
    samples=[r for r in rows if math.isfinite(number(r,'dt_s')) and number(r,'dt_s')>0]
    pulse_ids=sorted({int(number(e,'pulse')) for e in events if e.get('event')=='ON'})
    pulses=[]
    for k in pulse_ids:
        on=next(e for e in events if e.get('event')=='ON' and number(e,'pulse')==k)
        end=next((e for e in events if e.get('event') in ('OFF','OFF_CLEANUP') and number(e,'pulse')==k),None)
        t0=number(on,'call_return_s'); t1=number(end,'call_return_s') if end else math.nan
        next_on=next((number(e,'call_begin_s') for e in events if e.get('event')=='ON' and number(e,'pulse')==k+1),math.inf)
        before=[r for r in samples if t0-.5<=number(r,'t_s')<number(on,'call_begin_s')]
        active=[r for r in samples if number(on,'call_begin_s')<=number(r,'t_s')<=t1]
        response=[r for r in samples if number(on,'call_begin_s')<=number(r,'t_s')<next_on]
        post=[r for r in response if number(r,'t_s')>=t1]
        base=avg(vals(before,'filtered_rpm')); nadir=low(vals(response,'filtered_rpm')); rawbase=avg(vals(before,'rpm')); rawnadir=low(vals(response,'rpm'))
        vbase=avg(vals(before,'volts')); vmin=low(vals(response,'volts'))
        pulses.append(dict(pulse=k,off_event=end.get('event') if end else None,
          command_duration_ms=1000*(t1-t0) if end else None,
          sdk_call_interval_ms=[1000*(number(end,'call_begin_s')-t0),1000*(t1-number(on,'call_begin_s'))] if end else None,
          baseline_filtered_rpm=base,nadir_filtered_rpm=nadir,filtered_drop_rpm=base-nadir if base is not None and nadir is not None else None,
          raw_drop_rpm=rawbase-rawnadir if rawbase is not None and rawnadir is not None else None,
          recovery_seconds_from_off={str(t):recovery(post,t1,t) if end and end['event']=='OFF' else None for t in (30,40,50,60)},
          prefeed_voltage=vbase,min_response_voltage=vmin,sag_v=vbase-vmin if vbase is not None and vmin is not None else None,
          peak_flywheel_a=high(vals(response,'flywheel_a')),peak_transfer_a=high(vals(active,'transfer_a')),peak_sum_motor_a_not_battery_current=high(vals(response,'sum_motor_a')),
          transfer_encoder_delta_ticks=(number(active[-1],'transfer_ticks')-number(active[0],'transfer_ticks')) if len(active)>=2 else None,
          prefeed_rpm_sd=sd(vals(before,'rpm')),prefeed_filtered_sd=sd(vals(before,'filtered_rpm'))))
    saturation=[r for r in samples if number(r,'prior_flywheel_duty')*number(r,'volts')>=number(r,'voltage_cap')-.04]
    pre=[r for r in samples if not pulse_ids or number(r,'t_s')<next(number(e,'call_begin_s') for e in events if e.get('event')=='ON')]
    return dict(observation=observation,terminal=rows[-1].get('status') if rows else None,config=next((e.get('status') for e in events if e.get('event')=='CONFIG'),None),sample_count=len(samples),max_sample_interval_ms=1000*max(vals(samples,'dt_s')) if samples else None,first_observed_ready_s=next((number(r,'t_s') for r in pre if r.get('ready')=='true'),None),approx_saturated_seconds=sum(vals(saturation,'dt_s')),pulses=pulses)

def main(path):
    with zipfile.ZipFile(path) as z:
        files={PurePosixPath(n).name:n for n in z.namelist() if n.endswith('.csv') and PurePosixPath(n).name.startswith(('FlywheelLab-Cal103-','FlywheelLab-Cal1035-'))}
        def read(n):return list(csv.DictReader(io.StringIO(z.read(files[n]).decode('utf-8-sig'))))
        obs=[r for n in sorted(files) if '-Observation-' in n for r in read(n)]
        grouped={r.get('sample_file'):r for r in obs if r.get('sample_file')}
        result=[]
        for n in sorted(files):
            if '-Observation-' in n or n.endswith('-events.csv'):continue
            ev=n.replace('.csv','-events.csv'); result.append(dict(file=n,**summarize(read(n),read(ev) if ev in files else [],grouped.get(n))))
        result.extend(dict(observation_only=r) for r in obs if r.get('sample_file') not in files)
    def clean(x):
        if isinstance(x,float) and not math.isfinite(x):return None
        if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
        if isinstance(x,list):return [clean(v) for v in x]
        return x
    print(json.dumps(clean(result),indent=2,allow_nan=False))
if __name__=='__main__':main(sys.argv[1])
