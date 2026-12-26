"""Compare calibration and follow-up records in one LabExport ZIP (standard library only)."""
import csv, io, json, math, sys, zipfile
from pathlib import PurePosixPath
from analyze_calibration import summarize, number, vals, avg, low, high

def analyze(path):
    with zipfile.ZipFile(path) as z:
        files={PurePosixPath(n).name:n for n in z.namelist() if n.endswith('.csv') and PurePosixPath(n).name.startswith(('FlywheelLab-Cal103-','FlywheelLab-Follow104-'))}
        def read(n): return list(csv.DictReader(io.StringIO(z.read(files[n]).decode('utf-8-sig'))))
        obs=[r for n in sorted(files) if '-Observation-' in n for r in read(n)]
        grouped={r.get('sample_file'):r for r in obs if r.get('sample_file')}
        results=[]
        for n in sorted(files):
            if '-Observation-' in n or n.endswith('-events.csv'): continue
            rows=read(n); ev=n.replace('.csv','-events.csv'); events=read(ev) if ev in files else []
            report=summarize(rows,events,grouped.get(n)); report['file']=n
            if n.startswith('FlywheelLab-Follow104-'):
                samples=[r for r in rows if number(r,'dt_s')>0]
                drive=[r for r in samples if number(r,'drive_duty')>0]
                first_on=next((number(e,'call_begin_s') for e in events if e.get('event')=='ON'),None)
                cleanup=next((number(e,'call_return_s') for e in events if e.get('event')=='CLEANUP_RETURN'),None)
                offset=number(samples[0],'match_elapsed_s')-number(samples[0],'t_s') if samples else math.nan
                report.update(stage=rows[0].get('stage') if rows else None,
                    approximate_commanded_drive_seconds=high(vals(samples,'drive_seconds')),
                    drive_min_voltage=low(vals(drive,'volts')),drive_peak_sum_motor_a_not_battery_current=high(vals(drive,'sum_motor_a')),
                    first_feed_command_s=first_on,cleanup_sdk_return_s=cleanup,
                    simulated_match_elapsed_at_cleanup=offset+cleanup if cleanup is not None else None,
                    simulated_parking_margin_s=24.5-offset-cleanup if cleanup is not None else None,
                    trigger_release_samples=sum(1 for r in samples if r.get('driver_trigger')=='false'),
                    sampled_feed_drive_overlap_count=sum(1 for r in samples if number(r,'transfer_power')>0 and number(r,'drive_duty')>0),
                    note='Command timing and sampled interlocks, not actual ball exits or measured wheel motion. Stage 2 distance is nominal before driving.')
            results.append(report)
        results.extend(dict(observation_only=r) for r in obs if r.get('sample_file') not in files)
    def clean(x):
        if isinstance(x,float) and not math.isfinite(x):return None
        if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
        if isinstance(x,list):return [clean(v) for v in x]
        return x
    return clean(results)
if __name__=='__main__':print(json.dumps(analyze(sys.argv[1]),indent=2,allow_nan=False))
