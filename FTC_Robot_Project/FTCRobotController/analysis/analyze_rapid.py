"""Summarize V9.2 and linked V9.7 logs. No modification of data or commands."""
import csv,io,zipfile,sys,math,statistics,json
from pathlib import PurePosixPath

def val(r,k):
    try:return float(r[k])
    except (KeyError,ValueError,TypeError):return math.nan
def stats(rows,k):
    v=[val(r,k) for r in rows];v=[x for x in v if math.isfinite(x)]
    return dict(mean=statistics.mean(v),min=min(v),max=max(v),sd=statistics.stdev(v) if len(v)>1 else None) if v else None

def main(path):
    with zipfile.ZipFile(path) as z:
        names={PurePosixPath(n).name:n for n in z.namelist() if n.endswith('.csv')}
        def read(n):return list(csv.DictReader(io.StringIO(z.read(names[n]).decode('utf-8-sig'))))
        result=[]
        for n in sorted(names):
            if not n.startswith(('FlywheelLab-Concurrent92-','FlywheelLab-Rapid97-')):continue
            rows=read(n)
            if not rows:continue
            if n.startswith('FlywheelLab-Rapid97-'):
                meta=rows[-1];src=meta.get('session_csv','');samples=read(src) if src in names else []
                start,end=val(meta,'move_start_s'),val(meta,'move_end_s');drive=[r for r in samples if start<=val(r,'t_s')<=end];before=[r for r in samples if start-1<=val(r,'t_s')<start];after=[r for r in samples if end<val(r,'t_s')<=end+2]
                result.append(dict(file=n,summary=meta,session_present=bool(samples),session_terminal=samples[-1].get('status') if samples else None,drive_v=stats(drive,'volts'),before_v=stats(before,'volts'),drive_rpm=stats(drive,'filtered_rpm'),after_rpm=stats(after,'filtered_rpm'),wheel_currents={k:stats(drive,k+'_a') for k in ['frontRight','backRight','backLeft','frontLeft']},steady_estimator={k:stats([r for r in samples if 11<=val(r,'t_s')<12],k) for k in ['rpm','filtered_rpm','regression_rpm']}))
            else:
                powered=[r for r in rows if val(r,'t_s')<12];drive=[r for r in powered if val(r,'drive_duty')>0];result.append(dict(file=n,preset=rows[-1].get('preset'),terminal=rows[-1].get('status'),ready_s=rows[-1].get('first_ready_s'),battery=stats(powered,'volts'),load_battery=stats(drive,'volts'),final_rpm=stats([r for r in powered if val(r,'t_s')>=11],'rpm')))
        print(json.dumps(result,indent=2,allow_nan=False))
if __name__=='__main__':main(sys.argv[1])
