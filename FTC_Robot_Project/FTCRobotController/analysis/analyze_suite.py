"""Read LabExport ZIP (standard library only); no data or motor commands are modified."""
import argparse,csv,io,math,statistics,zipfile,json
from pathlib import PurePosixPath

def num(row,key):
    try: return float(row[key])
    except (ValueError,KeyError,TypeError): return math.nan

def vals(rows,key): return [x for r in rows if math.isfinite(x:=num(r,key))]
def avg(x): return statistics.mean(x) if x else None
def maximum(x): return max(x) if x else None
def minimum(x): return min(x) if x else None
def sd(x): return statistics.stdev(x) if len(x)>1 else None

def summarize(name,rows,commit):
    if not rows: return {'file':name,'committed':False,'status':'empty'}
    last=rows[-1]; p=int(num(last,'preset')); end=12 if p<=3 else 20.5
    powered=[r for r in rows if num(r,'t_s')<end]; final=[r for r in powered if num(r,'t_s')>=end-1]; baseline=[r for r in powered if 11<=num(r,'t_s')<12]; load=[r for r in powered if num(r,'drive_duty')>0]
    before=[r for r in powered if (1<=num(r,'t_s')<2 if p in (2,3) else 11<=num(r,'t_s')<12)]
    wheels=['frontRight_a','backRight_a','backLeft_a','frontLeft_a']
    motor_current_sum=[sum(num(r,k) for k in wheels+['amps']) for r in load]; motor_current_sum=[v for v in motor_current_sum if math.isfinite(v)]
    return {'file':name,'preset':p,'committed':commit,'status':last.get('status'),'ready_s':avg(vals([last],'first_ready_s')),'peak_rpm':maximum(vals(powered,'rpm')),'final_rpm':avg(vals(final,'rpm')),'peak_flywheel_a':maximum(vals(powered,'amps')),'min_v':minimum(vals(powered,'volts')),'limited_s':avg(vals([last],'limited_s')),'drive_s':avg(vals([last],'drive_seconds')),'pre_load_v':avg(vals(before,'volts')) if load else None,'min_load_v':minimum(vals(load,'volts')),'peak_sum_motor_a_not_battery_current':maximum(motor_current_sum),'wheel_peak_a':{k:maximum(vals(load,k)) for k in wheels},'steady_sd_raw':sd(vals(baseline,'rpm')),'steady_sd_filtered':sd(vals(baseline,'filtered_rpm')),'steady_sd_regression':sd(vals(baseline,'regression_rpm')),'shadow_voltage_residual_v':avg(vals([last],'ff_shadow_estimate_v')),'pulse_drop_rpm':num(last,'pulse_base_rpm')-num(last,'pulse_min_rpm') if p==6 else None,'pulse_recovery_s':avg(vals([last],'recovered_s'))}

def main():
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('zip');args=a.parse_args()
    results=[]
    with zipfile.ZipFile(args.zip) as z:
        files={PurePosixPath(n).name:n for n in z.namelist() if PurePosixPath(n).name.startswith('FlywheelLab-NoBall93-') and n.endswith('.csv')}
        for name,path in sorted(files.items()):
            if name.endswith('-result.csv'): continue
            def read(path): return list(csv.DictReader(io.StringIO(z.read(path).decode('utf-8-sig'))))
            rows=read(path); result=files.get(name.replace('.csv','-result.csv')); report=read(result) if result else []
            committed=bool(report and report[0].get('source')==name and report[0].get('committed')=='true')
            try: results.append(summarize(name,rows,committed))
            except (ValueError,KeyError,OverflowError) as e: results.append({'file':name,'committed':False,'error':str(e)})
    def clean(o):
        if isinstance(o,float) and not math.isfinite(o): return None
        if isinstance(o,dict): return {k:clean(v) for k,v in o.items()}
        if isinstance(o,list): return [clean(v) for v in o]
        return o
    print(json.dumps(clean(results),indent=2,allow_nan=False))
if __name__=='__main__': main()
