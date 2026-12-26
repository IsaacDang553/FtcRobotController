#!/usr/bin/env python3
"""Offline V7.1/V8 identification; never writes robot configuration.
Usage: python fit_models.py LabExport.zip --truth ground_truth.csv
Dependencies: numpy, pandas, scipy. Omit --truth to see historical turn diagnostics and fit flywheel.
"""
import argparse, io, json, zipfile
import numpy as np
import pandas as pd
from scipy.optimize import least_squares

TICKS_PER_MM=19.894367218017578

def load(path):
    with zipfile.ZipFile(path) as z:
        return {n:pd.read_csv(io.BytesIO(z.read(n))) for n in z.namelist() if n.endswith('.csv')}

def historical_turns(files):
    rows=[]
    for n,f in files.items():
        if not n.startswith('RobotLab-') or f.empty or 'mode' not in f:continue
        l=f.iloc[-1]; mode=l['mode']
        if mode not in ('ROTATION_PULSE','TURN_ENDPOINT_90') or l.event!='final':continue
        h=np.deg2rad(l.yaw_deg)
        if abs(h)<.15:continue
        J=np.array([[np.sin(h),-(1-np.cos(h))],[1-np.cos(h),np.sin(h)]])
        a,b=np.linalg.solve(J,[l.x_in,l.y_in])
        rows.append([mode,l.selected_power,l.turn_sign,-25.4*a,25.4*b])
    if rows:
        d=pd.DataFrame(rows,columns=['mode','power','sign','apparent_dx_mm','apparent_dy_mm'])
        print('\nHistorical apparent offset change IF physical center stayed fixed (not calibration):')
        print(d.groupby(['mode','power'])[['apparent_dx_mm','apparent_dy_mm']].agg(['median','min','max']).round(2).to_string())

def endpoint_basis(f):
    # Integrate each raw encoder increment with the SE(2) exponential.
    # xLeft, yForward are in mm, output inches. At zero offsets return q,
    # with columns giving the effect of adding 1 mm to each offset.
    raw=f[['signed_x_ticks','signed_y_ticks','yaw_deg']].to_numpy(float)
    if not np.isfinite(raw).all():raise ValueError('Nonfinite pose measurements')
    raw=np.vstack([np.zeros(3),raw]); d=np.diff(raw,axis=0)
    q=np.zeros(2); A=np.zeros((2,2))
    for i,(dx,dy,deg) in enumerate(d):
        h=np.deg2rad(raw[i,2]); w=np.deg2rad(deg)
        R=np.array([[np.cos(h),-np.sin(h)],[np.sin(h),np.cos(h)]])
        s=np.sinc(w/np.pi); c=(1-np.cos(w))/w if abs(w)>1e-8 else w/2
        J=R@np.array([[s,-c],[c,s]])
        q+=J@np.array([dx,dy])/TICKS_PER_MM/25.4
        A+=J@np.diag([w,-w])/25.4
    return q,A

def pose_fit(files,truth):
    if truth is None:return None
    g=pd.read_csv(truth); rows=[]; checks=[]
    for _,r in g.iterrows():
        n=str(r.filename).strip()
        if n not in files:continue
        f=files[n]
        if not n.startswith('PoseCal-') or len(f)<3 or f.iloc[-1].event!='final' or f.iloc[-1].status!='Operator finished':continue
        if not np.isfinite([r.actual_x_in,r.actual_y_in,r.actual_yaw_deg]).all():continue
        q,A=endpoint_basis(f); l=f.iloc[-1]; y=np.array([r.actual_x_in,r.actual_y_in]); old=np.array([l.old_x_mm,l.old_y_mm]); predicted=q+A@old
        h=float(l.yaw_deg); ground=float(r.actual_yaw_deg)
        print(f'{n} | {l.preset} | measured yaw error {h-ground:+.2f} deg | raw replay vs logged {np.linalg.norm(predicted-[l.x_in,l.y_in]):.3f} in')
        # Ground-truth rotation angle needed to rule out a gross heading error.
        if abs(h-ground)>3 or np.linalg.norm(predicted-[l.x_in,l.y_in])>.25:continue
        if abs(h)>=45:rows.append((n,A,y-q,old))
        else:checks.append((n,q,A,y))
    if len(rows)<4:
        print('Need >=4 valid, independently measured rotation trials for an offset candidate.');return None
    A=np.vstack([r[1] for r in rows]); b=np.concatenate([r[2] for r in rows]); condition=np.linalg.cond(A)
    if np.linalg.matrix_rank(A)<2 or condition>30:print('Ill-conditioned offsets: collect more rotations.');return None
    old=rows[0][3]
    if any(not np.allclose(r[3],old) for r in rows):print('Mixed baseline offset settings: separate datasets first.');return None
    solve=lambda a,b:least_squares(lambda x:a@x-b,old,loss='soft_l1',f_scale=.15).x
    new=solve(A,b); olderr=np.linalg.norm((A@old-b).reshape(-1,2),axis=1); newerr=np.linalg.norm((A@new-b).reshape(-1,2),axis=1)
    loo=[]
    for i,r in enumerate(rows):
        aa=np.vstack([x[1] for j,x in enumerate(rows) if j!=i]);bb=np.concatenate([x[2] for j,x in enumerate(rows) if j!=i]);fit=solve(aa,bb);loo.append(float(np.linalg.norm(r[1]@fit-r[2])))
    for n,q,a,y in checks:print(f'Translation check {n}: old error {np.linalg.norm(q+a@old-y):.3f} in, candidate error {np.linalg.norm(q+a@new-y):.3f} in')
    return dict(old_offsets_mm=old.tolist(),candidate_offsets_mm=new.tolist(),trials=len(rows),condition=float(condition),old_mean_error_in=float(olderr.mean()),fit_mean_error_in=float(newerr.mean()),leave_one_trial_out_mean_error_in=float(np.mean(loo)),warning='Candidate only. Verify physical pod geometry, separate holdout turns and tape measurements before applying; no automatic calibration.')

def fly_predict(f,pars):
    # First-order driven speed dynamics, with independent zero-duty coast time.
    # At sample i the recorded duty was applied over the preceding interval.
    gain,dead,tau,tau_coast=pars
    t=f.t_s.to_numpy(float); p=f.duty_applied.to_numpy(float); v=f.volts.to_numpy(float); y=f.rpm.to_numpy(float)
    pred=np.empty_like(y);pred[0]=y[0]
    for i in range(1,len(y)):
        dt=t[i]-t[i-1]; u=p[i]*(v[i]+v[i-1])/2
        equilibrium=gain*max(0,u-dead);tc=tau if p[i]>1e-5 else tau_coast
        pred[i]=equilibrium+(pred[i-1]-equilibrium)*np.exp(-dt/tc)
    return pred

def fly_fit(files):
    runs=[]
    for n,f in files.items():
        if not n.startswith('FlywheelID-') or len(f)<12:continue
        cols=['t_s','duty_applied','volts','rpm','amps'];a=f[cols].to_numpy(float)
        if not np.isfinite(a).all() or np.any(np.diff(a[:,0])<=0) or np.max(np.diff(a[:,0]))>.5:continue
        if f.iloc[-1].event!='final' or f.iloc[-1].status!='Duration reached':
            print(f'{n}: retained, excluded from fit ({f.iloc[-1].status})');continue
        if np.max(a[:,3])<100 or np.max(a[:,1])<=0:continue
        runs.append((n,f))
    levels={round(float(f.iloc[0].duty_target),2) for _,f in runs}
    if len(runs)<4 or len(levels)<3:
        print('Need >=4 full flywheel runs across 3 duty levels for initial fit.');return None
    def solve(rs):
        def residual(p):return np.concatenate([(fly_predict(f,p)-f.rpm.to_numpy(float))/np.sqrt(len(f)) for _,f in rs])
        return least_squares(residual,[600,.3,1,2],bounds=([1,0,.03,.05],[3000,3,10,30]),loss='soft_l1',f_scale=15).x
    params=solve(runs);rmse=[];holdout=[]
    for i,(n,f) in enumerate(runs):
        rmse.append(float(np.sqrt(np.mean((fly_predict(f,params)-f.rpm)**2))))
        rest=runs[:i]+runs[i+1:]
        if len({float(r.iloc[0].duty_target) for _,r in rest})>=3:holdout.append(float(np.sqrt(np.mean((fly_predict(f,solve(rest))-f.rpm)**2))))
    gain,dead,tau,coast=params
    measured_max=max(float(f.rpm.max()) for _,f in runs);u_max=max(float((f.duty_applied*f.volts).max()) for _,f in runs)
    return dict(trials=len(runs),duty_levels=sorted(levels),gain_rpm_per_volt=float(gain),dead_voltage=float(dead),powered_tau_s=float(tau),coast_tau_s=float(coast),mean_fit_rmse_rpm=float(np.mean(rmse)),mean_holdout_rmse_rpm=float(np.mean(holdout)) if holdout else None,highest_observed_rpm=measured_max,highest_observed_effective_voltage=u_max,voltage_for_2250_rpm_candidate=float(dead+2250/gain) if measured_max>=2250 and dead+2250/gain<=u_max else None,candidate_kp_volts_per_rpm=float(1/gain),candidate_ki_volts_per_rpm_s=float(1/(gain*tau)),warning='Open-loop effective voltage model, not a validated motor electrical model. No extrapolation beyond measured RPM/duty; production PI not installed.')

def main():
    p=argparse.ArgumentParser();p.add_argument('zip');p.add_argument('--truth');p.add_argument('--out',default='model_candidates.json');args=p.parse_args();files=load(args.zip);historical_turns(files)
    result={'pose':pose_fit(files,args.truth),'flywheel':fly_fit(files)}
    print(json.dumps(result,indent=2));open(args.out,'w').write(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':main()
