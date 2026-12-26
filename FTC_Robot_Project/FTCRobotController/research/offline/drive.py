"""RobotLab session-level analyses. Distances in inches, angles in degrees."""
from collections import Counter
import numpy as np
from scipy.optimize import least_squares
from data import col,rms,table


def active(rows):
    return [r for r in rows if r['event']=='active']


def ramps(group):
    samples=[]
    for n,r in group:
        a=active(r)[-1]
        u=max(abs(float(a[f+'_power'])) for f in ('fl','bl','br','fr'))
        samples.append([float(a['angle_deg']),u,float(a['volts'])])
    deg,u,v=np.array(samples).T
    theta=np.radians(deg)
    x=np.stack([np.ones(len(u)),np.cos(theta),np.sin(theta),np.cos(2*theta),
                np.sin(2*theta),np.cos(4*theta)],axis=1)
    methods={'global':x[:,:1],'direction':x,'direction_voltage':np.c_[x,v-v.mean()],
             'octant':np.eye(8)[(deg/45).astype(int)]}
    cv={}
    for k,X in methods.items():
        pred=[]
        for i in range(len(u)):
            mask=np.arange(len(u))!=i
            pred.append(X[i]@np.linalg.lstsq(X[mask],u[mask],rcond=None)[0])
        cv[k]=rms(u-pred)
    print('breakaway LOSO duty RMSE',cv)
    print('harmonic coefficients',np.linalg.lstsq(x,u,rcond=None)[0])
    print('partial duty per V',np.linalg.lstsq(methods['direction_voltage'],u,rcond=None)[0][-1])
    table('ramps','file angle_deg wheel_peak volts',[[n,*s] for (n,_),s in zip(group,samples)])
    table('ramp_cv','model rmse',cv.items())
    return deg,u,v


def series(n,r):
    a=active(r)
    deg=np.radians(float(a[0]['angle_deg']))
    rot=r[0]['mode']=='ROTATION_PULSE'
    sign=float(a[0]['turn_sign'])
    axis=('ccw' if sign>0 else 'cw') if rot else ('forward' if deg==0 else 'left')
    t=col(a,'t_s')-float(r[0]['t_s'])
    y=sign*col(a,'omega_dps') if rot else col(a,'vx_ips')*np.cos(deg)+col(a,'vy_ips')*np.sin(deg)
    command=abs(col(a,'cmd_turn')) if rot else np.hypot(col(a,'cmd_x'),col(a,'cmd_y'))
    return n,axis,t,y,command,col(a,'volts')


def response(x,p,kind):
    _,axis,t,y,cmd,v=x
    # First-order step with delay. Input uses active mean voltage as a conditional covariate.
    gain,threshold,tau,delay=p
    u=cmd.mean()*(v.mean()/13 if kind=='volts' else 1)
    return gain*max(0,u-threshold)*(-np.expm1(-np.maximum(t-delay,0)/tau))


def estimate(runs,kind):
    # Vectorized, equal weight per trajectory.
    t=np.concatenate([s[2] for s in runs])
    y=np.concatenate([s[3] for s in runs])
    u=np.concatenate([np.full(len(s[2]),s[4].mean()*(s[5].mean()/13 if kind=='volts' else 1)) for s in runs])
    w=np.concatenate([np.full(len(s[2]),len(s[2])**-.5) for s in runs])
    def residual(p):
        gain,threshold,tau,delay=p
        return w*(gain*np.maximum(0,u-threshold)*(-np.expm1(-np.maximum(t-delay,0)/tau))-y)
    fit=least_squares(residual,[120,.08,.12,.05],bounds=([1,0,.005,0],[2000,.139,2,.25]),x_scale='jac')
    if not fit.success:raise RuntimeError(fit.message)
    return fit.x


def evaluate(files):
    lab=[(n,r) for n,r in files.items() if n.startswith('RobotLab-')]
    counts=Counter(r[0]['mode'] if r else 'EMPTY' for n,r in lab)
    print('RobotLab',counts)
    table('robotlab','file mode records terminal_status',[[n,r[0]['mode'] if r else 'EMPTY',len(r),r[-1]['status'] if r else ''] for n,r in lab])
    def group(k):return [(n,r) for n,r in lab if r and r[0]['mode']==k]
    ramp=ramps(group('TRANSLATION_RAMP'))
    print('rotation ramp sign / breakaway',[(r[0]['turn_sign'],active(r)[-1]['cmd_turn']) for n,r in group('ROTATION_RAMP')])
    data=[series(n,r) for n,r in group('TRANSLATION_PULSE')+group('ROTATION_PULSE')]
    fits={}; summary=[]; details=[]; predictions=[]
    for axis in ('forward','left','cw','ccw'):
        runs=[s for s in data if s[1]==axis]
        # Direction is known at prediction. No mixing inches/s with degrees/s.
        for method in ('instant','duty','volts'):
            e=[]; power_out=[]
            for i,s in enumerate(runs):
                train=runs[:i]+runs[i+1:]
                other=[x for x in train if abs(x[4].mean()-s[4].mean())>.005]
                def predict(pool):
                    if method=='instant':
                        X=np.array([[1,x[4].mean()] for x in pool])
                        return np.full(len(s[2]),np.array([1,s[4].mean()])@np.linalg.lstsq(X,[x[3][-3:].mean() for x in pool],rcond=None)[0])
                    return response(s,estimate(pool,method),method)
                pred=predict(train)
                e.append(rms(pred-s[3]))
                power_out.append(rms(predict(other)-s[3]))
                details.append([s[0],axis,method,s[4].mean(),s[5].mean(),e[-1],power_out[-1]])
                predictions.extend([s[0],method,t,y,h] for t,y,h in zip(s[2],s[3],pred))
            pars=estimate(runs,method) if method!='instant' else [np.nan]*4
            summary.append([axis,method,len(e),rms(e),rms(power_out),*pars])
            if method=='duty':fits[axis]=pars
            print(axis,method,'LOSO / power-out',round(rms(e),3),round(rms(power_out),3),np.round(pars,4))
        acc=[np.max(np.diff(s[3])/np.diff(s[2])) for s in runs]
        print('median peak acceleration',np.median(acc))
    table('drive_models','axis method sessions loso_rmse power_out_rmse gain threshold tau_s delay_s',summary)
    table('drive_folds','file axis method duty volts rmse power_out_rmse',details)
    table('drive_predictions','file model elapsed_s measured predicted',predictions)
    endpoints=[]
    for n,r in group('ENDPOINT_12IN'):
        f=r[-1]
        endpoints.append([n,float(f['angle_deg']),float(f['along_in'])-12,float(f['cross_in']),float(f['yaw_deg'])])
    table('endpoints','file angle along_error_in cross_error_in yaw_deg',endpoints)
    for angle in (0,90):
        a=np.array([r[2:] for r in endpoints if r[1]==angle])
        print('endpoint',angle,'n',len(a),'bias',a.mean(0),'radial RMS',rms(np.linalg.norm(a[:,:2],axis=1)))
    coupling=[]
    for n,r in group('COUPLED_PULSE'):
        a=active(r)
        angle=float(a[0]['angle_deg'])
        theta=np.radians(col(a,'yaw_deg'))
        vx,vy=col(a,'vx_ips'),col(a,'vy_ips')
        fx,fy=vx*np.cos(theta)+vy*np.sin(theta),-vx*np.sin(theta)+vy*np.cos(theta)
        t=col(a,'t_s')-float(r[0]['t_s'])
        v=col(a,'volts')
        for axis,cmd,actual in [('left' if angle else 'forward',np.hypot(col(a,'cmd_x'),col(a,'cmd_y')),fy if angle else fx),
                                ('cw' if float(a[0]['turn_sign'])<0 else 'ccw',abs(col(a,'cmd_turn')),abs(col(a,'omega_dps')))]:
            pred=response((n,axis,t,actual,cmd,v),fits[axis],'duty')
            coupling.append([n,axis,cmd.mean(),actual.mean(),pred.mean(),rms(actual-pred),float(r[-1]['cross_in']),float(r[-1]['yaw_deg'])])
    table('coupling','file axis command mean_speed uncoupled_mean rmse final_cross_in final_yaw_deg',coupling)
    print('coupled extrapolation',np.round(np.array([r[2:6] for r in coupling]),3))
    return fits,ramp,summary,endpoints
