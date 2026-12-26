from base import *

def identify(files):
    groups={}
    for n,r in files.items():
        if n.startswith('RobotLab-') and r:
            groups.setdefault(r[0]['mode'],[]).append((n,r))
    pure=[drive.series(n,r) for n,r in groups['TRANSLATION_PULSE']+groups['ROTATION_PULSE']]
    fits={}
    for axis in ('forward','left','ccw','cw'):
        pool=[s for s in pure if s[1]==axis]
        fits[axis]=drive.estimate(pool,'volts' if axis=='forward' else 'duty')
    rows=[]
    for name,r in groups['COUPLED_PULSE']:
        a=drive.active(r)
        cmd=np.array([col(a,k) for k in ('cmd_x','cmd_y','cmd_turn')]).T
        wheel=np.array([col(a,k+'_power') for k in ('fl','bl','br','fr')]).T
        mixed=np.array([twin.mix(*c) for c in cmd])
        assert np.allclose([twin.unmix(w) for w in mixed],cmd)
        print(name,'max wheel readback discrepancy',np.max(abs(mixed-wheel)))
        t=col(a,'t_s')-float(r[0]['t_s'])
        yaw=np.radians(col(a,'yaw_deg'))
        vx,vy=col(a,'vx_ips'),col(a,'vy_ips')
        obs=np.array([vx*np.cos(yaw)+vy*np.sin(yaw),-vx*np.sin(yaw)+vy*np.cos(yaw),col(a,'omega_dps')]).T
        c=cmd.mean(axis=0)
        d=np.linalg.norm(c[:2])
        sign=np.sign(c[2])
        pred=[]; regress=[]
        for i,axis in enumerate(('forward','left','ccw' if sign>0 else 'cw')):
            g,b,tau,delay=fits[axis]
            rate=-np.expm1(-np.maximum(t-delay,0)/tau)
            v=col(a,'volts').mean()/13 if i==0 else 1.
            pred.append(rate*np.sign(c[i])*g*max(0,abs(c[i])*v-b))
            regress.append(rate*d*c[2])
        rows.append((name,c,t,obs,np.array(pred).T,np.array(regress).T))
    X=np.array([[c[2],np.linalg.norm(c[:2])*c[2],np.sign(c[2])] for _,c,*_ in rows])
    print('coupled turn design rank',np.linalg.matrix_rank(X))
    def fit(pool):
        a=np.concatenate([s[5]/np.sqrt(len(s[2])) for s in pool])
        b=np.concatenate([(s[3]-s[4])/np.sqrt(len(s[2])) for s in pool])
        return (a*b).sum(0)/(a*a).sum(0)
    folds=[]; samples=[]
    for i,(name,c,t,y,b,x) in enumerate(rows):
        trained=fit(rows[:i]+rows[i+1:])
        sign=np.sign(c[2])
        g,dead,tau,delay=fits['ccw' if sign>0 else 'cw']
        relief=b.copy()
        relief[:,2]=g*c[2]*(-np.expm1(-np.maximum(t-delay,0)/tau))
        for model,pred in [('isolated',b),('rolling',relief),('interaction',b+x*trained)]:
            folds.append([name,model,*np.sqrt(np.mean((y-pred)**2,0)),*np.mean(y-pred,0),*trained])
            samples.extend([[name,model,time,*o,*p] for time,o,p in zip(t,y,pred)])
    table('coupled','session model x_rmse y_rmse yaw_rate_rmse x_bias y_bias yaw_rate_bias coef_x coef_y coef_w',folds)
    for method in ('isolated','rolling','interaction'):
        print(method,np.sqrt(np.mean(np.square([r[2:5] for r in folds if r[1]==method]),0)))
    table('residuals','session model t vx vy omega px py pw',samples)
    print('interaction',fit(rows))
    return fits,fit(rows),folds

if __name__=='__main__':identify(data.load())
