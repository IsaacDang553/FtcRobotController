"""Observers and counterfactual policies for simulated motion only."""
import math
from time import perf_counter_ns
import numpy as np
from twin import Plant,Wheel,Encoder
from data import table,rms

TARGET=2250.
POLICIES=('PI','PI+KF','PI+disturbance','PI+RLS','MPC')


class Observer:
    """State is RPM and an additive equilibrium offset in RPM."""
    def __init__(self,plant,first,drift=True,noise=13.):
        self.m=plant
        self.x=np.array([first,0.])
        self.P=np.diag([noise**2,60.**2 if drift else 0.])
        self.q=15.**2 if drift else 0.
        self.R=noise**2

    def update(self,y,u,h):
        a=math.exp(-h/self.m.tau)
        F=np.array([[a,1-a],[0.,1.]])
        self.x=F@self.x+[(1-a)*self.m.k*max(0,u-self.m.dead),0]
        self.P=F@self.P@F.T+np.diag([400*h,self.q*h])
        pred=self.x[0]
        var=self.P[0,0]+self.R
        L=self.P[:,0]/var
        self.x+=L*(y-pred)
        self.P-=np.outer(L,self.P[0])
        return pred,math.sqrt(var)


class Recursive:
    """Regularized RLS on the one-step residual, offset and local slope corrections."""
    def __init__(self,plant):
        self.m=plant
        self.b=np.zeros(2)
        self.P=np.diag([160.**2,60.**2])

    def update(self,prev,y,u,h):
        f=(1-math.exp(-h/self.m.tau))*np.array([1.,u-6.05]) if u>self.m.dead else np.zeros(2)
        pred=self.m.predict(prev,u,h)+f@self.b
        self.P/=math.exp(-h/8)
        gain=self.P@f/(2*13**2+f@self.P@f)
        self.b+=gain*(y-pred)
        self.P-=np.outer(gain,f@self.P)
        return pred


def ceiling(y,f,battery,prev,h):
    return max(0.,min(6.65,.56*battery,6.65-.012*max(0.,max(y,f)-TARGET),prev+6*h))


class PI:
    """Port of HomeLabVoltageController at c63ab0e. Returns effective volts."""
    def __init__(self):
        self.i=0.
        self.u=0.

    def step(self,y,f,v,h,trim=0.):
        upper=ceiling(y,f,v,self.u,h)
        e=TARGET-f
        z=self.i
        if abs(e)<=100:z=max(-.20,min(.20,z+.0005*e*h))
        elif self.i*e<0:z*=math.exp(-h)
        wanted=6.05+.006*e-.004*max(0.,y-max(TARGET,f))+z+trim
        if 0<=wanted<=upper or (wanted>upper and e<0) or (wanted<0 and e>0):self.i=z
        self.u=max(0.,min(upper,wanted))
        return self.u


def mpc(model,state,previous,raw,filtered,battery,h):
    # Ramp to a candidate setpoint. A constant first input cannot cross
    # the dead zone from rest, which makes a move penalty stall startup.
    limit=ceiling(raw,filtered,battery,previous,h)
    targets=np.linspace(0.,min(6.65,.56*battery),65)
    us=np.minimum(targets,limit+6*h*np.arange(24)[:,None])
    eq=model.k*np.maximum(0.,us-model.dead)+state[1]
    a=np.exp(-np.arange(1,25)*h/model.tau)[:,None]
    traj=a*(state[0]+np.cumsum(eq*(-math.expm1(-h/model.tau))/a,axis=0))
    cost=np.mean((traj-TARGET)**2,axis=0)+30*(us[0]-previous)**2
    cost[np.max(traj,axis=0)>=2350]=np.inf
    return us[0,np.argmin(cost)] if np.isfinite(cost).any() else 0.


def replay(test,p):
    predictions=[]; output=[]
    for n,a in test:
        t,y,d,v,cmd,dt=a
        # Recorded dt, not a nominal constant. PI integrates from a cold start.
        m=Plant(*p)
        pi=PI()
        kf=Observer(m,y[0],False)
        obs=Observer(m,y[0])
        rls=Recursive(m)
        f=0.; delta=[]
        for i in range(len(t)):
            if i:
                h=t[i]-t[i-1]
                u=d[i]*v[i]
                basic=m.predict(y[i-1],u,h)
                k,_=kf.update(y[i],u,h)
                z,s=obs.update(y[i],u,h)
                ad=rls.update(y[i-1],y[i],u,h)
                predictions.append([n,t[i],y[i],y[i-1],f,basic,k,z,ad,s,obs.x[1],rls.b[0],rls.b[1]])
            f+=(max(0.,y[i])-f)*(1-math.exp(-dt[i]/.12))
            delta.append(pi.step(y[i],f,v[i],dt[i])/v[i]-cmd[i])
        output.append(max(abs(np.array(delta))))
    table('predictors','file t rpm persistence ema_hold plant KF observer RLS predictive_sd offset_rpm rls_offset rls_gain',predictions)
    z=np.array([r[2:] for r in predictions])
    print('PI max absolute duty discrepancies',output)
    assert max(output)<1e-8
    print('one-step persistence EMA plant KF observer RLS',np.round([rms(z[:,i]-z[:,0]) for i in range(1,7)],3),
          'observer nominal 95% fraction',np.mean(abs(z[:,5]-z[:,0])<=1.96*z[:,7]))
    return predictions


def trial(policy,model,actual,h,battery,shock,seed):
    rng=np.random.default_rng(seed)
    steps=int(15/h)
    noise=rng.standard_normal(steps)
    wheel=Wheel(actual)
    enc=Encoder()
    kf=Observer(model,0.,policy!='PI+KF')
    rls=Recursive(model)
    pi=PI()
    f=u=prev=0.
    history=[]; timings=[]
    for i in range(steps):
        t=i*h
        y=enc.read(wheel.rpm,noise[i])
        if y>=2350 or y< -100:break
        start=perf_counter_ns()
        f+=(max(0.,y)-f)*(1-math.exp(-h/.12))
        upper=ceiling(y,f,battery,u,h)
        if policy in ('PI+KF','PI+disturbance','MPC'):
            kf.update(y,u,h)
        if policy=='MPC':
            u=mpc(model,kf.x,u,y,f,battery,h)
        else:
            trim=0.
            if policy=='PI+RLS':
                rls.update(prev,y,u,h)
                trim=np.clip(-rls.b[0]/model.k,-.1,.1)
            if policy=='PI+disturbance':trim=np.clip(-kf.x[1]/model.k,-.1,.1)
            u=pi.step(y,kf.x[0] if policy=='PI+KF' else f,battery,h,trim)
            u=min(u,upper)
            pi.u=u
        timings.append((perf_counter_ns()-start)/1000)
        assert 0<=u<=upper+1e-9
        history.append([t,wheel.rpm,y,f,u,kf.x[0]])
        prev=y
        wheel.step(u,h,-shock if i+1==round(10/h) else 0.)
    a=np.array(history)
    return a,len(a)<steps,timings


def compare(p):
    rows=[]; sample={}; times={k:[] for k in POLICIES}
    for j,(scale,tau) in enumerate(((.96,1.1),(1.,1.),(1.04,.9))):
        for h in (.065,.106):
            for battery in (12.4,13.5):
                for shock in (0,120,300):
                    for seed in range(4):
                        for method in POLICIES:
                            a,stop,cost=trial(method,Plant(*p),Plant(p[0]*scale,p[1],p[2]*tau),h,battery,shock,seed)
                            times[method].extend(cost)
                            use=a[:,0]>=7
                            score=rms(a[use,1]-TARGET) if not stop else np.nan
                            rows.append([method,j,h,battery,shock,seed,stop,score,max(a[:,1]),
                                         np.sum(abs(np.diff(a[:,4]))),np.mean(a[:,4]**2)])
                            if (j,h,battery,shock,seed)==(1,.065,12.4,300,0):sample[method]=a
    table('counterfactuals','method plant interval_s battery_v shock_rpm seed guard_stop rmse_after7 peak_true variation_v mean_v2',rows)
    results=[]
    good=np.all(np.isfinite(np.array([r[7] for r in rows]).reshape(-1,len(POLICIES))),axis=1)
    for k in POLICIES:
        selected=[r for r in rows if r[0]==k]
        a=np.array([r[7:] for r in selected])
        stats=[k,len(a),np.isnan(a[:,0]).sum(),*np.mean(a[good],axis=0),*np.percentile(a[good,0],[10,90]),*np.percentile(times[k],[50,95])]
        results.append(stats)
        print(k,'stops',stats[2],'paired n',good.sum(),np.round(stats[3:],3))
    table('controllers','policy cases stops paired_mean_rmse mean_peak mean_variation mean_v2 p10_rmse p90_rmse median_us p95_us',results)
    assert all(a[:,1].max()>2000 for a in sample.values())
    return sample,results
