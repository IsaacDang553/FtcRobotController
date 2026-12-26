"""Paired synthetic trials. Voltage output is only passed into numerical plant equations."""
from identification import P,GAIN,Q,control,estimate,clocks,np,table,rms
from math import exp,sqrt
from time import perf_counter_ns

POLICIES=('PI','damping','split','release','confidence','fixed','RLS','MPC12','two_move')
SHAPES=('idle','step','impulse','two_pulses','decay','chirp')
DURATIONS=(0,1.9,0,1.05,1.65,1.45)
# Both true models are perturbed. Controller remains at original research calibration.
def scenario(seed,logs):
    i=seed%6
    rng=np.random.default_rng(seed)
    gain,tau,dead,batt,amp,on,noise=rng.uniform([.945,.89,-.075,12,300,8.65,2],[1.055,1.11,.075,13.4,585,9.35,10])
    clocks0=logs[(seed//12)%2].copy()
    if (seed//6)%2:
        for start in (133,163):
            clocks0[start:start+4]+=[.043,.028]
    t=0; steps=[]
    for h,age in clocks0:
        t+=h
        if t>16:break
        dt=t-on
        w=0.
        if 0<=dt<DURATIONS[i]:
            w=(0,1,0,float(dt<.21 or dt>.83),exp(-dt/.5),.5+.5*np.sin(10*dt*dt))[i]
        kick=amp*.22 if i==2 and 0<=dt<h else 0
        steps.append((t,h,min(age,.95*h),-amp*w,kick,rng.normal()*noise))
    return (gain,tau,dead,batt,on,i,steps)

def plant(r,u,h,load,case,alt):
    gain,tau,dead=case[:3]
    if not alt:
        a=exp(-h/(tau*P.tau))
        return max(0,r*a+(1-a)*(P.k*gain*max(0,u-P.dead-dead)+load))
    e=637.650064*gain*max(0,u-1.836257-dead)+load
    c=.1912171846/2250
    root=sqrt(1+4*c*e)
    diff=2*e/(1+root)-r
    z=exp(-h*root/(3.219538*tau))
    return max(0,r+diff-diff*z/(1+c*diff*(1-z)/root))

def two_move(x,prev,cap,h,batt):
    # Hold one target through the first 4 intervals and a second for the next 8.
    high=min(6.65,.56*batt)
    targets=np.clip(prev+np.linspace(-.42,.42,7),0,high)
    levels=np.unique(np.r_[targets,0.,high])
    first=np.repeat(levels,len(levels))
    second=np.tile(levels,len(levels))
    t=np.arange(12)[:,None]
    ramp=np.minimum(first,cap+t*6*h)
    u=np.where(t<4,ramp,np.minimum(second,ramp[3]+(t-3)*6*h))
    a=np.exp(-(t+1)*h/P.tau)
    eq=P.k*np.maximum(0,u-P.dead)+x[1]
    traj=a*(x[0]+np.cumsum(eq*(1-exp(-h/P.tau))/a,axis=0))
    cost=np.mean((traj-2250)**2,axis=0)+.30*(traj[-1]-2250)**2
    cost+=125*((u[0]-prev)**2+np.sum(np.diff(u,axis=0)**2,axis=0))
    cost[traj.max(axis=0)>=2350]=np.inf
    return u[0,np.argmin(cost)] if np.any(np.isfinite(cost)) else 0.

def trial(case,alt,method):
    _,_,_,V,on,i,steps=case
    f=estimate.Filter('split')
    rls=control.Recursive(P)
    pi=control.PI()
    mpc=method in ('MPC12','two_move')
    if mpc:f=estimate.Filter('observer')
    speed=v=y0=avg=0.
    history=[]; costs=[]; stopped=False
    for t,h,age,load,kick,noise in steps:
        speed=max(0,speed-kick)
        delayed=plant(speed,v,h-age,load,case,alt)
        speed=plant(delayed,v,age,load,case,alt)
        y=Q*round((delayed+noise)/Q)
        if y>=2350 or y< -100:
            stopped=True
            break
        start=perf_counter_ns()
        avg+=(y-avg)*(1-exp(-h/.12))
        cap=control.ceiling(y,avg,V,v,h)
        trim=0.; fast=0.; weight=0.
        if method=='RLS':
            rls.update(y0,y,v,h)
            trim=-rls.b[0]/P.k
        elif method=='fixed':
            f.x=estimate.Filter.matrix(h)@f.x
            f.x[0]+=(1-exp(-h/P.tau))*P.k*max(0,v-P.dead)
            f.x+=GAIN*(y-f.x[0])
            fast=f.x[2]
            trim=-(fast+f.x[1])/P.k
        elif method not in ('PI','damping'):
            f.predict(h,v)
            f.correct(y)
            fast=f.x[2]
            bias=f.x[1]+fast
            weight=1.
            if method=='confidence':
                sd=sqrt(max(1e-8,f.C[1,1]+f.C[2,2]+2*f.C[1,2]))
                weight=min(1.,abs(bias)/(2*sd))
            trim=-bias/P.k
        y0=y
        if mpc:
            requested=two_move(f.x,v,cap,h,V) if method=='two_move' else estimate.mpc(f.x,v,cap,h,12,65)
        else:
            trim=max(-.1,min(.1,trim))
            requested=pi.step(y,avg,V,h,trim*weight if method=='confidence' else trim)
            if method not in ('PI','RLS') and min(y,avg)>2100:
                damping=.070 if method=='release' and requested<v else .20
                requested=v+(requested-v)*(1-exp(-h/damping))
        # The dynamic ceiling can drop faster than a damped request.
        # Check the actual plant input after imposing it, never the unconstrained request.
        assert np.isfinite(requested) and requested>=0
        pi.u=v=min(cap,requested)
        assert 0<=v<=cap+1e-8 and v<=.56*V+1e-8
        costs.append((perf_counter_ns()-start)/1000)
        history.append([t,speed,v,fast,load,weight,abs(v-cap)<1e-7])
    if stopped:return [1]+[np.nan]*9,costs
    a=np.array(history)
    z=a[a[:,0]>=7]
    release=on+DURATIONS[i]
    post=z[z[:,0]>=release]
    since=None
    recovery=3.; censor=1
    for t,r,*_ in post:
        if t>release+3:break
        if abs(r-2250)>25:
            since=None
        elif since is None:
            since=t
        elif t-since>=.25:
            recovery=t-release; censor=0; break
    return [0,rms(z[:,1]-2250),np.sum(abs(np.diff(a[:,2]))),np.mean(a[:,2]**2),
            max(0,post[:,1].max()-2250),recovery,censor,rms(z[:,3]-z[:,4]),
            z[:,5].mean(),a[:,6].mean()],costs

def evaluate(files,seeds=range(31500,31548)):
    logs=clocks(files)
    timing={k:[] for k in POLICIES}
    rows=[]
    for seed in seeds:
        case=scenario(seed,logs)
        for alt in (False,True):
            for k in POLICIES:
                score,cost=trial(case,alt,k)
                timing[k].extend(cost)
                rows.append([seed,SHAPES[seed%6],alt,k,*score])
    table('simulation_rows','seed shape nonlinear method stop rpm variation effort overshoot recovery censored fast_error weight at_cap',rows)
    scores=np.array([r[4:] for r in rows]).reshape(-1,2,len(POLICIES),10)
    keep=~scores[:,:,:,0].any(axis=(1,2))
    matched=scores[keep,:,:,1:]
    assert len(matched)>0
    boot=np.random.default_rng(315).integers(len(matched),size=(4000,len(matched)))
    summary=[]; paired=[]; shapes=[]
    for j,k in enumerate(POLICIES):
        x=matched[:,:,j,:]
        stat=[k,int(scores[:,:,j,0].sum()),2*len(x),*x.mean(axis=(0,1)),x[:,:,0].max(),
              *np.percentile(timing[k],[50,95]),*x[:,:,0].mean(0)]
        summary.append(stat)
        for ref in ('PI','split'):
            delta=x-matched[:,:,POLICIES.index(ref)]
            resampled=delta.mean(1)[boot].mean(1)
            paired.append([k,ref,*(z for c in (0,1) for z in (delta[:,:,c].mean(),*np.percentile(resampled[:,c],[2.5,97.5]))),
                           int((delta[:,:,0]<0).sum()),delta[:,:,0].max()])
        for i,name in enumerate(SHAPES):
            a=x[np.array(seeds)[keep]%6==i]
            if len(a):shapes.append([k,name,*a.mean(axis=(0,1))])
    objectives=np.array([s[3:8]+[s[9],s[12],s[13]] for s in summary])
    for s,x in zip(summary,objectives):
        s.append(int(s[1]==0 and not np.any(np.all(objectives<=x,axis=1)&np.any(objectives<x,axis=1)&np.array([a[1]==0 for a in summary]))))
        print(s[0],np.round(s[1:],3))
    table('policies','method stops paired rpm variation effort overshoot recovery censored_fraction fast_error weight at_cap worst_rpm median_us p95_us linear nonlinear pareto',summary)
    table('by_load','method load rpm variation effort overshoot recovery censored_fraction fast_error weight at_cap',shapes)
    table('paired','method reference rpm_delta rpm_low rpm_high variation_delta variation_low variation_high wins worst_delta',paired)
    return summary,paired
