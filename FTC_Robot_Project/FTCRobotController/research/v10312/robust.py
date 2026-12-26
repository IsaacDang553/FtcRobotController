from common import *
from shadow import Sample,Shadow,PACK,Q
from time import perf_counter_ns
from math import exp
SHAPES=['none','impulse','short','sustained','triangle','double']
METHODS=['PI','damped','undamped','bins','gate']

def replay(files):
    train,test=spin.select(files)
    rows=[]
    for n,(t,y,d,v,*_) in test:
        for bins in (False,True):
            o=Shadow(bins); stats=[]; cost=[]
            for time,rpm,u in zip(t,y,d*v):
                sample=Sample(time,rpm,u)
                start=perf_counter_ns()
                packet=o.observe(sample)
                cost.append((perf_counter_ns()-start)/1000)
                if packet:stats.append(PACK.unpack(packet))
            a=np.array(stats)
            rows.append([n,bins,rms(a[:,2]),np.mean(abs(a[:,2])<=1.96*a[:,3]),*np.percentile(cost[1:],[50,95]),a[:,-1].sum()])
    table('archive','session bins rpm coverage median_us p95_us fallback',rows)
    print('archived',rows)
    stability=[]
    for h in (.032,.065,.095,.14):
        f=estimate.Filter('split'); F=f.matrix(h)
        O=np.vstack([np.linalg.matrix_power(F,j)[0] for j in range(3)])
        prod=np.eye(3); peak=0; end=0
        for j in range(round(10/h)):
            f.predict(h,6.05); g=f.correct(2250)
            A=(np.eye(3)-np.outer(g,[1,0,0]))@F
            prod=A@prod
            peak=max(peak,np.linalg.norm(prod,2))
            if j==round(1/h)-1:end=np.linalg.norm(prod,2)
        stability.append([h,np.linalg.cond(O),max(abs(np.linalg.eigvals(A))),peak,end,np.linalg.norm(prod,2),f.C[1,2]/np.sqrt(f.C[1,1]*f.C[2,2])])
    table('stability','h cond final_radius peak_norm norm_1s norm_10s corr',stability)

def scenario(seed,logs):
    rng=np.random.default_rng(seed)
    shape=SHAPES[seed%6]; cluster=(seed//6)%2
    clock=logs[(seed//12)%2].copy()
    factors=rng.uniform([.94,.88,-.08,12.,8.6,300,65],[1.06,1.12,.08,13.45,9.5,550,125])
    gain,tau,offset,V,on,amp,kick=factors
    if cluster:
        for i in (int(on/.065)-2,188):
            clock[i:i+4,0]+=.045
            clock[i:i+4,1]+=.035
    return shape,cluster,clock,rng.normal(size=len(clock)),twin.Plant(P.k*gain,P.dead+offset,P.tau*tau),V,on,amp,kick

def trial(case,method):
    shape,cluster,clock,noise,plant,V,on,amp,kick=case
    o=Shadow(method=='bins')
    o.observe(Sample(0,0,0))
    pi=control.PI()
    u=r=t=avg=pend=0.
    hist=[]; costs=[]; stopped=False
    duration=dict(none=0,impulse=0,short=.35,sustained=2.1,triangle=1.6,double=1.)[shape]
    for (h,age),eps in zip(clock,noise):
        t+=h
        if t>16:break
        dt=t-on
        if shape=='impulse' and 0<=dt<h:r=max(0,r-kick)
        w=0.
        if 0<=dt<duration:
            w=1.
            if shape=='triangle':w=1-abs(dt/.8-1)
            if shape=='double':w=float(dt<.22 or dt>.78)
        load=-amp*w
        def step(x,z):return max(0,plant.predict(x,u,z)+(1-exp(-z/plant.tau))*load)
        age=min(.95*h,age)
        sensed=step(r,h-age)
        r=step(sensed,age)
        y=Q*round((sensed+4*eps)/Q)
        if y>=2350 or y< -100:
            stopped=True
            break
        clock0=perf_counter_ns()
        avg+=(y-avg)*(1-exp(-h/.12))
        cap=control.ceiling(y,avg,V,u,h)
        slow=fast=0.
        active=False
        if method!='PI':
            o.observe(Sample(t,y,u))
            slow,fast=o.f.x[1:]
            pend=pend+h if abs(fast)>65 and fast*(avg-2250)>0 else 0.
            active=method!='gate' or pend>=.20
        trim=max(-.1,min(.1,-(slow+fast)/P.k)) if active else 0.
        req=pi.step(y,avg,V,h,trim)
        if active and method!='undamped' and min(y,avg)>2100:
            req=u+(req-u)*(1-exp(-h/.20))
        u=pi.u=min(cap,req)
        costs.append((perf_counter_ns()-clock0)/1000)
        assert 0<=u<=cap+1e-9
        hist.append([t,r,u,slow,fast,load,active,dt])
    a=np.array(hist)
    z=a[a[:,0]>=7]
    if stopped:return [True]+[np.nan]*8,costs,a
    post=z[(z[:,7]>=duration)&(z[:,7]<duration+1)]
    return [False,rms(z[:,1]-2250),np.sum(abs(np.diff(a[:,2]))),rms(post[:,1]-2250),
            rms(z[:,4]-z[:,5]),np.mean(z[:,6]),np.max(post[:,1])-2250,
            np.mean(a[:,2]**2),np.mean(abs(z[z[:,7]<0,4]))],costs,a

def run(files):
    replay(files)
    logs=clocks(files)
    trials=[]; traces=[]; cost={k:[] for k in METHODS}
    for seed in range(12000,12120):
        case=scenario(seed,logs)
        for k in METHODS:
            scores,c,a=trial(case,k)
            trials.append([seed,*case[:2],k,*scores])
            cost[k].extend(c)
            if seed in (12002,12003):traces.extend([[seed,k,*r] for r in a])
    table('runs','seed shape cluster method stop rpm tv post fast_error active peak effort pre_fast',trials)
    table('telemetry','seed method t rpm volts slow fast load active relative',traces)
    rows=[]
    for label in ['all','regular','clustered']+SHAPES:
        z=np.array([r[4:] for r in trials if label in ('all',r[1],('regular','clustered')[r[2]])]).reshape(-1,len(METHODS),9)
        a=z[~z[:,:,0].any(axis=1)]
        for i,k in enumerate(METHODS):
            x=a[:,i,1:]; delta=x-a[:,0,1:]
            row=[label,k,len(a),int(sum(z[:,i,0])),*x.mean(0),*interval(delta[:,0]),*interval(delta[:,1]),sum(delta[:,0]<0),*np.percentile(cost[k],[50,95])]
            rows.append(row)
            if label=='all':print(k,np.round(row[2:],3))
    table('observers','group method n stops rpm tv post fast_error active peak effort pre_fast rpm_lo rpm_hi tv_lo tv_hi wins median_us p95_us',rows)

if __name__=='__main__':run(data.load())
