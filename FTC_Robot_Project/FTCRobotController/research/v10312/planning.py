from common import *
from time import perf_counter
from itertools import product

def features(d,w,theta):
    # Normalized candidate sensitivities, theta in radians
    return np.array([w/.09,np.sign(w),w*d/(.09*.24),np.sign(w)*np.cos(2*theta),abs(w)/.09])

def identify(files):
    fits,coef,folds=coupled.identify(files)
    signals=[]
    for n,r in files.items():
        if n.startswith('RobotLab') and r and r[0]['mode']=='COUPLED_PULSE':
            a=drive.active(r)
            x,y,w=[float(a[0][k]) for k in ('cmd_x','cmd_y','cmd_turn')]
            d=np.hypot(x,y); angle=np.arctan2(y,x)
            g,b,tau,delay=fits['ccw' if w>0 else 'cw']
            t=col(a,'t_s')-float(r[0]['t_s'])
            ramp=-np.expm1(-np.maximum(t-delay,0)/tau)
            signals.append((n,d,w,angle,ramp,g,b,col(a,'omega_dps')))
    X=np.array([features(*s[1:4]) for s in signals])
    def diagnostics(X):
        sv=np.linalg.svd(X,compute_uv=False)
        return [np.linalg.matrix_rank(X),np.inf if np.linalg.matrix_rank(X)<5 else sv[0]/sv[-1],*sv,*([0]*(5-len(sv)))]
    candidates=[(d,w,deg) for d,w,deg in product([.08,.15,.22],[-.14,-.09,-.05,.05,.09,.14],[0,45,90,135])
                if d*(abs(np.cos(np.radians(deg)))+abs(np.sin(np.radians(deg))))+abs(w)<=.320001]
    rows=[['archive',0,0,0,*diagnostics(X)]]
    for i in range(8):
        def aug(c):return np.vstack((X,features(c[0],c[1],np.radians(c[2]))))
        best=max(candidates,key=lambda c:np.linalg.slogdet(aug(c).T@aug(c)+1e-4*np.eye(5))[1])
        X=aug(best); candidates.remove(best)
        rows.append([i+1,*best,*diagnostics(X)])
    table('design','step translation turn angle rank condition s1 s2 s3 s4 s5',rows)
    scores=[]
    for i,(name,d,w,theta,r,g,b,y) in enumerate(signals):
        train=signals[:i]+signals[i+1:]
        def residual(s):
            _,_,u,ang,q,gain,_,obs=s
            return np.mean(obs-q*gain*u)*np.sign(u)
        x=np.array([[1,np.cos(2*s[3])] for s in train])
        beta=np.linalg.lstsq(x,[residual(s) for s in train],rcond=None)[0]
        pred={'independent':r*g*np.sign(w)*max(0,abs(w)-b),
              'rolling':r*g*w,
              'smooth':r*g*np.sign(w)*max(0,abs(w)-b*np.exp(-d/.10)),
              'directional':r*(g*w+np.sign(w)*(beta@[1,np.cos(2*theta)]))}
        for k,p in pred.items():scores.append([name,k,rms(y-p),np.mean(y-p),np.percentile(abs(y-p),95)])
    table('mechanisms','file model yaw_rmse bias p95_abs',scores)
    for k in pred:print(k,rms([s[2] for s in scores if s[1]==k]))
    return fits,coef

WEIGHTS={'fast':[5,1,1,1,.2,.2,1,.2,.2],
         'precision':[.5,5,3,2,.2,.2,.5,.2,.2],
         'reserve':[.5,1,1,1,.25,.25,4,4,1]}
def run(files):
    fits,coef=identify(files)
    logs=clocks(files)
    plans={}
    for k in ('trap','S','quintic','LP'):
        t,v,a,j=route.plan(k,fits)
        for scale in (1,1.15,1.30):
            plans[k+'_'+str(scale)]=(t*scale,v/scale,a/scale**2,j/scale**3)
    choices=[]; results=[]; trials=[]
    for phase,seeds in [('development',range(13100,13112)),('validation',range(14100,14124))]:
        group=[]
        for name,q in plans.items():
            rows=[]
            start=perf_counter()
            for seed in seeds:
                for kind in ('rolling','interaction'):
                    rng=np.random.default_rng(seed)
                    s=route.Scenario(rng.uniform(12.5,13.4),rng.uniform(.2,.85),rng.uniform(.91,1.09),rng.uniform(.85,1.15),kind)
                    scores,trace=route.simulate(fits,coef,s,q,True,logs[seed%2],seed)
                    a=np.array(trace)
                    # Time-weighted command metrics during the move only.
                    m=a[:,0]<=q[0][-1]
                    dt=np.diff(np.r_[0,a[m,0]])
                    req=a[m,7]
                    x=[scores[0],abs(scores[1]),scores[2],np.average(req>.32,weights=dt),
                       np.average(np.maximum(0,.32-req),weights=dt),scores[4],scores[6],scores[5]]
                    trials.append([phase,name,seed,kind,*x]); rows.append(x)
            a=np.array(rows)
            row=[phase,name,q[0][-1],q[2],q[3],*a.mean(0),*np.percentile(a[:,0],[10,90]),np.percentile(a[:,1],90),
                 np.min(a[:,5]),np.max(a[:,6]),(perf_counter()-start)*1000/len(a)]
            group.append(row)
        # Cost scales are fixed in physical units. Infinite trapezoid jerk gets a finite ranking penalty.
        C=np.array([[r[2]/2,r[14],r[15]/4,r[7]/2,r[3]/20,min(2,r[4]/80),r[8],1-r[9]/.32,r[17]/4.2] for r in group])
        for r,c in zip(group,C):
            r.append(int(not np.any(np.all(C<=c,axis=1)&np.any(C<c,axis=1))))
        if phase=='development':
            for label,w in WEIGHTS.items():
                best=group[np.argmin(C@w)]
                choices.append([label,best[1]])
        results.extend(group)
    table('objectives','priority plan',choices)
    table('plans','phase plan duration accel jerk endpoint heading path saturation reserve bus wheel fly p10_endpoint p90_endpoint p90_heading min_bus max_wheel ms pareto',results)
    table('arcs','phase plan seed model endpoint heading path saturation reserve bus wheel fly',trials)
    print('frozen selections',choices)
if __name__=='__main__':run(data.load())
