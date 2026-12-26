from base import *
from math import exp
from time import perf_counter_ns

class Filter:
    def __init__(self,kind):
        self.kind=kind
        self.x=np.zeros(3)
        self.C=np.diag([169.,3600.,0.])
        self.q=np.array([400.,225.,0.])
        self.R=169.
        if kind=='slow':self.q[1]=9.
        if kind=='fast':self.q[1]=90000.
        if kind.startswith('split'):self.q[1:]=[9.,90000.]
        if kind.startswith('KF'):
            self.C[1,1]=self.q[1]=0.
            if kind=='KF-lowQ':self.q[0]=25.
            if kind=='KF-highQ':self.q[0]=6400.

    @staticmethod
    def matrix(h):
        a=exp(-h/P.tau)
        b=exp(-h/.55)
        return np.array([[a,1-a,(a-b)*.55/(P.tau-.55)],[0,1,0],[0,0,b]])

    def predict(self,h,u):
        F=self.matrix(h)
        self.x=F@self.x
        self.x[0]+=(1-F[0,0])*P.k*max(0.,u-P.dead)
        self.C=F@self.C@F.T+np.diag(h*self.q)
        return F

    def correct(self,y):
        gain=self.C[:,0]/(self.C[0,0]+self.R)
        self.x+=gain*(y-self.x[0])
        self.C-=np.outer(gain,self.C[0])
        return gain

def replay(files):
    tr,te=spin.select(files)
    rows=[]
    for n,(t,y,d,v,cmd,dt) in te:
        for k in ('KF','KF-lowQ','KF-highQ','slow','observer','fast','split'):
            f=Filter(k); f.x[0]=y[0]
            e=[]; radii=[]; ranks=[]; innovation=[]
            m=3 if k=='split' else 1 if k.startswith('KF') else 2
            state=np.eye(m)
            for i,h in enumerate(np.diff(t),1):
                F=f.predict(h,d[i]*v[i])
                e.append(y[i]-f.x[0])
                innovation.append(e[-1]/np.sqrt(f.C[0,0]+f.R))
                g=f.correct(y[i])
                A=(np.eye(3)-np.outer(g,[1,0,0]))@F
                state=A[:m,:m]@state
                radii.append(max(abs(np.linalg.eigvals(A[:m,:m]))))
                ranks.append(np.linalg.cond(np.array([np.linalg.matrix_power(F,j)[0,:m] for j in range(m)])))
            rows.append([n,k,rms(e),np.mean(np.abs(innovation)<1.96),np.median(ranks),max(radii),np.linalg.norm(state,2)])
    table('replay','session filter rmse coverage cond_median radius_max product_norm',rows)
    return rows

def excitation():
    rows=[]
    for signal in ('constant','narrow','wide'):
        for forget in (2,8,80):
            for sigma in (0,4,16):
                for seed in range(6):
                    rng=np.random.default_rng(seed)
                    h=.065
                    r=2200.; y=r
                    est=control.Recursive(P)
                    info=[]; errors=[]
                    for i in range(300):
                        u=6.05+{'constant':0,'narrow':.04,'wide':.5}[signal]*np.sign(np.cos(i*.23))
                        f=(1-exp(-h/P.tau))*np.array([1.,u-6.05])
                        r=P.predict(r,u,h)+f@[40.,30.]
                        z=twin.Encoder(300/7 if sigma else 0,sigma).read(r,rng.normal())
                        est.P*=exp(h/forget-h/8)
                        est.update(y,z,u,h)
                        y=z
                        info.append(f); errors.append(est.b.copy())
                    vals=np.linalg.eigvalsh(np.array(info).T@info)
                    rows.append([signal,forget,sigma,seed,*vals,*errors[74],*errors[-1]])
    table('excitation','signal memory_s sigma seed eig_min eig_max offset_75 slope_75 offset_300 slope_300',rows)
    return rows

def mpc(x,u,limit,h,H,N):
    targets=np.linspace(0,6.65,N)
    U=np.minimum(targets,limit+6*h*np.arange(H)[:,None])
    eq=P.k*np.maximum(0,U-P.dead)+x[1]
    a=np.exp(-np.arange(1,H+1)[:,None]*h/P.tau)
    traj=a*(x[0]+np.cumsum(eq*(1-exp(-h/P.tau))/a,axis=0))
    cost=np.mean((traj-2250)**2,axis=0)+30*(U[0]-u)**2
    cost[traj.max(axis=0)>=2350]=np.inf
    return U[0,np.argmin(cost)] if np.any(np.isfinite(cost)) else 0.

METHODS=['PI','observer','slow','fast','split','split-damped','split-light','smoothed','timestamp','RLS2','RLS8','RLS80',
         'KF','KF-lowQ','KF-highQ','MPC24','MPC12','MPC48','MPCfine']

def trial(k,clock,seed,alt,delayed,quantum):
    rng=np.random.default_rng(10311+seed)
    scale=rng.uniform(.96,1.04)
    tau=rng.uniform(.92,1.08)
    plant=twin.Plant(P.k*scale,P.dead,P.tau*tau)
    battery=rng.uniform(12,13.5)
    enc=twin.Encoder(quantum,4.)
    f=Filter(k); pi=control.PI(); rls=control.Recursive(P)
    t=r=u=smooth=y0=trim=lastage=older=0.
    log=[]; costs=[]; stop=False
    for h,age in clock:
        t+=h
        if t>16:break
        age=min(age,.95*h) if delayed else 0.
        load=-350. if seed%3==1 and 9<=t<11 else -650. if seed%3==2 and 9<=t<9.55 else 0.
        def advance(r,dt):
            if alt:
                # Independent nonlinear trajectory model from the quadratic fit.
                eq=637.650064*max(0.,u-1.836257)*scale+load
                c=.1912171846/2250
                g=np.sqrt(1+4*c*eq); root=2*eq/(1+g)
                e=exp(-g*dt/(3.219538*tau))
                return max(0,r+(root-r)*(1-e)*(1+c*(root-r)/g)/(1+c*(root-r)*(1-e)/g))
            return max(0,plant.predict(r,u,dt)+load*(1-exp(-dt/plant.tau)))
        sensed=advance(r,h-age)
        r=advance(sensed,age)
        y=enc.read(sensed,rng.normal())
        if y>=2350 or y< -100:
            stop=True
            break
        start=perf_counter_ns()
        smooth+=(y-smooth)*(1-exp(-h/.12))
        upper=control.ceiling(y,smooth,battery,u,h)
        feedback=smooth
        bias=0.
        if k.startswith('RLS'):
            rls.P*=exp(h/int(k[3:])-h/8)
            rls.update(y0,y,u,h)
            bias=rls.b[0]
        elif k not in ('PI','PI-damped'):
            if k=='timestamp':
                f.predict(lastage,older)
                f.predict(h-age,u)
            else:f.predict(h,u)
            f.correct(y)
            bias=sum(f.x[1:])
            if k.startswith('KF'):feedback=f.x[0]
        older=u; lastage=age; y0=y
        if k.startswith('MPC'):
            u=mpc(f.x,u,upper,h,24 if k=='MPCfine' else int(k[3:]),257 if k=='MPCfine' else 65)
        else:
            target=np.clip(-bias/P.k,-.1,.1) if k!='PI' else 0.
            trim+=(target-trim)*(1-exp(-h/.55)) if k=='smoothed' else target-trim
            requested=pi.step(y,feedback,battery,h,trim)
            if k in ('split-damped','split-light','PI-damped') and min(y,smooth)>2100:
                weight=1-exp(-h/(.09 if k=='split-light' else .20))
                requested=u+weight*(requested-u)
            u=min(upper,requested)
            pi.u=u
        costs.append((perf_counter_ns()-start)*.001)
        assert 0<=u<=upper+1e-8
        log.append([t,r,u,load,bias,f.x[2],upper])
    a=np.array(log); z=a[a[:,0]>=7]
    score=rms(z[:,1]-2250) if len(z) and not stop else np.nan
    return [stop,score,np.mean(a[:,2]**2),sum(abs(np.diff(a[:,2]))),rms(z[:,4]-z[:,3]) if len(z) else np.nan,
            rms(z[:,5]-z[:,3]) if len(z) else np.nan,np.mean(a[:,2]>=a[:,6]-1e-7)],costs,a
