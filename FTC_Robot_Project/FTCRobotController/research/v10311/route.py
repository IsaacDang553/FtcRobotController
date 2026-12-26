from base import *
from coupled import identify
from scipy.optimize import linprog
from time import perf_counter
from dataclasses import dataclass

L=12.
CURVE=3. # degrees per inch along body-forward path
LIMIT=.32
def plan(kind,fits):
    if kind=='trap':
        t=np.linspace(0,1.7,1701)
        v=np.minimum(10,20*np.minimum(t,1.7-t))
        return t,v,20,np.inf
    if kind!='LP':
        t,x,v,a,j=motion.profile(L,10,20,80,kind)
        return t,v,max(abs(a)),max(abs(j))
    # Largest area under a feasible speed curve at each integer duration.
    dt=.04
    g,b,*_=fits['forward']
    w=fits['ccw'][0]
    cap=min(10,(LIMIT*11.8/13-b)/(1/g+CURVE/w))
    for n in range(43,100):
        D=np.diff(np.eye(n),axis=0)/dt
        J=np.diff(D,axis=0)/dt
        A=np.vstack((D,-D,J,-J))
        B=np.r_[np.full(2*len(D),20),np.full(2*len(J),80)]
        sol=linprog(-np.ones(n),A_ub=A,b_ub=B,bounds=[(0,0)]*2+[(0,cap)]*(n-4)+[(0,0)]*2)
        assert sol.success
        if -sol.fun*dt>=L:
            v=sol.x*L/(-sol.fun*dt)
            assert max(A@v-B)<1e-6
            return np.arange(n)*dt,v,max(abs(D@v)),max(abs(J@v))
    raise RuntimeError('no feasible plan')

def target(x):
    k=np.radians(CURVE)
    return np.array([np.sin(k*x)/k,(1-np.cos(k*x))/k,k*x])

@dataclass
class Scenario:
    voltage:float
    sag:float
    gain:float
    turn:float
    model:str
    pos_sd:float=.025
    yaw_sd:float=.003
    tick:float=.01

class Joint:
    def __init__(self,fits,coef,s):
        self.fits=fits; self.coef=coef; self.s=s
        self.pose=twin.Pose()
        self.vel=np.zeros(3); self.q=[(-1,np.zeros(3))]
        self.wheel=twin.Wheel(twin.Plant(P.k*s.gain,P.dead,P.tau))
        self.pi=control.PI()
        self.filt=self.time=0.
        self.bus=s.voltage

    def step(self,command,h,noise):
        raw=twin.Encoder().read(self.wheel.rpm,noise)
        if raw>=2350 or raw< -100:raise RuntimeError('simulated RPM guard')
        self.filt+=(raw-self.filt)*(1-np.exp(-h/.12))
        u=self.pi.step(raw,self.filt,self.bus,h)
        w=twin.mix(*command)
        peak=max(abs(w))
        w*=min(1,LIMIT/max(peak,1e-8))
        duty=u/self.bus
        self.bus=self.s.voltage-self.s.sag*(duty+np.mean(abs(w)))
        self.wheel.step(duty*self.bus,h)
        self.q.append((self.time,twin.unmix(w)*self.bus/13))
        for i,key in enumerate(('forward','left','ccw')):
            g,b,tau,delay=self.fits[key]
            c=next(c for ts,c in reversed(self.q) if ts<=self.time-delay)
            d=np.linalg.norm(c[:2])
            if self.s.model=='rolling' and i==2:b*=max(0,1-d/.14)
            ref=g*np.sign(c[i])*max(0,abs(c[i])-b)
            if self.s.model=='interaction':ref+=self.coef[i]*d*c[2]
            ref*=self.s.turn if i==2 else self.s.gain
            self.vel[i]+=(ref-self.vel[i])*(-np.expm1(-h/tau))
        self.pose.advance(*self.vel[:2],np.radians(self.vel[2]),h)
        self.time+=h
        return np.array([self.pose.x,self.pose.y,self.pose.heading]),peak,self.bus,self.wheel.rpm,max(abs(w))*self.bus

def simulate(fits,coef,scenario,plan,feedback,clock,seed):
    bot=Joint(fits,coef,scenario)
    rng=np.random.default_rng(seed)
    t,v,_,_=plan
    x=np.r_[0,np.cumsum(np.diff(t)*(v[:-1]+v[1:])/2)]
    assert abs(x[-1]-L)<.001
    pose=np.zeros(3)
    out=[]
    for h,_ in clock:
        now=bot.time-8
        e=rng.normal(size=4)
        speed=np.interp(now,t,v,left=0,right=0)
        desired=target(np.interp(now,t,x))
        angle=speed*CURVE
        if feedback and 0<=now<t[-1]:
            meas=pose+e[:3]*[scenario.pos_sd,scenario.pos_sd,scenario.yaw_sd]
            meas[:2]=np.round(meas[:2]/scenario.tick)*scenario.tick
            dx,dy,da=desired-meas
            speed=np.clip(speed+1.2*(dx*np.cos(meas[2])+dy*np.sin(meas[2])),0,10)
            angle=np.clip(angle+1.5*np.degrees(da),0,40)
        g,b,*_=fits['forward']
        cmd=np.array([speed/g+b if speed>1e-6 else 0,0,angle/fits['ccw'][0]])*13/bot.bus
        pose,peak,bus,rpm,wv=bot.step(cmd,h,e[3])
        if now>=0:
            out.append([now+h,*pose,*target(np.interp(now+h,t,x)),peak,bus,rpm,wv])
        if now>t[-1]+.8:break
    z=np.array(out)
    err=z[:,1:4]-z[:,4:7]
    return [np.linalg.norm(err[-1,:2]),np.degrees(err[-1,2]),rms(np.linalg.norm(err[:,:2],axis=1)),
            np.mean(z[:,7]>LIMIT),min(z[:,8]),rms(z[:,9]-2250),max(z[:,10])],out

def run(files):
    fits,coef,folds=identify(files)
    clock=clocks(files)
    rows=[]; summary=[]; paths=[]
    for kind in ('trap','S','quintic','LP'):
        start=perf_counter()
        q=plan(kind,fits)
        ms=(perf_counter()-start)*1000
        for feedback in (False,True):
            group=[]
            for seed in range(32):
                rng=np.random.default_rng(3100+seed//2)
                s=Scenario(rng.uniform(12.5,13.4),rng.uniform(.2,.85),rng.uniform(.91,1.09),
                           rng.uniform(.85,1.15),('rolling','interaction')[seed%2])
                scores,trace=simulate(fits,coef,s,q,feedback,clock[(seed//2)%2],seed//2)
                group.append(scores)
                rows.append([kind,feedback,seed,s.model,*scores])
                if seed<2:paths.extend([[kind,feedback,s.model,*line] for line in trace])
            a=np.array(group)
            summary.append([kind,feedback,q[0][-1],q[2],q[3],ms,*np.mean(a[:,[0,2,3,5]],axis=0),np.percentile(a[:,0],90),rms(a[:,1]),a[:,4].min(),a[:,6].max()])
            print(kind,feedback,np.round(summary[-1][2:],3))
    table('routes','kind feedback time_s accel jerk plan_ms mean_endpoint tracking_rms saturated fly_rms p90_endpoint heading_rms min_bus peak_wheel_v',summary)
    table('route_trials','kind feedback seed model endpoint_in heading_deg tracking_in clipped_fraction bus_min fly_rmse peak_wheel_v',rows)
    table('paths','kind feedback model t x y theta ref_x ref_y ref_theta request bus rpm wheel_v',paths)
    return summary

if __name__=='__main__':run(data.load())
