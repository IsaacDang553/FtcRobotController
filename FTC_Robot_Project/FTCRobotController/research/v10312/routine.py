"""Abstract graph and decision simulation only. No motion or actuator interfaces."""
from common import *
from functools import lru_cache
from time import perf_counter
import json,math

def readiness(files,cfg):
    logs=clocks(files); times=[]
    for seed in range(15000,15100):
        rng=np.random.default_rng(seed)
        p=twin.Plant(P.k*rng.uniform(.95,1.05),P.dead,P.tau*rng.uniform(.9,1.1))
        wheel=twin.Wheel(p); pi=control.PI()
        t=f=held=0.
        for h,_ in logs[seed%2]:
            t+=h
            y=twin.Encoder().read(wheel.rpm,rng.normal())
            if y>=2350 or y< -100:break
            f+=(y-f)*(1-math.exp(-h/.12))
            u=pi.step(y,f,rng.uniform(12.1,13.2),h)
            wheel.step(u,h)
            held=held+h if abs(f-2250)<=cfg['ready_band_rpm'] else 0
            if held>=cfg['dwell_s']:break
        times.append(math.ceil(t) if held>=cfg['dwell_s'] else cfg['budget_s']+1)
    return times

def edge(a,b):
    length=math.dist(a[:2],b[:2])
    angle=abs((a[2]-b[2]+180)%360-180)
    def duration(x,v,a,j):return max(1.875*x/v,math.sqrt(10*x/(math.sqrt(3)*a)),(60*x/j)**(1/3))
    return max(duration(length,10,20,80),duration(angle,40,80,320))+.45

def solve(cfg,ready,p_scale,travel):
    sites=list(cfg['sites'])
    poses={s:v['pose'] for s,v in cfg['sites'].items()}|{'start':cfg['start'],'park':cfg['park']}
    p={s:min(1,cfg['sites'][s]['p']*p_scale) for s in sites}
    B=cfg['budget_s']; pr=cfg['park_reward']; ar=cfg['action_reward']
    assert 0<B<=20 and cfg['action_s']>=1
    values,counts=np.unique(ready,return_counts=True)
    dist=list(zip(values.tolist(),counts/len(ready)))
    edges={(i,j):[math.ceil(edge(a,b)*s*travel) for s in (1,1.23)] for i,a in poses.items() for j,b in poses.items() if i!=j}
    speed=[.75,.25]
    def park(i,t):return pr*sum(w for w,d in zip(speed,edges[i,'park']) if t+d<=B)
    def choices(i,mask):
        return [(s,mask|(1<<k)) for k,s in enumerate(sites) if not mask&(1<<k)]
    @lru_cache(None)
    def dp(i,mask,t):
        best=(park(i,t),'park')
        for s,m in choices(i,mask):
            score=0.
            for d,weight in zip(edges[i,s],speed):
                for r,freq in (dist if not mask else [(0,1.)]):
                    end=max(t+d,r)+cfg['action_s']
                    if end<=B:score+=weight*freq*(ar*p[s]+dp(s,m,end)[0])
            if score>best[0]:best=(score,s)
        return best
    start=perf_counter(); expected,first=dp('start',0,0)
    ms=(perf_counter()-start)*1000
    def play(seed,policy):
        rng=np.random.default_rng(seed)
        r=rng.choice(ready)
        slow=rng.random(len(sites)+1)>.75
        success={s:rng.random()<p[s] for s in sites}
        t=mask=points=attempts=0; i='start'
        path=[i]
        for k in range(len(sites)+1):
            if policy=='DP':j=dp(i,mask,t)[1]
            elif policy=='direct':j='park'
            else:
                valid=[s for s,m in choices(i,mask) if max(t+edges[i,s][0],0 if mask else int(np.median(ready)))+cfg['action_s']+edges[s,'park'][0]<=B]
                j=max(valid,key=lambda s:p[s]) if valid else 'park'
            t+=edges[i,j][int(slow[k])]
            path.append(j)
            if j=='park':return [points+pr*(t<=B),int(t<=B),attempts,t],path
            t=max(t,r)+cfg['action_s']
            if t>B:return [points,0,attempts,t],path
            attempts+=1; points+=ar*success[j]
            mask|=1<<sites.index(j)
            i=j
    rows=[]; examples=[]
    for policy in ('direct','greedy','DP'):
        out=[]
        for seed in range(16000,17000):
            z,path=play(seed,policy);out.append(z)
            if seed<16003:examples.append([policy,seed,' > '.join(path),*z])
        a=np.array(out)
        rows.append([policy,*a.mean(0),*interval(a[:,0]),first if policy=='DP' else '-',expected if policy=='DP' else '',ms if policy=='DP' else ''])
    return rows,examples

def run(files):
    cfg=json.loads((ROOT/'field.json').read_text())
    ready=readiness(files,cfg)
    print('ready',np.unique(ready,return_counts=True))
    rows=[]; examples=[]
    for label,p,scale in [('nominal',1.,1.),('lower_success',.5,1.),('slower',1.,1.25)]:
        a,b=solve(cfg,ready,p,scale)
        print(label,a)
        rows.extend([[label,*r] for r in a])
        examples.extend([[label,*r] for r in b])
    table('policies','world method reward parked attempts elapsed low high first predicted solve_ms',rows)
    table('examples','world method seed route reward parked attempts elapsed',examples)
    table('ready','seed second',enumerate(ready,15000))

if __name__=='__main__':run(data.load())
