"""Generate the virtual laboratory from verified historical data and prior studies."""
import csv,json,math,sys
from pathlib import Path
from itertools import product
import numpy as np
from navigation import clear,shortest,length,compare_routes
from localization import Registration,clock_fit,compare

ROOT=Path(__file__).resolve().parent
R=ROOT.parent
sys.path.insert(0,str(R/'v10312'))
from common import data,drive
from planning import features
from routine import edge
data.OUT=ROOT/'results'
data.OUT.mkdir(exist_ok=True)

def read(path):
    with path.open(encoding='utf8') as f:return list(csv.DictReader(f))

def design(pulses):
    # Separate historical fitting from hypothetical future evidence.
    def sensitivity(c):
        d,w,deg=c
        return features(d,w,np.radians(deg))
    old=[]
    for rows in pulses.values():
        a=drive.active(rows)[0]
        old.append((np.hypot(float(a['cmd_x']),float(a['cmd_y'])),float(a['cmd_turn']),float(a['angle_deg'])))
    prior=np.eye(5)/25.0
    X=np.array([sensitivity(c) for c in old])
    base=prior+X.T@X/6**2
    grid=[c for c in product([.08,.15,.22],[-.14,-.09,-.05,.05,.09,.14],[0,45,90,135])
          if c[0]*(abs(math.cos(math.radians(c[2])))+abs(math.sin(math.radians(c[2]))))+abs(c[1])<=.320001]
    def cost(c):return 5.+10*c[0]+6*abs(c[1])
    def information(c,uncertain):
        z=sensitivity(c)
        sd=6+(3 if uncertain and c[0]<=.08 else 0)+(2 if uncertain and c[2]%90 else 0)
        return np.outer(z,z)/sd**2
    def entropy(F):return .5*np.linalg.slogdet(F)[1]
    records=[]
    for strategy in ('uniform','gain','robust_per_cost'):
        F=base.copy()
        A=X.copy()
        pool=list(grid)
        total=0.
        for step in range(1,9):
            def value(c):
                values=[entropy(F+information(c,i))-entropy(F) for i in (False,True)]
                if strategy=='uniform':return -abs(c[0]-.15)-abs(abs(c[1])-.09)
                return values[0] if strategy=='gain' else min(values)/cost(c)
            c=max(pool,key=value)
            pool.remove(c)
            total+=cost(c)
            F+=information(c,True)
            A=np.vstack([A,sensitivity(c)])
            rank=np.linalg.matrix_rank(A)
            gain=entropy(F)-entropy(base)
            records.append([strategy,step,*c,rank,np.linalg.cond(A) if rank==5 else 'singular',
                            total,gain,gain/total,*np.sqrt(np.diag(np.linalg.inv(F)))])
    data.table('information','design step d w deg rank cond cost gain_nats gain_per_cost sd1 sd2 sd3 sd4 sd5',records)
    return records

def check_pose(pulses):
    # Independent sensor absent. Simulate one synchronized reading per odometry row.
    slope,offset,residual=clock_fit([0,1,2],[.05,1.051,2.052])
    assert abs(slope-1.001)<1e-8 and residual<1e-8
    pin=Registration('Pinpoint')
    cam=Registration('hypothetical_camera',scale=slope,offset=offset)
    imu=Registration('IMU')
    assert compare(pin.map(0,[0,0,math.radians(179)],np.eye(3)),imu.heading_only(0,math.radians(-179),.01))[1]<.01
    assert compare(pin.map(0,[0,0,0],np.eye(3)),imu.heading_only(.50,0,.1))[0]=='unpaired'
    rows=[]
    for j,(name,pulse) in enumerate(pulses.items()):
        rng=np.random.default_rng(21000+j)
        a=np.array([.22,.22,math.radians(.9)])
        b=np.array([.36,.36,math.radians(1.5)])
        for bias in [0,1.5]:
            out=[]
            for r in drive.active(pulse):
                t=float(r['t_s'])
                truth=np.array([float(r['x_in']),float(r['y_in']),math.radians(float(r['yaw_deg']))])
                for _ in range(25):
                    ref=pin.map(t,truth+rng.normal(size=3)*a,np.diag(a*a))
                    test=cam.map((t-offset)/slope,truth+rng.normal(size=3)*b+[bias,0,0],np.diag(b*b))
                    status,n,f=compare(ref,test)
                    out.append([float(status=='disagreement'),n,length(truth,ref.state)**2,length(truth,(f or ref).state)**2])
            mean=np.mean(out,axis=0)
            rows.append([name,bias,len(out),*mean[:2],*np.sqrt(mean[2:])])
    data.table('localization','session camera_bias_in draws flagged_fraction mean_nis anchor_rmse fused_or_anchor_rmse',rows)
    return rows

def build(path=None):
    files=data.load(path)
    pulses={n:r for n,r in files.items() if n.startswith('RobotLab-') and r and r[0]['mode']=='COUPLED_PULSE'}
    assert len(pulses)==4
    info=design(pulses)
    stats=check_pose(pulses)
    cfg=json.loads((R/'v10312/field.json').read_text())
    scene=json.loads((ROOT/'scene.json').read_text())
    ready=[int(r['second']) for r in read(R/'v10312/results/ready.csv')]
    assert len(ready)==100
    assert not clear([0,10],[22,10],scene,0)
    assert not clear([12,7],[16,7],scene,0)
    assert not clear([-20,0],[0,0],scene,0)
    assert clear([0,0],[0,6],scene,1)
    assert shortest([0,10],[22,10],{},scene,0,length) is None
    scores,clips=compare_routes(cfg,scene,edge,ready)
    assert all(0<=r[7]<=1 and 0<=r[8]<=1 for r in scores)
    data.table('routes','policy site path_exists attempted reward elapsed slack parked contact park_error distance hit_and_park',scores)
    records=[]
    for caption,points,index in clips:
        states=[[0,*points[0],0]]
        t=0.
        for i,(a,b) in enumerate(zip(points,points[1:]),1):
            T=edge(a,b)
            for s in np.linspace(0,1,41)[1:]:
                p=s**3*(10-15*s+6*s*s)
                states.append([t+s*T,a[0]+p*(b[0]-a[0]),a[1]+p*(b[1]-a[1]),a[2]+p*math.remainder(b[2]-a[2],360),0])
            t+=T
            if i==index:
                t=max(t,float(np.median(ready)))+cfg['action_s']
                states.append([t,*b,1])
        records.append([caption,'Reference only',states])
    for n,rows in pulses.items():
        states=[[float(r['t_s']),float(r['x_in']),float(r['y_in']),float(r['yaw_deg']),0] for r in rows]
        records.append([n[9:-4]+' / onboard pose','Historical odometry',states])
    paths=read(R/'v10311/results/paths.csv')
    for k in ['S','quintic','trap','LP']:
        for model in ['rolling','interaction']:
            z=[r for r in paths if r['kind']==k and r['model']==model and r['feedback']=='True']
            states=[[float(r['t']),float(r['x']),float(r['y']),math.degrees(float(r['theta'])),0,float(r['rpm']),float(r['bus']),float(r['ref_x']),float(r['ref_y'])] for r in z]
            records.append([k+' / '+model,'V10.3.11 synthetic',states])
    assert all(len(r)>1 and np.all(np.diff([v[0] for v in r])>=0) for _,_,r in records)
    for _,_,states in records:
        for i,s in enumerate(states):states[i]=[round(float(v),5) for v in s]
    plot={'clips':records,'scene':scene,'cfg':cfg,'scores':scores,'ready':float(np.median(ready))}
    content=json.dumps(plot,allow_nan=False,separators=(',',':')).replace('<',r'\u003c')
    (ROOT/'VirtualLab.html').write_text((ROOT/'template.html').read_text(encoding='utf8').replace('DATA_HERE',content),encoding='utf8')
    print('Verified',len(files),'files, clips',len(records))
    print('Design',[(r[0],r[5],*np.round(r[7:10],4)) for r in info[7::8]])
    for bias in (0,1.5):
        print('Camera bias',bias,'mean of 4 session summaries',np.mean([r[3:] for r in stats if r[1]==bias],axis=0))

if __name__=='__main__':build(*sys.argv[1:])
