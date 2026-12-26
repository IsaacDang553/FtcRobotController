"""Read-only trajectory and causal one-step replays. No robot dependencies."""
from pathlib import Path
import sys
from time import perf_counter_ns
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'v10312'))
from common import data,control,estimate,spin,table,clocks,np,rms,P
from scipy.special import log_ndtr
from scipy.optimize import least_squares
data.OUT=ROOT/'results'
data.OUT.mkdir(exist_ok=True)
Q=300/7

def bin_loss(e):
    # Use symmetry and log-difference of CDFs to avoid cancellation in the tails.
    z=np.abs(e)/20
    a=log_ndtr(Q/40-z)
    b=log_ndtr(-Q/40-z)
    return -a-np.log(-np.expm1(b-a))

def fit(runs,k):
    if k in ('base','quadratic'):
        return spin.fit(runs,k)[0]
    def residual(p):
        e=np.concatenate([spin.err(run,p) for run in runs])
        if k=='bin':
            return np.sign(e)*np.sqrt(2*np.maximum(0,bin_loss(e)-bin_loss(0)))
        return e
    result=least_squares(residual,[450,1,2.5],bounds=([50,0,.1],[1500,5,12]),
                         loss='soft_l1' if k=='robust' else 'linear',f_scale=Q/2,x_scale='jac')
    assert result.success
    return result.x

def fixed_gain(plant=P):
    f=estimate.Filter('split')
    for _ in range(1500):
        f.predict(.065,6.05)
        gain=f.correct(2250.)
    return gain

GAIN=fixed_gain()
def predictions(run,p,kind):
    name,(t,y,d,v,command,dt)=run
    k,dead,tau=p
    f=estimate.Filter('split')
    f.x[0]=y[0]
    rows=[]
    for i,h in enumerate(np.diff(t),1):
        u=d[i]*v[i]
        a=np.exp(-h/tau)
        decay=np.exp(-h/.55)
        F=np.array([[a,1-a,(a-decay)*.55/(tau-.55)],[0,1,0],[0,0,decay]])
        f.x=F@f.x
        f.x[0]+=(1-a)*k*max(0.,u-dead)
        f.C=F@f.C@F.T+np.diag(f.q*h)
        sd=np.sqrt(f.C[0,0]+f.R)
        e=y[i]-f.x[0]
        rows.append([t[i],f.x[0],e,sd])
        if kind=='filter':
            f.correct(y[i])
        else:
            f.x+=GAIN*e
            I=np.eye(3)-np.outer(GAIN,[1,0,0])
            f.C=I@f.C@I.T+f.R*np.outer(GAIN,GAIN)
    return np.array(rows)

def run(files):
    train,test=spin.select(files)
    rows=[]; residuals=[]; paths=[]; folds=[]
    for k in ('base','quadratic','robust','bin'):
        start=perf_counter_ns()
        p=fit(train,k)
        ms=(perf_counter_ns()-start)/1e6
        cv=[]
        for i,r in enumerate(train):
            pf=fit(train[:i]+train[i+1:],k)
            if k=='base':folds.append(pf)
            cv.append(spin.err(r,pf,k))
        errors=[]
        for r in test:
            e=spin.err(r,p,k)
            errors.append(e)
            residuals.append([k,r[0],rms(e),e.mean(),np.corrcoef(e[:-1],e[1:])[0,1],np.max(abs(e)),
                              np.mean(e[r[1][0]<3]),np.mean(e[r[1][0]>=3])])
        rows.append([k,*p[:3],p[3] if len(p)==4 else 0,rms(np.concatenate(cv)),rms(np.concatenate(errors)),ms])
    table('fits','method K V0 tau drag cv_rmse replay_rmse fit_ms',rows)
    table('residuals','method session rmse bias lag1 worst_abs before3 after3',residuals)
    assert abs(rows[0][-2]-48.569)<.001
    replay=[]
    for k in ('filter','fixed'):
        oof=np.concatenate([predictions(r,p,k) for r,p in zip(train,folds)])
        factor=np.quantile(abs(oof[:,2]/oof[:,3]),.95)
        for r in test:
            a=predictions(r,rows[0][1:4],k)
            paths.extend([[k,r[0],*row] for row in a])
            z=abs(a[:,2]/a[:,3])
            replay.append([k,r[0],rms(a[:,2]),np.mean(z<=1.96),factor,np.mean(z<=factor),np.mean(factor*a[:,3])])
    table('innovations','method session rmse ordinary_coverage multiplier adjusted_coverage mean_halfwidth',replay)
    table('replay_rows','method session t predicted measured_minus_prediction sd',paths)
    print('fits',rows)
    print('innovations',replay)
    return rows,replay
