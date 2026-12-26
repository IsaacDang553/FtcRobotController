"""Spin-up identification. Two V10.3.9 sessions never enter optimization."""
import re
import numpy as np
from scipy.optimize import least_squares
from data import col,rms,table

HIST = (420.714,1.063,2.674)
RETRO = (411.011,.973,2.582)
Q = 300/7


def select(files,inclusive=False):
    groups = [[],[]]
    ledger = []
    for name,rows in files.items():
        if not re.fullmatch(r'FlywheelLab-Cal103[789]-\d+\.csv',name):
            continue
        first = next((i for i,r in enumerate(rows) if float(r['transfer_power'])>0),None)
        pre = rows[:-1] if first is None else rows[:first+int(inclusive)]
        pre = [r for r in pre if float(r['t_s'])<=8]
        a = np.array([col(pre,k) for k in ('t_s','rpm','prior_flywheel_duty','volts','flywheel_duty','dt_s')])
        t,y,d,v,new,dt = a
        assert np.isfinite(a).all() and np.all(np.diff(t)>0)
        test = '1039-' in name
        ok = len(pre)>=20 and max(y)>=2100
        ledger.append([name,'excluded' if not ok else 'holdout' if test else 'train',len(t),t[-1],max(y)])
        if ok:groups[int(test)].append((name,a))
    table('sessions_inclusive' if inclusive else 'sessions','file subset rows last_s max_rpm',ledger)
    assert list(map(len,groups))==[7,2]
    return groups


def model(run,p,kind='base'):
    t,y,d,v,new,dt = run[1]
    h = np.diff(t) if kind!='dt' else dt[1:]
    u = d[1:]*v[1:]
    if kind=='previousV':u = d[1:]*v[:-1]
    if kind=='midpoint':u = d[1:]*(v[:-1]+v[1:])/2
    if kind=='newDuty':u = new[1:]*v[1:]
    k,v0,tau = p[:3]
    eq = k*np.maximum(0,u-v0)
    if kind=='quadratic':
        # tau*r' = eq - r - a*r^2; propagate via exact Riccati flow.
        a = p[3]/2250
        root = np.sqrt(1+4*a*eq)
        pos = 2*eq/(1+root)
        decay = np.exp(-h*root/tau)
        result = [y[0]]
        for r,g,e in zip(pos,root,decay):
            delta = result[-1]-r
            result.append(r+delta*e/(1+(a/g)*delta*(1-e)))
        return np.array(result)
    z = np.exp(-np.cumsum(h)/tau)
    return np.r_[y[0],z*(y[0]+np.cumsum(eq*(-np.expm1(-h/tau))/z))]


def err(r,p,kind='base'):
    return model(r,p,kind)-r[1][1]


def fit(runs,kind='base',weights=None):
    def unpack(x):
        return [x[0],0,x[1]] if kind=='noIntercept' else x
    def residual(x):
        blocks = []
        for i,r in enumerate(runs):
            e = err(r,unpack(x),kind)
            if kind=='bins':e = np.sign(e)*np.maximum(0,abs(e)-Q/2)
            blocks.append(e if weights is None else np.sqrt(weights[i])*e)
        return np.concatenate(blocks)
    start,lo,hi = [450,1,2.5],[50,0,.1],[1500,5,12]
    if kind=='noIntercept':start,lo,hi=[450,2.5],[50,.1],[1500,12]
    if kind=='quadratic':start.append(.05);lo.append(0);hi.append(3)
    res=least_squares(residual,start,bounds=(lo,hi),x_scale='jac',ftol=1e-12,xtol=1e-12)
    if not res.success:raise RuntimeError(res.message)
    return np.array(unpack(res.x)),res.jac


def evaluate(train,test):
    p,j = fit(train)
    print('fit',p,'counts',*[sum(len(r[1][0]) for r in g) for g in (train,test)])
    methods = ['historical','retrospective','base','dt','previousV','midpoint','newDuty','bins','noIntercept','quadratic']
    results,folds = [],[]
    for kind in methods:
        fixed = {'historical':HIST,'retrospective':RETRO}.get(kind)
        pars = fixed or fit(train,kind)[0]
        cv = []
        for i,r in enumerate(train):
            fold = fixed or fit(train[:i]+train[i+1:],kind)[0]
            cv.append(err(r,fold,kind))
            folds.append([kind,r[0],rms(cv[-1]),*fold[:3]])
        e = [err(r,pars,kind) for r in test]
        results.append([kind,*pars[:3],pars[3] if len(pars)>3 else '',rms(np.concatenate([err(r,pars,kind) for r in train])),
                        rms(np.concatenate(cv)),*[rms(x) for x in e],rms(np.concatenate(e)),rms(np.concatenate([x[1:] for x in e]))])
        print(kind,np.round(results[-1][5:],4))
    table('models','method K V0 tau quadratic train pooled_LOSO test1 test2 test_all test_skip_initial',results)
    table('folds','method withheld rmse K V0 tau',folds)
    return p,j,results


def uncertainty(train,p,j):
    # Whole-session bootstrap. No holdout observations in these draws.
    rng=np.random.default_rng(1039)
    weights=rng.multinomial(len(train),np.full(len(train),1/len(train)),size=300)
    draws=np.array([fit(train,weights=w)[0] for w in weights])
    draws=np.column_stack((draws,draws[:,1]+2250/draws[:,0]))
    table('bootstrap','K V0 tau equilibrium_V',draws)
    print('bootstrap percentiles',np.percentile(draws,[2.5,50,97.5],axis=0))
    print('K V0 corr',np.corrcoef(draws.T)[0,1],'log-J condition',np.linalg.cond(j*p))
    return draws
