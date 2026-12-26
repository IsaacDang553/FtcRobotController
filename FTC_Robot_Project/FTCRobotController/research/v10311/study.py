from estimate import *
import json

def run(files):
    clocks0=clocks(files)
    replay(files); excitation()
    trials=[]; timing={k:[] for k in METHODS}
    traces=[]
    for seed in range(12):
        clock=clocks0[seed%2]
        for mode in ('fixed','jitter','delayed','nonlinear','continuous'):
            actual=np.tile([.065,0.],(300,1)) if mode=='fixed' else clock
            for k in METHODS:
                scores,t,a=trial(k,actual,seed,mode=='nonlinear',mode in ('delayed','nonlinear'),0 if mode=='continuous' else 300/7)
                trials.append([seed,mode,k,*scores])
                timing[k].extend(t)
                if seed==1 and mode=='delayed' and k in ('PI','observer','smoothed','split'):
                    traces.extend([[k,*r] for r in a])
    table('trials','seed mode policy stopped rmse effort variation effective_error fast_error at_limit',trials)
    table('trace','policy t rpm volts load estimated fast upper',traces)
    rows=[]
    for mode in ('all','fixed','jitter','delayed','nonlinear','continuous'):
        arr=np.array([r[3:] for r in trials if mode=='all' or r[1]==mode]).reshape(-1,len(METHODS),7)
        good=~arr[:,:,0].any(axis=1)
        a=arr[good]
        assert len(a)>0
        for i,k in enumerate(METHODS):
            delta=a[:,i,1]-a[:,0,1]
            means=a[:,i,1:].mean(axis=0)
            rows.append([mode,k,int(arr[:,i,0].sum()),len(a),*means,*np.percentile(timing[k],[50,95]),delta.mean(),*np.percentile(delta,[10,90]),sum(delta<0)])
    objectives=np.array([x[4:8]+[x[10]] for x in rows])
    for r,v in zip(rows,objectives):
        pool=objectives[[s[0]==r[0] for s in rows]]
        r.append(int(not np.any(np.all(pool<=v,axis=1)&np.any(pool<v,axis=1))))
    table('scores','mode policy stops paired rpm effort_v2 variation_v effective_error fast_error at_limit us p95_us delta p10 p90 wins pareto',rows)
    for r in rows[:len(METHODS)]:print(r[1],np.round(r[2:11],2),r[-2:])
    return rows

if __name__=='__main__':run(data.load(*sys.argv[1:]))
