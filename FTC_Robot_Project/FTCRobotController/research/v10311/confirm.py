from estimate import *
POLICIES=('PI','PI-damped','observer','split-damped','split-light','MPC12')
def run(files):
    samples=[]
    clock=clocks(files)
    for seed in range(100,148):
        for alt in (False,True):
            for k in POLICIES:
                r,_,_=trial(k,clock[seed%2],seed,alt,True,300/7)
                samples.append([seed,alt,k,*r])
    table('paired','seed nonlinear method stopped rmse effort variation effective_error fast_error saturation',samples)
    a=np.array([r[3:] for r in samples]).reshape(-1,2,len(POLICIES),7)
    print('confirm stops',a[:,:,:,0].sum(axis=(0,1)))
    assert not a[:,:,:,0].any()
    rng=np.random.default_rng(311)
    ids=rng.integers(0,len(a),(3000,len(a)))
    rows=[]
    for i,k in enumerate(POLICIES):
        x=a[:,:,i,1:]
        delta=x-a[:,:,0,1:]
        paired=delta[ids].mean(axis=(1,2))
        row=[k,*x.mean(axis=(0,1)),*x[:,:,0].mean(axis=0),*np.percentile(paired[:,0],[2.5,97.5]),
             *np.percentile(paired[:,2],[2.5,97.5]),np.sum(delta[:,:,0]<0)]
        rows.append(row)
        print(k,np.round(row[1:],3))
    table('confirm','method rpm effort variation effective_error fast_error saturation linear nonlinear low_delta high_delta low_tv high_tv wins',rows)
    return rows
if __name__=='__main__':run(data.load())
