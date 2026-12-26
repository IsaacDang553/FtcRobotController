"""One offline rebuild. No network access, hardware, Gradle, or deployment."""
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import identification as ids
from identification import data,np
import comparison as bench

def verify(files):
    rng=np.random.default_rng(7)
    assert np.isfinite(ids.bin_loss(np.array([-5000,0,5000]))).all()
    assert np.allclose(ids.bin_loss([-200,0,200]),ids.bin_loss([200,0,-200]))
    for alt in (False,True):
        for _ in range(50):
            h=rng.uniform(.03,.13)
            c=(1.,1.,0.)
            x=rng.uniform(1400,2350)
            p=lambda r,t:bench.plant(r,5.8,t,-120,c,alt)
            assert np.isclose(p(x,h),p(p(x,.4*h),.6*h))
    # Recheck dry PI replay against recorded command, independently of simulated policies.
    _,test=ids.spin.select(files)
    for _,(_,rpm,_,v,recorded,dt) in test:
        pi=ids.control.PI()
        avg=0.
        for y,b,u,h in zip(rpm,v,recorded,dt):
            avg+=(max(0,y)-avg)*(1-np.exp(-h/.12))
            assert abs(pi.step(y,avg,b,h)/b-u)<1e-8
    case=bench.scenario(31500,ids.clocks(files))
    for method in bench.POLICIES:
        a,_=bench.trial(case,False,method)
        b,_=bench.trial(case,False,method)
        assert np.allclose(a,b,equal_nan=True)
    print('Equation, command replay and deterministic trial checks passed.')

def figure(fits,replay,summary,paired):
    plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,
                        'grid.alpha':.18,'axes.axisbelow':True,'axes.titleweight':'bold'})
    fig,((a,b),(c,d))=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    fig.suptitle('V10.3.15    /    Historical replay and synthetic policy confirmation',weight='bold',color='#173951',fontsize=16)
    palette=['#177a72','#b25027']
    for i,label in enumerate(['Session CV','V10.3.9 replay']):
        a.bar(np.arange(4)+(i-.5)*.35,[r[5+i] for r in fits],.35,color=palette[i],label=label)
    a.set_xticks(range(4),[r[0] for r in fits])
    a.set(title='Spin-up trajectory error',ylabel='RPM RMSE',ylim=(0,63))
    a.legend(ncol=2)
    for i,label in enumerate(['Nominal','Fold calibrated']):
        b.scatter([r[3+2*i]*100 for r in replay],range(4),color=palette[i],label=label)
    b.axvline(95,color='gray',ls='--')
    b.set_yticks(range(4),['Split 1','Split 2','Fixed 1','Fixed 2'])
    b.set(title='One-step replay  /  95% target',xlabel='Empirical coverage (%)',ylim=(-1.7,3.5))
    b.legend(ncol=2,loc='lower left')
    for i,ax in enumerate((c,d)):
        for j,row in enumerate(r for r in paired if r[1]=='PI'):
            center,low,high=row[2+3*i:5+3*i]
            ax.plot([low,high],[j,j],lw=3,color=palette[0 if high<0 else 1])
            ax.scatter(center,j,color='#173951',s=22)
        ax.axvline(0,color='gray',ls='--')
        ax.set_yticks(range(len(summary)),bench.POLICIES)
        ax.invert_yaxis()
        ax.set(title=('Tracking','Voltage variation')[i]+'  /  paired 95% intervals',xlabel='Difference from PI ('+('RPM','V')[i]+')')
    fig.savefig(data.OUT/'overview.png',dpi=140)
    plt.close(fig)

if __name__=='__main__':
    files=data.load(*sys.argv[1:])
    verify(files)
    fits,replay=ids.run(files)
    summary,paired=bench.evaluate(files)
    assert len(paired)==18 and all(r[2]>0 for r in summary)
    figure(fits,replay,summary,paired)
    print('Research checks complete.')
