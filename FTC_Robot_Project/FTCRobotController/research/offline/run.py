"""Rebuild the offline notebook from its immutable input."""
import sys
import numpy as np
import spin,control,drive,motion
from data import load,table,rms,col
from twin import Plant


def audit(files,p,test):
    table('inventory','file rows',[(n,len(r)) for n,r in files.items()])
    tr,te=spin.select(files,True)
    full=(420.71446446,1.06319777,2.67401069)
    hist=[]
    for n,r in files.items():
        if n.startswith('FlywheelID-') and r and r[-1]['status']=='Duration reached':
            a=[s for s in r if float(s['duty_applied'])>0]
            hist.append((n,np.array([col(a,k) for k in ('t_s','rpm','duty_applied','volts','duty_applied','t_s')])))
    scores=[]
    for name,q in [('rounded',spin.HIST),('source',full),('retro',spin.RETRO),('local',p)]:
        scores.append([name,*q,rms(np.concatenate([spin.err(r,q) for r in test])),
                       rms(np.concatenate([spin.err(r,q) for r in te])),np.mean([rms(spin.err(r,q)) for r in hist])])
    q=spin.fit(tr)[0]
    scores.append(['inclusive_refit',*q,'',rms(np.concatenate([spin.err(r,q) for r in te])),''])
    table('sensitivity','model K V0 tau strict inclusive historical_session_mean',scores)
    print('ID sessions',len(hist),'sensitivity',scores)
    trace=[]
    for n,_ in test:
        rows=files[n][:-1]
        ob=control.Observer(Plant(*p),float(rows[0]['rpm']))
        for prev,r in zip(rows,rows[1:]):
            t=float(r['t_s'])
            y=float(r['rpm'])
            pred,sd=ob.update(y,float(r['prior_flywheel_duty'])*float(r['volts']),t-float(prev['t_s']))
            trace.append([n,t,y,pred,y-pred,sd,ob.x[1],r['transfer_power']])
    table('innovations','file time_s observed predicted innovation sd bias transfer',trace)
    return trace


def main():
    files=load(*sys.argv[1:])
    train,test=spin.select(files)
    p,j,models=spin.evaluate(train,test)
    draws=spin.uncertainty(train,p,j)
    trace=audit(files,p,test)
    pred=control.replay(test,p)
    samples,stats=control.compare(p)
    fits,ramp,summary,end=drive.evaluate(files)
    paths=motion.run(fits)
    assert np.isclose(models[2][-2],48.569,atol=.001)
    assert np.isclose(models[0][-2],115.544,atol=.001)
    assert len(pred)==220 and len(files)==396
    import charts
    charts.render(test,p,draws,trace,samples,stats,ramp,summary,end,paths)
    print('Checks passed')


if __name__=='__main__':
    main()
