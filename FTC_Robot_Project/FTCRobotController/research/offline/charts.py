import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from data import OUT
import spin
from motion import profile

def render(test,p,draws,trace,samples,stats,ramp,summary,end,paths):
    plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,
                         'grid.alpha':.18,'axes.titleweight':'bold','axes.axisbelow':True,
                         'axes.prop_cycle':plt.cycler(color=['#126e72','#d56831','#355399','#804086','#606527'])})
    def page(title):
        fig,axs=plt.subplots(2,2,figsize=(12,7.6),layout='constrained')
        fig.suptitle(title,fontsize=17,weight='bold',color='#163350')
        return fig,axs.flat
    def save(fig,name):
        fig.savefig(OUT/(name+'.png'),dpi=140)
        plt.close(fig)
    fig,ax=page('01   /   Flywheel identification     •     V10.3.9 held out')
    for a,(name,r) in zip(ax[:2],test):
        a.scatter(r[0],r[1],s=9,label='Raw RPM')
        for label,q in [('Historical',spin.HIST),('Local',p)]:
            a.plot(r[0],spin.model((name,r),q),label=label)
        a.set(title=name[-14:-4],xlabel='Elapsed seconds',ylabel='RPM')
        a.legend()
        z=np.array([row[1:7] for row in trace if row[0]==name])
        ax[3].plot(z[:,0],z[:,4],label=name[-14:-4],lw=1)
    ax[2].scatter(draws[:,0],draws[:,1],s=15,alpha=.45)
    ax[2].set(title='Session bootstrap  /  300 draws',xlabel='Gain (RPM/V)',ylabel='Offset (V)')
    ax[3].set(title='Full sessions  /  one-step innovations',xlabel='Elapsed seconds',ylabel='Raw − prediction (RPM)')
    ax[3].legend()
    save(fig,'identification')
    fig,ax=page('02   /   Synthetic controller comparison     •     144 paired cases')
    for k,a in samples.items():
        ax[0].plot(a[:,0],a[:,1],label=k)
        ax[1].plot(a[:,0],a[:,4])
    for b in ax[:2]:b.set(xlim=(9.5,14.9),xlabel='Seconds')
    ax[0].set(title='300 RPM impulse  /  nominal plant',ylabel='True simulated RPM')
    ax[0].legend(fontsize=8)
    ax[1].set(title='Same case  /  simulated command',ylabel='Volts')
    for i,r in enumerate(stats):
        ax[2].plot([r[7],r[8]],[i,i],lw=4,color='#93bfbb')
        ax[2].scatter(r[3],i,color='#163350')
        ax[3].barh(i,r[9],color='#126e72')
    for b in ax[2:]:
        b.set_yticks(range(len(stats)),[r[0] for r in stats])
        b.invert_yaxis()
    ax[2].set(title='Tracking  /  mean and 10–90% range',xlabel='RMSE from 7 s (RPM)')
    ax[3].set(title='Desktop Python  /  median per step',xlabel='Microseconds')
    save(fig,'control')
    fig,ax=page('03   /   Historical motion and hypothetical paths')
    deg,u,v=ramp
    sc=ax[0].scatter(deg,u,c=v,cmap='viridis',s=35)
    fig.colorbar(sc,ax=ax[0],label='Battery (V)')
    ax[0].set(title='Observed breakaway proxy',xlabel='Direction (degrees)',ylabel='Peak wheel duty')
    for d in (0,90):
        z=np.array([r[2:4] for r in end if r[1]==d])
        ax[1].scatter(*z.T,label=str(d)+'°')
    ax[1].set(title='Logged 12-inch endpoint errors',xlabel='Along (in)',ylabel='Cross (in)')
    for k in ['S','quintic']:
        t,x,v,a,j=profile(12,10,20,80,k)
        ax[2].plot(t,v,label=k)
    ax[2].set(title='Ideal 12-inch move',xlabel='Seconds',ylabel='Speed (in/s)')
    for k,path in paths.items():
        if k[0]=='S':ax[3].plot(*path[:,1:3].T,label=k[1])
    ax[3].scatter(12,8,marker='x',label='Goal')
    ax[3].set(title='Simulated route  /  nominal 13 V',xlabel='Forward (in)',ylabel='Left (in)')
    for b in ax[1:]:b.legend()
    save(fig,'motion')
