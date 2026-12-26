from base import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import csv,json

def read(key):
    with (data.OUT/(key+'.csv')).open() as f:return list(csv.DictReader(f))

def vec(rows,key):return np.array([float(r[key]) for r in rows])
def render():
    plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,
      'grid.alpha':.18,'axes.titleweight':'bold','axes.axisbelow':True,'font.size':10,
      'axes.prop_cycle':plt.cycler(color=['#00786c','#b45526','#4053a4','#983a66'])})
    def page(title):
        fig,grid=plt.subplots(2,2,figsize=(12,8),layout='constrained')
        fig.suptitle(title,weight='bold',fontsize=17,color='#183950')
        return fig,grid.flatten()
    fig,(a,b,c,d)=page('01   /   Observer tradeoffs     •     synthetic trials')
    scores=read('scores')
    for r in scores:
        if r['mode']!='all':continue
        x,y=float(r['variation_v']),float(r['rpm'])
        a.scatter(x,y,color='#00786c' if r['pareto']=='1' else '#999999')
        if r['policy'] in ('PI','MPC48','MPC24','split','split-damped','KF-lowQ','KF'):
            a.annotate(r['policy'],(x,y),xytext=(3,6),textcoords='offset points')
    a.set(xlabel='Voltage variation (V)',ylabel='Tracking RMSE (RPM)',title='Screening  /  60 cases per policy',ylim=(13,40),xlim=(8,24))
    conf=read('confirm')
    for i,r in enumerate(conf):
        b.plot([float(r['low_delta']),float(r['high_delta'])],[i,i],lw=3,color='#66a69e')
        b.scatter(float(r['rpm'])-float(conf[0]['rpm']),i,color='#183950')
    b.axvline(0,color='grey',ls='--')
    b.set_yticks(range(len(conf)),[r['method'] for r in conf])
    b.set(title='Fresh seeds  /  paired bootstrap 95%',xlabel='RMSE difference from PI (RPM)')
    trace=read('trace')
    for k in ('PI','observer','split'):
        z=[r for r in trace if r['policy']==k]
        c.plot(vec(z,'t'),vec(z,'rpm'),label=k)
        if k=='split':
            d.plot(vec(z,'t'),vec(z,'load'),label='Injected load')
            d.plot(vec(z,'t'),vec(z,'fast'),label='Fast state')
            d.plot(vec(z,'t'),vec(z,'estimated'),label='Sum of states')
    c.set(title='Delayed case  /  seed 1',ylabel='Simulated RPM')
    d.set(title='Load attribution  /  same case',ylabel='Equilibrium offset (RPM)')
    for ax in (c,d):
        ax.set(xlim=(8,13),xlabel='Time (s)')
        ax.legend(fontsize=8)
        ax.autoscale(False,axis='x')
    c.set_ylim(2140,2310)
    fig.savefig(data.OUT/'estimation.png',dpi=140)
    plt.close(fig)
    fig,(a,b,c,d)=page('02   /   Mecanum motion     •     archived pulses and simulated arcs')
    folds=read('coupled')
    for i,k in enumerate(('isolated','rolling','interaction')):
        a.bar(np.arange(4)+(i-1)*.24,vec([r for r in folds if r['model']==k],'yaw_rate_rmse'),.24,label=k)
    a.set_xticks(range(4),['Forward CW','Left CW','Left CCW','Forward CCW'])
    a.set(title='Held-out sessions',ylabel='Yaw rate RMSE (°/s)')
    a.legend(fontsize=8)
    paths=read('paths')
    for k in ('rolling','interaction'):
        z=[r for r in paths if r['model']==k and r['feedback']=='True' and r['kind']=='quintic']
        b.plot(vec(z,'x'),vec(z,'y'),label=k)
    b.plot(vec(z,'ref_x'),vec(z,'ref_y'),'--',label='Reference')
    b.set(title='Quintic with feedback  /  one draw',xlabel='Forward (in)',ylabel='Left (in)')
    b.legend(fontsize=8)
    for feedback in ('False','True'):
        r=[r for r in read('routes') if r['feedback']==feedback]
        for ax,key in ((c,'mean_endpoint'),(d,'saturated')):
            ax.plot([s['kind'] for s in r],vec(r,key),'o-',label='Feedback' if feedback=='True' else 'Feedforward')
            ax.legend(fontsize=8)
    c.set(title='Mean endpoint error  /  32 cases',ylabel='Distance (in)')
    d.set(title='Requested wheel duty above 0.32',ylabel='Fraction of samples')
    fig.savefig(data.OUT/'motion.png',dpi=140)
    plt.close(fig)
    html=(ROOT/'template.html').read_text(encoding='utf8')
    content={k:read(k) for k in ('scores','confirm','routes','replay','coupled')}
    (ROOT/'Dashboard.html').write_text(html.replace('DATA_HERE',json.dumps(content)),encoding='utf8')

if __name__=='__main__':render()
