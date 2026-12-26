from common import *
import csv,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
def read(k):
    with (data.OUT/(k+'.csv')).open() as f:return list(csv.DictReader(f))
def arr(rows,k):return np.array([float(r[k]) for r in rows])
def summarize():
    rows=read('runs')
    cases=[]
    for i in range(0,len(rows),5):
        if rows[i]['shape']=='short':
            cases.append(rows[i:i+3])
    summary=[]
    for win in (True,False):
        for j in range(3):
            z=[s[j] for s in cases if (float(s[1]['rpm'])<float(s[0]['rpm']))==win]
            if z:summary.append([win,z[0]['method'],len(z),*[arr(z,k).mean() for k in ('rpm','post','peak','pre_fast')]])
    table('release','damped_won method n rpm post peak pre_fast',summary)
    plans=[r for r in read('plans') if r['phase']=='validation']
    a=np.array([arr(plans,k) for k in ('duration','p90_endpoint')]).T
    for r,c in zip(plans,a):r['front2']=int(not np.any(np.all(a<=c,axis=1)&np.any(a<c,axis=1)))
    table('front','plan duration p90_endpoint front2',[[r[k] for k in ('plan','duration','p90_endpoint','front2')] for r in plans])
    return plans

def render():
    plans=summarize()
    plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,
      'grid.alpha':.18,'axes.titleweight':'bold','axes.axisbelow':True,'font.size':10,
      'axes.prop_cycle':plt.cycler(color=['#00786c','#bd5925','#4053a4','#983a66','#575866'])})
    fig,((a,b),(c,d))=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    fig.suptitle('V10.3.12    /    Paired simulation and planning uncertainty',fontsize=17,weight='bold',color='#183950')
    rows=[r for r in read('observers') if r['method']=='damped' and r['group'] not in ('regular','clustered')]
    for i,r in enumerate(rows):
        lo,hi=float(r['rpm_lo']),float(r['rpm_hi'])
        a.plot([lo,hi],[i,i],lw=4,color='#00786c' if hi<0 else '#bd5925')
    a.axvline(0,color='grey',ls='--')
    a.set_yticks(range(len(rows)),[r['group'] for r in rows])
    a.set(title='Damped observer minus PI  /  95% intervals',xlabel='Paired RMSE difference (RPM)')
    a.invert_yaxis()
    for k in ('PI','damped','undamped'):
        z=[r for r in read('telemetry') if r['seed']=='12002' and r['method']==k and -.4<float(r['relative'])<1.8]
        b.plot(arr(z,'relative'),arr(z,'rpm'),label=k)
    b.axvspan(0,.35,alpha=.09,color='#183950')
    b.axhline(2250,color='grey',ls='--')
    b.set(title='Short load  /  one paired draw',xlabel='Time from onset (s)',ylabel='True simulated RPM')
    b.legend(fontsize=8)
    front=sorted([r for r in plans if r['front2']],key=lambda r:float(r['duration']))
    c.plot(arr(front,'duration'),arr(front,'p90_endpoint'),ls='--',color='grey')
    for k in ('trap','S','quintic','LP'):
        z=[r for r in plans if r['plan'].startswith(k+'_')]
        c.scatter(arr(z,'duration'),arr(z,'p90_endpoint'),s=65,label=k)
    c.set(title='Validation  /  dashed two-objective frontier',xlabel='Reference duration (s)',ylabel='90th percentile endpoint error (in)')
    c.legend(fontsize=8)
    for i,k in enumerate(('direct','greedy','DP')):
        z=[r for r in read('policies') if r['method']==k]
        d.bar(np.arange(3)+(i-1)*.24,arr(z,'parked')*100,.24,label=k)
    d.set_xticks(range(3),['Nominal','Lower success','Slower'])
    d.set(title='Hypothetical routines  /  1,000 draws per world',ylabel='Parked in budget (%)',ylim=(0,120))
    d.legend(ncol=3,fontsize=8)
    fig.savefig(data.OUT/'overview.png',dpi=135)
    plt.close(fig)
    content={k:read(k) for k in ('observers','archive','mechanisms','design','plans','objectives','policies','examples','release')}
    content['plans']=plans
    (ROOT/'Dashboard.html').write_text((ROOT/'template.html').read_text(encoding='utf8').replace('DATA_HERE',json.dumps(content)),encoding='utf8')

if __name__=='__main__':render()
