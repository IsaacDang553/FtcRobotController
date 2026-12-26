import sys
import zipfile,pandas as pd,numpy as np
from scipy.optimize import least_squares
z=zipfile.ZipFile(sys.argv[1])
runs=[]
for n in z.namelist():
 if 'ModelPI' in n or 'FlywheelID-' in n:
  d=pd.read_csv(z.open(n));
  if not str(d.iloc[-1].status).startswith('Duration reached'):continue
  d=d[(d.event=='drive')|(d.event=='power')|(d.duty_applied>0)].copy(); runs.append((n,d))
print([(n,len(d),d.event.unique()) for n,d in runs])
# integral regression of driven model using windows ~ 0.6s, smooth quantization endpoints via interpolation of 0.2s centered rolling average
rows=[]
for n,d in runs:
 t=d.t_s.to_numpy(); y=d.rpm.to_numpy(); u=(d.duty_applied*d.volts).to_numpy(); ys=pd.Series(y).rolling(5,center=True,min_periods=1).mean().to_numpy()
 for s in np.arange(.8,t[-1]-.65,.35):
  tt=np.linspace(s,s+.6,13); yy=np.interp(tt,t,ys); vv=np.interp(tt,t,u)
  if yy.min()<1100 or vv.min()<3:continue
  rows.append((n,np.mean(vv),np.mean(yy),(yy[-1]-yy[0])/.6))
a=pd.DataFrame(rows,columns=['n','v','rpm','deriv']); X=np.c_[a.v-4.6,a.rpm-1500,np.ones(len(a))]; b=a.deriv.values
fit=least_squares(lambda p:X@p-b,[170,-.4,0],loss='soft_l1',f_scale=35).x
print('local',fit,'K',-fit[0]/fit[1],'tau',-1/fit[1],'v1500',4.6-fit[2]/fit[0]); print(a.groupby(a.n.str.contains('ModelPI'))[['v','rpm','deriv']].agg(['min','max','mean']))
# full nonlinear trajectory fit all data and held-out PI, using quadratic damping option; one step analytic linear, nonlinear numerical Euler substep
from scipy.signal import lfilter
# fit speed responses directly via exact first order
runs2=[]
for n,d in runs:
 t=d.t_s.to_numpy(); y=d.rpm.to_numpy(); u=(d.duty_applied*d.volts).to_numpy(); runs2.append((n,t,y,u))
def pred(r,p):
 n,t,y,u=r; k,v0,tau=p; out=np.zeros(len(t));out[0]=y[0]
 for i,dt in enumerate(np.diff(t),1):
  eq=k*max(0,u[i]-v0);out[i]=eq+(out[i-1]-eq)*np.exp(-dt/tau)
 return out
for grp in [runs2,[r for r in runs2 if 'ModelPI' in r[0]],[r for r in runs2 if 'FlywheelID' in r[0]]]:
 p=least_squares(lambda p:np.concatenate([(pred(r,p)-r[2])/np.sqrt(len(r[2])) for r in grp]),[431,1.238,2.523],bounds=([100,0,.3],[1000,3,10]),loss='soft_l1',f_scale=10).x
 print('fit',len(grp),p,'v1500',p[1]+1500/p[0], 'rmse',np.mean([np.sqrt(np.mean((pred(r,p)-r[2])**2)) for r in grp]));print('PI pred err',np.mean([np.sqrt(np.mean((pred(r,p)-r[2])**2)) for r in runs2 if 'ModelPI' in r[0]]))
