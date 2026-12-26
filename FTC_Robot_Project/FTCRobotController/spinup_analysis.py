"""Offline diagnostic. Usage: python spinup_analysis.py LabExport.zip
Requires numpy, scipy, pandas. Does not issue motor commands.
"""
import sys, zipfile, numpy as np, pandas as pd
from scipy.optimize import least_squares

def load(path):
    with zipfile.ZipFile(path) as z:
        for name in z.namelist():
            if 'FlywheelLab-Encoder89-' not in name or not name.endswith('.csv'): continue
            d=pd.read_csv(z.open(name));
            if d.iloc[-1].status!='Duration reached - stable': continue
            yield name,d[d.event=='drive'].reset_index(drop=True)

def predict(t,v,k,v0,tau):
    y=np.zeros(len(t))
    for i in range(1,len(t)):
        a=np.exp(-(t[i]-t[i-1])/tau)
        y[i]=a*y[i-1]+(1-a)*k*max(0,v[i]-v0)
    return y

def fit(d):
    t=d.t_s.to_numpy(); v=(d.volts*d.duty_applied).to_numpy(); raw=d.rpm.to_numpy()
    p=least_squares(lambda p:predict(t,v,*p)-raw,[421,1.06,2.67],bounds=([200,0,.5],[1000,4,8]),loss='soft_l1',f_scale=30).x
    return p

def simulate(t,battery,p,policy):
    y=np.zeros(len(t)); filtered=np.zeros(len(t)); u=np.zeros(len(t)); integral=0
    for i in range(1,len(t)):
        dt=t[i]-t[i-1]; cap=min(6.65,.56*battery[i-1]); upper=min(cap,u[i-1]+6*dt)
        if policy=='envelope': voltage=upper
        else:
            e=2250-filtered[i-1]; ff=1.06319777+2250/420.71446446
            candidate=integral
            if abs(e)<=150: candidate=np.clip(integral+.001*e*dt,-cap,cap)
            elif integral*e<0:
                nxt=integral+.001*e*dt; candidate=0 if integral*nxt<=0 else nxt
            raw=ff+.0035*e+candidate
            if 0<=raw<=upper or (raw>upper and e<0) or (raw<0 and e>0): integral=candidate
            voltage=np.clip(ff+.0035*e+integral,0,upper)
        u[i]=voltage
        k,v0,tau=p; a=np.exp(-dt/tau)
        y[i]=a*y[i-1]+(1-a)*k*max(0,voltage-v0)
        filtered[i]=filtered[i-1]+(y[i]-filtered[i-1])*(1-np.exp(-dt/.12))
    return y,filtered,u

def cross(t,y,threshold=2190):
    idx=np.flatnonzero(y>=threshold)
    if not len(idx):return np.nan
    i=idx[0]
    return t[i] if i==0 else np.interp(threshold,[y[i-1],y[i]],[t[i-1],t[i]])

def main(path):
    runs=list(load(path)); rows=[]
    for name,d in runs:
        p=fit(d); t=d.t_s.to_numpy(); b=d.volts.to_numpy(); v=(d.volts*d.duty_applied).to_numpy(); y=predict(t,v,*p)
        base,_,_=simulate(t,b,p,'pi'); env,_,_=simulate(t,b,p,'envelope')
        row=dict(file=name,K=p[0],V0=p[1],tau=p[2],fit_rmse=np.sqrt(np.mean((y-d.rpm)**2)),actual_raw_cross=cross(t,d.rpm.to_numpy()),actual_readiness=d.first_ready_s.dropna().iloc[0],saturation_s=d.limited_s.max(),sim_pi_cross=cross(t,base),sim_envelope_cross=cross(t,env),potential_s=cross(t,base)-cross(t,env))
        rows.append(row)
    result=pd.DataFrame(rows); print(result.to_string(index=False)); result.to_csv('spinup_results.csv',index=False)
    for i,(name,d) in enumerate(runs):
        for j,(other,train) in enumerate(runs):
            if i==j:continue
            y=predict(d.t_s.to_numpy(),(d.volts*d.duty_applied).to_numpy(),*fit(train)); print('Held-out',name,'fit from',other,'RMSE',np.sqrt(np.mean((y-d.rpm)**2)))
if __name__=='__main__':main(sys.argv[1])
