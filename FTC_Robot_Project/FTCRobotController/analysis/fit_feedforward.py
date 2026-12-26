import sys,zipfile,numpy as np,pandas as pd
from pathlib import Path
z=zipfile.ZipFile(sys.argv[1]); rows=[]
for n in z.namelist():
    if not ('FlywheelLab-ModelPI' in n or 'FlywheelLab-Encoder89' in n): continue
    d=pd.read_csv(z.open(n)); a=d[d.event=='drive']
    if a.empty or d.status.iloc[-1]!='Duration reached - stable':continue
    b=a[a.t_s>=a.t_s.max()-1]
    rows.append([n,d.target_rpm.iloc[0],b.rpm.mean(),(b.duty_applied*b.volts).mean(),b.volts.mean()])
f=pd.DataFrame(rows,columns=['file','target','rpm','effective_v','battery']);x=f.rpm.to_numpy(); y=f.effective_v.to_numpy(); fit=np.polyfit(x,y,1)
base=1.06319777+x/420.71446446
pred=np.array([np.polyval(np.polyfit(np.delete(x,i),np.delete(y,i),1),x[i]) for i in range(len(x))]);group=np.array([np.polyval(np.polyfit(x[f.target!=t],y[f.target!=t],1),x[i]) for i,t in enumerate(f.target)])
print(f.to_string(index=False));print('fit slope, intercept:',*[f'{v:.12f}' for v in fit]); print('RMSE baseline, leave-one-trial-out, leave-one-speed-out:',*[np.sqrt(np.mean((p-y)**2)) for p in [base,pred,group]])
f.to_csv(Path(__file__).with_name('steady_state_trials.csv'),index=False)
