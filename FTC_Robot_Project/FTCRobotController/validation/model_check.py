import sys, pathlib
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'analysis'))
import fit_models as m
import numpy as np,pandas as pd
from scipy.optimize import least_squares
# synthetic pure rotations with chosen offsets, no true translation
truth=np.array([40.,-60.]); As=[]; bs=[]
for deg in [90,-90,180,-180]:
    h=np.linspace(0,deg,61); w=np.deg2rad(h)
    f=pd.DataFrame(dict(signed_x_ticks=-truth[0]*w*m.TICKS_PER_MM,signed_y_ticks=truth[1]*w*m.TICKS_PER_MM,yaw_deg=h))
    q,A=m.endpoint_basis(f); assert np.linalg.norm(q+A@truth)<1e-10
    As.append(A);bs.append(-q)
assert np.allclose(np.linalg.lstsq(np.vstack(As),np.concatenate(bs),rcond=None)[0],truth)
# synthetic voltage-driven first-order plant, exact known params
params=np.array([620,.32,.8,2.3]); runs=[]
for duty in [.25,.35,.45]:
    t=np.arange(0,6.01,.05);p=np.where(t<=4,np.minimum(duty,.5*np.maximum(0,t-.05)),0);v=12.5-.7*p
    f=pd.DataFrame(dict(t_s=t,duty_applied=p,volts=v,rpm=np.zeros_like(t)))
    f['rpm']=m.fly_predict(f,params);runs.append(f)
fit=least_squares(lambda x:np.concatenate([m.fly_predict(f,x)-f.rpm for f in runs]),[600,.3,1,2],bounds=([1,0,.03,.05],[3000,3,10,30])).x
assert np.allclose(fit,params,atol=1e-5)
print('6 synthetic geometry/identification checks passed')
