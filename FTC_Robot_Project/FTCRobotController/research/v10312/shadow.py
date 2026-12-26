"""Offline diagnostic sink. No command type, controller handle or device I/O."""
from dataclasses import dataclass
from math import exp,sqrt,isfinite
from struct import Struct
from common import estimate,np,P
from scipy.special import ndtr

PACK=Struct('<Q7fI')
Q=300/7
@dataclass(frozen=True)
class Sample:
    t:float
    rpm:float
    previous_volts:float

class Shadow:
    def __init__(self,quantized=False):
        self.f=estimate.Filter('split')
        self.quantized=quantized
        self.last=None
        self.count=0

    def observe(self,s):
        if not all(map(isfinite,(s.t,s.rpm,s.previous_volts))) or s.t<0:
            return None
        if self.last is None:
            self.f.x[0]=s.rpm
            self.last=s.t
            return None
        h=s.t-self.last
        if h<=0:return None
        self.last=s.t
        f=self.f
        f.predict(h,s.previous_volts)
        mean=f.x[0]; residual=s.rpm-mean
        sd=sqrt(f.C[0,0]+169)
        flag=0
        if self.quantized:
            var=f.C[0,0]+16
            lo,hi=(np.array([-.5,.5])*Q+residual)/sqrt(var)
            z=ndtr(hi)-ndtr(lo) if lo<0 else ndtr(-lo)-ndtr(-hi)
            if z>1e-12:
                a,b=np.exp(-.5*np.square([lo,hi]))/sqrt(2*np.pi)
                m=(a-b)/z
                ratio=np.clip(1+(lo*a-hi*b)/z-m*m,0,1)
                cov=f.C[:,0].copy()
                f.x+=cov*m/sqrt(var)
                f.C-=(1-ratio)*np.outer(cov,cov)/var
            else:
                flag=1
                f.correct(s.rpm)
        else:f.correct(s.rpm)
        self.count+=1
        return PACK.pack(round(s.t*1e6),mean,residual,sd,*f.x,sqrt(max(0,f.C[2,2])),flag)
