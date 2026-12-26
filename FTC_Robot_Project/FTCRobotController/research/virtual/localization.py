"""Independent measurements in inches and radians. Offline only."""
from dataclasses import dataclass
import math
import numpy as np

def wrap(h):
    return math.atan2(math.sin(h),math.cos(h))

@dataclass(frozen=True)
class Registration:
    """Rigid map from a calibrated local frame plus affine monotonic clock map."""
    source:str
    x:float=0
    y:float=0
    heading:float=0
    scale:float=1
    offset:float=0
    def _rotation(self):
        c,s=math.cos(self.heading),math.sin(self.heading)
        return np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def map(self,t,xyz,cov):
        R=self._rotation()
        state=R@np.asarray(xyz)+[self.x,self.y,self.heading]
        state[2]=wrap(state[2])
        return Measurement(self.source,t*self.scale+self.offset,state,R@cov@R.T)
    def heading_only(self,t,yaw,variance):
        return Measurement(self.source,t*self.scale+self.offset,np.array([wrap(yaw+self.heading)]),
                           np.array([[variance]]),(2,))

def clock_fit(local,host):
    """Affine clock fit and RMS residual, all timestamps in seconds."""
    x=np.array(local,dtype=float)
    y=np.array(host,dtype=float)
    if x.shape!=y.shape or len(x)<3 or min(np.diff(x))<=0 or min(np.diff(y))<=0:
        raise ValueError('Need at least three ordered synchronization marks')
    slope,offset=np.polyfit(x,y,1)
    return slope,offset,float(np.sqrt(np.mean((y-slope*x-offset)**2)))

@dataclass(frozen=True)
class Measurement:
    source:str
    t:float
    state:np.ndarray
    covariance:np.ndarray
    indices:tuple=(0,1,2)

def compare(anchor,external,max_lag=.03,clock_sd=.003,velocity=(0.,0.,0.)):
    """Align nearby samples and return normalized innovation plus optional fused estimate."""
    if anchor.indices!=(0,1,2) or anchor.source==external.source:
        raise ValueError('Use a full reference pose and a distinct source')
    if not np.isfinite([anchor.t,external.t,clock_sd,max_lag,*velocity]).all() or min(clock_sd,max_lag)<0:
        raise ValueError('Timing must be finite with nonnegative tolerances')
    dt=external.t-anchor.t
    if abs(dt)>max_lag:return 'unpaired',None,None
    for z in (anchor,external):
        C=z.covariance
        if z.indices not in ((0,1,2),(2,)) or z.state.shape!=(len(z.indices),) or C.shape!=(len(z.indices),)*2:
            raise ValueError('Measurement dimension mismatch')
        if not np.isfinite(z.state).all() or not np.isfinite(C).all() or not np.allclose(C,C.T) or np.linalg.eigvalsh(C).min()<=0:
            raise ValueError('Invalid pose or non-positive covariance')
    h=np.eye(3)[list(external.indices)]
    x=anchor.state+dt*np.array(velocity)
    P=anchor.covariance+clock_sd**2*np.outer(velocity,velocity)
    v=external.state-h@x
    v[-1]=wrap(v[-1])
    S=h@P@h.T+external.covariance
    nis=float(v@np.linalg.solve(S,v))
    # 99% reference thresholds for 1 or 3 independent dimensions.
    if nis>{1:6.635,3:11.345}[len(v)]:return 'disagreement',nis,None
    K=np.linalg.solve(S,h@P).T
    state=x+K@v
    state[2]=wrap(state[2])
    M=np.eye(3)-K@h
    return 'consistent',nis,Measurement('fused',external.t,state,M@P@M.T+K@external.covariance@K.T)
