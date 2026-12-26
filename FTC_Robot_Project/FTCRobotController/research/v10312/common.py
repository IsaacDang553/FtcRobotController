from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'v10311'))
from base import data,control,spin,twin,drive,motion,P,clocks,rms,table,col,np
import estimate,route,coupled
data.OUT=ROOT/'results'
data.OUT.mkdir(exist_ok=True)
def interval(delta):
    rng=np.random.default_rng(10312)
    return np.percentile(rng.choice(delta,(4000,len(delta))).mean(1),[2.5,97.5])
