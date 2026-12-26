from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'offline'))
import data,control,spin,twin,drive,motion
data.OUT=ROOT/'results'
data.OUT.mkdir(exist_ok=True)
from data import table,rms,col
P=twin.Plant(558.4058574130912,2.0128638921054613,2.584878249766844)

def clocks(files):
    result=[]
    for name,r in files.items():
        if 'Cal1039-' in name and name.endswith('-timing.csv'):
            h=col(r,'dt_s')[1:-1]
            age=col(r,'age_ms')[1:-1]/1000
            result.append(np.array([h,age]).T)
    assert len(result)==2
    return result
