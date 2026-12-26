"""Pure, scalar simulation components. No hardware interface; units RPM, V, s, in, rad."""
from dataclasses import dataclass,field
import math
import numpy as np


@dataclass(frozen=True)
class Plant:
    k:float
    dead:float
    tau:float
    def predict(self,rpm,volts,h):
        a=math.exp(-h/self.tau)
        return a*rpm+(1-a)*self.k*max(0.,volts-self.dead)


@dataclass(frozen=True)
class Encoder:
    quantum:float=300/7
    sigma:float=4.
    def read(self,rpm,standard_normal):
        y=rpm+self.sigma*standard_normal
        return self.quantum*round(y/self.quantum) if self.quantum else y


@dataclass
class Wheel:
    plant:Plant
    rpm:float=0.
    def step(self,volts,h,disturbance=0.):
        self.rpm=max(0.,self.plant.predict(self.rpm,volts,h)+disturbance)
        return self.rpm


@dataclass
class Pose:
    x:float=0.
    y:float=0.
    heading:float=0.
    def advance(self,vx,vy,omega,h):
        mid=self.heading+.5*h*omega
        scale=h*np.sinc(.5*h*omega/math.pi)
        self.x+=scale*(vx*math.cos(mid)-vy*math.sin(mid))
        self.y+=scale*(vx*math.sin(mid)+vy*math.cos(mid))
        self.heading+=h*omega


def mix(x,y,w):
    # FL BL BR FR, positive y left. w is normalized turn, not rad/s.
    return np.array([x-y-w,x+y-w,x-y+w,x+y+w])


def unmix(wheels):
    a,b,c,d=wheels
    return np.array([a+b+c+d,-a+b-c+d,-a-b+c+d])/4


@dataclass
class Chassis:
    axes:dict
    pose:Pose=field(default_factory=Pose)
    velocity:np.ndarray=field(default_factory=lambda:np.zeros(3))
    history:list=field(default_factory=list)
    t:float=0.
    reference_v:float=13.
    ceiling:float=.32
    def step(self,body,battery,h):
        wheel=mix(*body)
        wheel*=min(1,self.ceiling/max(1.e-9,max(abs(wheel))))
        self.history.append((self.t,unmix(wheel*battery/self.reference_v)))
        self.history=self.history[-max(2,math.ceil(.26/h)+2):]
        for i,name in enumerate(('forward','left','ccw' if body[2]>=0 else 'cw')):
            gain,threshold,tau,delay=self.axes[name]
            u=next((cmd[i] for ts,cmd in reversed(self.history) if ts<=self.t-delay),0.)
            v=math.copysign(gain*max(0.,abs(u)-threshold),u)
            if i==2:v=math.radians(v)
            self.velocity[i]+=(v-self.velocity[i])*(-math.expm1(-h/tau))
        self.pose.advance(*self.velocity,h)
        self.t+=h
        return wheel*battery
