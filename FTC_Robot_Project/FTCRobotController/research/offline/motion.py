"""Scalar rest-to-rest profiles and illustrative three-leg route."""
import numpy as np
from twin import Chassis,mix,unmix
from data import table


def profile(L,V,A,J,kind):
    if kind=='quintic':
        T=max(1.875*L/V,(10*L/np.sqrt(3)/A)**.5,(60*L/J)**(1/3))
        s=np.linspace(0,1,1001)
        return np.array([T*s,L*(10*s**3-15*s**4+6*s**5),30*L*s**2*(1-s)**2/T,
                         60*L*s*(1-s)*(1-2*s)/T**2,60*L*(1-6*s+6*s*s)/T**3])
    tj=min(A/J,np.sqrt(V/J))
    ta=max(0,V/(J*tj)-tj)
    tv=L/V-2*tj-ta
    if tv<0:
        tv=0
        if L<2*A**3/J**2:
            tj=(L/(2*J))**(1/3)
            ta=0
        else:
            ta=(np.sqrt(tj*tj+4*L/A)-3*tj)/2
    t=x=v=a=0.
    out=[]
    for d,j in zip([tj,ta,tj,tv,tj,ta,tj],[J,0,-J,0,-J,0,J]):
        if d<=0:continue
        for h in np.linspace(0,d,201):
            out.append([t+h,x+v*h+a*h*h/2+j*h**3/6,v+a*h+j*h*h/2,a+j*h,j])
        t,x,v,a,_=out[-1]
    return np.array(out).T


LOOKUP={'forward':[4.963,8.795,12.665,17.856],'left':[2.097,6.009,9.438,14.015]}


def run(fits):
    assert np.allclose(unmix(mix(.1,.2,-.03)),[.1,.2,-.03])
    for L,V in ((.1,10),(6,10),(12,10),(4,2)):
        t,x,v,a,j=profile(L,V,20,80,'S')
        assert np.allclose([x[-1],v[-1],a[-1]],[L,0,0])
        assert max(v)<=V+1e-8 and max(abs(a))<=20.00001 and max(abs(j))<=80
    stats=[]; routes=[]; paths={}
    for kind in ('S','quintic'):
        legs=[]
        for axis,L,V,A,J in [('forward',12,10,20,80),('left',8,10,20,80),('ccw',45,40,80,320)]:
            t,x,v,a,j=profile(L,V,A,J,kind)
            lower=L/V+V/A if L>=V**2/A else 2*np.sqrt(L/A)
            stats.append([kind,axis,L,t[-1],lower,max(v),max(abs(a)),max(abs(j))])
            legs.append((axis,t,v))
        for mode in ('lookup','inverse'):
            for battery in (12,13,14):
                for scale in (.9,1.,1.1):
                    robot=Chassis({k:p*np.array([scale,1,1,1]) for k,p in fits.items()})
                    track=[]
                    for i,(axis,t,v) in enumerate(legs):
                        g,b,_,_=fits[axis]
                        for s in np.arange(0,t[-1]+.8,.01):
                            speed=np.interp(s,t,v,right=0)
                            u=np.zeros(3)
                            if speed>1e-8:
                                u[i]=np.interp(speed,LOOKUP[axis],[.14,.2,.26,.32]) if mode=='lookup' and i<2 else b+speed/g
                            volts=robot.step(u,battery,.01)
                            q=robot.pose
                            track.append([robot.t,q.x,q.y,np.degrees(q.heading),*volts])
                    routes.append([kind,mode,battery,scale,*track[-1][:4],np.hypot(q.x-12,q.y-8),track[-1][3]-45])
                    if battery==13 and scale==1:paths[kind,mode]=np.array(track)
    table('profiles','profile axis distance time_s no_jerk_limit_s peak_v peak_a peak_j',stats)
    table('routes','profile feedforward battery gain_scale elapsed_s x_in y_in heading_deg radial_error_in heading_error_deg',routes)
    table('paths','profile feedforward t x y heading_deg fl_v bl_v br_v fr_v',[[*k,*r] for k,z in paths.items() for r in z[::5]])
    return paths
