"""Obstacle-aware virtual planning. All distances, scoring and timing are hypothetical."""
import heapq
import math
import random

def clear(a,b,scene,pad):
    """Segment/slab test including tangential contact. Inflate boxes conservatively."""
    for i in range(2):
        if min(a[i],b[i])<=scene['bounds'][i]+pad or max(a[i],b[i])>=scene['bounds'][i+2]-pad:
            return False
    for box in scene['obstacles']:
        lo,hi=0.,1.
        for i in range(2):
            x,y=box[i]-pad,box[i+2]+pad
            d=b[i]-a[i]
            if abs(d)<1e-12:
                if not x<=a[i]<=y:lo,hi=1.,0.
            else:
                u,v=sorted(((x-a[i])/d,(y-a[i])/d))
                lo,hi=max(lo,u),min(hi,v)
        if lo<=hi:return False
    return True

def shortest(a,b,points,scene,pad,weight):
    """Dijkstra over supplied waypoints. No free-space completeness guarantee."""
    graph={'S':a,'F':b,**points}
    costs={'S':0.}
    queue=[(0.,'S',['S'])]
    while queue:
        score,i,path=heapq.heappop(queue)
        if score>costs[i]:continue
        if i=='F':return [graph[k] for k in path]
        for j,x in graph.items():
            if j in path or not clear(graph[i],x,scene,pad):continue
            z=score+weight(graph[i],x)
            if z<costs.get(j,math.inf):
                costs[j]=z
                heapq.heappush(queue,(z,j,path+[j]))

def duration(route,weight):
    return sum(weight(a,b) for a,b in zip(route,route[1:]))

def length(a,b):
    return math.dist(a[:2],b[:2])

def compare_routes(cfg,scene,edge,readiness):
    """Compare one-stop alternatives with the same readiness, motion and outcome draws."""
    output=[]; clips=[]
    for policy in ('shortest','fastest','reserve'):
        pad=scene['radius']+(scene['margin'] if policy=='reserve' else 0)
        weight=length if policy=='shortest' else edge
        def find(a,b):return shortest(a,b,scene['waypoints'],scene,pad,weight)
        direct=find(cfg['start'],cfg['park'])
        for name,z in cfg['sites'].items():
            outbound=find(cfg['start'],z['pose'])
            home=find(z['pose'],cfg['park'])
            if not direct:raise ValueError('No parking route in the supplied graph')
            feasible=bool(outbound and home)
            if feasible:
                points=outbound+home[1:]
                clips.append((policy+' via '+name,points,len(outbound)-1))
            samples=[]
            for seed in range(*scene['seeds']):
                rng=random.Random(seed)
                r=rng.choice(readiness)
                travel=rng.uniform(.9,1.27)
                drift=rng.uniform(.35,1.05)
                success=rng.random()<z['p']
                def elapsed(route):return duration(route,edge)*travel
                attempt=feasible
                if policy=='reserve' and feasible:
                    reserve=max(max(readiness),1.23*duration(outbound,edge))+cfg['action_s']+1.23*duration(home,edge)
                    attempt=reserve<=cfg['budget_s']
                route=direct
                if attempt:
                    total=max(r,elapsed(outbound))+cfg['action_s']+elapsed(home)
                    route=outbound+home[1:]
                else:total=elapsed(direct)
                jitter=[route[0]]+[[x+rng.gauss(0,drift),y+rng.gauss(0,drift),h] for x,y,h in route[1:]]
                contact=any(not clear(a,b,scene,scene['radius']) for a,b in zip(jitter,jitter[1:]))
                error=length(jitter[-1],route[-1])
                parked=total<=cfg['budget_s'] and not contact and error<=2
                hit=attempt and not contact and success and max(r,elapsed(outbound))+cfg['action_s']<=cfg['budget_s']
                pts=int(parked)*cfg['park_reward']+int(hit)*cfg['action_reward']
                samples.append([int(attempt),pts,total,cfg['budget_s']-total,int(parked),int(contact),error,duration(route,length),int(parked and hit)])
            output.append([policy,name,feasible,*[sum(c)/len(c) for c in zip(*samples)]])
        clips.append((policy+' direct',direct,-1))
    return output,clips
