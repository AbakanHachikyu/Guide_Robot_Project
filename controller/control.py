"""Sensor-only visual person-following controller. SI units and radians."""
import math
from dataclasses import dataclass
from typing import Optional

def clamp(x, low, high):
    return min(high, max(low, x))

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def yaw_from_quat(x,y,z,w):
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

@dataclass(frozen=True)
class Detection:
    x1: float
    y1: float
    x2: float
    y2: float
    confidence: float
    @property
    def cx(self):return (self.x1+self.x2)/2
    @property
    def h(self):return self.y2-self.y1
    @property
    def area(self):return (self.x2-self.x1)*self.h

@dataclass(frozen=True)
class Command:
    v: float
    w: float
    state: str
    error: str = ''

class Controller:
    def __init__(self, desired=1.4, height=1.7, hfov=math.pi/2, stale=1.5, max_v=.48,
                 max_w=.85, stop_distance=.52, full_turn_clearance=.42, lidar_x=.23):
        self.desired=desired; self.person_height=height; self.hfov=hfov
        self.stale=stale; self.max_v=max_v; self.max_w=max_w
        self.stop_distance=stop_distance; self.full_turn_clearance=full_turn_clearance;self.lidar_x=lidar_x
        self.t_img=self.t_scan=self.t_odom=-math.inf
        self.target=None; self.last_target=None;self.width=640
        self.angle=0.; self.scan=None;self.scan_min=0.;self.scan_step=0.
        self.state='WAIT'; self.error='';self.v=self.w=0.
        self.lost_since=None; self.search_angle=0.; self.previous_yaw=None; self.last_tick=None
        self.avoid_sign=0;self.avoid_since=None;self.avoid_phase=None
    def on_image(self, detections, width, now):
        self.t_img=now; self.width=width
        candidates=[d for d in detections if d.confidence>.5 and d.h>5 and d.area>0]
        if not candidates:
            self.target=None; return
        if self.last_target is not None and self.target is not None:
            old=self.last_target
            def score(d):
                inter=max(0,min(d.x2,old.x2)-max(d.x1,old.x1))*max(0,min(d.y2,old.y2)-max(d.y1,old.y1))
                iou=inter/max(1,d.area+old.area-inter)
                return 3*iou+0.5*d.confidence-abs(d.cx-old.cx)/width
        else:
            def score(d):return d.confidence+.40*d.area/(width*width)-.22*abs(d.cx-width/2)/width
        self.target=max(candidates,key=score); self.last_target=self.target
    def on_scan(self,ranges,angle_min,angle_step,range_min,range_max,now):
        # +inf means a valid no-return ray; NaN/negative are invalid.
        self.scan=[range_max if r==math.inf else r if math.isfinite(r) and range_min<=r<=range_max else None for r in ranges]
        self.scan_min=angle_min; self.scan_step=angle_step; self.t_scan=now
    def on_odom(self,yaw,now):
        if self.state=='SEARCH' and self.previous_yaw is not None:
            self.search_angle+=wrap(yaw-self.previous_yaw)
        self.previous_yaw=yaw
        self.angle=yaw;self.t_odom=now
    def clearance(self,center,halfwidth):
        vals=[r for i,r in enumerate(self.scan or []) if r is not None and abs(wrap(self.scan_min+i*self.scan_step-center))<=halfwidth]
        return min(vals,default=0.)
    def rotation_clearance(self):
        # Lidar is 0.23m ahead of robot center. Transform obstacle range to
        # rotation center and protect the complete chassis swept envelope.
        vals=[math.hypot(self.lidar_x+r*math.cos(self.scan_min+i*self.scan_step),
                         r*math.sin(self.scan_min+i*self.scan_step))
              for i,r in enumerate(self.scan or []) if r is not None]
        return min(vals,default=0.)
    def halt(self,state,error=''):
        self.v=self.w=0.; self.state=state;self.error=error
        return Command(0.,0.,state,error)
    def motion(self,v,w,state,dt):
        self.state=state;self.error=''
        # Accelerate gradually, but decelerate immediately for safety.
        self.v=min(v,self.v+.45*dt) if v>=0 else max(v,self.v-.45*dt)
        self.w+=clamp(w-self.w,-2.0*dt,2.0*dt)
        return Command(self.v,self.w,state)
    def step(self,now):
        dt=0.1 if self.last_tick is None else clamp(now-self.last_tick,0,.2)
        self.last_tick=now
        if self.state=='ERROR':return self.halt('ERROR',self.error)
        if max(now-self.t_img,now-self.t_scan,now-self.t_odom)>self.stale:
            # Interrupted search is not allowed to continue until sensors recover.
            self.lost_since=None;self.search_angle=0.
            return self.halt('WAIT','Waiting for fresh camera, lidar and odometry')
        front=self.clearance(0,.35)
        left=self.clearance(.85,.45); right=self.clearance(-.85,.45)
        nearest=self.rotation_clearance()
        if self.target is None:
            self.avoid_sign=0;self.avoid_phase=None
            if self.lost_since is None:
                self.lost_since=now
                return self.halt('LOST_STOP')
            if now-self.lost_since<.6:
                return self.halt('LOST_STOP')
            if self.state=='SEARCH' and self.search_angle>=2*math.pi:
                return self.halt('ERROR','Person not found after 360 degree measured rotation')
            if nearest<self.full_turn_clearance:
                return self.halt('ERROR','Cannot safely rotate: obstacle too close')
            if self.state!='SEARCH':
                self.search_angle=0.;self.previous_yaw=self.angle
            return self.motion(0.,.32,'SEARCH',dt)
        self.lost_since=None; self.search_angle=0.
        f=self.width/(2*math.tan(self.hfov/2))
        d=f*self.person_height/self.target.h
        bearing=math.atan2(self.width/2-self.target.cx,f)
        v=clamp(.65*(d-self.desired),0,self.max_v)
        v*=max(0, math.cos(bearing)) if abs(bearing)<.45 else 0
        w=clamp(2.0*bearing,-self.max_w,self.max_w)
        if nearest<self.full_turn_clearance:
            return self.halt('BLOCKED','Obstacle within rotation clearance')
        # Commit to a side and a short clearance manoeuvre rather than
        # immediately steering back into the same detected obstacle.
        if self.avoid_phase=='pass':
            if front<.72:
                self.avoid_phase='turn';self.avoid_since=now
            elif now-self.avoid_since<3.8:
                return self.motion(min(.23,max(0.,.85*(front-self.stop_distance))),0.,'AVOID',dt)
            else:
                self.avoid_phase=None;self.avoid_sign=0
        if front<.72 or self.avoid_phase=='turn':
            if max(left,right)<self.stop_distance:
                self.avoid_sign=0;self.avoid_phase=None
                return self.halt('BLOCKED','Obstacle blocks both sides')
            if not self.avoid_sign:
                self.avoid_sign=1 if left>=right else -1
                self.avoid_since=now;self.avoid_phase='turn'
            if front>.95 and now-self.avoid_since>=.8:
                self.avoid_phase='pass';self.avoid_since=now
                return self.motion(0.,0.,'AVOID',dt)
            return self.motion(0.,.60*self.avoid_sign,'AVOID',dt)
        self.avoid_sign=0;self.avoid_phase=None
        # Brake smoothly before collision with any object, including the person.
        v=min(v,max(0.,.85*(front-self.stop_distance)))
        if w>0 and left<.42:w=0.
        if w<0 and right<.42:w=0.
        return self.motion(v,w,'FOLLOW',dt)
