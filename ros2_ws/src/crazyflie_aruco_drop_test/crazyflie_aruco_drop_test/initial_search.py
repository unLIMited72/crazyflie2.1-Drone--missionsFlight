"""Operator-authorized forward acquisition before the first valid marker pose.
Distance is bounded both by onboard displacement and integrated requested velocity;
neither is an independent measurement of real travel when Flow is invalid.
"""
import math

class InitialSearch:
    def __init__(self,c):
        self.c=c; self.origin=None; self.yaw=None; self.started=None; self.requested_travel=0.; self.exhausted=False
    def command(self,now,s,height,dt):
        c=self.c
        if self.origin is None:
            self.origin=(s['x'],s['y']); self.yaw=s.get('yaw',0.); self.started=now
        displacement=math.hypot(s['x']-self.origin[0],s['y']-self.origin[1])
        distance=max(displacement,self.requested_travel)
        if distance>=c['initial_search_forward_m'] or now-self.started>=c['initial_search_max_s']: self.exhausted=True
        report=dict(reason='initial_forward_search',requested_travel_m=self.requested_travel,onboard_displacement_m=displacement,completion_evidence=False)
        if self.exhausted or not c['initial_search_enabled']:
            return None,dict(report,reason='initial_search_budget_exhausted')
        yaw_error=math.atan2(math.sin(self.yaw-s.get('yaw',0.)),math.cos(self.yaw-s.get('yaw',0.)))
        rate=max(-c['max_yaw_rate_rps'],min(c['max_yaw_rate_rps'],c['yaw_gain']*yaw_error))
        vx=0.
        if abs(yaw_error)<=c['initial_search_yaw_tolerance_rad'] and dt>0:
            vx=min(c['initial_search_speed_mps'],max(0.,c['initial_search_forward_m']-distance)/dt)
        self.requested_travel+=vx*dt
        return dict(vx=vx,vy=0.,yaw_rate=rate,height=height),report
