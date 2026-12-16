import numpy as np
class MarkerTracker:
    def __init__(self,c):
        self.c=c; self.last=None; self.latest=None; self.count=0; self.since=None
    def update(self,d):
        if self.latest and d['frame_id']==self.latest['frame_id']: return
        self.latest=d
        if not d['valid']: return  # A missed frame never deletes the last valid observation.
        continuous=bool(d['valid'] and self.last and self.last['valid'] and 0<d['received']-self.last['received']<=self.c['marker_timeout_s'] and np.max(np.linalg.norm(np.array(d['corners'])-self.last['corners'],axis=1))<=self.c['corner_jump_px'])
        self.count=self.count+1 if continuous else int(d['valid'])
        if not continuous: self.since=d['received'] if d['valid'] else None
        self.last=d
    def fresh(self,now):
        return bool(self.last and self.last['valid'] and 0<=now-self.last['received']<=self.c['marker_timeout_s'])
    def stable(self,now):
        return self.fresh(now) and self.count>=self.c['observations'] and self.last['received']-self.since>=self.c['stable_s']
