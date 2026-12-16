"""M2 airborne handoff -> patrol -> observed straight -> existing landing FSM."""
import math
import numpy as np
from crazyflie_aruco_drop_test.experiment_fsm import ExperimentFSM
from crazyflie_aruco_drop_test.marker_tracker import MarkerTracker
from crazyflie_aruco_drop_test.aruco_detector import ArucoDetector
from crazyflie_aruco_drop_test.pad_observation import body_rotation
from cf_mission1.geometry import rz
from .plan import associate
from .road_alignment import RoadAlignment

class Runtime:
    def __init__(self,plan,calibration,event):
        self.plan=plan;self.c=plan['landing'];self.cfg=plan['policy'];self.event=event
        self.c['camera_K']=calibration['K'];self.detector=ArucoDetector(self.c,calibration)
        self.tracker=MarkerTracker(self.c);self.fsm=ExperimentFSM(self.c,event)
        self.approach_height_locked=False;self.active=False;self.approaching=False;self.terminal=False;self.done=False
        self.index=0;self.frame=0;self.last=None;self.straight_since=None;self.route_match=None
        self.height=None;self.run_id=None;self.epoch=None;self.latest_detection=None
        self.origin=None;self.cutoff_at=None;self.disarm_confirmed=False
        self.entry_complete=not bool(plan.get('entry'));self.search_phase='PATROL_SCAN'
        self.road=RoadAlignment(calibration,self.c)
    def activate(self,nav,s,now):
        if self.active:return
        self.active=True;self.run_id=nav['run_id'];self.epoch=nav['source_epoch'];self.last=now
        yaw=math.atan2(nav['R_arena_body'][1][0],nav['R_arena_body'][0][0])
        self.rotation=rz(yaw-s['yaw']);self.yaw_offset=yaw-s['yaw']
        self.raw_origin=np.array([s['x'],s['y'],s['z']]);self.origin=np.array(nav['position'])
        self.height=s['z'];self.index=1
        self.event('M3_HANDOFF',dict(time=now,height=self.height,run_id=self.run_id))
    def arena_state(self,s):
        out=dict(s);p=self.origin+self.rotation@(np.array([s['x'],s['y'],s['z']])-self.raw_origin)
        v=self.rotation@np.array([s['vx'],s['vy'],s['vz']])
        out.update(zip(('x','y','z'),p));out.update(zip(('vx','vy','vz'),v));out['yaw']=s['yaw']+self.yaw_offset
        # Landing setpoint remains onboard local Z; geometry uses consistent arena XY/Z.
        return out
    def image(self,pixels,now,state=None):
        self.frame+=1
        try:d=self.detector.detect(pixels,self.frame,now)
        except Exception as exc:d=dict(frame_id=self.frame,received=now,valid=False,marker_id=None,reason='perception_error_retry',error=type(exc).__name__)
        self.tracker.update(d);self.latest_detection=d
        self.event('M3_VISION',d)
        if self.plan.get('entry') and self.active and not self.approaching and state is not None:
            self.event('M3_ROAD',dict(received=now,**self.road.observe(pixels,now,self.arena_state(state),self.plan['entry']['yaw'])))
    def straight_match(self,match,velocity):
        entry=self.plan.get('entry');speed=np.linalg.norm(velocity)
        return bool(self.entry_complete and match is not None and
            (entry is None or match['segment']==entry['target_segment']) and
            match['cross_track_m']<=self.cfg['straight_corridor_m'] and speed>=self.cfg['straight_min_speed_mps'] and
            float(velocity@np.array(match['direction']))/max(speed,1e-9)>=math.cos(self.cfg['straight_heading_tolerance_rad']) and
            match['heading_error_rad']<=self.cfg['straight_heading_tolerance_rad'])
    def tick(self,s,now):
        if not self.active:return None
        dt=min(.1,max(0.,now-self.last));self.last=now;a=self.arena_state(s)
        if self.terminal:
            if not s.get('armed',True) and s.get('block_times',{}).get('G',0)>self.cutoff_at:
                self.disarm_confirmed=True;self.done=True
            return self.envelope(dict(action='m3_cutoff',height=self.height,vx=0.,vy=0.,yaw_rate=0.),now)
        if not self.approaching:
            self.fsm.predictor.advance(now,a,self.fsm.last_sent_command)
            target_fresh=self.tracker.fresh(now) and self.tracker.last.get('marker_id')==self.c['marker_id']
            if target_fresh and self.tracker.last['frame_id']!=self.fsm.predictor.frame_id:
                d=self.tracker.last;self.fsm.predictor.observe(d,dict(a,control_time=now))
                world=np.array([a['x'],a['y'],a['z']])+body_rotation(a)@np.array(d['position_body_m'])
                velocity=self.fsm.predictor.target_motion.at(now)
                self.route_match=associate(self.plan['rover'],world,a['yaw']+d['yaw_error_rad']+math.pi,velocity)
                straight=self.straight_match(self.route_match,velocity)
                if not straight:self.straight_since=None
                elif self.straight_since is None:self.straight_since=now
            if not target_fresh:self.straight_since=None
            if self.straight_since is not None and now-self.straight_since>=self.cfg['straight_observation_s']:
                self.approaching=True;self.fsm.started=now;self.fsm.airborne=True
                self.fsm.height=self.height;self.fsm.takeoff_local_target=self.height
                self.fsm.transition('MARKER_APPROACH',now,'observed_straight_rover_motion')
            else:return self.search(a,s,now,dt)
        # Descend from search height toward the configured marker-relative approach height.
        goal=self.c['takeoff_height_m']-a['z']+s['z']
        self.height+=float(np.clip(goal-self.height,-self.cfg['vertical_speed_mps']*dt,self.cfg['vertical_speed_mps']*dt))
        if not self.approach_height_locked and abs(goal-self.height)<=.025 and abs(a['z']-self.c['takeoff_height_m'])<=.05:
            self.approach_height_locked=True
        self.c['tof_trigger_inhibited']=not self.approach_height_locked
        self.fsm.takeoff_local_target=self.height;self.fsm.height=self.height
        cmd=self.fsm.step(now,a,self.tracker,dt)
        if cmd and cmd['action']=='tof_stop':
            self.terminal=True;self.cutoff_at=now
            cmd=dict(action='m3_cutoff',height=self.height,vx=0.,vy=0.,yaw_rate=0.)
        if cmd is None:cmd=dict(action='hover',height=self.height,vx=0.,vy=0.,yaw_rate=0.)
        self.fsm.last_sent_command=cmd
        return self.envelope(cmd,now)
    def search(self,a,s,now,dt):
        path=self.plan['patrol'];entry=self.plan.get('entry')
        wait_policy=bool(entry and self.cfg.get('wait_for_rover_straight',False))
        if wait_policy and self.entry_complete:self.index=entry['left_end_index']
        target=np.asarray(path[self.index])
        p=np.array([a['x'],a['y'],a['z']]);error=target-p
        if np.linalg.norm(error)<self.cfg['waypoint_tolerance_m']:
            if self.plan.get('entry') and self.index>=self.plan['entry']['left_end_index']:self.entry_complete=True
            if not (wait_policy and self.entry_complete):
                self.index=self.index+1 if self.index+1<len(path) else self.plan['loop_index']
            target=np.asarray(path[self.index]);error=target-p
        v=error[:2];v=v*min(1.,self.cfg['search_speed_mps']/max(np.linalg.norm(v),1e-9))
        body=rz(a['yaw']).T@np.array([*v,0.])
        waiting=wait_policy and self.entry_complete
        if waiting:body[:]=0.  # Only real target-marker straight evidence releases translation in tick().
        station=min(self.plan['stations'],key=lambda x:np.linalg.norm(np.array(x['position'])-target))
        entry=self.plan.get('entry');base_yaw=entry['yaw'] if entry else station['yaw']
        yaw=base_yaw+self.cfg['scan_yaw_rad']*math.sin(2*math.pi*now/self.cfg['scan_period_s'])
        if entry and self.entry_complete and self.cfg['road_yaw_correction']:
            yaw=base_yaw+float(np.clip(yaw-base_yaw+self.road.at(now),-self.cfg['scan_yaw_rad'],self.cfg['scan_yaw_rad']))
        if self.tracker.fresh(now):
            observed_yaw=a['yaw']+math.atan2(self.tracker.last['position_body_m'][1],self.tracker.last['position_body_m'][0])
            delta=math.atan2(math.sin(observed_yaw-base_yaw),math.cos(observed_yaw-base_yaw))
            if waiting:delta+=self.cfg['scan_yaw_rad']*math.sin(2*math.pi*now/self.cfg['scan_period_s'])
            yaw=base_yaw+float(np.clip(delta,-self.cfg['scan_yaw_rad'],self.cfg['scan_yaw_rad'])) if entry else observed_yaw
        if entry and not self.entry_complete and entry.get('fixed_yaw',False):yaw=base_yaw
        self.search_phase=('ENTRY_FORWARD_SCAN' if entry and not self.entry_complete and self.index<=entry.get('forward_end_index',-1) else 'WAIT_ROVER_STRAIGHT' if waiting else 'ENTRY_LEFT_SCAN' if not self.entry_complete else
            'WAIT_STRAIGHT' if entry and self.index==len(path)-1 and np.linalg.norm(error)<self.cfg['waypoint_tolerance_m'] else
            'FORWARD_SCAN' if entry else 'PATROL_SCAN')
        e=math.atan2(math.sin(yaw-a['yaw']),math.cos(yaw-a['yaw']))
        goal=s['z']+error[2];self.height+=float(np.clip(goal-self.height,-self.cfg['vertical_speed_mps']*dt,self.cfg['vertical_speed_mps']*dt))
        cmd=dict(action='hover',vx=float(body[0]),vy=float(body[1]),height=self.height,yaw_rate=float(np.clip(e,-.8,.8)))
        self.fsm.last_sent_command=cmd
        return self.envelope(cmd,now)
    def envelope(self,cmd,now):
        return dict(cmd,vz=0.,stamp=now,valid_until=now+.15,valid=True,phase='APPROACH',mode='hover',
            mission_id='M3',task=self.plan['rover']['id'],run_id=self.run_id,source_epoch=self.epoch,
            m3_complete=self.done,disarm_confirmed=self.disarm_confirmed,
            tof_triggered_at=self.cutoff_at,tracking=dict(phase='CUTOFF' if self.terminal else self.fsm.state if self.approaching else self.search_phase,
                entry_complete=self.entry_complete,patrol_index=self.index,target_segment=(self.plan.get('entry') or {}).get('target_segment'),
                road_alignment=dict(self.road.report,control_enabled=self.cfg['road_yaw_correction']),
                route_match=self.route_match,rover_start_known=False,tof=self.fsm.tof_stop.status,
                prediction=self.fsm.prediction_geometry,marker_id=self.c['marker_id']))
