"""Independent transmitter-side TTL, ownership, telemetry and landing guard."""
import math
from .telemetry import HostEstimator
from .landing_evidence import LandingEvidence


class FlightGuard:
    def __init__(self,cfg):
        self.cfg=cfg
        from .landing_guidance import settings as landing_settings
        self.landing_cfg=landing_settings(cfg)
        self.last_rejection=None
        self.gate_seen=False
        self.gate_height=None
        self.gate_braking=False
        self.gate_last_speed=0.
        self.gate_speed_limit=cfg.get('gate_speed_limit',cfg['speed'])
        if ('gate_speed_limit' in cfg and (type(self.gate_speed_limit) not in (float,int) or
                not math.isfinite(self.gate_speed_limit) or not 0<self.gate_speed_limit<=.5)):
            raise ValueError('invalid gate_speed_limit')
        self.watchdog_timeout_s=cfg.get('command_watchdog_s',.15)
        if (type(self.watchdog_timeout_s) not in (int,float) or
                not math.isfinite(self.watchdog_timeout_s) or self.watchdog_timeout_s<=0):
            raise ValueError('command_watchdog_s must be positive and finite')
        self.estimator=HostEstimator(dict(cfg,require_motor_permission=False))
        self.owner=None
        self.epoch=None
        self.last_stamp=-math.inf
        self.fault=None
        self.floor_local=None
        self.land=LandingEvidence()
        self.cutoff_ready=False
        self.finished=False
        self.horizontal_ready=not cfg["trial"].get("vertical_takeoff",False)
        self.horizontal_since=None
        self.armed_at=None
        self.hover_started=False
        self.last_hover_height=None
        self.link_hold_since=None
        self.link_hold_height=None

    def watchdog_expired(self, last_sent, now):
        return (not self.finished and last_sent is not None and
                now-last_sent>self.watchdog_timeout_s)

    def accept(self,c,now):
        self.last_rejection=None
        if self.fault or (self.finished and c.get('action')!='stop'):
            return False
        if not c.get('valid'):
            # Continue estimation during the intentional ARM-to-takeoff wait.
            if self.owner is not None and not self.hover_started:
                self.estimator.update(now)
            return False
        if c.get('mode')=='link_hold':
            return self.accept_link_hold(c,now)
        vertical=self.cfg['trial'].get('vertical_takeoff',False)
        level=c.get('mode') in ('level_height','takeoff_hover')
        if c.get('mode')=='takeoff_hover' and not self.cfg['trial'].get('motion_commander_takeoff',False):
            return False
        self.estimator.vertical_only=vertical and (c.get('action')=='arm' or level or
            (not self.horizontal_ready and c.get('action')=='stop'))
        self.estimator.allow_ground_tof_invalid=(c.get('action')=='arm' or
            (level and c.get('phase')=='TAKEOFF' and self.floor_local is not None and
             'A' in self.estimator.blocks and
             self.estimator.blocks['A'][2]['stateEstimate.z']-self.floor_local<=.10))
        state,error=self.estimator.update(now)
        if state is None:
            return False
        if self.estimator.tof_degraded:
            from .link_recovery import gate_tof_continuation_allowed
            if not (c.get('mode') in ('gate_cross','gate_brake','gate_recover') and self.gate_seen
                    and gate_tof_continuation_allowed(self.estimator,now,self.gate_height)):
                return False
        try:
            stamp=float(c['stamp']);until=float(c['valid_until'])
            if not all(math.isfinite(x) for x in (stamp,until)) or not stamp<=now<until or until-stamp>.151 or stamp<=self.last_stamp:
                return False
            action=c['action']
            if c['source_epoch'] != self.estimator.epoch:
                return False
            if not isinstance(c['run_id'],str) or not c['run_id']:
                return False
            if self.owner is not None and (c['run_id']!=self.owner or self.epoch!=c['source_epoch']):
                return False
            t=self.cfg['trial'];g=self.estimator.blocks['G'][2]
            if vertical and not self.horizontal_ready:
                speed=math.sqrt(sum(self.estimator.blocks['A'][2]['stateEstimate.v'+a]**2 for a in 'xyz'))
                if (speed<=t.get('airborne_speed_limit',.35) and
                        abs(state.position[2]-t.get('takeoff_height_m',1.))<(.10 if t.get('immediate_approach_after_takeoff',False) else .03)):
                    self.horizontal_since=now if self.horizontal_since is None else self.horizontal_since
                    if (t.get('immediate_approach_after_takeoff',False) or now-self.horizontal_since>=.5):
                        self.horizontal_ready=True
                else:self.horizontal_since=None
            if action=='arm':
                if self.owner is not None or c['phase']!='ARMING' or int(g['supervisor.info'])&(1<<4):
                    return False
                tof=self.estimator.blocks['E'][2]['range.zrange']/1000
                if (not vertical and not 0<=tof<=t['landing_tof_max_m']) or abs(state.ekf_z-t['ground_body_z'])>t['landing_height_tolerance_m']:
                    return False
                reference=c.get('ground_reference')
                floor=state.ekf_z
                if self.cfg.get('require_shared_ground_reference',False) and reference is None:return False
                if reference is not None:
                    ground_stamp=float(reference['stamp']);floor=float(reference['z'])
                    if (not math.isfinite(ground_stamp) or not math.isfinite(floor) or
                            not 0<=now-ground_stamp<=.15*self.estimator.delay_multiplier or
                            abs(floor-state.ekf_z)>.02 or
                            not any(abs(t-ground_stamp)<1e-8 and abs(z-floor)<1e-8 and epoch==self.estimator.epoch
                                    for t,z,epoch in self.estimator.ground_samples)):
                        return False
                self.owner,self.epoch=c['run_id'],c['source_epoch']
                self.floor_local=floor
                self.armed_at=now
            elif action in ('hover','stop'):
                if self.owner is None:
                    return False
                values=[float(c[k]) for k in ('vx','vy','vz','height','yaw_rate')]
                if not all(math.isfinite(v) for v in values):return False
                vx,vy,vz,height,rate=values
                speed_limit=self.cfg['speed'];yaw_limit=self.cfg['yaw_rate']
                if c.get('mission_id')=='M2':
                    chain=self.cfg.get('mission_chain',{})
                    if not chain.get('enabled') or c.get('task') not in chain.get('ring_ids',[]) or c.get('phase')!='APPROACH' or c.get('mode')!='hover':return False
                    speed_limit=max(self.cfg['m2']['approach_speed_mps'],self.cfg['m2']['cross_speed_mps'])
                    yaw_limit=self.cfg['m2']['yaw_rate_rps']
                mode=c.get('mode')
                if mode in ('gate_cross','gate_brake','gate_recover'):
                    tracking=c.get('tracking') or {}
                    allowed_phase={'gate_cross':('GATE_CROSS',),'gate_brake':('GATE_BRAKE','GATE_STOP'),'gate_recover':('GATE_RECOVER',)}[mode]
                    if (action!='hover' or c['phase']!='APPROACH' or not self.cfg.get('gate_object_id')
                            or c.get('task')!=self.cfg['gate_object_id']
                            or tracking.get('guidance_phase') not in allowed_phase
                            or tracking.get('gate_pose_frozen') is not True
                            or tracking.get('collision_frame')!='visual_gate_local'
                            or tracking.get('local_path_rejection') is not None
                            or tracking.get('observation_count',0)<self.cfg.get('gate_guidance',{}).get('min_observations',5)):
                        return False
                    if mode=='gate_cross':
                        if self.gate_braking:return False
                        speed_limit=self.gate_speed_limit
                    elif mode=='gate_brake':
                        if not self.gate_seen:return False
                        speed_limit=min(self.gate_speed_limit,self.gate_last_speed)
                    else:
                        if abs(vx)+abs(vy)+abs(vz)+abs(rate)>1e-9:return False
                        speed_limit=0.
                    frozen=tracking.get('frozen_height_m')
                    if frozen is None or not math.isfinite(frozen) or abs(height-frozen)>.04:return False
                    if self.gate_height is not None and abs(frozen-self.gate_height)>1e-8:return False
                if (math.hypot(vx,vy)>speed_limit+1e-6 or abs(rate)>yaw_limit+1e-6 or
                        height<self.floor_local-.031 or height>self.cfg['trial']['max_local_height_m']):
                    return False
                if action=='hover':
                    if c['phase'] not in ('TAKEOFF','AIRBORNE_CHECK','APPROACH','HOLD','LAND'):
                        return False
                    if vertical:
                        if level:
                            if c['phase'] not in ('TAKEOFF','AIRBORNE_CHECK','APPROACH','LAND') or abs(vx)+abs(vy)+abs(rate)>1e-9:
                                return False
                            if height>self.floor_local+t.get('takeoff_height_m',1.)+.05:
                                return False
                            if c['phase']!='LAND' and now-self.armed_at>20.:
                                return False
                        elif not self.horizontal_ready:
                            return False
                    if not int(g['ddSafety.flags'])&1 or not int(g['supervisor.info'])&(1<<3):
                        return False
                    if c['phase']=='LAND':
                        from .landing_guidance import height_command_reason
                        self.last_rejection=height_command_reason(height,state.ekf_z,self.floor_local,t,self.landing_cfg,negative_tolerance=self.landing_cfg['negative_error_recovery_m'])
                        if self.last_rejection:return False
                        self.cutoff_ready=self.land.update(now,self.estimator,state,height,self.floor_local,t)
                else:
                    # Re-evaluate current independent sensor data. Do not accept a
                    # remote phase string alone as proof that motors may be stopped.
                    ready=self.land.update(now,self.estimator,state,height,self.floor_local,t)
                    if c['phase'] not in ('STOPPING','DONE') or not (ready or (self.cutoff_ready and self.land.current_valid)):return False
                    # cached ready only survives fresh low-ground evidence
                    if (self.estimator.blocks['E'][2]['range.zrange']/1000>t['landing_tof_max_m'] or
                            abs(state.ekf_z-self.floor_local)>t['landing_height_tolerance_m']):return False
                    self.finished=True
            else:
                return False
        except (KeyError,TypeError,ValueError):
            return False
        if action=='hover':
            self.hover_started=True
            self.last_hover_height=float(c['height'])
            self.link_hold_since=None
            self.link_hold_height=None
        if c.get('mode') in ('gate_cross','gate_brake','gate_recover'):
            self.gate_seen=True
            self.gate_height=c['tracking']['frozen_height_m']
            self.gate_braking=self.gate_braking or c['mode']=='gate_brake'
            self.gate_last_speed=math.hypot(c['vx'],c['vy'])
        self.last_stamp=stamp
        return True

    def accept_link_hold(self,c,now):
        from .link_recovery import hold_allowed
        if not self.hover_started or self.owner is None or self.finished:
            return False
        try:
            stamp=float(c['stamp']);until=float(c['valid_until']);height=float(c['height'])
            values=[float(c[k]) for k in ('vx','vy','vz','yaw_rate')]
            if (not all(math.isfinite(v) for v in [stamp,until,height,*values]) or
                    not stamp<=now<until or until-stamp>.151 or stamp<=self.last_stamp or
                    c['action']!='hover' or c['source_epoch']!=self.epoch or self.estimator.epoch!=self.epoch or
                    c['run_id']!=self.owner or any(v!=0 for v in values) or
                    c['phase'] not in ('TAKEOFF','AIRBORNE_CHECK','APPROACH','HOLD','LAND')):
                return False
            since=now if self.link_hold_since is None else self.link_hold_since
            if not hold_allowed(self.estimator,now,since):return False
            reference=self.last_hover_height if self.link_hold_height is None else self.link_hold_height
            if (abs(height-reference)>(.03 if self.link_hold_height is None else 1e-8) or
                    not self.floor_local-.031<=height<=self.cfg['trial']['max_local_height_m']):return False
            g=self.estimator.blocks['G'][2]
            if not int(g['ddSafety.flags'])&1 or not int(g['supervisor.info'])&(1<<3):return False
        except (KeyError,TypeError,ValueError):return False
        self.land.since=None
        self.land.current_valid=False
        self.cutoff_ready=False
        self.link_hold_since=since
        self.link_hold_height=height
        self.estimator.link_pause_active=True
        self.last_stamp=stamp
        return True
