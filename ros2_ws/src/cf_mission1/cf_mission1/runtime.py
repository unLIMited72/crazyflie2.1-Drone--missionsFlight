"""Single-owner pipeline used by CLI, ROS, replay and tests."""
import math
import numpy as np
from .telemetry import HostEstimator
from .mission import Mission1
from .reference import vision_age_ok
from .perception import Perception
from .safety import corridor_reason
from .geometry import rz


class Runtime:
    def __init__(self, reference, cfg):
        issues = reference.readiness(cfg)
        if issues:
            raise ValueError('; '.join(issues))
        self.reference, self.cfg = reference, cfg
        self.estimator = HostEstimator(cfg)
        self.mission = Mission1(reference, cfg)
        self.perception = Perception(cfg)
        self.last_image_stamp = -math.inf
        self.frame = 0
        self.state = None
        self.error = 'waiting_for_telemetry'

    def telemetry(self, row):
        self.estimator.ingest(row)

    def image(self, image, received_at):
        if not hasattr(self,'vision_diagnostics'):
            self.vision_diagnostics=dict(frames=0,accepted=0,reasons={},targets={})
        d=self.vision_diagnostics
        d['frames']+=1
        d['target_id']=self.mission.target.get('marker_id',self.mission.target['id'])
        target_stats=d['targets'].setdefault(str(d['target_id']),dict(frames=0,accepted=0,reasons={}))
        target_stats['frames']+=1
        def rejected(reason):
            d['last_reason']=reason
            d['reasons'][reason]=d['reasons'].get(reason,0)+1
            target_stats['reasons'][reason]=target_stats['reasons'].get(reason,0)+1
            return 0
        stamp = received_at-self.cfg['camera_latency_s']
        if stamp <= self.last_image_stamp:
            return rejected('reordered_frame')
        self.last_image_stamp = stamp
        self.frame += 1
        state = self.estimator.at(stamp,check_age=self.cfg.get('vision_age_checks',True))
        if state is None:
            return rejected('no_associated_state')
        target=self.mission.target
        if target['kind']=='gate' and self.cfg.get('gate_perception',{}).get('mode')=='panel_opening':
            context=dict(state=state)
            gate=getattr(self.mission,'gate_guidance',None)
            if gate is not None:
                if gate.local_center is not None and gate.local_epoch==state.epoch:context['tracked_center_odom']=gate.local_center
                elif gate.center is not None and gate.count>=gate.cfg['min_observations']:context['tracked_center_odom']=gate.center
            observations=self.perception.detect(image,target,self.frame,stamp,state.epoch,gate_context=context)
        else:observations=self.perception.detect(image,target,self.frame,stamp,state.epoch)
        d['perception']=self.perception.diagnostics.copy()
        sequence=getattr(self.mission,'sequence',None)
        if sequence is not None:
            for bearing in self.perception.bearings:
                if sequence.observe_bearing(self.mission,bearing,state,received_at):
                    target_stats['bearing_frames']=target_stats.get('bearing_frames',0)+1
        if not observations:
            return rejected(self.perception.diagnostics.get('reason','no_pose'))
        gate=getattr(self.mission,'gate_guidance',None)
        if self.mission.target['kind']=='gate' and gate is not None:
            candidates=[];reasons=[]
            for obs in observations:
                reason=gate.association_reason(self.mission,obs,state)
                if reason:reasons.append(reason)
                else:candidates.append(obs)
            d['gate_candidate_rejections']=reasons
            if not candidates:return rejected(reasons[0])
            observations=candidates
        # One accepted hypothesis per frame; ambiguous distinct gate candidates rejected.
        if len(observations) > 1 and any(np.linalg.norm(o.relative_body-observations[0].relative_body) > .2
                                         for o in observations[1:]):
            return rejected('ambiguous_pose')
        for obs in sorted(observations, key=lambda o:o.error_px):
            if self.mission.observe(obs, state, received_at):
                if obs.kind == 'marker':
                    sequence=getattr(self.mission,'sequence',None)
                    if sequence is not None and sequence.usable(self.mission,state,received_at):
                        self.estimator.align_route(self.mission.target,self.mission.landmark_odom,
                                                   self.frame,sequence.cfg['alignment_step_m'])
                    elif sequence is None:
                        self.estimator.correct_anchor(self.mission.target, obs.relative_body, state, self.frame)
                d['accepted']+=1
                target_stats['accepted']+=1
                d['last_reason']='accepted'
                d['last_accepted_frame']=self.frame
                return 1
        sequence=getattr(self.mission,'sequence',None)
        gate=getattr(self.mission,'gate_guidance',None)
        return rejected(gate.diagnostic['reason'] if self.mission.target['kind']=='gate' and gate else sequence.diagnostic['reason'] if sequence else 'association_rejected')

    def tick(self, now):
        self.state, self.error = self.estimator.update(now)
        if not vision_age_ok(self.cfg,now-self.last_image_stamp,.5):
            command = self.mission.command(now, None, 'camera_stale_or_missing')
        else:
            command = self.mission.command(now, self.state, self.error)
        if self.state is not None and command['valid']:
            yaw = math.atan2(self.state.R_arena_body[1,0], self.state.R_arena_body[0,0])
            v = rz(yaw) @ np.array([command[k] for k in ('vx','vy','vz')])
            reason = (corridor_reason(self.reference, self.cfg, self.state, v) or
                      corridor_reason(self.reference, self.cfg, self.state, self.state.velocity))
            if reason:
                self.mission.fail(reason)
                command.update(valid=False, vx=0., vy=0., vz=0., yaw_rate=0.,
                               phase=self.mission.phase, reason=reason)
        command['calibration_id'] = self.perception.calibration.metadata.get('calibration_id', 'legacy')
        command['calibration_sha256'] = self.perception.calibration.sha256
        command['navigation'] = None if self.state is None else dict(
            arena_position=self.state.position.tolist(), host_odom=self.state.odom.tolist(),
            sigma_heuristic_m=self.state.sigma, epoch=self.state.epoch)
        return command
