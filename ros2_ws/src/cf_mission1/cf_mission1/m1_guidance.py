"""M1 guidance: JSON route plus marker/gate visual controllers."""
import numpy as np
from .mission import Mission1
from .reference import vision_age_ok


class M1Guidance(Mission1):
    def __init__(self, reference, cfg):
        super().__init__(reference,cfg)
        self.external_marker_completion=True
        self.path_trigger_mode=reference.mode=='marker_sequence'
        from .sequence_guidance import SequenceGuidance
        self.sequence=SequenceGuidance(cfg) if self.path_trigger_mode else None
        from .gate_guidance import GateGuidance
        self.gate_guidance=GateGuidance(cfg) if reference.gate and self.path_trigger_mode else None

    def observe(self, obs, state, now):
        # This trial uses a surveyed upright facing direction. At ~20px code
        # size planar PnP normals are ambiguous; servo translation from PnP,
        # but do not rotate a 1m standoff vector with that unstable normal.
        if self.target['kind']=='gate' and self.gate_guidance is not None:
            return self.gate_guidance.observe(self,obs,state,now)
        if self.sequence is not None:
            return self.sequence.observe(self,obs,state,now)
        from dataclasses import replace
        normal=np.asarray(self.target['normal'],float)
        normal/=np.linalg.norm(normal)
        obs=replace(obs,normal_body=state.R_arena_body.T@normal)
        return super().observe(obs,state,now)

    def sequence_error(self, state, now):
        return self.sequence.error(self,state,now)

    def sequence_command(self,state,now):
        return self.sequence.guide(self,state,now)

    def command(self, now, state, error=None):
        if (self.point['event_type'] == 'OBSERVE_MARKER' and self.phase == 'TRANSIT'
                and self.count >= 3 and self.observation is not None
                and vision_age_ok(self.cfg,now-self.observation.stamp,self.cfg['vision_timeout'])):
            self.phase='SERVO'
        return super().command(now,state,error)

    def advance(self):
        if self.sequence is not None:
            self.sequence.reset()
        if self.index == len(self.ref.points)-1:
            # Keep visual servo active at the last marker for the timed hold.
            self.phase = 'SERVO'
            self.completed = list(dict.fromkeys(self.completed))
            self.dwell = None
        else:
            super().advance()


