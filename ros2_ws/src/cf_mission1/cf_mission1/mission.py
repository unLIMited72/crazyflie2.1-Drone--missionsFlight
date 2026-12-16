"""Event-gated path following; reference time never certifies task completion."""
from .reference import vision_age_ok
import math
import numpy as np
from .geometry import vec, limit, wrap, rz


class Mission1:
    def __init__(self, reference, cfg):
        self.ref, self.cfg = reference, cfg
        self.index = 1
        self.phase = 'TRANSIT'
        self.reason = ''
        self.completed = []
        self.observation = None
        self.landmark_odom = None
        self.normal = None
        self.last_frame = -1
        self.count = 0
        self.dwell = None
        self.search_since = None
        self.epoch = None
        self.gate_center = None
        self.gate_normal = None
        self.gate_start = None
        self.gate_previous = None
        self.crossed = False
        self.last_tick = None
        self.last_velocity = np.zeros(3)
        self.height = None
        self.last_yaw_rate = 0.
        self.failed = False

    @property
    def point(self):
        return self.ref.points[min(self.index, len(self.ref.points)-1)]

    @property
    def target(self):
        return self.ref.objects[self.point['object_id']]

    def observe(self, obs, state, now):
        if (self.failed or self.phase in ('COMPLETE', 'GATE_CROSS')
                or obs.epoch != state.epoch or obs.object_id != self.target['id']
                or obs.frame <= self.last_frame or not vision_age_ok(self.cfg,now-obs.stamp,self.cfg['vision_timeout'])):
            return False
        point = state.position + state.R_arena_body @ obs.relative_body
        normal = state.R_arena_body @ obs.normal_body
        expected = vec(self.target.get('normal', [1,0,0]))
        if self.target['kind'] == 'gate':
            normal = -normal  # crossing direction away from the visible face
        expected /= np.linalg.norm(expected)
        if (np.linalg.norm(point-vec(self.target['position'])) > self.cfg['map_innovation_limit']
                or np.dot(normal, expected) < .75 or abs(normal[2]) > .35):
            return False
        landmark = state.odom + state.R_arena_body @ obs.relative_body
        if self.landmark_odom is not None and np.linalg.norm(landmark-self.landmark_odom) > .3:
            self.count = 0
            return False
        if self.observation is None or (self.cfg.get('vision_age_checks',True) and
                                      obs.stamp-self.observation.stamp > self.cfg['vision_timeout']):
            self.count = 0
            self.dwell = None
        self.last_frame, self.observation = obs.frame, obs
        self.landmark_odom = landmark if self.landmark_odom is None else .7*self.landmark_odom+.3*landmark
        normal[2] = 0
        self.normal = normal / np.linalg.norm(normal)
        self.count += 1
        return True

    def advance(self):
        self.index += 1
        self.observation = None
        self.landmark_odom = None
        self.count = 0
        self.dwell = self.search_since = None
        self.phase = 'TRANSIT'

    def fail(self, reason):
        self.failed = True
        self.phase, self.reason = 'ABORT_HOLD', reason

    def command(self, now, state, error=None):
        base = dict(stamp=now, valid_until=now+.15, frame_id='body_heading_flu',
                    vx=0., vy=0., vz=0., height=None, yaw_rate=0.,
                    height_frame='onboard_local_z', mode='hover', valid=False,
                    phase=self.phase, reason=error or self.reason,
                    task=self.point['object_id'], completed=list(self.completed),
                    source_epoch=self.epoch)
        if state is None:
            # No trustworthy altitude => no valid hover setpoint can be synthesized.
            self.last_velocity[:] = 0
            self.dwell = None
            if self.epoch is not None:
                self.fail(error or 'state_unavailable')
            base.update(phase=self.phase, reason=error or self.reason)
            return base
        if self.epoch is None:
            self.epoch = state.epoch
        if state.epoch != self.epoch:
            self.fail('epoch_changed')
        if self.failed:
            base.update(phase=self.phase, reason=self.reason)
            return base
        dt = .05 if self.last_tick is None else now-self.last_tick
        if not 0 < dt <= .2:
            self.fail('control_timer_gap')
            base.update(phase=self.phase, reason=self.reason)
            return base
        self.last_tick = now
        desired_yaw = self.point['yaw']
        goal = vec(self.point['position'])
        error_position = goal-state.position
        near = np.linalg.norm(error_position) < self.cfg['position_tolerance']
        event = self.point['event_type']
        fresh = (self.observation is not None and
                 vision_age_ok(self.cfg,now-self.observation.stamp,self.cfg['vision_timeout']))
        yaw = math.atan2(state.R_arena_body[1,0], state.R_arena_body[0,0])
        settled = np.linalg.norm(state.velocity) < self.cfg['settle_speed']
        if self.phase == 'COMPLETE':
            error_position = np.zeros(3)
            desired_yaw = yaw
        elif self.phase == 'GATE_CROSS' and getattr(self,'gate_guidance',None) is None:
            error_position, desired_yaw = self.cross_gate(state, now)
        elif event == 'OBSERVE_MARKER' and getattr(self,'path_trigger_mode',False):
            error_position,desired_yaw=self.sequence_command(state,now)
        elif event == 'OBSERVE_MARKER':
            if near or self.phase in ('ACQUIRE', 'SERVO', 'VERIFY'):
                if fresh and self.count >= 3:
                    self.search_since = None
                else:
                    self.search_since = now if self.search_since is None else self.search_since
                    if now-self.search_since > self.cfg['search_timeout']:
                        self.fail('marker_timeout')
                if not fresh or self.count < 3:
                    self.phase = 'ACQUIRE'
                    error_position = np.zeros(3)
                    self.dwell = None
                else:
                    self.phase = 'SERVO'
                    goal_odom = self.landmark_odom + self.normal*self.target.get('standoff', .7)
                    error_position = goal_odom-state.odom
                    desired_yaw = math.atan2(-self.normal[1], -self.normal[0])
                    close = np.linalg.norm(error_position) < self.cfg['position_tolerance']
                    if close and settled and abs(wrap(desired_yaw-yaw)) < .12:
                        self.phase = 'VERIFY'
                        if self.dwell is None:
                            self.dwell = now
                        if not getattr(self,'external_marker_completion',False) and now-self.dwell >= self.cfg['dwell_s']:
                            self.completed.append(self.target['id'])
                            self.advance()
                            error_position = np.zeros(3)
                    else:
                        self.dwell = None
        elif self.target['kind']=='gate' and getattr(self,'gate_guidance',None) is not None and event in ('APPROACH','CROSS_GATE','EXIT'):
            error_position,desired_yaw=self.gate_guidance.guide(self,state,now)
            self.phase=self.gate_guidance.phase
        elif event == 'APPROACH' and self.target['kind'] == 'gate':
            if near or self.phase == 'GATE_ALIGN':
                self.phase = 'GATE_ALIGN'
                if self.search_since is None:
                    self.search_since = now
                if now-self.search_since > self.cfg['search_timeout']:
                    self.fail('gate_timeout_or_not_fully_visible')
                error_position = np.zeros(3)
                if fresh and self.count >= 5:
                    distance = self.target.get('approach', 1.)
                    error_position = self.landmark_odom-self.normal*distance-state.odom
                    desired_yaw = math.atan2(self.normal[1], self.normal[0])
                    if (np.linalg.norm(error_position) < self.cfg['position_tolerance']
                            and settled and abs(wrap(desired_yaw-yaw)) < .12):
                        if self.dwell is None:
                            self.dwell = now
                        if not getattr(self,'external_marker_completion',False) and now-self.dwell >= self.cfg['dwell_s']:
                            reserve = self.cfg['body_radius']
                            if min(self.target['width'], self.target['height'])/2 <= reserve:
                                self.fail('gate_clearance_insufficient')
                            else:
                                self.gate_center = self.landmark_odom.copy()
                                self.gate_normal = self.normal.copy()
                                self.gate_start = now
                                self.gate_previous = state.odom.copy()
                                self.phase = 'GATE_CROSS'
                    else:
                        self.dwell = None
                else:
                    self.dwell = None
        elif event in ('CROSS_GATE', 'EXIT'):
            self.fail('gate_cannot_complete_from_reference_event')
        elif near and (settled or getattr(self,'path_trigger_mode',False)):
            self.advance()
            if not getattr(self,'path_trigger_mode',False):
                error_position = np.zeros(3)
        if self.failed:
            base.update(phase=self.phase, reason=self.reason)
            return base
        speed = min(self.cfg['speed'], self.ref.config['limits']['speed'])
        height_speed=speed
        gate=getattr(self,'gate_guidance',None)
        gate_active=gate is not None and self.target['kind']=='gate' and gate.cross_started is not None
        if gate_active and gate.phase=='GATE_CROSS':
            speed=min(gate.cfg['speed_mps'],self.cfg.get('gate_speed_limit',speed))
            base['mode']='gate_cross'
        elif gate_active and gate.phase in ('GATE_BRAKE','GATE_STOP'):
            base['mode']='gate_brake'
        if getattr(self,'path_trigger_mode',False) and not state.flow_valid and not gate_active:
            speed=min(speed,self.sequence.cfg['degraded_speed_mps'])
        desired_v = limit(.8*error_position, speed)
        yaw_error = wrap(desired_yaw-yaw)
        # Turn in place before moving toward a new viewing direction.
        if abs(yaw_error) > .6:
            desired_v[:2] = 0
        acceleration=self.cfg['acceleration']
        gate=getattr(self,'gate_guidance',None)
        if gate is not None and self.target['kind']=='gate' and gate.phase in ('GATE_BRAKE','GATE_STOP'):
            acceleration=gate.cfg['brake_acceleration']
        velocity = self.last_velocity + limit(desired_v-self.last_velocity, acceleration*dt)
        if getattr(self,'path_trigger_mode',False) and not state.flow_valid and not gate_active:
            velocity=limit(velocity,self.sequence.cfg['degraded_speed_mps'])
        if gate_active:
            velocity[2]=0.  # Hover transmitter uses absolute height, not vz.
        self.last_velocity = velocity
        body = rz(yaw).T @ velocity  # hover firmware rotates horizontal velocities by yaw only
        # Absolute Z in current onboard epoch, adjusted from host height error.
        max_height=self.cfg.get('trial',{}).get('max_local_height_m',math.inf)
        target_height = min(gate.frozen_height if gate_active else state.ekf_z + error_position[2],max_height)
        if self.height is None:
            self.height = state.ekf_z
        self.height += float(np.clip(target_height-self.height, -min(speed,height_speed)*dt, min(speed,height_speed)*dt))
        self.height=min(self.height,max_height)
        rate = float(np.clip(1.2*yaw_error, -self.cfg['yaw_rate'], self.cfg['yaw_rate']))
        self.last_yaw_rate += float(np.clip(rate-self.last_yaw_rate, -dt, dt))
        base.update(vx=float(body[0]), vy=float(body[1]), vz=float(body[2]),
                    height=self.height, yaw_rate=self.last_yaw_rate, valid=True,
                    phase=self.phase, reason=self.reason, source_epoch=self.epoch,
                    completed=list(self.completed))
        return base

    def cross_gate(self, state, now):
        n, c = self.gate_normal, self.gate_center
        displacement = state.odom-c
        lateral = np.array([-n[1], n[0], 0.])
        reserve = self.cfg['body_radius']
        half_w, half_h = self.target['width']/2-reserve, self.target['height']/2-reserve
        before, after = float((self.gate_previous-c) @ n), float(displacement @ n)
        if (half_w <= 0 or half_h <= 0 or abs(displacement @ lateral) > half_w
                or abs(displacement[2]) > half_h or now-self.gate_start > self.cfg['gate_blind_timeout']):
            self.fail('gate_corridor_or_timeout')
            return np.zeros(3), math.atan2(n[1], n[0])
        if before < 0 <= after:
            hit = self.gate_previous+(state.odom-self.gate_previous)*(-before)/(after-before)
            if abs((hit-c) @ lateral) < half_w and abs(hit[2]-c[2]) < half_h:
                self.crossed = True
        self.gate_previous = state.odom.copy()
        exit_distance = self.target.get('approach', 1.)
        goal = c+n*exit_distance
        if self.crossed and after >= exit_distance-.08 and np.linalg.norm(state.velocity) < .08:
            self.phase = 'COMPLETE'
            self.completed.append(self.target['id'])
            self.reason = 'M1_COMPLETE_GATE_EXIT_CONFIRMED_BY_HOST_ODOMETRY'
        return goal-state.odom, math.atan2(n[1], n[0])
