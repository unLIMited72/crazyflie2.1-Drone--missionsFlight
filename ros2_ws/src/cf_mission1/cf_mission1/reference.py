"""Import arena_planner JSON without interpreting arrival events as success."""
import json
import copy
import math
from pathlib import Path
import numpy as np
from .geometry import vec, rotation


MARKER_WIDTH_M = 0.21
MARKER_HEIGHT_M = 0.20


def apply_marker_dimensions(marker):
    """Fixed physical black-border dimensions; imported size fields are ignored."""
    marker.update(code_width=MARKER_WIDTH_M, code_height=MARKER_HEIGHT_M,
                  code_size=max(MARKER_WIDTH_M, MARKER_HEIGHT_M))


class Reference:
    def __init__(self, data, mode="full"):
        if data.get('frame_id') != 'arena' or data.get('version') != 1:
            raise ValueError('arena reference version 1 required')
        data = copy.deepcopy(data)
        for marker in data['configuration']['objects']:
            if marker['kind'] == 'marker':
                apply_marker_dimensions(marker)
        self.data = data
        self.config = data['configuration']
        self.objects = {o['id']: o for o in self.config['objects']}
        self.points = [p for p in data['path']['points'] if p['mission_id'] == 'M1']
        self.samples = [p for p in data['samples'] if p['mission_id'] == 'M1']
        if not self.points or self.points[0]['event_type'] != 'START':
            raise ValueError('M1 START required (airborne reference)')
        gates = [p for p in self.points if p['event_type'] == 'CROSS_GATE']
        self.mode = mode
        if mode not in ('full', 'marker_trial', 'marker_sequence'):
            raise ValueError('unknown reference mode')
        if mode == 'marker_trial':
            if gates or len([p for p in self.points if p['event_type'] == 'OBSERVE_MARKER']) != 1 or self.points[-1]['event_type'] != 'OBSERVE_MARKER':
                raise ValueError('marker_trial requires one terminal marker and no gate')
        elif mode == 'marker_sequence':
            if self.points[-1]['event_type'] not in ('OBSERVE_MARKER','EXIT') or any(
                    p['event_type'] not in ('START','TRANSIT','WAYPOINT','OBSERVE_MARKER','APPROACH','CROSS_GATE','EXIT') for p in self.points):
                raise ValueError('M1 sequence must end at a marker or gate exit')
            gate_events=[p['event_type'] for p in self.points if p['event_type'] in ('APPROACH','CROSS_GATE','EXIT')]
            if gate_events and (gate_events!=['APPROACH','CROSS_GATE','EXIT'] or self.points[-1]['event_type']!='EXIT' or len({p['object_id'] for p in self.points if p['event_type'] in gate_events})!=1):
                raise ValueError('one ordered terminal gate approach/cross/exit required')
            if any(p['event_type'] == 'START' for p in self.points[1:]):
                raise ValueError('multiple START events')
        elif len(gates) != 1 or self.points[-1]['event_type'] != 'EXIT':
            raise ValueError('M1 requires one terminal CROSS_GATE followed by EXIT')
        self.gate = self.objects[gates[0]['object_id']] if gates else None
        self.markers = [self.objects[p['object_id']] for p in self.points
                        if p['event_type'] == 'OBSERVE_MARKER']
        if not self.markers and not (mode=='marker_sequence' and self.gate):
            raise ValueError('M1 marker tasks required')
        if mode == 'marker_sequence':
            allowed={'start','marker','wall','pillar','no_fly','gate','ring','waypoint','rover'}
            if any(o['kind'] not in allowed for o in self.config['objects']):
                raise ValueError('unsupported map geometry; use prepare_m1_sequence to expand R3 structures')
            if len(self.objects)!=len(self.config['objects']):
                raise ValueError('duplicate object IDs')
            for p in self.points[1:]:
                target=self.objects[p['object_id']]
                if target['kind'] not in ('marker','gate'):
                    raise ValueError('sequence waypoints must lead to a marker')
                if p['event_type']=='OBSERVE_MARKER':
                    dwell=target.get('alignment_hold_s',0.)
                    if not isinstance(dwell,(int,float)) or not math.isfinite(dwell) or dwell<0:
                        raise ValueError('invalid marker alignment hold')
                    normal=vec(target['normal']);norm=np.linalg.norm(normal)
                    if norm<1e-6:
                        raise ValueError('invalid marker normal')
                    expected=vec(target['position'])+normal/norm*target['standoff']
                    if not np.allclose(vec(p['position']),expected,atol=1e-6):
                        raise ValueError('standoff changed without replanning; prepare the bundle again')
        if mode=='marker_sequence' and self.gate:
            g=self.gate
            for key in ('width','height','thickness','frame','approach'):
                if type(g.get(key)) not in (float,int) or not math.isfinite(g[key]) or g[key]<=0:raise ValueError('invalid gate '+key)
            normal=vec(g['normal'])
            if not np.isclose(np.linalg.norm(normal),1.) or abs(normal[2])>.01:raise ValueError('upright unit gate normal required')
            radius=self.config['limits']['body_radius']
            if min(g['width'],g['height'])<=2*radius:raise ValueError('gate smaller than physical body')
            approach=next(p for p in self.points if p['event_type']=='APPROACH')
            cross=next(p for p in self.points if p['event_type']=='CROSS_GATE')
            if not np.allclose(cross['position'],g['position']) or not np.allclose(approach['position'],vec(g['position'])-normal*g['approach']):raise ValueError('gate path geometry mismatch')
            exit_distance=float((vec(self.points[-1]['position'])-vec(g['position']))@normal)
            if g.get('handoff_to_m2'):
                if exit_distance+1e-9<g['thickness']/2+radius+g.get('handoff_exit_clearance_m',.05):
                    raise ValueError('insufficient M1 to M2 body clearance at exit')
            elif exit_distance<=g['thickness']/2+radius+.3:raise ValueError('insufficient gate exit braking space')
        for p in self.points:
            vec(p['position'])
            if not math.isfinite(p['yaw']):
                raise ValueError('invalid path yaw')
        # Preserve all intermediate planner points, including avoidance waypoints.
        for s in self.samples:
            vec([s[k] for k in ('x', 'y', 'z')])
        times = [s['timestamp'] for s in self.samples]
        if any(b <= a for a, b in zip(times, times[1:])):
            raise ValueError('reference timestamps must increase')

    @classmethod
    def load(cls, path, mode="full"):
        return cls(json.loads(Path(path).read_text()), mode=mode)

    def readiness(self, cfg):
        issues = []
        ids = [o.get('marker_id') for o in self.markers]
        if any(type(i) is not int or not 0 <= i < 50 for i in ids):
            issues.append('M1 marker IDs must be explicitly assigned (DICT_4X4_50)')
        if len(set(ids)) != len(ids):
            issues.append('M1 marker IDs must be unique')
        for o in self.markers:
            try:
                marker_dimensions(o)
            except ValueError as exc:
                issues.append(f"{o['id']}: {exc}")
        try:
            rotation(cfg['camera']['R_body_camera'])
            vec(cfg['camera']['t_body_camera'])
        except (KeyError, ValueError, TypeError):
            issues.append('camera-to-body extrinsics are unmeasured/missing')
        if not cfg['registration'].get('verified') and not assumption_accepted(cfg,'registration'):
            issues.append('local-to-arena position/yaw registration is unverified')
        for key in ('extrinsics_verified', 'metric_verified'):
            if not cfg['camera'].get(key) and not assumption_accepted(cfg,'camera.'+key):
                issues.append('camera.' + key + ' is false')
        if self.mode == 'full' and not cfg.get('gate_contour_verified'):
            issues.append('gate contour/opening association is unverified')
        if cfg.get('camera_latency_s') is None:
            issues.append('camera latency must be measured/configured')
        return issues


def load_settings(path):
    cfg = json.loads(Path(path).read_text())
    cfg['camera_file'] = str((Path(path).parent / cfg['camera_file']).resolve())
    for name in ('speed', 'acceleration', 'yaw_rate', 'vision_timeout', 'max_odom_sigma',
                 'search_timeout', 'dwell_s', 'gate_blind_timeout'):
        if not math.isfinite(cfg[name]) or cfg[name] <= 0:
            raise ValueError(f'invalid {name}')
    vec(cfg['registration']['arena_start'])
    if not math.isfinite(cfg['registration']['yaw']):
        raise ValueError('invalid registration yaw')
    latency = cfg.get('camera_latency_s')
    if latency is not None and (not math.isfinite(latency) or not 0 <= latency <= .3):
        raise ValueError('camera latency outside supported [0,.3] seconds')
    return cfg


def marker_dimensions(marker):
    """Fixed decoded TL/TR/BR/BL axes, including black border, excluding white margin."""
    return MARKER_WIDTH_M, MARKER_HEIGHT_M


def assumption_accepted(cfg, key):
    """Operator-accepted experimental assumptions are distinct from measurements."""
    experiment=cfg.get('experimental',{})
    return (experiment.get('enabled') is True and
            key in experiment.get('accepted_assumptions',[]))


def vision_age_ok(cfg, age, limit):
    """Optional image-age limit; clock ordering is still required."""
    return math.isfinite(age) and age >= 0 and (not cfg.get('vision_age_checks',True) or age <= limit)
