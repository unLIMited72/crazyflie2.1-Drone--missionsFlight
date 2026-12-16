"""Independent near-ground evidence shared by runtime and transmitter."""
import numpy as np
from .telemetry import health_ok


class LandingEvidence:
    """Near-floor cutoff evidence, not an independent physical contact sensor."""
    def __init__(self):
        self.since = None
        self.last_sample = None
        self.current_valid = False
        self.checks = {}

    def update(self, now, estimator, state, height, floor_local, cfg):
        e = estimator.blocks.get('E')
        vertical_only=cfg.get('landing_velocity_mode','xyz')=='vertical'
        speed=None if state is None else (abs(state.velocity[2]) if vertical_only else np.linalg.norm(state.velocity))
        speed_limit=cfg.get('landing_vertical_speed_max_mps',.08) if vertical_only else .05
        self.checks=dict(
            telemetry_available=e is not None and state is not None,
            tof_valid=e is not None and health_ok(e[2]['ddHealth.tofHealth'],now-e[0],.3*estimator.delay_multiplier),
            range_low=e is not None and 0 < e[2]['range.zrange']/1000 <= cfg['landing_tof_max_m'],
            onboard_height_low=state is not None and abs(state.ekf_z-floor_local) <= cfg['landing_height_tolerance_m'],
            speed_low=speed is not None and speed <= speed_limit,
            target_low=height <= floor_local-.01)
        self.diagnostics=dict(arena_height=None if state is None else float(state.position[2]),
                              arena_height_used_for_cutoff=False)
        self.checks={key:bool(value) for key,value in self.checks.items()}
        valid=all(self.checks.values())
        self.current_valid = bool(valid)
        if not valid:
            self.since = None
            return False
        if self.last_sample == e[0]:
            return False
        self.last_sample = e[0]
        self.since = now if self.since is None else self.since
        return now-self.since >= cfg['landing_settle_s']


