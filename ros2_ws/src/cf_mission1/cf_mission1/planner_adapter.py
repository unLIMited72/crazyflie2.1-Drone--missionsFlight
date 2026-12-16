"""Offline planner adapter: raw arena bounds, physical-body obstacle checks.

The external planner has no boundary-margin argument. Substitute its world
factory only during synchronous preparation, restoring both consumers on exit.
No external planner files or map dimensions are edited.
"""
import copy
import threading
import numpy as np

_LOCK = threading.RLock()


def generate(data):
    from arena_planner import planner, trajectory
    from arena_planner.geometry import CollisionWorld

    class WorldWithoutBoundaryMargin(CollisionWorld):
        def __init__(self, configuration):
            super().__init__(configuration)
            self.lo = np.asarray(configuration['bounds'][0], dtype=float)
            self.hi = np.asarray(configuration['bounds'][1], dtype=float)

    data=copy.deepcopy(data)
    data['limits']['margin']=0.
    data['limits']['map_error']=0.
    for obj in data['objects']:
        obj['clearance']=0.

    with _LOCK:
        original_planner, original_trajectory = planner.CollisionWorld, trajectory.CollisionWorld
        try:
            planner.CollisionWorld = trajectory.CollisionWorld = WorldWithoutBoundaryMargin
            return trajectory.generate(data)
        finally:
            planner.CollisionWorld, trajectory.CollisionWorld = original_planner, original_trajectory
