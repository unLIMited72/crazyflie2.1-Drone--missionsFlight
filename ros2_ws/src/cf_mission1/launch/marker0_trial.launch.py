"""Legacy entry point; shares the canonical M1 launch implementation."""
from cf_mission1.ros_launch import generate_launch_description as _launch

def generate_launch_description():
    return _launch(default_mode="marker_trial")
