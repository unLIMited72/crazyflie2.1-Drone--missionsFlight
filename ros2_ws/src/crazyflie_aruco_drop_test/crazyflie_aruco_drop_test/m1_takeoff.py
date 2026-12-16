"""M1Runtime TAKEOFF logic adapted without the arena/mission manager dependency.
Source: cf_mission1/m1_runtime.py TAKEOFF, immediate_approach_after_takeoff branch.
Map registration cancels from local_target = ekf_z + target - arena_z;
freeze the resulting ground-referenced local target before arming.
"""
import math

def takeoff_step(height,target,dt,s,c):
    step=c['takeoff_speed_mps']*dt
    height+=max(-step,min(step,target-height))
    speed=math.sqrt(sum(s[k]**2 for k in ('vx','vy','vz')))
    reached=(abs(s['z']-target)<c['takeoff_arrival_tolerance_m']
             and abs(height-target)<c['takeoff_command_tolerance_m']
             and speed<=c['takeoff_arrival_speed_mps'] and s.get('flying',False))
    return dict(action='hover',mode='takeoff_hover',vx=0.,vy=0.,yaw_rate=0.,height=height),reached
