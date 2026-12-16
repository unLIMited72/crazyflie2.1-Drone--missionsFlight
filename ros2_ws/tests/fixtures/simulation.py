"""Deterministic kinematic integration harness; not a Crazyflie dynamics SITL."""
import copy
import json
import math
from pathlib import Path
import numpy as np
from cf_mission1.geometry import rz
from cf_mission1.reference import Reference, load_settings
from cf_mission1.runtime import Runtime
from cf_mission1.perception import Observation


def fixture():
    root = Path(__file__).resolve().parents[2]
    cfg = load_settings(root/'config/mission1.json')
    cfg['camera'].update(R_body_camera=[[0,0,1],[-1,0,0],[0,-1,0]],
                         t_body_camera=[0,0,0], extrinsics_verified=True, metric_verified=True)
    cfg['registration'] = dict(arena_start=[2,4,1.5],yaw=0.,verified=True)
    cfg.update(camera_latency_s=0., gate_contour_verified=True, gate_blind_timeout=20., search_timeout=25.)
    markers = [dict(id='m0',kind='marker',marker_id=7,position=[4,4,1.5],normal=[-1,0,0],
                    code_size=.24,standoff=1.,measured=False),
               dict(id='m1',kind='marker',marker_id=19,position=[5,5,1.5],normal=[-1,0,0],
                    code_size=.24,standoff=1.,measured=False)]
    gate = dict(id='gate12',kind='gate',position=[7,5,1.5],normal=[1,0,0],width=1.8,
                height=1.8,frame=.1,thickness=.1,approach=2.,measured=False)
    points = [dict(position=p,yaw=0.,mission_id='M1',event_type=e,object_id=o) for p,e,o in [
        ([2,4,1.5],'START','start'), ([3,4,1.5],'OBSERVE_MARKER','m0'),
        ([4,5,1.5],'OBSERVE_MARKER','m1'), ([5,5,1.5],'APPROACH','gate12'),
        ([7,5,1.5],'CROSS_GATE','gate12'), ([9,5,1.5],'EXIT','gate12')]]
    data = dict(version=1,frame_id='arena',configuration=dict(objects=markers+[gate],
                bounds=[[0,0,0],[12,10,4]],limits=dict(speed=.3,map_error=.02)),
                path=dict(points=points),samples=[])
    return Reference(data),cfg


def telemetry_rows(t, position, velocity, yaw, reset=2, overrides=None):
    health = (1<<24)|(1<<25)|(1<<27)
    blocks = {
        'A':{**{'stateEstimate.'+a:float(v) for a,v in zip('xyz',position)},
             **{'stateEstimate.v'+a:float(v) for a,v in zip('xyz',velocity)}},
        'B':dict(zip(['stateEstimate.q'+a for a in 'xyzw'],[0.,0.,math.sin(yaw/2),math.cos(yaw/2)])),
        'C':dict(zip(['gyro.x','gyro.y','gyro.z','kalman.statePX','kalman.statePY','kalman.statePZ'],[0.]*6)),
        'D':{'ddHealth.flowHealth':health},
        'E':{'ddHealth.tofHealth':health,'range.zrange':int(position[2]*1000)},
        'F':{'ddHealth.ekfResetCnt':reset,'ddHealth.estimator':2,'ddHealth.ekfBounds':1,
             'kalman.varX':.01,'kalman.varY':.01,'kalman.varZ':.001},
        'G':{'ddSafety.flags':1,'supervisor.info':(1<<3)|(1<<4),'pm.vbat':4.,'pm.state':0},
        'H':{'ddHealth.uptimeMs':int(t*1000)}}
    for b, values in (overrides or {}).items():
        blocks[b].update(values)
    for b, data in blocks.items():
        yield dict(event='sample',block=b,host_monotonic_ns=round(t*1e9),
                   firmware_timestamp_ms24=round(t*1000)&0xffffff,data=data,accepted=True)


def run(output):
    ref,cfg = fixture()
    runtime = Runtime(ref,cfg)
    position = np.array([2.,4.,1.5])
    velocity = np.zeros(3)
    yaw = 0.
    dt = .05
    phases = []
    with output.open('x') as f:
        for i in range(4000):
            now = 1.+i*dt
            # Deliberately useless raw XY; only velocity and EKF height are consumed.
            raw_position = position+np.array([20.,-10.,0.])
            measured_v = velocity+np.array([.003,-.002,0.])
            for row in telemetry_rows(now,raw_position,measured_v,yaw):
                runtime.telemetry(row)
            state, error = runtime.estimator.update(now)
            if state is not None and i%2 == 0:
                target = runtime.mission.target
                body = rz(yaw).T @ (np.array(target['position'])-position)
                normal = rz(yaw).T @ np.array(target['normal'])
                if target['kind'] == 'gate':
                    normal = -normal
                if body[0] > .15 and abs(math.atan2(body[1],body[0])) < .7:
                    obs = Observation(target['kind'],target['id'],i,now,state.epoch,body,normal,.2)
                    runtime.mission.observe(obs,state,now)
            runtime.last_image_stamp = now  # synthetic camera stream is alive even with no detection
            command = runtime.tick(now)
            if not phases or phases[-1] != command['phase']:
                phases.append(command['phase'])
            f.write(json.dumps(dict(time=now,truth=position.tolist(),**command))+'\n')
            if not command['valid']:
                raise AssertionError(command['reason'])
            desired = rz(yaw) @ np.array([command['vx'],command['vy'],0.])
            desired[2] = np.clip(2*(command['height']-position[2]),-.3,.3)
            velocity += .3*(desired-velocity)
            position += velocity*dt
            yaw += command['yaw_rate']*dt
            if command['phase'] == 'COMPLETE':
                return dict(status='PASS',seconds=now-1,completed=command['completed'],
                            phases=phases,final_position=position.tolist(),
                            scope='kinematic closed loop with synthetic relative observations; not flight validation')
    raise AssertionError('mission did not finish within 200 seconds')
