"""End-to-end ground-start kinematic harness, optional rendered ArUco images."""
import json
import math
from pathlib import Path
import cv2
import numpy as np
from cf_mission1.reference import Reference,load_settings
from cf_mission1.trial import TrialRuntime
from cf_mission1.flight_guard import FlightGuard
from .simulation import telemetry_rows
from cf_mission1.geometry import rz
from cf_mission1.perception import Observation

ROOT=Path(__file__).resolve().parents[2]


def fixture():
    base=ROOT/'scenarios/marker0_approach/confirmed_dimensions'
    ref=Reference.load(base/'reference.json',mode='marker_trial')
    cfg=load_settings(base/'settings.json')
    cfg['camera'].update(R_body_camera=[[0,0,1],[-1,0,0],[0,-1,0]],t_body_camera=[0,0,0],
                         extrinsics_verified=True,metric_verified=True)
    cfg['registration']['verified']=True
    cfg['camera_latency_s']=0.
    cfg['trial']['landing_area_verified']=True
    cfg['trial']['marker_facing_verified']=True
    return ref,cfg


def render_marker(perception,target,position,yaw):
    """Project raw distorted corners; interior homography approximates lens warp.

    Synthetic raster tests exercise detector/PnP, not real lighting or motion blur.
    """
    w,h=target['code_width'],target['code_height']
    center=np.array(target['position'])
    normal=np.array(target['normal'],float);normal/=np.linalg.norm(normal)
    up=np.array([0.,0.,1.]);right=np.cross(up,normal)
    corners=center+np.array([-right*w/2+up*h/2,right*w/2+up*h/2,
                             right*w/2-up*h/2,-right*w/2-up*h/2])
    camera=(perception.Rbc.T@(rz(yaw).T@(corners-position).T-perception.tbc[:,None])).T
    image=np.full((160,160),255,np.uint8)
    if np.any(camera[:,2]<=.1):return image
    pixels,_=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),perception.K,perception.D)
    pixels=pixels.reshape(4,2).astype(np.float32)
    dictionary=perception.dictionary
    marker=(cv2.aruco.generateImageMarker(dictionary,target['marker_id'],120)
            if hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.drawMarker(dictionary,target['marker_id'],120))
    transform=cv2.getPerspectiveTransform(np.array([[0,0],[119,0],[119,119],[0,119]],np.float32),pixels)
    return cv2.warpPerspective(marker,transform,(160,160),flags=cv2.INTER_NEAREST,borderValue=255)


def render_gate(perception,target,position,yaw):
    """Synthetic upright frame with known clear inner dimensions."""
    center=np.asarray(target['position']);normal=np.asarray(target['normal'])
    up=np.array([0.,0.,1.]);right=np.cross(up,-normal)
    image=np.full((160,160),0 if target.get('opaque_panel') else 255,np.uint8)
    layers=((0.,255),) if target.get('opaque_panel') else ((target['frame'],0),(0.,255))
    for extra,color in layers:
        w=target['width']/2+extra;h=target['height']/2+extra
        corners=center+np.array([-right*w+up*h,right*w+up*h,right*w-up*h,-right*w-up*h])
        camera=(perception.Rbc.T@(rz(yaw).T@(corners-position).T-perception.tbc[:,None])).T
        if np.any(camera[:,2]<=.1):return np.full((160,160),255,np.uint8)
        pixels,_=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),perception.K,perception.D)
        cv2.fillConvexPoly(image,np.rint(pixels.reshape(4,2)).astype(np.int32),color)
    return image


def run(output,rendered=False,scenario_dir=None,prepared=None,expect_success=True,velocity_bias=None,hide_marker=None,flow_invalid=False,telemetry_dropout=None,image_filter=None,tof_invalid=None,render_target_transform=None):
    if prepared is not None:
        ref,cfg=prepared
    elif scenario_dir is None:
        ref,cfg=fixture()
    else:
        base=Path(scenario_dir)
        ref=Reference.load(base/'reference.json',mode='marker_trial')
        cfg=load_settings(base/'settings.field.json')
    runtime=TrialRuntime(ref,cfg);guard=FlightGuard(cfg)
    position=np.array(cfg['registration']['arena_start'],float);velocity=np.zeros(3);yaw=cfg['registration']['yaw']
    armed=False;dt=.05;detections=0;hold_start=None
    with Path(output).open('x') as log:
        for i in range(2400):
            now=1+i*dt
            flying=armed and position[2]>.10
            info=1|((1<<3)|(1<<1) if armed else 0)|((1<<4) if flying else 0)
            overrides={'G':{'ddSafety.flags':int(armed),'supervisor.info':info},
                       # ToF aperture is below body origin; synthetic ground reading 20mm.
                       'E':{'range.zrange':int(round(1000*max(.001,position[2]-cfg['trial']['ground_body_z']+.02)))}}
            if tof_invalid is not None and tof_invalid(now,runtime.phase):
                overrides['E']['ddHealth.tofHealth']=(1<<25)|(1<<27)|(7<<16)|50
            if flow_invalid:overrides['D']={'ddHealth.flowHealth':0}
            reported_velocity=velocity if velocity_bias is None else velocity+np.asarray(velocity_bias)
            for row in telemetry_rows(now,position+[20,-10,0],reported_velocity,yaw,overrides=overrides):
                if telemetry_dropout is None or not telemetry_dropout(now,runtime.phase):
                    runtime.telemetry(row);guard.estimator.ingest(row)
            state,_=runtime.update_state(now)
            if i%2==0:
                if rendered:
                    renderer=render_gate if runtime.mission.target['kind']=='gate' else render_marker
                    render_target=runtime.mission.target if render_target_transform is None else render_target_transform(runtime.mission.target)
                    image=renderer(runtime.perception,render_target,position,yaw)
                    if hide_marker is not None and hide_marker(runtime.mission.target,now):
                        image=np.full((160,160),255,np.uint8)
                    if image_filter is not None:image=image_filter(image,runtime.mission.target,position,now)
                    detections+=runtime.image(image,now)
                else:
                    runtime.last_image_stamp=now
                    if state is not None:
                        target=runtime.mission.target
                        body=rz(yaw).T@(np.array(target['position'])-position)
                        # Real camera cannot see the elevated marker from floor.
                        if body[0]>.1 and abs(math.atan2(body[2],body[0]))<.6:
                            obs=Observation(target['kind'],target['id'],i,now,state.epoch,body,
                                            rz(yaw).T@np.array(target['normal'])*(-1 if target['kind']=='gate' else 1),.1)
                            detections+=int(runtime.mission.observe(obs,state,now))
            c=runtime.tick(now)
            accepted=guard.accept(c,now)
            log.write(json.dumps(dict(time=now,truth=position.tolist(),tx_accepted=accepted,**c))+'\n')
            if c['phase']=='FAULT':raise AssertionError(c['reason'])
            if c['valid'] and not accepted:raise AssertionError('guard rejected '+str(c))
            if accepted:
                if c['action']=='arm':armed=True
                elif c['action']=='stop':armed=False
            if armed and c['valid'] and c['action']=='hover':
                desired=rz(yaw)@np.array([c['vx'],c['vy'],0.])
                desired[2]=np.clip(2*(c['height']-position[2]),-.2,.2)
                yaw+=c['yaw_rate']*dt
            else:desired=np.zeros(3)
            velocity+=.3*(desired-velocity)
            position+=velocity*dt
            if position[2]<cfg['trial']['ground_body_z']:
                position[2]=cfg['trial']['ground_body_z'];velocity[2]=0.
            if c['phase']=='DONE':
                complete=(all(o['id'] in runtime.mission.completed for o in ref.markers) and (ref.gate is None or ref.gate['id'] in runtime.mission.completed) if ref.mode=='marker_sequence'
                          else runtime.held_s >= cfg['trial']['hold_s'])
                if expect_success and (not complete or runtime.abort_reason):
                    raise AssertionError('trial landed without completing mission: '+runtime.abort_reason)
                if not expect_success and complete:
                    raise AssertionError('unexpected success without visual evidence')
                return dict(status='PASS' if complete and not runtime.abort_reason else 'INCOMPLETE',abort_reason=runtime.abort_reason,seconds=now-1,events=runtime.events,held_s=runtime.held_s,
                            final_position=position.tolist(),disarmed=not armed,detections=detections,
                            completed=list(runtime.mission.completed),rendered=rendered,scope='kinematic synthetic test, not real flight/metric validation')
    raise AssertionError('trial timeout')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True)
    parser.add_argument('--rendered',action='store_true')
    parser.add_argument('--scenario-dir')
    args=parser.parse_args()
    print(json.dumps(run(args.output,rendered=args.rendered,scenario_dir=args.scenario_dir),indent=2))
