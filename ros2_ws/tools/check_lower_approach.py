#!/usr/bin/env python3
"""Ideal single-observation kinematics and camera geometry; no hardware flight."""
import json,math,sys
from pathlib import Path
import cv2
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/crazyflie_aruco_drop_test'))
from crazyflie_aruco_drop_test.experiment_fsm import ExperimentFSM
from crazyflie_aruco_drop_test.marker_tracker import MarkerTracker
from crazyflie_aruco_drop_test.prediction_guidance import rotation
c=yaml.safe_load((ROOT/'src/crazyflie_aruco_drop_test/config/test_params.yaml').read_text())
cal=json.loads((ROOT/'src/crazyflie_aruco_drop_test/config/camera_raw.json').read_text())
c.update(mode='MARKER_STOP_TEST',air_stop_launch_approved=True,camera_K=cal['K'])
events=[];f=ExperimentFSM(c,lambda event,data:events.append(dict(event=event,**data)))
f.state='MARKER_APPROACH';f.started=0.;f.entered=0.;f.airborne=True;f.ground=.04
f.height=c['takeoff_height_m'];f.takeoff_local_target=f.height
tracker=MarkerTracker(c);target=np.array([2.,.25,c['marker_center_height_m']]);position=np.array([0.,0.,f.height]);velocity=np.zeros(3);yaw=.2;rows=[]
for i in range(1500):
    now=i*.02;relative=rotation(yaw).T@(target-position)
    s=dict(connected=True,estimator_valid=True,motor_allowed=True,armed=True,flow_valid=True,
        x=float(position[0]),y=float(position[1]),z=float(position[2]),vx=float(velocity[0]),vy=float(velocity[1]),vz=0.,
        roll=0.,pitch=0.,yaw=yaw,stamp=now,tof=f.height-.09 if f.tof_stop.armed_at is not None and now-f.tof_stop.armed_at>=.04 else f.height,
        block_times={k:now for k in 'ABDEFG'},tof_valid=True)
    if i==0:
        camera=np.asarray(c['R_body_camera']).T@(relative-np.asarray(c['t_body_camera_m']))
        pixel=np.asarray(c['camera_K'])@camera;pixel=pixel[:2]/pixel[2]
        tracker.update(dict(valid=True,frame_id=1,received=now,corners=[[10,10],[20,10],[20,20],[10,20]],
            error=((pixel-80)/80).tolist(),depth_m=float(camera[2]),position_body_m=relative.tolist(),
            yaw_error_rad=-yaw,normal_camera=[math.sin(yaw),0.,math.cos(yaw)],width_fraction=.1,height_fraction=.1,edge_margin=10.))
    out=f.step(now,s,tracker,.02)
    rows.append(dict(time=now,position=position.tolist(),yaw=yaw,slant_distance=float(np.linalg.norm(relative)),
        prediction=f.prediction_geometry,command=out,range_armed=f.tof_stop.armed_at is not None))
    if out and out['action']=='tof_stop':break
    if out:
        velocity=rotation(yaw)@np.array([out['vx'],out['vy'],0.]);position+=velocity*.02
        yaw+=out['yaw_rate']*.02;f.last_sent_command=out
assert out['action']=='tof_stop' and f.tof_stop.armed_source=='predicted_marker'
assert all(abs(r['position'][2]-c['takeoff_height_m'])<1e-9 for r in rows)
vertical_gap=c['marker_center_height_m']-c['takeoff_height_m']
# Calibrated planar-marker projection with level body, configured camera offset.
visible=[]
for x in np.arange(.2,1.001,.001):
    pts=np.array([[x,y,z] for y in (-c['code_width_m']/2,c['code_width_m']/2)
        for z in (vertical_gap-c['code_height_m']/2,vertical_gap+c['code_height_m']/2)])
    camera=(np.asarray(c['R_body_camera']).T@(pts-np.asarray(c['t_body_camera_m'])).T).T
    projected,_=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),np.asarray(cal['K']),np.asarray(cal['D']))
    px=projected.reshape(-1,2)
    if px.min()>=c['edge_margin_px'] and px.max()<=159-c['edge_margin_px']:visible.append(float(x))
summary=dict(kind='ideal_kinematics_only',real_marker_observations=1,height_m=c['takeoff_height_m'],marker_height_m=c['marker_center_height_m'],
    arm_slant_threshold_m=c['tof_marker_arm_distance_m'],prediction_min_depth_m=c['prediction_min_distance_m'],
    tof_is_synthetic=True,stop_time_s=rows[-1]['time'],stop_slant_distance_m=rows[-1]['slant_distance'],
    armed_source=f.tof_stop.armed_source,armed_distance_m=f.tof_stop.armed_distance,
    lateral_error_at_stop_m=float(target[1]-position[1]),yaw_at_stop_deg=math.degrees(yaw),
    closest_horizontal_for_full_marker_visibility_m=min(visible),
    closest_slant_for_full_marker_visibility_m=math.hypot(min(visible),vertical_gap),
    flight_validated=False,hardware_commands_sent=False)
outdir=ROOT/'results/height50_slant57_20261118';outdir.mkdir(parents=True,exist_ok=True)
(outdir/'ideal_single_frame.json').write_text(json.dumps(dict(summary=summary,rows=rows,events=events),indent=2))
print(json.dumps(summary,indent=2))
