import signal
import argparse
import fcntl
import json
import math
import threading
import time
from pathlib import Path
import cv2
import yaml
from .aruco_detector import ArucoDetector
from .marker_tracker import MarkerTracker
from .camera_receiver import NanoCamera
from .data_logger import DataLogger,finite_json
from .safety_guard import SafetyGuard,validate_config,constrain_flow_command,height_command_valid
from .camera_profile import validate_calibration
from .m1_startup import STARTUP_PHASES
from .experiment_fsm import ExperimentFSM
from .motor_stop_interface import MotorStopInterface


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from ament_index_python.packages import get_package_share_directory
    share=Path(get_package_share_directory('crazyflie_aruco_drop_test'))
    parser=argparse.ArgumentParser(description='Stationary ID4 experiment. Default: perception only; --fly enables DRY_RUN flight with verified config.')
    parser.add_argument('--config',default=str(share/'config/test_params.yaml'))
    parser.add_argument('--calibration',default=str(share/'config/camera_raw.json'))
    parser.add_argument('--connect-radio',action='store_true',help='read telemetry; no arm without --fly')
    parser.add_argument('--fly',action='store_true',help='explicitly enable configured experiment actuation')
    parser.add_argument('--camera-host',help='AI-deck hostname or measured IP address')
    parser.add_argument('--viewer',action='store_true')
    parser.add_argument('--check',action='store_true',help='offline flight-configuration check; no radio/camera connection')
    parser.add_argument('--marker-stop-test',action='store_true',help='latch configured marker range; raw ToF decrease requests a short forward pulse then STOP/disarm')
    parser.add_argument('--approve-air-stop',action='store_true',help='explicit approval of airborne motor cut for this run')
    args,ros_args=parser.parse_known_args()
    c=yaml.safe_load(Path(args.config).read_text()); c['enable_flight']=args.fly; c['viewer']=args.viewer or c['viewer']
    if args.camera_host: c['camera_host']=args.camera_host
    if args.marker_stop_test: c['mode']='MARKER_STOP_TEST'
    c['air_stop_launch_approved']=bool(args.approve_air_stop and args.fly and args.marker_stop_test)
    if args.approve_air_stop and not c['air_stop_launch_approved']: parser.error('--approve-air-stop requires --fly --marker-stop-test')
    if args.fly and c['mode']=='MARKER_STOP_TEST' and not c['air_stop_launch_approved']: parser.error('airborne cut requires --marker-stop-test --approve-air-stop')
    validate_config(c,args.fly or args.check)
    calibration=json.loads(Path(args.calibration).read_text()); c['camera_K']=calibration['K']
    validate_calibration(c,calibration)
    if args.check:
        print(json.dumps(dict(configuration_ready=True,startup_policy='M1_VERTICAL_ONLY',horizontal_handoff='M1_IMMEDIATE_NO_EXTRA_DWELL',hardware_connected=False,flight_validated=False,
            m3_enabled=c.get('m3_enabled',False),m3_observation_pipeline_ready=bool(c.get('m3_enabled')),m3_time_reference="host_receive",m3_exposure_time_known=False,m3_session=c.get('m3_session'),
            mode=c['mode'],camera_profile=c.get('camera_profile'),R_body_camera=c['R_body_camera'],t_body_camera_m=c['t_body_camera_m'],
            metric_verified=c['metric_verified'],extrinsics_measured=c.get('extrinsics_measured',False),
            telemetry_age_checks=c['telemetry_age_checks'],initial_search_forward_m=c['initial_search_forward_m'],initial_search_speed_mps=c['initial_search_speed_mps'],
            reset_estimator_before_logging=c['reset_estimator_before_logging'],telemetry_max_age_s=c['telemetry_max_age_s'],min_battery_v=c['min_battery_v'],continue_without_valid_flow=c['continue_without_valid_flow'],
            preflight_stable_s=c['preflight_stable_s'],arming_settle_s=c['arming_settle_s'],takeoff_speed_mps=c['takeoff_speed_mps'],
            marker_id=c['marker_id'],takeoff_height_m=c['takeoff_height_m'],marker_center_height_m=c['marker_center_height_m'],marker_vertical_offset_m=c['marker_center_height_m']-c['takeoff_height_m'],ascent_m=c['ascent_m'],
            continue_predicted_approach=c.get('continue_predicted_approach'),prediction_min_distance_m=c['prediction_min_distance_m'],tof_allow_predicted_marker_arm=c.get('tof_allow_predicted_marker_arm'),
            require_ground_marker=c['require_ground_marker'],motor_stop_enabled=c['enable_drop'] or c['mode']=='MARKER_STOP_TEST',
            alignment_lateral_tolerance_m=c['alignment_lateral_tolerance_m'],alignment_completion_required=False,alignment_frame_max_age_s=c['alignment_frame_max_age_s'],
            alignment_speed_scale=c['alignment_speed_scale'],alignment_max_lateral_mps=c['max_lateral_mps']*c['alignment_speed_scale'],alignment_max_yaw_rate_rps=c['max_yaw_rate_rps']*c['alignment_speed_scale'],
            approach_feedback_max_mps=c['max_forward_mps'],predicted_approach_max_mps=c['prediction_speed_mps'],flow_loss_speed_cap_applied=not (c['mode']=='MARKER_STOP_TEST' and c.get('continue_without_valid_flow',False)),
            target_ff_enabled=c.get('target_ff_enabled') and c['mode']=='MARKER_STOP_TEST',target_ff_max_command_mps=c.get('target_ff_max_command_mps'),target_ff_nominal_rover_mps=c.get('target_ff_nominal_rover_mps'),
            motor_power_ramp_enabled=c.get('motor_power_ramp_enabled') and c['mode']=='MARKER_STOP_TEST',motor_power_ramp_duration_s=.5,
            tof_stop_level_enabled=c.get('tof_stop_level_enabled') and c['mode']=='MARKER_STOP_TEST',tof_stop_level_duration_s=c.get('tof_stop_level_duration_s'),
            tof_stop_pulse_enabled=c.get('tof_stop_pulse_enabled') and c['mode']=='MARKER_STOP_TEST',tof_stop_pulse_speed_mps=c.get('tof_stop_pulse_speed_mps'),tof_stop_pulse_duration_s=c.get('tof_stop_pulse_duration_s'),tof_stop_pulse_count=c.get('tof_stop_pulse_count'),
            tof_jump_stop_enabled=c.get('tof_jump_stop_enabled') and c['mode']=='MARKER_STOP_TEST',
            control_hz=c['control_hz'],tof_log_period_ms=c['tof_log_period_ms'],pad_height_m=c['pad_height_m'],
            tof_trigger_direction='decreasing_only',tof_jump_threshold_m=c.get('tof_jump_threshold_m'),tof_jump_window_s=c.get('tof_jump_window_s'),tof_marker_arm_distance_m=c.get('tof_marker_arm_distance_m')),indent=2))
        return
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO)

    class Experiment(Node):
        def __init__(self):
            super().__init__('aruco_drop_test')
            self.owner=open('/tmp/cf_mission1_hardware.lock','a+')
            try: fcntl.flock(self.owner,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError: self.owner.close(); raise RuntimeError('Radio/camera already owned; stop the existing experiment first')
            self.log=DataLogger(c,dict(calibration=calibration,mode=c['mode'],flight_enabled=args.fly,hardware_validated=False))
            self.detector=ArucoDetector(c,calibration); self.tracker=MarkerTracker(c); self.guard=SafetyGuard(c)
            self.fsm=ExperimentFSM(c,self.log.event); self.stopper=MotorStopInterface(c,self.log.event)
            self.stop_thread=None;self.stop_result=None
            self.m3=None; self.radio=None; self.camera=None; self.camera_error=None; self.last_frame=None; self.pending_detections=[]; self.frame_lock=threading.Lock(); self.closing=False
            self.shutdown_event=threading.Event()
            self.started=time.monotonic(); self.previous=self.started; self.last_status=0.; self.latest_state=None; self.video_fps=None; self.last_video_received=None
            self.publisher=self.create_publisher(String,'/aruco_drop/status',10)
            self.create_service(Trigger,'/aruco_drop/abort',self.abort)
            self.approval_service='/aruco_drop/approve_stop_'+self.log.path.name.split('_')[-1]
            self.create_service(Trigger,self.approval_service,self.approve)
            self.get_logger().info(f'Mode={c["mode"]}; actuation={args.fly}; startup=M1_VERTICAL_ONLY; run={self.log.path}; approval={self.approval_service}')
            try:
                if args.connect_radio or args.fly:
                    from .radio_bridge import RadioBridge
                    self.radio=RadioBridge(c,self.log)
                    if args.fly and c.get("m3_enabled"):
                        from .m3_runtime import M3Runtime
                        self.m3=M3Runtime(self.radio.transport.cf,c,self.log)
                        self.create_subscription(String,"/aruco_drop/m3_observation",self.receive_m3_observation,10)
                self.started=time.monotonic()  # readiness timeout begins after radio setup/reset
                self.camera_thread=threading.Thread(target=self.receive_camera,daemon=True); self.camera_thread.start()
                self.timer=self.create_timer(1/c['control_hz'],self.tick)
            except BaseException:
                if self.m3: self.m3.close()
                if self.stop_thread:self.stop_thread.join(timeout=5.)
                if self.radio: self.radio.close()
                self.log.close(dict(result='startup_failed')); self.owner.close(); raise
        def receive_m3_observation(self,msg):
            try: self.m3.submit(json.loads(msg.data))
            except Exception as exc: self.log.event("M3_OBSERVATION_REJECTED",{"error":str(exc)})
        def receive_camera(self):
            fid=0
            while not self.closing:
                try:
                    self.camera=NanoCamera(c['camera_host'],c['camera_port'])
                    self.camera.sock.settimeout(c['camera_socket_timeout_s'])
                    self.camera_error=None; self.log.event('CAMERA_CONNECTED')
                    while not self.closing:
                        image,received=self.camera.receive(); fid+=1
                        self.log.frame(image,fid,received)
                        d=self.detector.detect(image,fid,received)
                        d.update(device_sequence=getattr(self.camera,'sequence',None),device_tick=getattr(self.camera,'device_tick',None))
                        d.update(getattr(self.camera,'timing',{}))
                        self.log.log('detections',d)
                        with self.frame_lock:
                            self.last_frame=(image,d)
                            self.pending_detections.append(d)
                except Exception as exc:
                    self.camera_error=repr(exc); self.log.event('CAMERA_RECONNECT_WAIT',dict(error=repr(exc),host=c['camera_host']))
                    self.get_logger().warning(f"Camera {c['camera_host']}: {exc}; no image received on this connection")
                finally:
                    if self.camera: self.camera.close(); self.camera=None
                self.shutdown_event.wait(c['camera_reconnect_s'])
        def abort(self,request,response):
            self.fsm.abort(time.monotonic(),'operator_abort'); response.success=True; response.message='Abort requested; controlled landing requires valid telemetry.'; return response
        def approve(self,request,response):
            now=time.monotonic()
            valid=bool(args.fly and self.radio and not self.stopper.latched and self.latest_state and self.guard.check(self.latest_state,now,self.fsm.airborne) is None)
            response.success=valid and self.fsm.approve(now)
            response.message='One-shot approval accepted' if response.success else 'Approval rejected: mode/state/telemetry interlock'
            self.log.event('OPERATOR_APPROVAL',dict(accepted=response.success,time=now)); return response
        def tick(self):
            now=time.monotonic(); dt=min(.1,max(0,now-self.previous)); self.previous=now
            with self.frame_lock:
                frame=self.last_frame
                pending=self.pending_detections; self.pending_detections=[]
            now=time.monotonic()
            for detection in pending:
                self.tracker.update(detection)
                if args.fly: self.fsm.arm_tof_trigger(now,self.tracker)
            if frame:
                image,d=frame
                if self.last_video_received is not None and d['received']>self.last_video_received: self.video_fps=1/(d['received']-self.last_video_received)
                self.last_video_received=d['received']
                if c['viewer']:
                    overlay=cv2.cvtColor(image,cv2.COLOR_GRAY2BGR)
                    if 'corners' in d:
                        import numpy as np
                        cv2.polylines(overlay,[np.array(d['corners'],dtype=np.int32)],True,(0,255,0) if d['valid'] else (0,0,255),1)
                    cv2.putText(overlay,'ToF stop: '+('ARMED' if self.fsm.tof_stop.armed_at is not None else 'waiting marker <=%.0fcm'%(c['tof_marker_arm_distance_m']*100)),(2,24),cv2.FONT_HERSHEY_SIMPLEX,.25,(0,255,255),1)
                    cv2.putText(overlay,self.fsm.alignment.status.get('reason','waiting visual'),(2,36),cv2.FONT_HERSHEY_SIMPLEX,.25,(0,255,255),1)
                    geometry=self.fsm.prediction_geometry
                    if 'marker_slant_distance_m' in geometry:
                        cv2.putText(overlay,'EST r/h/z %.0f/%.0f/%.0fcm'%(100*geometry['marker_slant_distance_m'],100*geometry['marker_horizontal_distance_m'],100*geometry['marker_vertical_difference_m']),(2,48),cv2.FONT_HERSHEY_SIMPLEX,.25,(0,255,255),1)
                    cv2.putText(overlay,self.fsm.state,(2,12),cv2.FONT_HERSHEY_SIMPLEX,.3,(0,255,255),1)
                    cv2.imshow('ArUco drop test',cv2.resize(overlay,(480,480)))
                    if cv2.waitKey(1)&255==27: self.fsm.abort(now,'operator_escape')
            s=self.radio.snapshot(now) if self.radio else None; self.latest_state=s
            now=time.monotonic()  # Include samples received while snapshot was being assembled.
            if s: self.log.log('telemetry',s)
            if self.m3 and s:
                self.m3.builder.add_state(s)
                if frame: self.m3.submit_detection(frame[1],now)
            if self.stop_result is not None:
                result,self.stop_result=self.stop_result,None
                if result.get('error'):
                    self.fsm.abort_reason=result['error'];self.fsm.transition('EMERGENCY',now,result['error'])
                else:
                    self.fsm.stop_ground=result['ground'];self.fsm.stop_sent_at=result['sent_at'];self.fsm.transition('MOTOR_STOP',now)
            cmd=None; reason=None
            if args.fly and s and not self.fsm.finished and not self.stopper.latched and self.stop_thread is None:
                self.fsm.check_tof_trigger(now,s,self.tracker)
                reason=None if self.fsm.tof_stop_due(now) else self.guard.check(s,now,self.fsm.airborne,phase=self.fsm.state,ground_height=self.fsm.ground)
                if reason in ('BATTERY_LOW','TRAVEL_LIMIT','SPEED_LIMIT') and self.fsm.airborne:
                    if self.fsm.state not in ('NORMAL_LANDING','APPROACH_HOLD') or reason=='BATTERY_LOW': self.fsm.abort(now,reason)
                    reason=self.guard.check(s,now,self.fsm.airborne,phase=self.fsm.state,allow_operational_limits=True,ground_height=self.fsm.ground)
                if reason:
                    if self.fsm.state in ('INIT','PREFLIGHT_CHECK'): self.fsm.since=None
                    if self.fsm.airborne:
                        # Unknown height/link cannot support a guaranteed controlled landing.
                        self.fsm.transition('CONNECTION_LOST' if reason=='CONNECTION_LOST' else 'TELEMETRY_INVALID',now,reason) if self.fsm.state not in ('CONNECTION_LOST','TELEMETRY_INVALID') else None
                        self.fsm.abort_reason=reason
                    # Like M1 WAIT_READY, remain on the ground until startup conditions pass.
                else:
                    if (self.log.errors or self.log.dropped_records) and self.fsm.state not in STARTUP_PHASES:
                        if c['mode']!='MARKER_STOP_TEST' or not c.get('continue_on_logging_error',False): self.fsm.abort(now,'logging_failure')
                    try:
                        previous_phase=self.fsm.state
                        cmd=self.fsm.step(now,s,self.tracker,dt)
                        self.log.log('alignment',dict(state=self.fsm.state,**self.fsm.alignment.status))
                        if previous_phase in ('TAKEOFF','POST_TAKEOFF_STABILIZE') and self.fsm.state=='MARKER_APPROACH':
                            self.guard.begin_navigation(s)
                            if self.m3: self.m3.start_after_stabilized()
                            self.log.event('M1_HORIZONTAL_HANDOFF',dict(time=now,position=[s['x'],s['y'],s['z']],raw_velocity=[s['vx'],s['vy'],s['vz']],extra_hold=False))
                        if self.fsm.predicted_detection is not None: self.log.log('prediction',dict(state=self.fsm.state,**self.fsm.prediction_geometry,control_guidance=self.fsm.prediction_status))
                        if cmd and cmd['action'] in ('approved_stop','ground_stop','tof_stop'):
                            stop_args=dict(ground=cmd['action']=='ground_stop',detection=self.tracker.last,visual_stable=self.tracker.stable(now),tof_triggered_at=self.fsm.tof_triggered_at if cmd['action']=='tof_stop' else None,stop_height=self.fsm.takeoff_local_target)
                            self.stop_thread=threading.Thread(target=self.execute_terminal,args=(s,now,self.fsm.approved_at,stop_args),daemon=True)
                            self.stop_thread.start()
                        elif cmd:
                            if self.guard.tof_grace_active and cmd['action']=='hover' and not (c['mode']=='MARKER_STOP_TEST' and c.get('continue_fixed_height_on_tof_invalid')):
                                cmd.update(vx=0.,vy=0.,yaw_rate=0.,height=self.fsm.height)
                                self.log.log('sensor_recovery',dict(reason='short_tof_dropout',state=self.fsm.state,height=cmd['height']))
                            cmd=constrain_flow_command(c,s,cmd)
                            if cmd['action']=='hover':
                                if not s['motor_allowed']: raise ValueError('firmware motor permission lost')
                                if not height_command_valid(c,cmd,s,self.fsm.state,ground_height=self.fsm.ground,locked_height=self.fsm.takeoff_local_target): raise ValueError('height command disagreement')
                            self.radio.send(cmd,self.fsm.state)
                            self.fsm.last_sent_command=dict(cmd)
                            self.guard.record_command(cmd,s,dt)
                    except Exception as exc:
                        self.log.event('COMMAND_REJECTED',dict(error=repr(exc)))
                        self.fsm.abort_reason=repr(exc); self.fsm.transition('EMERGENCY',now,repr(exc))
            elif self.stopper.latched and s and not self.fsm.finished and self.fsm.state=='MOTOR_STOP':
                self.fsm.step(now,s,self.tracker,dt)
            if self.fsm.finished:
                self.log.event('EXPERIMENT_COMPLETED',dict(state=self.fsm.state,abort_reason=self.fsm.abort_reason)); self.timer.cancel()
            if now-self.last_status>.5:
                status=dict(visual_alignment=self.fsm.alignment.status,tof_pad_stop=self.fsm.tof_stop.status,logging_errors=self.log.errors,dropped_records=self.log.dropped_records,tof_degraded=self.guard.tof_grace_active,mode=c['mode'],flight_enabled=args.fly,state=self.fsm.state,interlock=reason,command=cmd,telemetry=s,
                    detection=None if not frame else frame[1],video_receive_age_s=None if not frame else now-frame[1]['received'],true_video_latency_s=None,video_fps=self.video_fps,
                    m3_status=None if self.m3 is None else self.m3.report,prediction=self.fsm.prediction_status,vision_wait_s=self.fsm.vision_wait_s,approval_service=self.approval_service,run=str(self.log.path))
                self.publisher.publish(String(data=json.dumps(finite_json(status),allow_nan=False))); self.get_logger().info(f'{self.fsm.state}: {reason or self.fsm.abort_reason or ("flow_degraded" if s and not s.get("flow_valid") else "ok")}'); self.last_status=now
        def execute_terminal(self,s,now,approved,kwargs):
            try:
                self.stopper.execute(self.radio,s,now,approved,**kwargs)
                self.stop_result=dict(ground=kwargs['ground'],sent_at=time.monotonic())
            except BaseException as exc:self.stop_result=dict(error=repr(exc))

        def close(self):
            self.closing=True; self.shutdown_event.set()
            if self.camera: self.camera.close()
            if hasattr(self,'camera_thread'): self.camera_thread.join(timeout=3)
            if self.m3: self.m3.close()
            if self.stop_thread:self.stop_thread.join(timeout=5.)
            if self.radio: self.radio.close()
            self.log.close(dict(state=self.fsm.state,abort_reason=self.fsm.abort_reason,complete=self.fsm.finished,motor_stop_sent=self.stopper.latched,disarm_confirmed=self.fsm.disarm_confirmed,vision_wait_s=self.fsm.vision_wait_s,physical_success_verified=False))
            self.owner.close()
            try:
                from .analysis import analyze
                analyze(self.log.path)
            except Exception as exc: self.get_logger().error(f'Analysis failed: {exc}')
    node=None
    try:
        node=Experiment()
        interrupts=[0]
        def interrupt(signum,frame):
            interrupts[0]+=1
            if interrupts[0]>1:
                node.log.event('FORCED_PROCESS_EXIT',dict(controlled_landing_confirmed=False)); node.fsm.finished=True; return
            if args.fly and node.fsm.airborne and not node.stopper.latched:
                node.fsm.abort(time.monotonic(),'operator_signal')
                node.get_logger().warning('Landing requested. Invalid telemetry cannot guarantee landing; use independent hardware safety procedures.')
            else: node.fsm.finished=True
        signal.signal(signal.SIGINT,interrupt)
        signal.signal(signal.SIGTERM,interrupt)
        while rclpy.ok() and not node.fsm.finished:
            rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:
        if node: node.log.event('PROCESS_INTERRUPTED',dict(controlled_landing_confirmed=False))
    finally:
        if node: node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
