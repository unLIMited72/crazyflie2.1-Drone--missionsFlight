"""Single Radio owner + NanoCockpit receiver -> ROS2, optional guarded transmitter."""
import json
import queue
import threading
import time
import fcntl
from .reference import load_settings, assumption_accepted, vision_age_ok
from .radio import Radio
from .camera import NanoCamera
from .flight_guard import FlightGuard


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from std_msgs.msg import String
    from sensor_msgs.msg import Image

    class Bridge(Node):
        def __init__(self):
            super().__init__('cf_io_bridge')
            for name,value in [('settings',''),('uri','radio://0/82/2M/E7E7E7E777'),('camera_host','aideck.local'),
                               ('enable_flight',False),('record','')]:
                self.declare_parameter(name,value)
            if self.get_parameter('use_sim_time').value:
                raise ValueError('hardware bridge requires wall/monotonic time')
            self.cfg=load_settings(self.get_parameter('settings').value)
            self.enabled=self.get_parameter('enable_flight').value
            if self.enabled and not self.cfg['trial'].get('hardware_flight_verified') and not assumption_accepted(self.cfg,'trial.hardware_flight_verified'):
                raise ValueError('hardware_flight_verified required for actual transmission')
            self.guard=FlightGuard(self.cfg)
            self.rows=queue.Queue(maxsize=1000);self.frames=queue.Queue(maxsize=1)
            self.faults=queue.Queue();self.stop=threading.Event()
            self.m3_radio=None;self.m3_authority=None;self.terminal_worker=None;self.terminal_result=None
            self.command=None;self.last_sent=None;self.transmission_fault=None
            self.last_guard_rejection=None
            self.telemetry_pub=self.create_publisher(String,'/cf/telemetry/blocks',100)
            image_qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,
                                 reliability=ReliabilityPolicy.BEST_EFFORT)
            self.image_pub=self.create_publisher(Image,'/cf/camera/image_raw',image_qos)
            self.status_pub=self.create_publisher(String,'/cf/io/status',10)
            self.create_subscription(String,'/cf/trial/command',self.receive_command,1)
            # Prevent multiple project-owned radio/camera consumers. External
            # programs must still be closed by the operator before ownership.
            self.lock=open('/tmp/cf_mission1_hardware.lock','a+')
            fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            self.record=None
            self.radio=None
            self.camera=None
            try:
                record=self.get_parameter('record').value
                self.record=open(record,'x',buffering=262144) if record else None
                self.last_flush=time.monotonic()
                self.radio=Radio(self.get_parameter('uri').value,self.row,
                                 reset_before_logging=self.enabled and
                                 self.cfg['trial'].get('motion_commander_takeoff',False),
                                 motor_log=bool(self.cfg.get('m3')),
                                 log_periods=(dict(self.cfg.get('radio_log_period_ms',{}),E=20) if self.cfg.get('m3') else self.cfg.get('radio_log_period_ms')))
                if self.cfg.get('m3'):
                    from cf_mission3.shared_radio import adapter
                    from cf_mission3.authority import Authority
                    from crazyflie_aruco_drop_test.firmware_landing import FirmwareLanding
                    self.m3_radio=adapter(self.cfg['m3']['landing'],lambda name,data:self.rows.put(dict(event='m3_terminal',name=name,data=data)),self.radio)
                    if self.cfg['m3']['landing']['landing_backend']=='firmware_a':
                        self.m3_radio.firmware_landing=FirmwareLanding(self.radio.cf,self.m3_radio.log.event)
                    self.m3_authority=Authority(self.cfg['m3'])
                self.worker=threading.Thread(target=self.camera_loop,daemon=True)
                self.worker.start()
                self.create_timer(.01,self.poll)
                self.get_logger().info('I/O ready; real transmission='+str(self.enabled))
            except BaseException:
                if self.radio:self.radio.close()
                if self.record:self.record.close()
                self.lock.close()
                raise

        def row(self,row):
            if self.m3_radio is not None:self.m3_radio.receive(row)
            try:self.rows.put_nowait(row)
            except queue.Full:self.faults.put('telemetry_queue_overflow')

        def receive_command(self,msg):
            try:self.command=json.loads(msg.data)
            except (ValueError,TypeError):self.command=None

        def camera_loop(self):
            while not self.stop.is_set():
                camera=None
                try:
                    camera=NanoCamera(self.get_parameter('camera_host').value)
                    self.camera=camera
                    while not self.stop.is_set():
                        frame=camera.receive()
                        try:self.frames.get_nowait()
                        except queue.Empty:pass
                        self.frames.put_nowait(frame)
                except Exception as exc:
                    if not self.stop.is_set():
                        self.faults.put('camera:'+str(exc)+'; reconnecting in 1s')
                finally:
                    if camera:camera.close()
                    self.camera=None
                self.stop.wait(1.)

        def emit_status(self, status):
            self.status_pub.publish(String(data=json.dumps(status)))
            if self.record:
                self.record.write(json.dumps(dict(event='io_status',host_monotonic_ns=time.monotonic_ns(),**status))+'\n')
            if 'reason' in status:
                self.get_logger().error(str(status['reason']))

        def poll(self):
            # Bound each callback so a burst cannot indefinitely delay commands.
            # Keep telemetry ordered: reset/session/health events must not be dropped.
            for _ in range(64):
                try:row=self.rows.get_nowait()
                except queue.Empty:break
                if row.get('event')!='m3_terminal':self.guard.estimator.ingest(row)
                text=json.dumps(row,allow_nan=False)
                self.telemetry_pub.publish(String(data=text))
                if self.record:self.record.write(text+'\n')
            for _ in range(8):
                try:reason=self.faults.get_nowait()
                except queue.Empty:break
                self.emit_status(dict(reason=reason))
                # Camera loss is handled by mission -> controlled LAND with healthy
                # radio. Radio/queue failures cannot be hidden by this path.
                if not reason.startswith('camera:'):
                    self.guard.estimator.invalidate(reason)
            try:frame=self.frames.get_nowait()
            except queue.Empty:frame=None
            if frame is not None:
                pixels,received=frame
                now=time.monotonic()
                if not vision_age_ok(self.cfg,now-received,.2):
                    pixels=None
                if pixels is not None:
                    msg=Image();msg.height=msg.width=160;msg.step=160;msg.encoding='mono8'
                    stamp=self.get_clock().now().nanoseconds-int((now-received)*1e9)
                    msg.header.stamp.sec=stamp//1_000_000_000
                    msg.header.stamp.nanosec=stamp%1_000_000_000
                    msg.header.frame_id='aideck_optical';msg.data=pixels.tobytes()
                    self.image_pub.publish(msg)
            if self.record and time.monotonic()-self.last_flush>=1.:
                self.record.flush()
                self.last_flush=time.monotonic()
            now=time.monotonic()
            if self.enabled and not self.transmission_fault:
                if self.guard.watchdog_expired(self.last_sent,now):
                    self.transmission_fault='command_watchdog_expired'
                    self.emit_status(dict(reason=self.transmission_fault,
                        telemetry=self.guard.estimator.diagnostics(now),
                        guard_fault=self.guard.estimator.fault,
                        last_command_phase=None if self.command is None else self.command.get('phase')))
                    return
                c=self.command
                if self.terminal_worker is not None:
                    if self.terminal_result is not None:self.emit_status(self.terminal_result)
                    return
                if c and c.get('mission_id')=='M3' and self.m3_authority is not None:
                    snapshot=self.m3_radio.snapshot(now,consume_tof=False)
                    if self.m3_authority.accept(c,snapshot,now,self.guard.owner,self.guard.epoch):
                        if c['action']=='m3_cutoff':
                            self.guard.finished=True
                            self.terminal_worker=threading.Thread(target=self.m3_terminal,args=(c,snapshot,now),daemon=True)
                            self.terminal_worker.start()
                        else:
                            try:
                                self.radio.send(c,now);self.last_sent=now
                                self.emit_status(dict(transmitted='hover',mission_id='M3',stamp=c['stamp'],run_id=c['run_id'],source_epoch=c['source_epoch'],delivery_confirmed=False))
                            except Exception as exc:
                                self.transmission_fault=str(exc);self.emit_status(dict(reason=self.transmission_fault))
                    return
                accepted=c is not None and self.guard.accept(c,now)
                rejection=self.guard.last_rejection
                if not accepted and rejection and rejection!=self.last_guard_rejection:
                    self.emit_status(dict(reason=rejection,event_detail='landing_command_rejected',
                        phase=c.get('phase') if c else None))
                    self.last_guard_rejection=rejection
                if accepted:
                    try:
                        if c['action']=='arm':self.radio.arm(True)
                        elif c['action']=='stop':self.radio.stop_on_ground()
                        else:self.radio.send(c,now)
                        # ARMING has its own 3s timeout; no hover watchdog until first hover.
                        if c['action']=='hover':self.last_sent=now
                        self.emit_status(dict(transmitted=c['action'],delivery_confirmed=False,
                            stamp=c['stamp'],source_epoch=c['source_epoch'],run_id=c['run_id']))
                    except Exception as exc:
                        self.transmission_fault=str(exc)
                        self.emit_status(dict(reason=self.transmission_fault))

        def m3_terminal(self,c,s,now):
            from crazyflie_aruco_drop_test.motor_stop_interface import MotorStopInterface
            stopper=MotorStopInterface(self.cfg['m3']['landing'],self.m3_radio.log.event)
            try:
                trigger=c['tof_triggered_at']
                stopper.execute(self.m3_radio,s,now,trigger,tof_triggered_at=trigger,stop_height=c['height'])
                from cf_mission3.shared_radio import terminal_result
                self.terminal_result=terminal_result(self.m3_radio)
            except Exception as exc:self.terminal_result=dict(landing_done=False,landing_error=str(exc),landing_a_done=False,landing_a_error=str(exc))

        def close(self):
            self.stop.set()
            if self.camera:self.camera.close()
            self.worker.join(timeout=1.)
            if self.terminal_worker:self.terminal_worker.join(timeout=5.)
            if self.m3_radio and getattr(self.m3_radio,'firmware_landing',None):self.m3_radio.firmware_landing.close()
            self.radio.close()
            if self.record:self.record.close()
            self.lock.close()

    rclpy.init(args=args);node=None
    try:
        node=Bridge();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
