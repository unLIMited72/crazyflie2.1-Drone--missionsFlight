"""ROS2 adapter. Produces typed-by-schema JSON proposals, never arms a vehicle."""
import json
import time
import numpy as np
from .reference import Reference, load_settings, vision_age_ok
from .runtime import Runtime


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from std_msgs.msg import String, Empty
    from sensor_msgs.msg import Image

    class MissionNode(Node):
        def __init__(self):
            super().__init__('cf_mission1')
            self.declare_parameter('reference', '')
            self.declare_parameter('settings', '')
            self.declare_parameter('mode', 'full')
            self.declare_parameter('record', '')
            if self.get_parameter('use_sim_time').value:
                raise ValueError('real host MONOTONIC pipeline does not support ROS sim time')
            mode = self.get_parameter('mode').value
            from .m1_runtime import M1Runtime
            runtime_type = M1Runtime if mode in ('marker_trial','marker_sequence') else Runtime
            self.runtime = runtime_type(Reference.load(self.get_parameter('reference').value,mode=mode),
                                       load_settings(self.get_parameter('settings').value))
            topic = '/cf/trial/command' if mode in ('marker_trial','marker_sequence') else '/cf/m1/hover_proposal'
            self.output = self.create_publisher(String, topic, 1)
            self.navigation_pub=self.create_publisher(String,'/cf/navigation/state',1)
            if self.runtime.cfg.get('mission_chain',{}).get('enabled'):
                self.create_subscription(String,'/cf/mission/land',self.chain_land,1)
            self.m1_status_pub=self.create_publisher(String,'/cf/m1/status',1)
            record = self.get_parameter('record').value
            self.record = open(record,'x',buffering=262144) if record else None
            self.image_record=None
            if record and self.runtime.reference.gate is not None:
                from .image_record import ImageRecorder
                from pathlib import Path
                self.image_record=ImageRecorder(Path(record).parent/'gate_frames')
            self.last_flush = time.monotonic()
            self.pending_image = None
            self.create_subscription(String, '/cf/telemetry/blocks', self.telemetry, 100)
            image_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                   reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Image, '/cf/camera/image_raw', self.image, image_qos)
            if mode in ('marker_trial','marker_sequence'):
                self.create_subscription(Empty,'/cf/trial/land',lambda msg:self.runtime.request_landing(),1)
            self.last_m1_status=None;self.last_m1_status_time=-float('inf')
            self.last_status=None
            self.last_status_time=-float('inf')
            self.create_timer(.05, self.tick)
            self.get_logger().info('Mission1 ready; hover proposals only, no radio commands')

        def chain_land(self,message):
            data=json.loads(message.data)
            if data.get('run_id')!=self.runtime.run_id:return
            if self.runtime.handoff_ready:
                height=data.get('height')
                if isinstance(height,(int,float)) and np.isfinite(height):self.runtime.height=float(height)
                self.runtime.chain_landing_reason=data.get('error') or ''
                self.runtime.request_landing()

        def telemetry(self, message):
            try:
                self.runtime.telemetry(json.loads(message.data))
            except (ValueError, KeyError, TypeError) as exc:
                self.runtime.estimator.invalidate('malformed_telemetry')
                self.get_logger().error(str(exc))

        def image(self, message):
            if (message.encoding != 'mono8' or (message.width,message.height) != (160,160)
                    or message.step < 160 or len(message.data) != message.step*160):
                self.get_logger().error('raw 160x160 mono8 required')
                return
            ros_stamp = message.header.stamp.sec + message.header.stamp.nanosec/1e9
            age = self.get_clock().now().nanoseconds/1e9-ros_stamp
            if not vision_age_ok(self.runtime.cfg,age,.2):
                return
            # Replace the pending frame; do not run perception on every callback.
            # Header is ROS wall time at receiver completion, not a GAP8 tick.
            self.pending_image = (message, time.monotonic()-age)

        def tick(self):
            pending, self.pending_image = self.pending_image, None
            if pending is not None:
                message, received = pending
                if vision_age_ok(self.runtime.cfg, time.monotonic()-received, .2):
                    pixels = np.frombuffer(message.data, np.uint8).reshape(160,message.step)[:,:160]
                    self.runtime.image(pixels, received)
                    if self.image_record is not None and self.runtime.phase not in ('DONE','FAULT'):
                        self.image_record.submit(pixels,dict(received_at=received,frame=self.runtime.frame,
                            phase=self.runtime.phase,target=self.runtime.mission.target['id'],
                            vision=json.loads(json.dumps(getattr(self.runtime,'vision_diagnostics',{})))))
            command = self.runtime.tick(time.monotonic())
            state=self.runtime.state
            if self.runtime.cfg.get('mission_chain',{}).get('enabled'):
                nav=dict(valid=state is not None,stamp=time.monotonic(),run_id=self.runtime.run_id,
                    source_epoch=self.runtime.estimator.epoch,height=self.runtime.height,
                    handoff_ready=self.runtime.handoff_ready,phase=self.runtime.phase,
                    target_kind=self.runtime.mission.target['kind'],navigation_origin=self.runtime.navigation_origin,
                    m1_velocity_world=self.runtime.handoff_velocity.tolist())
                if state is not None:
                    nav.update(time=state.time,odom=state.odom.tolist(),position=state.position.tolist(),velocity=state.velocity.tolist(),
                        R_arena_body=state.R_arena_body.tolist(),ekf_z=state.ekf_z,sigma=state.sigma,epoch=state.epoch,flow_valid=state.flow_valid)
                self.navigation_pub.publish(String(data=json.dumps(nav,allow_nan=False)))
            tracking=command.get('tracking') or {}
            vision=command.get('vision_diagnostics') or {}
            status=(command.get('phase'),command.get('task'),tracking.get('guidance_phase'),
                    command.get('reason'),vision.get('last_reason'))
            now=time.monotonic()
            if status!=self.last_status and now-self.last_status_time>=1.:
                self.get_logger().info('Mission status: '+str(status)+' readiness='+
                                       json.dumps(command.get('readiness',{}))+' tracking='+json.dumps(tracking))
                self.last_status=status;self.last_status_time=now
            if self.image_record is not None:
                command['image_recording']=dict(written=self.image_record.written,dropped=self.image_record.dropped,error=self.image_record.error)
            encoded=json.dumps(command,allow_nan=False)
            self.output.publish(String(data=encoded))
            if command.get('m1_status') is not None:
                m1_encoded=json.dumps(command['m1_status'],allow_nan=False)
                if m1_encoded!=self.last_m1_status or now-self.last_m1_status_time>=1.:
                    self.m1_status_pub.publish(String(data=m1_encoded))
                    self.last_m1_status=m1_encoded;self.last_m1_status_time=now
            if self.record:
                self.record.write(encoded+'\n')
                if now-self.last_flush >= 1.:
                    self.record.flush()
                    self.last_flush = now

    rclpy.init(args=args)
    node = None
    try:
        node = MissionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            if node.image_record is not None:node.image_record.close()
            if node.record:
                node.record.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
