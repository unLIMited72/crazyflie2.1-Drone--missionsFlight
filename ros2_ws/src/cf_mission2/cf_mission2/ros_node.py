"""Independent M2 perception/guidance node. Uses shared M1 navigation frame; no radio."""
import json
import time
from pathlib import Path
import numpy as np
import cv2
from cf_mission1.perception import Perception
from cf_mission1.reference import load_settings
from cf_mission1.telemetry import State
from .guidance import RingGuidance
from .perception import refine_ring


def decode_state(data):
    return State(**{k:np.asarray(data[k],float) if k in ('odom','position','velocity','R_arena_body') else data[k]
                   for k in State.__dataclass_fields__})

def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
    from std_msgs.msg import String
    from sensor_msgs.msg import Image
    class Mission2(Node):
        def __init__(self):
            super().__init__('cf_mission2')
            for k in ('route','settings','record'):self.declare_parameter(k,'')
            self.cfg=load_settings(self.get_parameter('settings').value)
            self.guidance=RingGuidance(json.loads(Path(self.get_parameter('route').value).read_text()),self.cfg['m2'])
            self.perception=Perception(self.cfg);self.nav=None;self.pending=None;self.frame=0;self.origin=None;self.error=None
            self.last_image_stamp=None;self.ring_width_refinements=0
            self.last_image_received=None;self.image_diagnostics={}
            record=self.get_parameter('record').value;self.record=open(record,'x',buffering=1) if record else None
            self.output=self.create_publisher(String,'/cf/m2/command',1);self.status=self.create_publisher(String,'/cf/m2/status',1)
            self.create_subscription(String,'/cf/navigation/state',self.navigation,1)
            qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Image,'/cf/camera/image_raw',self.image,qos)
            self.create_timer(.05,self.tick)
        def navigation(self,msg):
            self.nav=json.loads(msg.data)
            origin=(self.nav.get('navigation_origin') or {}).get('stamp')
            if origin!=self.origin and not self.guidance.active:self.guidance.cache.clear();self.origin=origin
        def image(self,msg):
            if msg.encoding=='mono8' and (msg.width,msg.height)==(160,160) and msg.step>=160 and len(msg.data)==msg.step*160:
                stamp=(msg.header.stamp.sec,msg.header.stamp.nanosec)
                if stamp!=self.last_image_stamp:
                    received=time.monotonic()
                    interval=None if self.last_image_received is None else received-self.last_image_received
                    self.pending=(msg,received,interval);self.last_image_stamp=stamp;self.last_image_received=received
        def tick(self):
            now=time.monotonic();nav=self.nav
            if not nav or not nav.get('valid') or now-nav['stamp']>.15:return
            state=decode_state(nav)
            if self.pending is not None and nav.get('navigation_origin') and (nav['target_kind']=='gate' or self.guidance.active):
                (msg,received,interval),self.pending=self.pending,None;self.frame+=1
                try:
                    pixels=np.frombuffer(msg.data,np.uint8).reshape(160,msg.step)[:,:160]
                    perception=self.perception
                    corners,ids,_=(perception.detector.detectMarkers(pixels) if perception.detector else cv2.aruco.detectMarkers(pixels,perception.dictionary,parameters=perception.params))
                    self.image_diagnostics=dict(frame=self.frame,received=received,receive_interval_s=interval,
                        processing_delay_s=now-received,detected_ids=[] if ids is None else ids.ravel().tolist(),observations=[])
                    if ids is not None:
                        rings={r['marker_id']:r for r in self.guidance.rings}
                        for quad,mid in zip(corners,ids.ravel()):
                            ring=rings.get(int(mid))
                            entry=dict(marker_id=int(mid),accepted=False)
                            self.image_diagnostics['observations'].append(entry)
                            if ring is None:entry['reason']='id_not_in_route';continue
                            if np.count_nonzero(ids==mid)!=1:entry['reason']='duplicate_id_in_image';continue
                            board_ids={e['id'] for e in self.cfg.get('gate_perception',{}).get('marker_board',{}).get('markers',[])}
                            if not self.guidance.active and int(mid) in board_ids:entry['reason']='m1_board_id_before_handoff';continue
                            pose=perception.solve(quad,ring['marker_code_width_m'],ring['marker_code_height_m'])
                            entry['reason']=perception.solve_reason
                            if pose:
                                relative,refined=refine_ring(perception,pixels,ring,pose[0],state)
                                self.ring_width_refinements+=int(refined)
                                accepted=self.guidance.observe(int(mid),relative,state,self.frame,received,normal_body=pose[1])
                                entry.update(accepted=accepted,rim_refined=bool(refined),reason='accepted' if accepted else 'guidance_association_rejected')
                    if self.record:self.record.write(json.dumps(dict(event='m2_image',stamp=now,**self.image_diagnostics),allow_nan=False)+'\n')
                except Exception as exc:
                    self.image_diagnostics=dict(frame=self.frame,received=received,reason='perception_error_retry',error=type(exc).__name__)
                    if self.record:self.record.write(json.dumps(dict(event='m2_image',stamp=now,**self.image_diagnostics))+'\n')
            if nav.get('handoff_ready') and not self.guidance.active:
                self.guidance.activate(state,now,nav['m1_velocity_world'],nav['height'])
            output=None
            if self.guidance.active and nav['phase'] not in ('LAND','STOPPING','DONE','FAULT'):
                try:output=None if self.error else self.guidance.command(state,now)
                except ValueError as exc:self.error=str(exc)
                if output is None:output=dict(vx=0.,vy=0.,vz=0.,yaw_rate=0.,height=self.guidance.height)
                command=dict(stamp=now,valid_until=now+.15,valid=True,action='hover',phase='APPROACH',mode='hover',
                    frame_id='body_heading_flu',height_frame='onboard_local_z',source_epoch=nav['source_epoch'],run_id=nav['run_id'],
                    mission_id='M2',task=self.guidance.rings[min(self.guidance.index,4)]['id'],
                    m2_complete=self.guidance.done,m2_error=self.error,tracking=self.guidance.diagnostic,**output)
                self.output.publish(String(data=json.dumps(command,allow_nan=False)))
                if self.record:self.record.write(json.dumps(command,allow_nan=False)+'\n')
            report=dict(ring_width_m=.5,ring_width_refinements=self.ring_width_refinements,active=self.guidance.active,phase=self.guidance.phase,completed=self.guidance.completed,
                perception=self.image_diagnostics,
                prefetched=list(self.guidance.cache),ring_index=self.guidance.index,error=self.error,
                image_time_basis='latest_host_processing_state_not_exposure_time',guidance=self.guidance.diagnostic)
            self.status.publish(String(data=json.dumps(report,allow_nan=False)))
    rclpy.init(args=args);node=Mission2()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node.record:node.record.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
