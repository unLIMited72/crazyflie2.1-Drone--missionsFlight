"""M3 proposes commands; the common bridge alone owns radio and terminal sequence."""
import json
import time
import numpy as np
from cf_mission1.reference import load_settings
from cf_mission1.calibration import RawCalibration
from .shared_radio import adapter
from .runtime import Runtime

def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
    from std_msgs.msg import String
    from sensor_msgs.msg import Image
    class Mission3(Node):
        def __init__(self):
            super().__init__('cf_mission3')
            for name in ('settings','record'):self.declare_parameter(name,'')
            cfg=load_settings(self.get_parameter('settings').value)
            path=self.get_parameter('record').value;self.record=open(path,'x',buffering=1) if path else None
            cal=RawCalibration(cfg['camera_file']);self.runtime=Runtime(cfg['m3'],dict(K=cal.K.tolist(),D=cal.D.tolist()),self.event)
            self.raw=adapter(cfg['m3']['landing'],lambda *args:None);self.nav=None;self.m2=None;self.pending=None;self.last_image=None;self.io=None
            self.output=self.create_publisher(String,'/cf/m3/command',1)
            self.create_subscription(String,'/cf/navigation/state',lambda m:setattr(self,'nav',json.loads(m.data)),1)
            self.create_subscription(String,'/cf/m2/command',lambda m:setattr(self,'m2',json.loads(m.data)),1)
            self.create_subscription(String,'/cf/telemetry/blocks',lambda m:self.raw.receive(json.loads(m.data)),100)
            self.create_subscription(String,'/cf/io/status',lambda m:setattr(self,'io',json.loads(m.data)),10)
            qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Image,'/cf/camera/image_raw',self.image,qos);self.create_timer(.02,self.tick)
        def event(self,name,data):
            if self.record:self.record.write(json.dumps(dict(event=name,**data),allow_nan=False)+'\n')
        def image(self,msg):
            stamp=(msg.header.stamp.sec,msg.header.stamp.nanosec)
            if stamp!=self.last_image and msg.encoding=='mono8' and (msg.width,msg.height)==(160,160) and msg.step>=160 and len(msg.data)==160*msg.step:
                self.pending=np.frombuffer(msg.data,np.uint8).reshape(160,msg.step)[:,:160].copy();self.last_image=stamp
        def tick(self):
            now=time.monotonic();s=self.raw.snapshot(now);nav=self.nav;m2=self.m2;rt=self.runtime
            if not all(np.isfinite(s.get(k,float('nan'))) for k in ('x','y','z','roll','pitch','yaw')):return
            if not rt.active:
                if not (nav and nav.get('valid') and m2 and m2.get('m2_complete') and m2.get('run_id')==nav.get('run_id') and m2.get('source_epoch')==nav.get('source_epoch') and now<m2.get('valid_until',0)):return
                rt.activate(nav,s,now)
            if self.pending is not None:
                pixels,self.pending=self.pending,None;rt.image(pixels,now,s)
            command=rt.tick(s,now)
            # Landing sequence completion and subsequent disarm are separate evidence.
            command['m3_complete']=bool(rt.disarm_confirmed and self.io and self.io.get('landing_done',self.io.get('landing_a_done')))
            if self.io and self.io.get('landing_error',self.io.get('landing_a_error')):command['m3_error']=self.io.get('landing_error',self.io.get('landing_a_error'))
            self.output.publish(String(data=json.dumps(command,allow_nan=False)));self.event('command',command)
    rclpy.init(args=args);node=Mission3()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node.record:node.record.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
