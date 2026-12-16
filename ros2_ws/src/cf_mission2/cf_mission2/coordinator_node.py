import json
import time
from .coordinator import MissionMux

def main(args=None):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    class Coordinator(Node):
        def __init__(self):
            super().__init__('cf_mission_coordinator');self.declare_parameter('m3_enabled',False)
            self.mux=MissionMux(self.get_parameter('m3_enabled').value);self.m1=None;self.m2=None;self.m3=None
            self.output=self.create_publisher(String,'/cf/trial/command',1)
            self.land=self.create_publisher(String,'/cf/mission/land',1)
            self.status=self.create_publisher(String,'/cf/mission/status',1)
            self.create_subscription(String,'/cf/m1/command',lambda m:setattr(self,'m1',json.loads(m.data)),1)
            self.create_subscription(String,'/cf/m2/command',lambda m:setattr(self,'m2',json.loads(m.data)),1)
            self.create_subscription(String,'/cf/m3/command',lambda m:setattr(self,'m3',json.loads(m.data)),1)
            self.create_timer(.02,self.tick)
        def tick(self):
            command,land=self.mux.select(self.m1,self.m2,time.monotonic(),self.m3)
            if land:self.land.publish(String(data=json.dumps(land)))
            if command:self.output.publish(String(data=json.dumps(command,allow_nan=False)))
            self.status.publish(String(data=json.dumps(dict(owner=self.mux.owner,landing=self.mux.landing,run_id=self.mux.run_id,m2_complete=self.mux.m2_complete,m3_complete=self.mux.m3_complete,error=self.mux.error,
                mission_success=bool((self.mux.m3_complete if self.mux.m3_enabled else self.mux.m2_complete and self.m1 and self.m1.get('mission_success')) and not self.mux.error)))))
    rclpy.init(args=args);node=Coordinator()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
