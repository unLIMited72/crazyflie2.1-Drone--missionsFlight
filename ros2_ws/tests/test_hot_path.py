"""Regression checks for the bounded, vectorized flight hot path."""
from types import SimpleNamespace
import math
import numpy as np
import pytest
from cf_mission1.safety import clearance, clearances, column_obstacle, corridor_reason

SHAPES = [
    dict(kind='wall', position=[.2,.3,.4], end=[2.,1.], thickness=.1, height=2.),
    dict(kind='wall', position=[.2,.3,.4], end=[.2,.3], thickness=.1, height=2.),
    dict(kind='no_fly', position=[.2,.3,.4], size=[2.,.1,1.], yaw=.72),
    dict(kind='pillar', position=[.2,.3,.4], radius=.2, height=2.),
    dict(kind='gate', position=[.2,.3,.4], normal=[1.,.3,.2], thickness=.1,
         width=1.,height=1.5,frame=.1),
    dict(kind='ring', position=[.2,.3,.4], normal=[1.,.3,.2], thickness=.1,
         inner_diameter=.7,outer_diameter=1.),
    dict(kind='marker', position=[.2,.3,.4]),
    dict(kind='ring', position=[.2,.3,.4], normal=[0.,0.,1.], thickness=.1,
         inner_diameter=.7,outer_diameter=1.),
]

@pytest.mark.parametrize('shape', SHAPES)
def test_vector_distances_match_scalar_geometry(shape):
    points=np.random.default_rng(481).uniform(-2,3,(200,3))
    np.testing.assert_allclose(clearances(points,shape),
                               [clearance(p,shape) for p in points],atol=2e-15)


def test_column_preserves_first_hit_order_and_map_edits():
    objects=[dict(id='high',kind='no_fly',position=[0,0,.9],size=[.1,.1,.1]),
             dict(id='low',kind='no_fly',position=[0,0,.3],size=[.1,.1,.1])]
    ref=SimpleNamespace(config=dict(objects=objects,bounds=[[-2,-2,0],[2,2,2]]))
    cfg=dict(body_radius=.12,acceleration=.2)
    assert column_obstacle(ref,cfg,np.array([0.,0.,1.]),0.)=='low'
    objects[1]['position'][0]=1.
    assert column_obstacle(ref,cfg,np.array([0.,0.,1.]),0.)=='high'
    objects[0]['position'][0]=1.
    assert column_obstacle(ref,cfg,np.array([0.,0.,1.]),0.) is None


def test_corridor_matches_scalar_first_reason():
    rng=np.random.default_rng(145)
    objects=[dict(s,id=str(i)) for i,s in enumerate(SHAPES) if i not in (1,7)]
    ref=SimpleNamespace(config=dict(objects=objects,bounds=[[-2,-2,0],[2,2,2]]))
    cfg=dict(body_radius=.12,acceleration=.2)
    for _ in range(100):
        position=rng.uniform(-2,2,3);velocity=rng.uniform(-.3,.3,3)
        end=position+velocity*(.2+np.linalg.norm(velocity)/(2*cfg['acceleration']))
        distance=np.linalg.norm(end-position);count=max(1,math.ceil(distance/.04))
        radius=cfg['body_radius']+distance/(2*count)
        expected=None
        for p in position+np.linspace(0,1,count+1)[:,None]*(end-position):
            if np.any(p<[-2,-2,0]) or np.any(p>[2,2,2]):
                expected='map_boundary_exceeded';break
            hit=next((o['id'] for o in objects if clearance(p,o)<=radius),None)
            if hit is not None:
                expected='map_obstacle:'+hit;break
        assert corridor_reason(ref,cfg,SimpleNamespace(position=position),velocity)==expected


def test_ros_adapter_only_processes_latest_frame_on_tick(monkeypatch, tmp_path):
    """Drive actual adapter callbacks without ROS transport or flight hardware."""
    import sys
    from unittest.mock import MagicMock
    from cf_mission1 import ros_node, m1_runtime
    runtime=MagicMock()
    runtime.reference.gate=None
    runtime.cfg={'vision_age_checks':False}
    runtime.tick.return_value={'phase':'APPROACH','reason':'','valid':False,'m1_status':{'mission_id':'M1'}}
    runtime_type=MagicMock(return_value=runtime)
    monkeypatch.setattr(m1_runtime,'M1Runtime',runtime_type)
    monkeypatch.setattr(ros_node.Reference,'load',lambda *a,**k:None)
    monkeypatch.setattr(ros_node,'load_settings',lambda *a:runtime.cfg)
    monkeypatch.setattr(ros_node.time,'monotonic',lambda:20.)
    subscriptions={};timers=[];publishers={}
    class Node:
        def __init__(self,*a):pass
        def declare_parameter(self,*a):pass
        def get_parameter(self,name):
            return SimpleNamespace(value={'mode':'marker_sequence','record':str(tmp_path/'commands.jsonl'),
                                          'use_sim_time':False}.get(name,''))
        def create_publisher(self,kind,topic,qos):
            publishers[topic]=MagicMock();return publishers[topic]
        def create_subscription(self,kind,topic,callback,qos):subscriptions[topic]=(callback,qos)
        def create_timer(self,period,callback):timers.append(callback)
        def get_logger(self):return MagicMock()
        def get_clock(self):return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000))
        def destroy_node(self):pass
    rclpy=MagicMock();rclpy.ok.return_value=True
    def spin(node):
        callback,qos=subscriptions['/cf/camera/image_raw']
        assert qos.depth==1
        for value in range(10):
            callback(SimpleNamespace(encoding='mono8',width=160,height=160,step=160,
                data=bytes([value])*25600,header=SimpleNamespace(stamp=SimpleNamespace(sec=10,nanosec=0))))
        runtime.image.assert_not_called()
        timers[0]()
        assert runtime.image.call_count==1
        assert np.all(runtime.image.call_args.args[0]==9)
        assert runtime.image.call_args.args[1]==20.
        timers[0]()
        assert runtime.image.call_count==1  # Never reuse a frame as a new observation.
    rclpy.spin.side_effect=spin
    for name,module in {
        'rclpy':rclpy,'rclpy.node':SimpleNamespace(Node=Node),
        'rclpy.qos':SimpleNamespace(QoSProfile=lambda **kw:SimpleNamespace(**kw),
            ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1),HistoryPolicy=SimpleNamespace(KEEP_LAST=1)),
        'std_msgs.msg':SimpleNamespace(String=lambda **kw:SimpleNamespace(**kw),Empty=object),
        'sensor_msgs.msg':SimpleNamespace(Image=object),
    }.items():monkeypatch.setitem(sys.modules,name,module)
    ros_node.main()
    assert len((tmp_path/'commands.jsonl').read_text().splitlines())==2
    assert publishers['/cf/m1/status'].publish.call_count==1
    assert publishers['/cf/trial/command'].publish.call_count==2
