"""Prepare a modular M1/M2 bundle from one arena export, without hardware access."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from cf_mission1.sequence import prepare as prepare_m1
from cf_mission1.reference import Reference,load_settings
from cf_mission1.m1_runtime import M1Runtime
from .guidance import RingGuidance,DEFAULTS


def check(directory):
    d=Path(directory);manifest=json.loads((d/'manifest.json').read_text())
    for name,digest in manifest.items():
        if hashlib.sha256((d/name).read_bytes()).hexdigest()!=digest:raise ValueError('bundle changed: '+name)
    cfg=load_settings(d/'settings.json');ref=Reference.load(d/'reference.json',mode='marker_sequence')
    M1Runtime(ref,cfg)
    from cf_mission1.flight_guard import FlightGuard
    FlightGuard(cfg)
    guidance=RingGuidance(json.loads((d/'route.json').read_text()),cfg['m2'])
    if not cfg['mission_chain']['enabled']:raise ValueError('chain must be enabled')
    if any(p['position'][2]>cfg['trial']['max_local_height_m'] for p in json.loads((d/'route.json').read_text())['path']['points'] if p.get('mission_id')=='M2'):
        raise ValueError('M2 altitude exceeds trial.max_local_height_m; revise settings or plan')
    if cfg['mission_chain']['ring_ids']!=[r['id'] for r in guidance.rings]:raise ValueError('ring ownership mismatch')
    if cfg.get('m3'):
        from crazyflie_aruco_drop_test.safety_guard import validate_config
        from cf_mission3.runtime import Runtime
        from cf_mission1.calibration import RawCalibration
        validate_config(cfg['m3']['landing'])
        if cfg['m3']['landing'].get('landing_backend') not in ('firmware_a','host_pwm') or not cfg['mission_chain'].get('m3_enabled'):raise ValueError('M3 landing chain configuration required')
        cal=RawCalibration(cfg['camera_file']);Runtime(cfg['m3'],dict(K=cal.K.tolist(),D=cal.D.tolist()),lambda *args:None)
    return cfg


def marker_visit_route(route, policy):
    """Preplan board viewpoints; keep the terminal opening and downstream tasks."""
    import copy
    import numpy as np
    from arena_planner.trajectory import generate
    data=copy.deepcopy(route['configuration'])
    objects={o['id']:o for o in data['objects']}
    tasks=[i for i in data['sequence'] if i['mission']=='M1']
    gate=objects[tasks[-1]['object']]
    if gate['kind']!='gate':raise ValueError('marker visits require a terminal M1 gate')
    normal=np.asarray(gate['normal'],dtype=float);normal/=np.linalg.norm(normal)
    right=np.cross(normal,[0.,0.,1.]);right/=np.linalg.norm(right)
    center=np.asarray(gate['position'],dtype=float)
    board=policy['gate_perception']['marker_board']
    layout={m['id']:m for m in board['markers']}
    visits=[]
    for mid in (1,2,3):
        oid='m1_board_visit_'+str(mid)
        if oid in objects:raise ValueError('reserved object ID: '+oid)
        offset=layout[mid]
        position=center+right*offset['right_m']+np.array([0.,0.,offset['up_m']])
        data['objects'].append(dict(id=oid,kind='marker',marker_id=mid,
            position=position.tolist(),normal=(-normal).tolist(),code_size=.21,
            print_size=.21,code_width=.21,code_height=.20,standoff=.8,
            alignment_hold_s=1.,measured=False,clearance=0.))
        visits.append(dict(mission='M1',object=oid))
    data['sequence']=visits+[dict(mission='M1',object=gate['id'])]+[
        i for i in data['sequence'] if i['mission']!='M1']
    return generate(data)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path,nargs='?');p.add_argument('--check',type=Path)
    for name in ('settings','policy','planner','output'):p.add_argument('--'+name,type=Path)
    p.add_argument('--m1-mode',choices=('direct','markers'),default='direct')
    p.add_argument('--m3',action='store_true');p.add_argument('--landing-profile',type=Path)
    p.add_argument('--landing-backend',choices=('firmware_a','host_pwm'),default='firmware_a')
    a=p.parse_args()
    if a.check:check(a.check);print('M1/M2 bundle verified (offline)');return
    if not all((a.source,a.settings,a.policy,a.planner,a.output)):p.error('source, settings, policy, planner, output required')
    if a.output.exists():p.error('output already exists')
    sys.path.insert(0,str(a.planner.resolve()))
    from arena_planner.model import load
    from arena_planner.trajectory import generate
    raw=json.loads(a.source.read_text())
    route=raw if 'configuration' in raw else generate(load(a.source))
    original_hash=hashlib.sha256(json.dumps(route['configuration'],sort_keys=True,allow_nan=False).encode()).hexdigest()
    if route.get('config_sha256')!=original_hash:raise ValueError('export configuration hash mismatch')
    for obj in route['configuration']['objects']:
        if obj['kind']=='gate':obj['width']=.5
    route['config_sha256']=hashlib.sha256(json.dumps(route['configuration'],sort_keys=True,allow_nan=False).encode()).hexdigest()
    policy=json.loads(a.policy.read_text())
    if a.m1_mode=='markers':route=marker_visit_route(route,policy)
    guidance=RingGuidance(route)
    a.output.mkdir(parents=True)
    (a.output/'route.json').write_text(json.dumps(route,indent=2,ensure_ascii=False))
    settings_path=a.settings
    policy_path=a.policy
    if a.m1_mode=='markers':
        settings=load_settings(a.settings)
        height=max(o['position'][2] for o in route['configuration']['objects'] if o.get('alignment_hold_s'))
        settings['trial']['max_local_height_m']=max(settings['trial']['max_local_height_m'],height+.05)
        settings_path=a.output/'visit_settings.json'
        settings_path.write_text(json.dumps(settings,indent=2))
        policy['markers']={str(i):dict(standoff_m=.8,trigger_radius_m=.1) for i in (1,2,3)}
        policy.pop('marker_ids',None)
        policy_path=a.output/'visit_policy.json'
        policy_path.write_text(json.dumps(policy,indent=2))
    reference,cfg,report=prepare_m1(a.output/'route.json',settings_path,policy_path,a.planner,handoff=True)
    cfg['mission_chain']['m1_mode']=a.m1_mode
    report['m1_mode']=a.m1_mode
    if reference['path']['points'][-1]['event_type']!='EXIT':raise ValueError('M1 must end at M1→M2 opening')
    cfg['mission_chain']=dict(enabled=True,retry_perception=True,m1_mode=a.m1_mode,ring_ids=[r['id'] for r in guidance.rings])
    cfg['m2']=dict(DEFAULTS)
    # This is the supplied team's 0.70 m/s crossing envelope, not the M1 general limit.
    policy=json.loads(a.policy.read_text());cfg['m2'].update(policy.get('m2',{}))
    cfg['m2']['retry_perception']=True
    RingGuidance(route,cfg['m2'])
    if a.m3:
        import yaml
        from cf_mission3.plan import prepare as prepare_m3
        if not a.landing_profile:p.error('--landing-profile required with --m3')
        cfg['m3']=prepare_m3(route,yaml.safe_load(a.landing_profile.read_text()),policy.get('m3'),cfg['m2'])
        cfg['m3']['landing'].update(R_body_camera=cfg['camera']['R_body_camera'],t_body_camera_m=cfg['camera']['t_body_camera'],motor_power_ramp_enabled=a.landing_backend=='host_pwm',landing_backend=a.landing_backend)
        cfg['m3']['landing'].update(min_battery_v=cfg['min_battery_v'],battery_low_hold_s=cfg.get('battery_low_hold_s',0.))
        cfg['mission_chain']['m3_enabled']=True
        if cfg['m3']['search_height_m']>cfg['trial']['max_local_height_m']:raise ValueError('M3 search height exceeds configured flight height')
    report.update(scope='M1 opening → M2 five rectangles → M1 landing lifecycle',handoff='body_clearance_no_exit_stop',m2_rings=guidance.rings,
                  hardware_connected=False,flight_validated=False)
    if a.m3:report.update(scope='M1 opening → M2 five rectangles → M3 rover visual approach → '+a.landing_backend+' landing',m3=cfg['m3'],rover_start_known=False)
    (a.output/'camera.json').write_bytes(Path(cfg['camera_file']).read_bytes());cfg['camera_file']='camera.json'
    for name,value in [('reference.json',reference),('settings.json',cfg),('report.json',report)]:
        (a.output/name).write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False))
    names=('reference.json','settings.json','report.json','route.json','camera.json')
    (a.output/'manifest.json').write_text(json.dumps({n:hashlib.sha256((a.output/n).read_bytes()).hexdigest() for n in names},indent=2))
    check(a.output)
    print(json.dumps(dict(bundle=str(a.output.resolve()),m2_ids=[r['marker_id'] for r in guidance.rings],handoff=True,hardware_connected=False),ensure_ascii=False))

if __name__=='__main__':main()
