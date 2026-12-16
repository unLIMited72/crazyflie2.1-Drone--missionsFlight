"""Offline import/replanning of arena_planner exports; never opens hardware."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np
from .reference import Reference, load_settings, apply_marker_dimensions
from .m1_runtime import M1Runtime


def prepare(source, settings, policy, planner, handoff=False):
    source=Path(source)
    if source.suffix.lower() in ('.yaml','.yml'):
        import yaml
        exported=yaml.safe_load(source.read_text())
    elif source.suffix.lower()=='.json':
        exported=json.loads(source.read_text())
    else:
        raise ValueError('JSON/YAML trajectory export required; CSV lacks geometry and configuration')
    if exported.get('version')!=1 or exported.get('frame_id')!='arena' or 'configuration' not in exported:
        raise ValueError('arena_planner trajectory export version 1 required')
    data=copy.deepcopy(exported['configuration'])
    digest=hashlib.sha256(json.dumps(data,sort_keys=True,allow_nan=False).encode()).hexdigest()
    if exported.get('config_sha256') != digest:
        raise ValueError('export configuration hash mismatch; export again from planner')
    cfg=load_settings(settings)
    cfg['trial'].pop('hold_s',None)
    if handoff:cfg['mission_chain']={'enabled':True}
    cfg['require_shared_ground_reference']=True
    rules=json.loads(Path(policy).read_text())
    from .landing_guidance import settings as landing_settings
    cfg['landing_guidance']=landing_settings(rules)
    cfg['firmware_profile']=rules.get('firmware_profile','unspecified')
    cfg['tof_health_grace_s']=rules.get('tof_health_grace_s',0.)
    battery=rules.get('min_battery_v',cfg['min_battery_v'])
    if type(battery) not in (int,float) or not math.isfinite(battery) or not 2.5<=battery<=4.2:
        raise ValueError('min_battery_v must be finite and within 2.5..4.2V')
    cfg['min_battery_v']=battery
    cfg['battery_low_hold_s']=rules.get('battery_low_hold_s',0.)
    if type(cfg['battery_low_hold_s']) not in (int,float) or not math.isfinite(cfg['battery_low_hold_s']) or cfg['battery_low_hold_s']<0:
        raise ValueError('battery_low_hold_s must be finite and nonnegative')
    cfg['battery_low_by_voltage']='min_battery_v' in rules
    from .sequence_guidance import settings as guidance_settings
    cfg['sequence_guidance']=guidance_settings(dict(sequence_guidance=rules.get('sequence_guidance',{})))
    from .link_recovery import settings as link_settings
    cfg['link_recovery']=link_settings(dict(link_recovery=rules.get('link_recovery',{'enabled':True})))
    cfg['radio_log_period_ms']=rules.get('radio_log_period_ms',{'C':200,'D':200,'H':500})
    cfg['telemetry_delay_multiplier']=rules.get('telemetry_delay_multiplier',cfg.get('telemetry_delay_multiplier',1.))
    cfg['command_watchdog_s']=rules.get('command_watchdog_s',cfg.get('command_watchdog_s',.15))
    from .flight_guard import FlightGuard
    FlightGuard(cfg)  # Validate shared telemetry/watchdog settings before planning.
    sys.path.insert(0,str(Path(planner).resolve()))
    from .planner_adapter import generate
    from arena_planner.facility import boxes
    for marker in data['objects']:
        if marker['kind']=='marker':
            apply_marker_dimensions(marker)
            # Planner optical extent uses the fixed code bounding square, not an imported paper size.
            marker['print_size']=marker['code_size']
    objects={o['id']:o for o in data['objects']}
    if len(objects)!=len(data['objects']):
        raise ValueError('duplicate object IDs')
    sequence=[]; excluded=[]
    gate_objects=[]
    overrides_gate=rules.get('gate_overrides',{})
    for obj in data['objects']:
        if obj['id'] in overrides_gate:
            height=overrides_gate[obj['id']]['center_height_m']
            if not isinstance(height,(float,int)) or not math.isfinite(height):raise ValueError('invalid gate center height')
            if obj['kind']=='gate':obj['position'][2]=height
            elif obj.get('opening'):obj['opening']['bottom']=height-obj['position'][2]-obj['opening']['height']/2
            else:raise ValueError('gate override target has no opening')
    if set(overrides_gate)-set(objects):raise ValueError('unknown gate override ID')
    for item in data['sequence']:
        if item['mission']!='M1':
            excluded.append(item);continue
        obj=objects[item['object']]
        if obj['kind']=='gate' or (obj['kind']=='structure' and obj.get('opening')):
            gate_objects.append(obj);sequence.append(item);continue
        if obj['kind']!='marker':
            excluded.append(item);continue
        sequence.append(item)
    if not sequence:
        raise ValueError('no M1 markers or gate in export')
    if len(gate_objects)>1 or (gate_objects and sequence[-1]['object']!=gate_objects[0]['id']):
        raise ValueError('one terminal M1 gate is supported')
    if len({i['object'] for i in sequence})!=len(sequence):
        raise ValueError('repeated marker visits are unsupported')
    marker_ids=[objects[i['object']].get('marker_id') for i in sequence if objects[i['object']]['kind']=='marker']
    if any(type(i) is not int or not 0<=i<50 for i in marker_ids) or len(set(marker_ids))!=len(marker_ids):
        raise ValueError('assign unique DICT_4X4_50 marker IDs (0..49) in planner')
    selected=rules.get('marker_ids')
    if selected is not None and gate_objects:raise ValueError('marker_ids subset cannot be used with a gate')
    if selected is not None:
        if (not isinstance(selected,list) or not selected or
                any(type(i) is not int for i in selected) or len(set(selected))!=len(selected)
                or set(selected)-set(marker_ids)):
            raise ValueError('marker_ids must be a nonempty unique subset of M1 IDs')
        excluded.extend(i for i in sequence if objects[i['object']]['marker_id'] not in selected)
        # Subset selection preserves the planner's visit order.
        sequence=[i for i in sequence if objects[i['object']]['marker_id'] in selected]
    overrides=rules.get('markers',{})
    if set(overrides)-{str(i) for i in marker_ids}:
        raise ValueError('policy contains marker IDs absent from M1 sequence')
    for item in sequence:
        marker=objects[item['object']]
        if marker['kind']!='marker':continue
        rule=dict(rules['defaults'],**overrides.get(str(marker['marker_id']),{}))
        if rule.get('standoff_m') is None:
            rule['standoff_m']=marker['standoff']
        rule.setdefault('trigger_radius_m',cfg['trial'].get('arrival_tolerance_m',.1))
        for key in ('standoff_m','trigger_radius_m'):
            value=rule[key]
            if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
                raise ValueError('positive finite '+key+' required')
        marker.pop('hold_s',None)
        marker.update(standoff=rule['standoff_m'],trigger_radius_m=rule['trigger_radius_m'])
    start=next(o for o in data['objects'] if o['kind']=='start')
    start_height=start.get('takeoff_altitude',start['position'][2])
    if type(start_height) not in (int,float) or not math.isfinite(start_height) or start_height<=cfg['trial']['ground_body_z']:
        raise ValueError('START Z must be a finite airborne takeoff height above ground')
    source_start=exported['path']['points'][0]
    if source_start['event_type']!='START' or not np.allclose(source_start['position'],start['position']):
        raise ValueError('export START disagrees with start object; export again')
    cfg['trial']['takeoff_height_m']=start_height
    cfg['registration']['arena_start']=[*start['position'][:2],cfg['trial']['ground_body_z']]
    cfg['registration']['yaw']=start.get('yaw',0.)
    data['sequence']=sequence
    # Physical body only: no map/estimator uncertainty or extra obstacle buffer.
    data['limits']['body_radius']=cfg['body_radius']
    if handoff:
        data['limits']['clearance_radius']=cfg['body_radius']
        for obj in data['objects']:
            if 'passage_radius' in obj:obj['passage_radius']=max(obj['passage_radius'],cfg['body_radius'])
    data['limits']['margin']=0.
    data['limits']['map_error']=0.
    cfg['margin']=0.
    for obj in data['objects']:
        obj['clearance']=0.
    from .gate_guidance import settings as gate_settings
    cfg['gate_guidance']=gate_settings(rules)
    if 'gate_perception' in rules:cfg['gate_perception']=dict(rules['gate_perception'])
    exit_adjustments=[]
    if handoff:
        for obj in gate_objects:
            thickness=obj.get('thickness',obj.get('size',[.1])[0])
            required=thickness/2+cfg['body_radius']+cfg['gate_guidance']['exit_clearance_m']
            requested=obj.get('exit_m',obj.get('approach',1.))
            if requested<required:
                obj['exit_m']=required
                exit_adjustments.append(dict(object_id=obj['id'],requested_m=requested,prepared_m=required,
                                             reason='M1_to_M2_body_clearance_no_braking'))
    cfg['gate_speed_limit']=min(data['limits']['speed'],cfg['gate_guidance']['speed_mps']) if gate_objects else cfg['speed']
    cfg['gate_object_id']=gate_objects[0]['id'] if gate_objects else None
    for key in ('speed','acceleration','yaw_rate'):
        data['limits'][key]=min(data['limits'][key],cfg[key])
        cfg[key]=data['limits'][key]
    result=generate(data)  # Recompute avoidance points after changing standoff/height.
    # New exports separate ground START and TAKEOFF; runtime owns vertical takeoff.
    result['path']['points'][0]['position']=[*start['position'][:2],start_height]
    result['path']['points']=[p for p in result['path']['points'] if p['event_type']!='TAKEOFF']
    if any(p['position'][2]>cfg['trial']['max_local_height_m'] for p in result['path']['points']):
        raise ValueError('planned altitude exceeds trial.max_local_height_m; revise plan or settings')
    # Freeze R3 opening/net/sag boxes so runtime does not need the planner installed.
    result['configuration']['objects']=[b for o in data['objects'] for b in boxes(o)]
    for obj in gate_objects:
        cross=next(p for p in result['path']['points'] if p['event_type']=='CROSS_GATE' and p['object_id']==obj['id'])
        approach=next(p for p in result['path']['points'] if p['event_type']=='APPROACH' and p['object_id']==obj['id'])
        opening=obj.get('opening',obj)
        gate=dict(id=obj['id'],kind='gate',position=cross['position'],normal=[math.cos(cross['yaw']),math.sin(cross['yaw']),0.],
                  width=opening['width'],height=opening['height'],frame=obj.get('frame',.035),
                  thickness=obj.get('thickness',obj.get('size',[.1])[0]),approach=float(np.linalg.norm(np.asarray(cross['position'])-approach['position'])),
                  measured=bool(obj.get('measured')),opaque_panel=obj['kind']=='structure',handoff_to_m2=handoff,handoff_exit_clearance_m=cfg['gate_guidance']['exit_clearance_m'])
        result['configuration']['objects']=[o for o in result['configuration']['objects'] if o['id']!=obj['id']]
        result['configuration']['objects'].append(gate)
    result['config_sha256']=hashlib.sha256(json.dumps(result['configuration'],sort_keys=True,allow_nan=False).encode()).hexdigest()
    for sample in result['samples']:
        sample['config_sha256']=result['config_sha256']
    cfg['trial']['phase_timeout_s']=max(cfg['trial']['phase_timeout_s'],
        result['samples'][-1]['timestamp']+cfg['sequence_guidance']['search_timeout_s']+30.)
    ref=Reference(result,mode='marker_sequence')
    landing_points=[] if handoff else [('landing',ref.points[-1])]
    if ref.gate:
        g=ref.gate;v=cfg['gate_speed_limit']
        if g['approach']-cfg['gate_guidance']['depth_tolerance_m']<v*v/(2*cfg['acceleration'])+cfg['body_radius']+g['thickness']/2:
            raise ValueError('gate approach too short to accelerate before crossing')
        stop_distance=g['thickness']/2+cfg['body_radius']+cfg['gate_guidance']['exit_clearance_m']+v*v/(2*cfg['gate_guidance']['brake_acceleration'])+.05
        if handoff:stop_distance=g['thickness']/2+cfg['body_radius']+cfg['gate_guidance']['exit_clearance_m']
        n=np.asarray(g['normal']);center=np.asarray(g['position'])
        if stop_distance-1e-9>float((np.asarray(ref.points[-1]['position'])-center)@n):
            raise ValueError('gate stopping distance exceeds planned exit')
        from .safety import segment_reason
        offset=np.array([0.,0.,cfg['gate_guidance']['aim_up_m']])
        crossing_obstacle=segment_reason(ref,cfg,center-n*g['approach']+offset,center+n*stop_distance+offset)
        if crossing_obstacle:raise ValueError('gate offset crossing blocked: '+crossing_obstacle)
        if not handoff:landing_points.append(('gate_stop_landing',{'position':(center+n*stop_distance+np.array([0.,0.,cfg['gate_guidance']['aim_up_m']])).tolist()}))
        if cfg['gate_guidance']['aim_up_m']+cfg['gate_guidance']['vertical_tolerance_m']>=g['height']/2-cfg['body_radius']:
            raise ValueError('gate aim height and vertical tolerance exceed clear aperture')
        if g['position'][2]+cfg['gate_guidance']['aim_up_m']>cfg['trial']['max_local_height_m']:
            raise ValueError('gate aim height exceeds flight height limit')
        if cfg['gate_guidance']['align_tolerance_m']>=min(g['width'],g['height'])/2-cfg['body_radius']:
            raise ValueError('gate alignment tolerance exceeds clear aperture')
    M1Runtime(ref,cfg)  # All existing startup/configuration checks, offline.
    # Existing vertical column checks must also pass at takeoff and final landing.
    from .safety import column_obstacle
    low,high=np.asarray(ref.config['bounds'])
    for label,point in [('takeoff',ref.points[0])]+landing_points:
        pos=np.asarray(point['position'])
        if np.any(pos<low) or np.any(pos>high):
            raise ValueError(label+' column outside runtime boundary')
        obstacle=column_obstacle(ref,cfg,pos,cfg['trial']['ground_body_z'])
        if obstacle:
            raise ValueError(label+' column blocked: '+obstacle)
    report=dict(source=str(source.resolve()),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        marker_count=len(ref.markers),markers=[dict(object_id=o['id'],marker_id=o['marker_id'],
        position=o['position'],normal=o['normal'],code_width_m=o['code_width'],code_height_m=o['code_height'],
        standoff_m=o['standoff'],trigger_radius_m=o['trigger_radius_m']) for o in ref.markers],
        start=dict(ground_position=cfg['registration']['arena_start'],
                   takeoff_position=result['path']['points'][0]['position'],yaw=cfg['registration']['yaw']),
        excluded_tasks=excluded,waypoints=len(ref.points),warnings=result['warnings'],
        min_battery_v=cfg['min_battery_v'],telemetry_delay_multiplier=cfg['telemetry_delay_multiplier'],
        command_watchdog_s=cfg['command_watchdog_s'],
        completion='visual_markers_then_gate_cross_and_stop' if gate_objects else 'visual_proximity_trigger_no_hold',
        sequence_guidance=cfg['sequence_guidance'],link_recovery=cfg['link_recovery'],
        radio_log_period_ms=cfg['radio_log_period_ms'],
        boundary_margin_m=0.0,obstacle_margin_m=0.0,physical_body_radius_m=cfg['body_radius'],
        obstacle_clearance_checks=True,
        vision_age_checks=cfg.get('vision_age_checks',True),hardware_connected=False,
        gates=[o for o in result['configuration']['objects'] if o['id'] in {g['id'] for g in gate_objects}],
        gate_exit_adjustments=exit_adjustments,gate_overrides=overrides_gate,gate_guidance=cfg['gate_guidance'],
        scope='M1 markers, optional terminal visual gate, stop, then landing; no M2/M3',
        flight_validated=False)
    return result,cfg,report


def check_bundle(directory):
    directory=Path(directory)
    manifest=json.loads((directory/'manifest.json').read_text())
    for name in ('reference.json','settings.json','camera.json','report.json'):
        if hashlib.sha256((directory/name).read_bytes()).hexdigest()!=manifest.get(name):
            raise ValueError('prepared bundle changed: '+name+'; prepare again')
    runtime=M1Runtime(Reference.load(directory/'reference.json',mode='marker_sequence'),
                         load_settings(directory/'settings.json'))
    from .flight_guard import FlightGuard
    FlightGuard(runtime.cfg)
    return runtime


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('--settings',type=Path,required=True)
    p.add_argument('--policy',type=Path,required=True)
    p.add_argument('--planner',type=Path,default=Path(__import__('os').environ.get('CF_ARENA_PLANNER','drone_arena')))
    p.add_argument('--output-dir',type=Path,required=True)
    a=p.parse_args()
    if a.output_dir.exists():
        p.error('output directory exists; choose a new directory to preserve saved plans')
    try:
        ref,cfg,report=prepare(a.source,a.settings,a.policy,a.planner)
    except (ValueError,KeyError,TypeError,StopIteration,OSError) as exc:
        p.error(str(exc))
    a.output_dir.mkdir(parents=True)
    # Copy calibration to make the prepared bundle independent of source paths.
    calibration=Path(cfg['camera_file']).read_bytes()
    (a.output_dir/'camera.json').write_bytes(calibration)
    cfg['camera_file']='camera.json'
    for name,value in [('reference.json',ref),('settings.json',cfg),('report.json',report)]:
        (a.output_dir/name).write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    names=('reference.json','settings.json','camera.json','report.json')
    manifest={name:hashlib.sha256((a.output_dir/name).read_bytes()).hexdigest() for name in names}
    (a.output_dir/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(report,indent=2,ensure_ascii=False))


if __name__=='__main__':
    main()
