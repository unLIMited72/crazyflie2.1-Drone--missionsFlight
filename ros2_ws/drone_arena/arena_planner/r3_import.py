"""R3 project/scene adapter. Never executes archive JavaScript."""
import copy
import hashlib
import json
import math
from pathlib import Path
from .model import PlanningError,validate

def convert(project):
    p=copy.deepcopy(project)
    if p.get('schema')=='real_arena_scene_v1':p=p['source_project']
    if p.get('schema')!='mission2_arena_editor_v2' or p.get('facility',{}).get('schema')!='real_arena_facility_v1':raise PlanningError('Unsupported R3 project schema')
    if p.get('nav_markers') or p.get('visit_order'):raise PlanningError('R3 import: navigation markers/visit order require explicit conversion; not silently discarded')
    import yaml
    d=yaml.safe_load((Path(__file__).resolve().parents[1]/'configs/beginner_arena.yaml').read_text())
    for key in ('background','calibration'):d.pop(key,None)
    f=p['facility'];d['bounds']=[[0,0,0],[p['arena']['width_m'],p['arena']['height_m'],f['enclosure_height_m']]]
    d['regions']=[{'id':z['mission'],'bounds':[[z['x_m'],z['y_m']],[z['x_m']+z['width_m'],z['y_m']+z['length_m']]]} for z in f['zones']]
    d['objects']=[dict(id='start',kind='start',position=[2,1,1.2],yaw=math.pi/2,measured=False,source_note='원본 시작점은 경기장 밖의 편집 기준점입니다. 내부 임시 기준점이며 실제 이륙 위치를 입력하세요.')]
    d['limits'].update(clearance_mode='fixed',clearance_radius=.3)
    d['sequence']=[];d['scene_note']='R3 원본 구조·도로 기준 지도. 실제 출발점·마커·미션 장애물·로버 경로 미확정.'
    d['road_network']=copy.deepcopy(f['road_network'])
    d['reference_source']={'schema':p['schema'],'name':p['name'],'sha256':hashlib.sha256(json.dumps(project,sort_keys=True).encode()).hexdigest(),'project':p,'note':'Read-only source snapshot; current objects and road_network are authoritative after edits.'}
    for src in p['objects']:
        k=src['kind']
        if k not in {'post','beam','net_wall','net_ceiling','partition','massing'}:raise PlanningError(f"R3 import unsupported object: {src['id']} / {k}")
        if src.get('collision') is False:raise PlanningError(f"R3 import collision-disabled structure: {src['id']}")
        o=dict(id=src['id'],kind='structure',structure_type=k,label=src.get('label',src['id']),
               position=[src['x_m'],src['y_m'],src['z_m']],size=[src['depth_m'],src['span_m'],src['height_m']],
               yaw=math.radians(src['heading_deg']),measured=False,clearance=0.,
               layer='city' if k=='massing' else 'roof' if k=='net_ceiling' or src.get('structure_role')=='roof_beam' else 'facility',
               material='net' if k.startswith('net_') else 'opaque' if k=='partition' else 'city' if k=='massing' else 'frame',
               display_color=src.get('appearance',{}).get('body','#d9d5c9' if k=='partition' else '#91a9b1'),
               source_note=src.get('evidence_note','R3 사진 추정 형상'),source_metadata=copy.deepcopy(src))
        if src.get('marker_id') is not None:o['marker_id']=src['marker_id']
        if 'opening' in src:
            a=src['opening'];o['opening']={'offset':a['left_m'],'bottom':a['bottom_m']-src['z_m'],'width':a['width_m'],'height':a['height_m']}
            n=src.get('surround_net')
            if n:o['surround']={'width':n['width_m'],'height':n['height_m'],'thickness':n['depth_m']}
            o['approach']=1.
        if k=='net_ceiling':o['sag']=src.get('sag_m',0)
        d['objects'].append(o)
    d['objects'].append(dict(id='m2_m3_curb',kind='no_fly',position=[2,10,.02],size=[4,.12,.04],appearance='curb',measured=False,source_note='사용자 확인: 벽 없음. 턱 높이 4 cm·폭 12 cm는 임시 추정값.'))
    rover=f.get('rover_preview',{})
    if rover.get('waypoints_xy_m'):
        # Keep core import independent of Qt.
        pts=copy.deepcopy(rover['waypoints_xy_m'])
        if rover.get('loop') and pts[-1]!=pts[0]:pts.append(pts[0][:])
        r=dict(id='rover1',kind='rover',position=[*pts[0],0],yaw=0,size=[.322,.22,.251],route=pts,speeds=[rover['speed_m_s']]*(len(pts)-1),dwell=[0.]*len(pts),pattern='loop' if rover.get('loop') else 'once',start_time=0,handoff_time=120,marker_id=None,marker_offset=[0,0,.85],marker_yaw=math.pi,pad_offset=[0,0,.251],standoff=1.1,measured=False,reference_turn_radius=rover.get('turn_radius_m'),source_note='원본 미리보기 경로. 회전 반경은 메타데이터로 보존; 현재 선분 예측 모델 적용. 마커 부착 오프셋은 임시값.')
        d['objects'].append(r)
    from .mission_rules import upgrade_r3
    upgrade_r3(d)
    validate(d,require_mission=False)
    return d
