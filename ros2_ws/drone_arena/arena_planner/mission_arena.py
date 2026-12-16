"""Restore the original M3 city without replacing edited M1/M2 objects."""
import copy
import json
from pathlib import Path

def restore_m3(data):
    result=copy.deepcopy(data)
    source=json.loads((Path(__file__).resolve().parents[1]/'configs/r3_arena.json').read_text())
    result['bounds'][1][0]=max(4.,result['bounds'][1][0])
    result['bounds'][1][1]=max(17.,result['bounds'][1][1])
    result['regions']=[r for r in result.get('regions',[]) if r['id'] not in ('M1','M2','M3')]+[
        dict(id='M1',bounds=[[0,0],[4,5]]),dict(id='M2',bounds=[[0,5],[4,10]]),dict(id='M3',bounds=[[0,10],[4,17]])]
    result.setdefault('road_network',copy.deepcopy(source['road_network']))
    names={o['id'] for o in result['objects']}
    result['objects'].extend(copy.deepcopy(o) for o in source['objects'] if o.get('layer')=='city' and o['id'] not in names)
    result['limits']['boundary_margin_xy_m']=0.
    return result
