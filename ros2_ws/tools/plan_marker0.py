#!/usr/bin/env python3
"""Generate an offline, single-marker approach using the existing arena planner.

This creates no takeoff or radio commands. Default dimensions are illustrative.
"""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--planner', type=Path, default=ROOT/'drone_arena')
    parser.add_argument('--output-dir', type=Path, default=ROOT/'scenarios/marker0_approach/draft')
    parser.add_argument('--height', type=float, default=1.2)
    parser.add_argument('--forward', type=float, default=2.)
    parser.add_argument('--left', type=float, default=0.)
    parser.add_argument('--marker-height', type=float, default=1.2)
    parser.add_argument('--code-size', type=float, default=.16)
    parser.add_argument('--code-width', type=float, help='black code width, excludes white margin')
    parser.add_argument('--code-height', type=float, help='black code height, excludes white margin')
    parser.add_argument('--standoff', type=float, default=.8)
    parser.add_argument('--start-xy', type=float, nargs=2, default=[1.,2.])
    parser.add_argument('--bounds-min', type=float, nargs=3, default=[0.,0.,0.])
    parser.add_argument('--bounds-max', type=float, nargs=3, default=[4.,5.,3.])
    args = parser.parse_args()
    width = args.code_width if args.code_width is not None else args.code_size
    height = args.code_height if args.code_height is not None else args.code_size
    if (args.code_width is None) != (args.code_height is None):
        parser.error('specify both --code-width and --code-height')
    if not all(math.isfinite(v) and v > 0 for v in (width,height)):
        parser.error('code width/height must be positive and finite')
    if not all(math.isfinite(x) for x in (args.height,args.forward,args.left,args.marker_height,args.code_size,args.standoff)):
        parser.error('dimensions must be finite')
    if args.forward <= args.standoff or min(args.height,args.marker_height,args.code_size,args.standoff) <= 0:
        parser.error('positive dimensions and forward > standoff required')
    if args.output_dir.exists():
        parser.error('output directory exists; use a new path to preserve previous plans')
    sys.path.insert(0,str(args.planner))
    from arena_planner.model import save
    from arena_planner.trajectory import export
    from arena_planner.visualize import save_plot
    if not all(math.isfinite(v) for v in args.start_xy+args.bounds_min+args.bounds_max):
        parser.error('map coordinates must be finite')
    start = [*args.start_xy,args.height]
    marker = [start[0]+args.forward,start[1]+args.left,args.marker_height]
    data = dict(version=1,frame_id='arena',units='m_rad_s',
        vehicle=dict(model='Crazyflie 2.1',decks=['Flow Deck v2','AI-deck 1.1'],dimensions_verified=False),
        bounds=[args.bounds_min,args.bounds_max], survey_confirmed=False,
        bounds_description='Assumed computational planning envelope, not surveyed physical walls or floor',
        regions=[dict(id='M1',bounds=[args.bounds_min[:2],args.bounds_max[:2]])],
        limits=dict(body_radius=.12,margin=.05,map_error=.3,speed=.2,acceleration=.2,
                    yaw_rate=.4,yaw_acceleration=.8,dt=.05,grid=.25),
        camera=dict(dictionary='DICT_4X4_50',verified=False,horizontal_fov=1.,vertical_fov=1.,
                    min_range=.3,max_range=2.),
        registration=dict(local_origin=[0,0,0],arena_origin=start,yaw=0.,epoch=0,verified=False),
        objects=[dict(id='start',kind='start',position=start,yaw=0.,measured=False),
                 dict(id='marker0',kind='marker',marker_id=0,position=marker,normal=[-1,0,0],
                      code_size=max(width,height),code_width=width,code_height=height,
                      print_size=max(width,height)+.04,
                      standoff=args.standoff,measured=False)],
        sequence=[dict(mission='M1',object='marker0')])
    # First generate/verify before committing the new directory.
    from arena_planner.trajectory import generate
    result = generate(data)
    args.output_dir.mkdir(parents=True)
    save(data,args.output_dir/'arena.yaml')
    for extension in ('json','csv'):
        export(data,args.output_dir/('reference.'+extension))
    for dimensions in (2,3):
        save_plot(data,result['path'],str(args.output_dir/f'path_{dimensions}d.png'),dimensions==3)
    summary=dict(status='REFERENCE_ONLY_ASSUMED_LAYOUT',marker_id=0,start_airborne=start,
                 marker_position=marker,approach_endpoint=result['path']['points'][-1]['position'],
                 standoff_m=args.standoff,code_width_m=width,code_height_m=height,
                 legacy_code_size_is_bounding_square=True,print_size_is_assumed=True,duration_s=result['samples'][-1]['timestamp'],
                 samples=len(result['samples']),maximum_speed_mps=.2,
                 includes_takeoff=False,includes_gate=False,flight_authorized=False,
                 existing_full_m1_runtime_compatible=False,
                 marker_trial_runtime_compatible=True,
                 reason='Use marker_trial ROS mode; full M1 mode still requires a gate',
                 warnings=result['warnings'])
    (args.output_dir/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps(summary,indent=2,ensure_ascii=False))


if __name__ == '__main__':
    main()
