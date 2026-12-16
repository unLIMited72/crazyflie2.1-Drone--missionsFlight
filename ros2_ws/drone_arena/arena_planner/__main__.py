import argparse
import json
import sys
from pathlib import Path
from .model import load, PlanningError
from .trajectory import export

def main():
    parser=argparse.ArgumentParser(description='Offline drone arena reference planner (no radio)')
    parser.add_argument('--config',default=str(Path(__file__).resolve().parents[1]/'configs/m1_m2_five_rings.json'))
    parser.add_argument('--output',help='Generate CSV/JSON/YAML without GUI')
    parser.add_argument('--plots',action='store_true')
    args=parser.parse_args()
    try:
        data=load(args.config, require_mission=bool(args.output))
        if not args.output:
            from .editor import run
            return run(data)
        result=export(data,args.output)
        if args.plots:
            from .visualize import save_plot
            for dim in (2,3):save_plot(data,result['path'],str(Path(args.output).with_suffix(f'.{dim}d.png')),dim==3)
        print(json.dumps({'status':result['status'],'samples':len(result['samples']),'duration_s':result['samples'][-1]['timestamp'],'output':str(Path(args.output).resolve()),'warnings':result['warnings']},ensure_ascii=False,indent=2))
        return 0
    except (PlanningError,ValueError,OSError) as e:
        print(f'PLANNING_FAILED: {e}',file=sys.stderr);return 2

if __name__=='__main__':sys.exit(main())
