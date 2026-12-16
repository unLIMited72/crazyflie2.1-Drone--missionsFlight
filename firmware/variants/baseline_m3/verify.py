#!/usr/bin/env python3
"""Offline validation, requires built ELF, host cc, ARM build prerequisites for --build."""
from pathlib import Path
import argparse,subprocess,sys,tempfile
base=Path(__file__).resolve().parent;root=base/'firmware';evidence=base/'docs/evidence';evidence.mkdir(exist_ok=True)
p=argparse.ArgumentParser();p.add_argument('--build',action='store_true');args=p.parse_args()
def run(name,cmd):
    with (evidence/(name+'.log')).open('w') as f:
        result=subprocess.run(cmd,cwd=root,stdout=f,stderr=subprocess.STDOUT)
    print(('PASS' if result.returncode==0 else 'FAIL')+': '+name,flush=True)
    if result.returncode:print((evidence/(name+'.log')).read_text());raise SystemExit(result.returncode)
if args.build:run('build-final',['make','-j8'])
for name,path in [('v2-native','tools/tof_guard/tests/run_native.py'),('m3-native','tools/m3/tests/run_native.py'),
 ('m3-bridge','tools/m3/tests/run_bridge.py'),('telemetry-host','tools/dynamic_drone/host/dd_telemetry_selftest.py'),
 ('telemetry-elf','tools/dynamic_drone/tests/validate_elf.py'),('compatibility','tools/m3/tests/validate_compatibility.py')]:
    run(name,[sys.executable,path])
run('m3-host-ros',[sys.executable,'-m','unittest','discover','-s','tools/m3/tests','-p','test_*.py'])
with tempfile.TemporaryDirectory(prefix='m3-health-') as tmp:
    exe=str(Path(tmp)/'test')
    run('health-compile',['cc','-std=c11','-Wall','-Wextra','-Wno-unused-variable',
      '-Itools/dynamic_drone/tests/stubs','-Isrc/modules/interface','tools/dynamic_drone/tests/test_health.c','-o',exe])
    run('health-native',[exe])
run('cli-help',[sys.executable,'tools/m3/host/m3_cli.py','--help'])
run('whitespace',['git','diff','--check'])
print('All offline checks passed. This does not validate radio timing, motors, camera calibration or flight.')
