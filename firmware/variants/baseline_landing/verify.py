from pathlib import Path
import argparse,subprocess,sys,tempfile
b=Path(__file__).resolve().parent;r=b/'firmware';e=b/'docs/evidence';e.mkdir(exist_ok=True)
p=argparse.ArgumentParser();p.add_argument('--build',action='store_true');a=p.parse_args()
def run(name,args):
    with (e/(name+'.log')).open('w') as f:result=subprocess.run(args,cwd=r,stdout=f,stderr=subprocess.STDOUT)
    print(('PASS: ' if result.returncode==0 else 'FAIL: ')+name,flush=True)
    if result.returncode:print((e/(name+'.log')).read_text());raise SystemExit(result.returncode)
if a.build:
    for variant,profile in [('a',1),('b',2)]:run('build-'+variant,['make',f'KBUILD_OUTPUT=build_{variant}',f'KCFLAGS=-DLANDING_PROFILE={profile}','-j8'])
for name,path in [('landing-core','tools/landing/tests/run_core.py'),('landing-bridge','tools/landing/tests/run_bridge.py'),
('landing-output','tools/landing/tests/run_output.py'),('v2-guard','tools/tof_guard/tests/run_native.py'),
('telemetry-host','tools/dynamic_drone/host/dd_telemetry_selftest.py'),('telemetry-elf','tools/dynamic_drone/tests/validate_elf.py'),
('compatibility','tools/landing/tests/validate_compatibility.py')]:run(name,[sys.executable,path])
run('landing-host',[sys.executable,'-m','unittest','discover','-s','tools/landing/tests','-p','test_*.py'])
with tempfile.TemporaryDirectory(prefix='landing-health-') as tmp:
    exe=str(Path(tmp)/'test');run('health-compile',['cc','-std=c11','-Wall','-Wextra','-Wno-unused-variable','-Itools/dynamic_drone/tests/stubs','-Isrc/modules/interface','tools/dynamic_drone/tests/test_health.c','-o',exe]);run('health-native',[exe])
run('whitespace',['git','diff','--check'])
print('Offline checks passed. No hardware flashing, motor actuation, radio or flight tests performed.')
