"""Package already-built and verified A/B artifacts; does not flash or rebuild."""
from pathlib import Path
import hashlib,json,shutil,tarfile,difflib,subprocess,datetime,re,tempfile
b=Path(__file__).resolve().parents[1];r=b/'firmware';original=b.parent/'baseline/firmware';a=b/'artifacts';shared=a/'shared';shared.mkdir(parents=True,exist_ok=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
snapshot=json.loads((b/'reference/baseline_v2-source-hashes.json').read_text())
changed=sorted(n for n,d in snapshot.items() if sha(r/n)!=d)
added=[str(p.relative_to(r)) for p in (r/'tools/landing').rglob('*') if p.is_file() and '__pycache__' not in p.parts]
added+=['src/modules/interface/landing_core.h','src/modules/interface/landing_thrust.h','src/modules/src/landing_core.c','src/modules/src/landing_thrust.c']
paths=sorted(set(changed+added));patch=[]
for n in paths:
    before=(original/n).read_text().splitlines(keepends=True) if (original/n).is_file() else []
    after=(r/n).read_text().splitlines(keepends=True)
    patch.extend(difflib.unified_diff(before,after,fromfile='a/'+n if before else '/dev/null',tofile='b/'+n))
(shared/'change-from-baseline-v2.patch').write_text(''.join(patch))
with tarfile.open(shared/'modified-source.tar.gz','w:gz') as tar:
    for n in paths:tar.add(r/n,arcname=n)
hashes={n:sha(r/n) for n in paths};(shared/'source-hashes.json').write_text(json.dumps(hashes,indent=2)+'\n')
with tempfile.TemporaryDirectory(prefix='landing-patch-') as tmp:
    for n in paths:
        if (original/n).is_file():
            p=Path(tmp)/n;p.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(original/n,p)
    result=subprocess.run(['patch','-p1','--batch','-i',str(shared/'change-from-baseline-v2.patch')],cwd=tmp,capture_output=True,text=True,check=True)
    for n,d in hashes.items():assert sha(Path(tmp)/n)==d,n
    (b/'docs/evidence/patch-roundtrip.log').write_text(result.stdout+f'PASS: all {len(paths)} files reconstructed from v2 match source hashes\n')
records=[]
for name,variant,profile in [('landing_a_log','a',1),('landing_b_brake','b',2)]:
    out=a/name;out.mkdir(exist_ok=True);build=r/f'build_{variant}'
    for n in ('cf2.bin','cf2.elf','cf2.map'):shutil.copyfile(build/n,out/n)
    shutil.copyfile(build/'.config',out/'build.config')
    log=(b/f'docs/evidence/build-{variant}.log').read_text()
    assert not re.search(r'warning:|error:',log,re.I)
    mem={k:int(re.search(k+r'\s*\|\s*(\d+)',log)[1]) for k in ('Flash','RAM','CCM')}
    manifest={'name':name,'profile':profile,'created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
     'baseline':'baseline_v2','baseline_bin_sha256':sha(b/'reference/baseline_v2/cf2.bin'),
     'upstream_ancestor':'d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1',
     'compile_profile_flag':f'KCFLAGS=-DLANDING_PROFILE={profile}','config_identical_to_baseline':True,
     'motor_model_config':'CONFIG_CRAZYFLIE_21_PLUS=y (unchanged baseline; verify actual propellers before B)',
     'compiler':subprocess.check_output(['arm-none-eabi-gcc','--version'],text=True).splitlines()[0],
     'artifacts':{n:{'bytes':(out/n).stat().st_size,'sha256':sha(out/n)} for n in ('cf2.bin','cf2.elf','cf2.map','build.config')},
     'memory_bytes':mem,'original_log_vars':584,'additional_land_logs':20,'parameter_count':336,
     'original_files_modified':changed,'shared_patch':'../shared/change-from-baseline-v2.patch',
     'source_hash_manifest_sha256':sha(shared/'source-hashes.json'),
     'validation':{'core_A_scenarios':13,'core_B_scenarios':21,'bridge_scenarios_each_profile':12,
       'driver_and_integrator_test_groups':4,'host_tests':13,'baseline_guard_scenarios':26,'legacy_host_tests':8,
       'baseline_source_files_verified':len(snapshot),'hardware_flashed':False,'hardware_flight_validated':False},
     'restart_policy':'output inhibit + disarm until reboot on ground',
     'B_calibration':{'mass_g':None,'contact_offset_mm_user_estimate':15,'contact_offset_verified':False,
       'model_and_geometry_confirmation_required':True,'default_brake_ratio':1.3,'default_total_timeout_ms':3000,
       'fixed_time_flare':False,'valid_continuous_range_required_ms':100}}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+'\n')
    (out/'SHA256SUMS').write_text(''.join(f'{sha(p)}  {p.name}\n' for p in sorted(out.iterdir()) if p.is_file() and p.name!='SHA256SUMS'))
    subprocess.run(['sha256sum','-c','SHA256SUMS'],cwd=out,check=True)
    records.append({'name':name,'bin':manifest['artifacts']['cf2.bin'],'memory':mem})
(shared/'SHA256SUMS').write_text(''.join(f'{sha(p)}  {p.name}\n' for p in sorted(shared.iterdir()) if p.is_file() and p.name!='SHA256SUMS'))
print(json.dumps(records,indent=2))
