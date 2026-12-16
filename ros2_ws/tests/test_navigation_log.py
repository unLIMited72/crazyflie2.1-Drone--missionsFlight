import csv
import importlib.util
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

SCRIPT=Path(__file__).resolve().parents[1]/'tools/navigation_log.py'
spec=importlib.util.spec_from_file_location('navigation_log',SCRIPT)
nav=importlib.util.module_from_spec(spec);spec.loader.exec_module(nav)


def row(t,xyz=(0,0,0),**extra):
    return dict(stamp=t,run_id='flight',source_epoch=0,phase='WAIT_READY',
                navigation={'host_odom':list(xyz)},**extra)


def write(directory,name,rows):
    (directory/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))


def load(directory):return list(csv.DictReader((directory/'navigation_log.csv').open()))


def test_complete_events_distinct_at_handoff_and_fixed_axes(tmp_path):
    records=[row(10+i*.05,(i*.1,i*.2,i*.03)) for i in range(21)]
    for r in records[1:]:r['phase']='APPROACH'
    records[5].update(gate_complete=True,m1_status={'handoff_ready':True})
    write(tmp_path,'m1',records)
    m2=row(10.5,m2_complete=True,tracking={'completed':[{'marker_id':8,'time':10.49,'plane_crossed':True}]})
    write(tmp_path,'m2',[m2,m2])
    write(tmp_path,'m3',[row(10.75,event='command',m3_complete=True,disarm_confirmed=True)])
    result=nav.export(tmp_path);rows=load(tmp_path)
    names=[r['status'] for r in result['events']]
    for stage in (1,2,3):
        for action in ('START','COMPLETE'):assert names.count(f'STAGE_{stage}_{action}')==1
    pair=[r for r in rows if r['timestamp']=='0.250000']
    assert [r['status'] for r in pair]==['STAGE_1_COMPLETE','STAGE_2_START','STAGE_2']
    assert [float(rows[-1][k]) for k in ('x','y','z')]==[4.,-2.,.6]
    assert result['mission_software_complete'] and not result['physical_pad_landing_verified']


def test_failed_m1_never_invents_downstream_completions(tmp_path):
    records=[row(1),row(1.05)]
    records[1]['phase']='TAKEOFF'
    write(tmp_path,'m1',records)
    write(tmp_path,'m2',[row(2,m2_complete=True)])
    write(tmp_path,'m3',[row(3,event='command',m3_complete=True,disarm_confirmed=True)])
    result=nav.export(tmp_path)
    assert [r['status'] for r in result['events']]==['STAGE_1_START']
    assert not result['mission_software_complete']


def test_known_rebase_preserves_frame_and_no_interpolation_across_loss(tmp_path):
    records=[row(1),row(1.05,(0,1,.5)),row(1.1,(0,0,0),navigation_origin={'stamp':1.1}),
             row(1.15,(0,.1,.1),navigation_origin={'stamp':1.1}),row(2,(0,.2,.2),navigation_origin={'stamp':1.1})]
    write(tmp_path,'m1',records);write(tmp_path,'m2',[]);write(tmp_path,'m3',[])
    result=nav.export(tmp_path);rows=load(tmp_path)
    assert [float(r['x']) for r in rows]==[0,1,1,1.1,1.2]
    assert result['gaps_over_0_1_s']==1
    assert len(result['rebase_stitches'])==1


def test_bad_partial_rows_and_epoch_reset_not_faked(tmp_path):
    write(tmp_path,'m1',[row(1),dict(row(1.05),source_epoch=1)])
    with (tmp_path/'m1.jsonl').open('a') as f:f.write('{')
    result=nav.export(tmp_path)
    assert result['position_rows']==1
    assert any('invalid/incomplete' in w for w in result['warnings'])
    assert any('epoch change' in w for w in result['warnings'])


def test_wrapper_exports_even_on_child_failure(tmp_path):
    write(tmp_path,'m1',[row(1)])
    completed=subprocess.run([sys.executable,str(SCRIPT),'--record-dir',str(tmp_path),'--',sys.executable,'-c','raise SystemExit(7)'],capture_output=True,text=True)
    assert completed.returncode==7
    assert (tmp_path/'navigation_log.csv').exists()


def test_wrapper_sigint_waits_for_child_log_flush(tmp_path):
    child=tmp_path/'child.py'
    child.write_text('''import signal,time,json
from pathlib import Path
p=Path(__file__).parent
stop=False
def end(*args):
 global stop
 stop=True
signal.signal(signal.SIGINT,end)
(p/'ready').touch()
while not stop:time.sleep(.01)
(p/'m1.jsonl').write_text(json.dumps(dict(stamp=1,run_id='a',source_epoch=0,phase='WAIT_READY',navigation=dict(host_odom=[0,0,0])))+'\\n')
''')
    proc=subprocess.Popen([sys.executable,str(SCRIPT),'--record-dir',str(tmp_path),'--',sys.executable,str(child)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
    try:
        deadline=time.monotonic()+5
        while not (tmp_path/'ready').exists() and time.monotonic()<deadline:time.sleep(.02)
        assert (tmp_path/'ready').exists()
        proc.send_signal(signal.SIGINT)
        proc.communicate(timeout=5)
        assert proc.returncode==0
        assert len(load(tmp_path))==1
    finally:
        if proc.poll() is None:proc.kill();proc.wait()
