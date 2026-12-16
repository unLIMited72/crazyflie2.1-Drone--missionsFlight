import json
import cv2
import numpy as np
from cf_mission1.perception import Perception
from cf_mission1.image_record import ImageRecorder
from .test_gate_sequence import prepared_gate


def test_panel_outer_boundary_need_not_be_rectangular():
    ref,cfg,_=prepared_gate();p=Perception(cfg)
    image=np.full((160,160),255,np.uint8)
    cv2.fillPoly(image,[np.array([[20,20],[140,20],[140,140],[100,140],[100,120],[20,120]])],0)
    cv2.rectangle(image,(55,45),(105,95),255,-1)
    assert p.detect(image,ref.gate,1,1.,0)


def test_recorded_frame_and_diagnostics_match(tmp_path):
    rec=ImageRecorder(tmp_path/'frames')
    image=np.arange(160*160,dtype=np.uint8).reshape(160,160)
    rec.submit(image,dict(frame=7,received_at=1.25,vision={'last_reason':'gate_no_valid_opening'}))
    rec.close()
    assert rec.error is None and rec.written==1
    entry=json.loads((tmp_path/'frames/frames.jsonl').read_text())
    assert entry['frame']==7 and entry['received_at']==1.25
    np.testing.assert_array_equal(cv2.imread(str(tmp_path/'frames'/entry['file']),0),image)
