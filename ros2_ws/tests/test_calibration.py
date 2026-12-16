import copy
import json
from pathlib import Path
import cv2
import numpy as np
import pytest
from cf_mission1.calibration import RawCalibration
from tests.fixtures.simulation import fixture
from cf_mission1.perception import Perception

ROOT = Path(__file__).resolve().parents[1]


def test_active_matches_frozen_bundle():
    active=RawCalibration(ROOT/'config/camera_raw.json')
    frozen=json.loads((ROOT/'config/calibration_history/validated_capture_20261116/camera_params.json').read_text())
    np.testing.assert_array_equal(active.K,frozen['K'])
    np.testing.assert_array_equal(active.D,frozen['D'])
    assert active.metadata['camera_to_body']['R_BC'] is None
    cfg=json.loads((ROOT/'config/mission1.json').read_text())
    assert not cfg['camera']['metric_verified'] and not cfg['camera']['extrinsics_verified']


@pytest.mark.parametrize('change',[
    {'image_width':320}, {'distortion_model':'equidistant'},
    {'image_domain':'rectified_same_K'}, {'D':[0.,0.]},
    {'K':[[float('nan'),0,80],[0,90,80],[0,0,1]]},
    {'camera_matrix':{'data':[1]*9}},
    {'distortion_order':['k1','p1','p2','k2','k3']}
])
def test_invalid_calibration_rejected(tmp_path,change):
    p=json.loads((ROOT/'config/camera_raw.json').read_text());p.update(change)
    path=tmp_path/'bad.json';path.write_text(json.dumps(p))
    with pytest.raises(ValueError):RawCalibration(path)


def test_rays_and_gate_view():
    c=RawCalibration(ROOT/'config/camera_raw.json')
    np.testing.assert_allclose(c.ray(c.K[0,2],c.K[1,2]),[0,0,1],atol=1e-8)
    assert c.ray(10,80)[0]<0 and c.ray(150,80)[0]>0
    assert not c.gate_view(2.4,2.4,1.)['nominal_full_opening_visible']
    assert c.gate_view(2.4,2.4,2.)['nominal_full_opening_visible']
    with pytest.raises(ValueError):c.ray(160,0)


def test_off_axis_distorted_pnp_new_calibration():
    _,cfg=fixture(); p=Perception(cfg)
    obj=np.array([[-.12,.12,0],[.12,.12,0],[.12,-.12,0],[-.12,-.12,0]])
    translation=np.array([.20,-.10,.9])
    corners,_=cv2.projectPoints(obj,np.array([3.0,.1,.05]),translation,p.K,p.D)
    result=p.solve(corners,.24,.24)
    assert result is not None
    np.testing.assert_allclose(result[0],p.Rbc@translation+p.tbc,atol=.005)


def test_rectangular_marker_pose_and_detection_dimensions():
    from cf_mission1.reference import marker_dimensions
    ref,cfg=fixture(); p=Perception(cfg)
    target=dict(ref.markers[0],code_width=.21,code_height=.20,code_size=.21)
    assert marker_dimensions(target)==(.21,.20)
    obj=np.array([[-.105,.10,0],[.105,.10,0],[.105,-.10,0],[-.105,-.10,0]])
    t=np.array([.1,-.05,1.])
    corners,_=cv2.projectPoints(obj,np.array([3.05,.05,0.]),t,p.K,p.D)
    pose=p.solve(corners,*marker_dimensions(target))
    np.testing.assert_allclose(pose[0],p.Rbc@t,atol=.005)
    image=np.full((160,160),255,np.uint8)
    marker=(cv2.aruco.generateImageMarker(p.dictionary,7,60) if hasattr(cv2.aruco,'generateImageMarker')
            else cv2.aruco.drawMarker(p.dictionary,7,60))
    image[50:110,49:112]=cv2.resize(marker,(63,60),interpolation=cv2.INTER_NEAREST)
    calls=[]
    solve=p.solve
    def capture(points,width,height):
        calls.append((width,height))
        return solve(points,width,height)
    p.solve=capture
    observations=p.detect(image,target,1,1.,0)
    assert observations and calls==[(.21,.20)]
    assert marker_dimensions({})==(.21,.20)
    assert marker_dimensions({'code_width':.06,'code_height':.06,'code_size':.06})==(.21,.20)
