import numpy as np
import pytest
from cf_mission2.guidance import RingGuidance
from cf_mission2.rings import axes
from tests.test_m2_chain import route,state


def observe(g,s,frame,delta=(.2,0,.1),normal=None):
    ring=g.rings[g.index]
    marker=np.asarray(ring['position'])+axes(ring)@ring['marker_offset_local']+delta
    return g.observe(ring['marker_id'],s.R_arena_body.T@(marker-s.odom),s,frame,s.time,normal)


def test_two_frames_then_two_cm_xy_only_and_no_timer_reapplication():
    g=RingGuidance(route());s=state(1,[2,4.8,1]);g.activate(s,1)
    s.time+=.05;assert observe(g,s,1);assert np.linalg.norm(g.map_shift)==0
    s.time+=.05;assert observe(g,s,2)
    assert g.map_shift==pytest.approx([.02,0,0])
    for _ in range(5):g.command(s,s.time)
    assert g.map_shift==pytest.approx([.02,0,0])
    assert not observe(g,s,2)
    s.time+=.05;observe(g,s,3)
    assert g.map_shift==pytest.approx([.04,0,0])


def test_observation_gap_rebuilds_coherent_track():
    g=RingGuidance(route());s=state(1,[2,4.8,1]);g.activate(s,1)
    observe(g,s,1);s.time=1.1;observe(g,s,2);s.time=2.;observe(g,s,3)
    assert g.cache[g.rings[0]['id']]['count']==1
    assert g.map_shift==pytest.approx([.02,0,0])


def test_completed_ring_cannot_correct_again_and_xy_offset_persists():
    g=RingGuidance(route());s=state(1,[2,4.8,1]);g.activate(s,1);g.map_shift[:2]=[.1,.05]
    g.completed.append(dict(object_id=g.rings[0]['id']));before=g.map_shift.copy()
    assert not observe(g,s,1)
    assert np.array_equal(g.map_shift,before)
    assert len(g.rings)==5  # Completed geometry is not deleted from the map.


def test_back_facing_marker_is_not_used():
    g=RingGuidance(route());s=state(1,[2,4.8,1]);g.activate(s,1)
    forward=s.R_arena_body.T@axes(g.rings[0])[:,0]
    assert not observe(g,s,1,normal=forward)
    assert observe(g,s,2,normal=-forward)


def aligned_guidance():
    g=RingGuidance(route());r=g.rings[0]
    s=state(1,np.asarray(r['position'])-axes(r)[:,0]*r['approach'])
    g.activate(s,1)
    return g,s


def test_single_frame_cannot_freeze_plane_but_two_consistent_frames_can():
    g,s=aligned_guidance()
    for frame in (1,2):
        s.time+=.05;assert observe(g,s,frame,delta=(0,0,0))
        g.command(s,s.time)
        assert (g.frozen is not None)==(frame==2)


def test_lateral_motion_must_intersect_opening_before_commit():
    g,s=aligned_guidance()
    for frame in (1,2,3):
        s.time+=.05;assert observe(g,s,frame,delta=(0,0,0))
    s.velocity=axes(g.rings[0])[:,1]*.5
    g.command(s,s.time)
    assert g.frozen is None and not g.diagnostic['intercept_aligned']
    s.velocity[:]=0;s.time+=.05;g.command(s,s.time)
    assert g.frozen is not None


def test_confirmed_plane_survives_marker_loss_during_crossing():
    g,s=aligned_guidance()
    for frame in (1,2,3):
        s.time+=.05;assert observe(g,s,frame,delta=(0,0,0))
    g.command(s,s.time);frozen=g.frozen.copy()
    s.time+=2.;g.command(s,s.time)
    assert g.phase=='CROSS' and np.array_equal(g.frozen,frozen)
