#!/usr/bin/env python3
import math
import unittest
from dd_telemetry_health import *
from dd_telemetry_config import *
from dd_telemetry_types import Store

class Tests(unittest.TestCase):
    def close(self,a,b):
        for x,y in zip(a,b): self.assertAlmostEqual(x,y,places=6)
    def test_rotations(self):
        s=math.sqrt(.5)
        self.close(world_to_body((1,2,3),(0,0,0,1)),(1,2,3))
        self.close(world_to_body((1,0,0),(0,0,s,s)),(0,-1,0))
        self.close(world_to_body((1,0,0),(0,0,-s,s)),(0,1,0))
        self.close(world_to_body((0,1,0),(s,0,0,s)),(0,0,-1))
        self.close(world_to_body((0,0,1),(0,s,0,s)),(-1,0,0))
    def test_invalid(self):
        for q in ((0,0,0,0),(0,0,0,2),(math.nan,0,0,1),(0,math.inf,0,1)):
            with self.assertRaises(ValueError): normalize(q)
        for x in (math.nan,math.inf):
            with self.assertRaises(ValueError): world_to_body((x,0,0),(0,0,0,1))
    def test_layout_and_compatibility(self):
        full = dict(v for b in BLOCKS for v in b.variables)
        blocks,missing = select_blocks(full)
        self.assertFalse(missing); self.assertEqual(len(blocks),8)
        self.assertLessEqual(sum(len(b.variables) for b in blocks),128)
        self.assertTrue(all(sum(SIZES[t] for _,t in b.variables)<=26 for b in blocks))
        old = {n:t for n,t in full.items() if not n.startswith('ddHealth.')}
        blocks,missing=select_blocks(old)
        self.assertTrue(missing)
        self.assertEqual(sensor_health(None,0)['state'],'UNAVAILABLE')
        old['stateEstimate.x']='uint16_t'
        with self.assertRaises(ValueError): select_blocks(old)
    def test_health(self):
        for status in (0,176):
            word = (status<<16)|(1<<25)|(1<<24)|10
            self.assertEqual(sensor_health(word,10)['state'],'VALID')
            self.assertEqual(sensor_health(word & ~(1<<24),10)['state'],'INVALID')
            self.assertEqual(sensor_health(word,400)['state'],'STALE')
        self.assertEqual(sensor_health(65535,0)['state'],'UNKNOWN')
        self.assertEqual(sensor_health(1<<26,0)['state'],'INVALID')
    def test_timestamp_counter_and_stale(self):
        s=Store(BLOCKS);s.connected=True
        s.ingest('A',0xfffff0,{},0)
        s.ingest('A',34,{},50_000_000)
        self.assertEqual(s.stats['A']['estimated_missing'],0)
        self.assertFalse(s.ingest('A',34,{},51_000_000))
        self.assertFalse(s.ingest('A',33,{},52_000_000))
        self.assertTrue(s.snapshot(100_000_000).valid_by_block['A'])
        self.assertFalse(s.snapshot(250_000_000).valid_by_block['A'])
        self.assertEqual(counter_delta(0,0xffffffff),1)
    def test_reset_and_session(self):
        s=Store(BLOCKS); s.connected=True
        s.ingest('F',100,{'ddHealth.ekfResetCnt':0xffffffff},0)
        s.ingest('A',110,{},0)
        s.ingest('F',200,{'ddHealth.ekfResetCnt':0},0)
        self.assertEqual(s.reset_events,1);self.assertNotIn('A',s.samples)
        s.ingest('H',300,{'ddHealth.uptimeMs':10000},0)
        old=s.session
        s.ingest('H',10,{'ddHealth.uptimeMs':10},0)
        self.assertNotEqual(s.session,old);self.assertEqual(s.reboot_suspicions,1)
    def test_snapshot_conversion_and_skew(self):
        s=Store(BLOCKS);s.connected=True
        s.ingest('A',100,dict(zip(('stateEstimate.'+k for k in 'x y z vx vy vz'.split()),(1,2,3,1,0,0))),0)
        s.ingest('B',100,dict(zip(('stateEstimate.'+k for k in 'qx qy qz qw'.split()),(0,0,0,1))),0)
        self.close(s.snapshot(0).values['velocity_body_mps'],(1,0,0))
        s.ingest('B',200,{'stateEstimate.qx':0,'stateEstimate.qy':0,'stateEstimate.qz':0,'stateEstimate.qw':1},0)
        self.assertIsNone(s.snapshot(0).values['velocity_body_mps'])
        self.assertIsNone(s.snapshot(0).boot_id)
    def test_supervisor(self):
        self.assertTrue(supervisor_flags(2)['armed'])
        self.assertFalse(supervisor_flags(1)['armed'])
        self.assertTrue(supervisor_flags(2048)['deck_fault'])

if __name__ == '__main__': unittest.main(verbosity=2)
