import sys
from pathlib import Path
import tempfile
import unittest
from datetime import timedelta
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mount
import satellites
from connection import parse_status, FIELDS

# Historical Skyfield example supplied in the old SatTracker source.
TLE='''ISS (historical test only)
1 25544U 98067A   14020.93268519  .00009878  00000-0  18200-3 0  5829
2 25544  51.6498 109.4756 0003572  55.9686  37.5258 15.49815350868473
'''
def cfg():
    return dict(mount.DEFAULT, ra_min=-175,ra_max=175,dec_min=-175,dec_max=175)

class Geometry(unittest.TestCase):
    def test_roundtrip(self):
        c=cfg();b=mount.euler(15,35,70)
        for q in ([32000,52000],[-82000,-37000],[0,0]):
            a,h=mount.pointing(q,b,c)
            self.assertTrue(any(np.max(abs(x[0]-q))<=1 for x in mount.candidates([a],[h],b,c)) or q==[0,0])
    def test_two_axis_move(self):
        c=cfg();path=mount.move([80000,-32000],[0,0],c)
        self.assertEqual(list(path[-1]),[80000,-32000]);mount.validate(path,c)
        self.assertTrue(np.any(np.all(np.diff(path,axis=0)!=0,axis=1)))
    def test_reject_limits(self):
        with self.assertRaises(ValueError):mount.move([100000,0],[0,0],mount.DEFAULT)
        with self.assertRaises(ValueError):mount.validate([[0,0],[700,0]],cfg())
    def test_imu_wrap_and_unstable(self):
        b,spread=mount.average_basis([(0,0,179.9),(0,0,-179.9)]*5,cfg())
        self.assertLess(spread,.2);self.assertAlmostEqual(np.linalg.det(b),1)
        with self.assertRaises(ValueError):mount.average_basis([(0,0,0),(0,0,20)]*5,cfg())
    def test_pass_and_correction(self):
        c=cfg();base=np.eye(3)
        # Slowly changing angles, safely away from RA-axis singularity.
        a=np.linspace(65,85,601);h=np.linspace(45,50,601)
        current=next(x[0] for x in mount.candidates([65],[45],base,c) if np.max(abs(x))<300000)
        plan=mount.make_plan(a,h,current,base,c);mount.validate(plan['path'],c)
        self.assertEqual(plan['count'],601)
        idx=plan['lead']+200
        corrected=mount.correct_plan(plan,a,h,base,c,(.5,-.4),idx)
        np.testing.assert_array_equal(corrected['path'][:idx],plan['path'][:idx])
        mount.validate(corrected['path'],c)
        end=corrected['lead']+corrected['count']-1
        az,el=mount.pointing(corrected['path'][end],base,c)
        self.assertAlmostEqual(az,85.5,places=2);self.assertAlmostEqual(el,49.6,places=2)
    def test_status(self):
        raw='ST1 '+' '.join(['0']*len(FIELDS))
        self.assertEqual(parse_status(raw)['mode'],0)
        with self.assertRaises(ValueError):parse_status('OLD 0')

class Orbital(unittest.TestCase):
    def test_import_offline_passes(self):
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/'tle.txt';f.write_text(TLE)
            path=Path(d)/'catalog.json';cat=satellites.Catalogue(path)
            self.assertEqual(cat.import_file(f),(1,0))
            cat=satellites.Catalogue(path);self.assertEqual(cat.entries('25544')[0][0],'25544')
            s=cat.get('25544');c=cfg();start=s.epoch.utc_datetime()
            self.assertEqual(cat.info('25544')['id'],25544)
            rows=satellites.predict(s,c,start)
            self.assertTrue(rows)
            p=rows[0];t=satellites.trajectory(s,c,p['start'],p['end'])
            self.assertTrue(np.isfinite(t['az']).all());self.assertGreaterEqual(len(t['az']),10)
            az,alt,_=satellites.positions(s,c,p['start'])
            self.assertAlmostEqual(az,t['az'][0],places=5)
            self.assertAlmostEqual(alt,t['alt'][0],places=5)
            with self.assertRaises(ValueError):satellites.fresh(s,satellites.now(),c)
            satellites.fresh(s,start,c)

if __name__=='__main__':unittest.main()
