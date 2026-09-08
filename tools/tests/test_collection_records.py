import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

spec=importlib.util.spec_from_file_location('quality',Path(__file__).resolve().parents[1]/'summarize_contact_collection.py')
quality=importlib.util.module_from_spec(spec);spec.loader.exec_module(quality)

class CollectionQuality(unittest.TestCase):
    def fixture(self,root):
        fields=['index','episode','source_sec','source_nsec','source_frame_number','pose_sec','pose_nsec','force_norm','fx','fy','fz','nx','ny','nz']+quality.AXES
        rows=[]
        for i in range(4):
            row={k:0 for k in fields};row.update(index=i,episode=i//2,source_sec=100,source_nsec=i*10000000,source_frame_number=i,pose_sec=100,force_norm=2,fx=2,xi_x=i*.001)
            rows.append(row)
        for name,keys in [('offline_contact_samples.csv',fields),('offline_data.csv',['index']+quality.AXES)]:
            with (root/name).open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=keys,extrasaction='ignore');w.writeheader();w.writerows(rows)
    def test_grouping_and_units(self):
        with tempfile.TemporaryDirectory() as d:
            r=Path(d);self.fixture(r);out=quality.summarize(r)
            self.assertEqual(out['episodes_with_samples'],2)
            self.assertEqual(out['per_episode'][0]['xi_x_span_mm'],1)
            self.assertEqual(out['per_episode'][0]['force_median_N'],2)
    def test_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            r=Path(d);self.fixture(r);p=r/'offline_data.csv';p.write_text('\n'.join(p.read_text().splitlines()[:-1])+'\n')
            with self.assertRaises(ValueError):quality.summarize(r)
    def test_pose_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            r=Path(d);self.fixture(r);p=r/'offline_data.csv';p.write_text(p.read_text().replace('0.001','0.002'))
            with self.assertRaises(ValueError):quality.summarize(r)

if __name__=='__main__':unittest.main()
