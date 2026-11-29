import csv
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from saved_global_route import digest, load_saved_route, same, verify_static_path


class SavedRouteTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.inputs = [self.root / name for name in ('waypoints.yaml', 'map.yaml', 'map.pgm', 'params.yaml')]
        for path in self.inputs:
            path.write_text(path.name)
        lattice = self.root / 'lattice.json'
        lattice.write_text('{}')
        self.route = SimpleNamespace(waypoints=[SimpleNamespace(id=f'wp{i+1}', x=float(i), y=0.0, skippable=i<2,
            orientation_required=False, wait_time_sec=0.0, speed_limit_mps=None) for i in range(3)])
        rows = [dict(id=w.id, x=w.x, y=w.y, required=not w.skippable, orientation_required=False,
                     wait_time_sec=0.0, speed_limit_mps=None, status='anchor' if i==0 else 'planned',
                     **({'from_id':f'wp{i}', 'section':1, 'pose_count':2, 'length_m':1.0} if i else {}))
                for i,w in enumerate(self.route.waypoints)]
        self.report = dict(frame_id='map', error=None, waypoints=rows,
            summary=dict(required_route_planned=True, all_waypoints_included=True, continuous_path_available=True,
                         waypoint_count=3, attempted_segments=2, successful_segments=2, failed_attempts=0,
                         skipped_ids=[], failed_or_unreached_required_ids=[]),
            inputs_sha256={key:digest(path) for key,path in zip(('route','map_yaml','map_image','nav2_params'), self.inputs)},
            effective_configuration=dict(lattice_file=str(lattice), lattice_sha256=digest(lattice)))
        self.rows = [[1,'wp1','wp2',0,0,0,0],[1,'wp1','wp2',1,1,0,0],
                     [1,'wp2','wp3',0,1,0,0],[1,'wp2','wp3',1,2,0,0]]
        self.save()

    def save(self):
        (self.root/'report.yaml').write_text(yaml.safe_dump(self.report))
        with (self.root/'path.csv').open('w', newline='') as stream:
            writer=csv.writer(stream)
            writer.writerow(['section','from_id','to_id','index','x','y','yaw_rad'])
            writer.writerows(self.rows)

    def load(self):
        return load_saved_route(self.root, self.route, *self.inputs)

    def test_complete(self):
        self.assertEqual(list(self.load()), ['wp2','wp3'])

    def test_skip_rejected(self):
        self.report['summary']['all_waypoints_included'] = False
        self.save()
        with self.assertRaises(ValueError): self.load()

    def test_changed_input(self):
        self.inputs[2].write_text('changed')
        with self.assertRaisesRegex(ValueError, 'Input changed'): self.load()

    def test_missing_segment(self):
        self.rows = self.rows[:2]
        self.save()
        with self.assertRaises(ValueError): self.load()

    def test_gap(self):
        self.rows[2][4] = 1.04
        self.save()
        with self.assertRaisesRegex(ValueError, 'seam'): self.load()

    def test_nonfinite(self):
        self.rows[1][4] = float('nan')
        self.save()
        with self.assertRaisesRegex(ValueError, 'Nonfinite'): self.load()

    def test_static_clearance(self):
        calls = []
        def check(x,y,yaw,footprint,clearance,unknown):
            calls.append((x, unknown))
            return True, ''
        verify_static_path(self.load(), SimpleNamespace(resolution=0.1,clearance_check=check), (), 0.05)
        self.assertTrue(all(unknown for _,unknown in calls))
        self.assertTrue(any(0<x<1 for x,_ in calls))

    def test_static_unknown_midpoint(self):
        def check(x,y,yaw,footprint,clearance,unknown):
            return not (0.4<x<0.6 and unknown), 'unknown'
        with self.assertRaisesRegex(ValueError, 'unsafe between poses'):
            verify_static_path(self.load(), SimpleNamespace(resolution=0.1,clearance_check=check), (), 0.05)

    def test_float(self):
        self.assertTrue(same(0.009999999776482582,0.01))
        self.assertFalse(same(0.011,0.01))
        self.assertFalse(same(1,True))


if __name__ == '__main__':
    unittest.main()
