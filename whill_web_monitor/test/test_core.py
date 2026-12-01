from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import base64
import json
import struct
import time
import unittest
import zlib

from whill_web_monitor.core import load_map, load_route, parse_pgm, png_gray, sample_path, serialize_costmap
from whill_web_monitor.state import MonitorState


def ns(**fields):
    return SimpleNamespace(**fields)


class MonitorCoreTests(unittest.TestCase):
    def test_p5_first_pixel_is_whitespace(self):
        w, h, pixels = parse_pgm(b'P5\n# comment\n2 2\n255\n\x0a\x20\x00\xff')
        self.assertEqual((w, h, pixels), (2, 2, b'\x0a\x20\x00\xff'))

    def test_p5_crlf(self):
        self.assertEqual(parse_pgm(b'P5\r\n2 1\r\n255\r\n\x10\x20')[2], b'\x10\x20')

    def test_p2_normalization(self):
        self.assertEqual(parse_pgm(b'P2\n2 1\n15\n0 15')[2], b'\x00\xff')

    def test_bad_map(self):
        with self.assertRaises(ValueError):
            parse_pgm(b'P5\n100 100\n255\n\0')

    def test_png_signature_and_data(self):
        result = png_gray(2, 2, b'\x00\xff\x7f\xff')
        self.assertTrue(result.startswith(b'\x89PNG\r\n\x1a\n'))
        self.assertIn(b'IHDR', result)
        self.assertEqual(struct.unpack('!II', result[16:24]), (2, 2))
        datastart = result.index(b'IDAT') + 4
        chunksize = struct.unpack('!I', result[datastart-8:datastart-4])[0]
        self.assertEqual(zlib.decompress(result[datastart:datastart+chunksize]),
                         b'\x00\x00\xff\x00\x7f\xff')

    def test_load_map_and_route(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)
            (p/'map.pgm').write_bytes(b'P5\n2 1\n255\n\x00\xff')
            (p/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [1.0, 2.0, 0.0]\n')
            (p/'waypoints.yaml').write_text('version: 1\nframe_id: map\nmap_yaml: '+str(p/'map.yaml')+'\nwaypoints:\n  - {id: wp001, x: 1.5, y: 2.7}\n')
            result = load_map(p/'map.yaml')
            self.assertEqual(result.metadata['origin'], [1,2,0])
            self.assertEqual(len(load_route(p/'waypoints.yaml',p/'map.yaml')), 1)
            with self.assertRaises(ValueError):
                load_route(p/'waypoints.yaml',p/'wrong-map.yaml')

    def test_costmap_encoding(self):
        msg = ns(header=ns(frame_id='map'), info=ns(width=2,height=1,resolution=0.1,
                 origin=ns(position=ns(x=1,y=2),orientation=ns(x=0,y=0,z=0,w=1))),data=[-1,0])
        res = serialize_costmap(msg)
        self.assertEqual(base64.b64decode(res['data_b64']), b'\xff\x00')

    def test_sample_path_preserves_endpoint(self):
        pts = [ns(pose=ns(position=ns(x=i,y=0.0))) for i in range(21)]
        out = sample_path(ns(header=ns(frame_id='map'), poses=pts), max_points=5)
        self.assertEqual(out[0], [0,0.0])
        self.assertEqual(out[-1], [20,0.0])

    def test_waypoint_event_dedup_without_progress_inference(self):
        state = MonitorState([{'id':'wp001'}])
        event = {'mission_id':'x','sequence':1,'event':'reached','waypoint_id':'wp001'}
        self.assertTrue(state.waypoint_event(event))
        self.assertFalse(state.waypoint_event(event))
        self.assertIsNone(state.snapshot()['mission']['current'])
        self.assertEqual(state.snapshot()['waypoint_event']['event'], 'reached')

    def test_freshness_expires(self):
        state = MonitorState([],timeout_sec=1)
        state.put('pose',{'x':1})
        state.stamps['pose'] -= 2
        self.assertIsNone(state.snapshot()['pose'])


if __name__ == '__main__':
    unittest.main()
