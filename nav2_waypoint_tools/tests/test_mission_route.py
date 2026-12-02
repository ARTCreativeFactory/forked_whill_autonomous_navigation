import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission_route import sections,Progress,MissedPoint,effective_limit,append_path


def wp(name,x,y=0,wait=0,yaw=False,speed=None,optional=True):
    return SimpleNamespace(
        id=name,x=x,y=y,
        wait_for_input=wait,
        orientation_required=yaw,
        speed_limit_mps=speed,
        skippable=optional
    )


class MissionTest(unittest.TestCase):
    def test_group(self):
        w = [
            wp('a', 0),
            wp('b', 1, speed=.2, optional=False),
            wp('c', 2, wait=True, optional=False),
            wp('d', 3, optional=False),
            wp('e', 4),
        ]
        paths={p.id:[(max(0,p.x-1),0,0),(p.x,0,0)] for p in w}
        s=sections(w,paths)
        self.assertEqual([[p.id for p,_ in v.marks] for v in s],[['a','b','c'],['d','e']])
        self.assertEqual(s[0].points[-1],s[1].points[0])
        self.assertEqual(effective_limit(.5,w),.2)
        self.assertEqual(effective_limit(.2,[wp('f',5,speed=.5)]),.2)

    def test_order_and_return(self):
        w=[wp('a',0),wp('b',1),wp('c',0)]
        s=sections(w,{'a':[(0,0,0)],'b':[(0,0,0),(1,0,0)],'c':[(1,0,0),(0,0,3.14)]})[0]
        p=Progress(s,.15)
        p.update((0,0,0)); self.assertEqual(p.next_visit((0,0,0)).id,'a'); p.advance(w[0])
        for x in (.2,.4,.6,.8,1.0): p.update((x,0,0))
        self.assertEqual(p.next_visit((1,0,0)).id,'b'); p.advance(w[1])
        for x in (.8,.6,.4,.2,0): p.update((x,0,0))
        self.assertGreater(p.arc,1.8)
        self.assertIsNone(p.next_visit((0,0,0)))
        self.assertGreaterEqual(len(p.suffix()),2)

    def test_speed_not_early(self):
        w=[wp('a',0),wp('b',1,speed=.5),wp('c',2)]
        p=Progress(sections(w,{'a':[(0,0,0)],'b':[(0,0,0),(1,0,0)],'c':[(1,0,0),(2,0,0)]})[0],.25)
        p.update((0,0,0)); p.advance(w[0])
        for x in (.2,.4,.6,.8): p.update((x,0,0))
        self.assertIsNone(p.next_visit((.8,0,0)))
        p.update((1,0,0)); self.assertEqual(p.next_visit((1,0,0)).id,'b')

    def test_missed_and_jump(self):
        w=[wp('a',0),wp('b',1),wp('c',2)]
        p=Progress(sections(w,{'a':[(0,0,0)],'b':[(0,0,0),(1,0,0)],'c':[(1,0,0),(2,0,0)]})[0],.15)
        p.update((0,0,0)); p.advance(w[0])
        for x,y in ((.2,.1),(.4,.2),(.6,.3),(.8,.4),(1,.4),(1.2,.4)):
            p.update((x,y,0))
        with self.assertRaises(MissedPoint): p.next_visit((1.2,.4,0))
        with self.assertRaises(RuntimeError): p.update((2,0,0))

    def test_seam_and_single(self):
        with self.assertRaises(ValueError): append_path([(0,0,0)],[(1,0,0)])
        p=Progress(sections([wp('a',0)],{'a':[(0,0,0)]})[0],.1)
        p.update((0,0,0)); self.assertEqual(len(p.suffix()),1)

if __name__ == '__main__': unittest.main()
