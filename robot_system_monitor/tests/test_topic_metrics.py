from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_system_monitor.topic_metrics import TopicMetrics, Spec, applies, classify, observe
from types import SimpleNamespace as NS


class TopicMetricsTests(unittest.TestCase):
    def test_rate_gap_delay(self):
        m=TopicMetrics()
        for t,d in [(1.,10.),(1.1,20.),(1.2,-5.)]:
            m.receive(t,d,int(t*1e9))
        r=m.snapshot(1.3,5.)
        self.assertEqual(r['rate_hz'],10.)
        self.assertEqual(r['max_gap_ms'],100.)
        self.assertEqual(r['age_ms'],100.)
        self.assertEqual(r['delay_ms'],-5.)
        self.assertEqual(r['max_delay_ms'],20.)
        self.assertIsNone(m.snapshot(10.,5.)['rate_hz'])

    def test_stamp_and_no_header(self):
        node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=2_000_000_000)))
        m=TopicMetrics();observe(node,m,NS(header=NS(stamp=NS(sec=1,nanosec=900_000_000))),1.)
        self.assertEqual(m.snapshot(1.,5.)['delay_ms'],100.)
        observe(node,m,NS(),2.)
        self.assertIsNone(m.snapshot(2.,5.)['delay_ms'])

    def test_conditional_and_modes(self):
        spec=Spec.parse('/cmd|Twist|Control|ekf|20|0.5|0|moving|direct')
        row={'rate_hz':20.,'age_ms':10.}
        self.assertTrue(applies(spec,'ekf',True));self.assertFalse(applies(spec,'slam',True))
        self.assertEqual(classify(spec,row,None,False),'conditional')
        self.assertEqual(classify(spec,row,'waiting',True),'inactive')
        self.assertEqual(classify(spec,row,'navigating',True),'ok')
        self.assertEqual(classify(spec,dict(row,age_ms=700),'navigating',True),'lost')
        self.assertEqual(classify(spec,dict(row,rate_hz=2),'navigating',True),'warning')

    def test_static_and_event(self):
        row={'age_ms':100000,'rate_hz':None}
        static=Spec.parse('base -> lidar|TF|TF|all|0|1|0|static|tf')
        event=Spec.parse('/plan|Path|Control|all|0|1|0|event|direct')
        self.assertEqual(classify(static,row,None,False),'ok')
        self.assertEqual(classify(event,row,None,False),'event')
        self.assertEqual(classify(static,row,None,False,False),'unavailable')

    def test_tf_nonadvancing(self):
        spec=Spec.parse('map -> odom|TF|TF|all|0|1|0|always|tf')
        m=TopicMetrics();m.receive(1,10,100);m.receive(3,10,100)
        self.assertEqual(classify(spec,m.snapshot(3,5),None,False),'warning')

if __name__=='__main__': unittest.main()
