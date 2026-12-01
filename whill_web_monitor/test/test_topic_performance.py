import json
import unittest
from whill_web_monitor.performance import parse_performance

class TopicPerformanceTests(unittest.TestCase):
    def test_dynamic_topics(self):
        payload={'system':{},'processes':{},'topics':{
            '/ouster/points':{'topic':'/ouster/points','group':'LiDAR','source':'shared','state':'ok','rate_hz':10.,'delay_ms':-2.,'age_ms':40.},
            'map -> odom':{'state':'warning','delay_ms':float('nan'),'stamp_age_ms':2000.},
            '/imu/data':{'state':'inactive','rate_hz':None},
            '/invalid':{'state':[],'rate_hz':True,'max_gap_ms':-1}}}
        result=parse_performance(json.dumps(payload))['topics']
        self.assertEqual(result['/ouster/points']['delay_ms'],-2.)
        self.assertEqual(result['map -> odom']['stamp_age_ms'],2000.)
        self.assertIsNone(result['map -> odom']['delay_ms'])
        self.assertEqual(result['/imu/data']['state'],'inactive')
        self.assertEqual(result['/invalid']['state'],'unavailable')
        self.assertIsNone(result['/invalid']['rate_hz'])
        json.dumps(result,allow_nan=False)

if __name__=='__main__': unittest.main()
