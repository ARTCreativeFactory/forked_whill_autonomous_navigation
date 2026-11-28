from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

from system_performance_monitor import process_category


class ProcessCategoryTests(unittest.TestCase):

    def category(self, executable):
        return process_category({
            'name': executable,
            'cmdline': [f'/workspace/install/lib/package/{executable}'],
        })

    def test_python_and_cpp_sensor_filters_have_same_categories(self):
        cases = [
            ('ouster_obstacle_filter.py', 'ouster_obstacle_filter_cpp',
             'ouster_obstacle_filter'),
            ('urg_front_obstacle_filter.py', 'urg_front_obstacle_filter_cpp',
             'urg_front_obstacle_filter'),
            ('urg_side_obstacle_filter.py', 'urg_side_obstacle_filter_cpp',
             'urg_side_obstacle_filter'),
            ('odom_to_base_link.py', 'odom_to_base_link_cpp',
             'odom_to_base_link'),
        ]
        for python_name, cpp_name, expected in cases:
            with self.subTest(executable=python_name):
                self.assertEqual(self.category(python_name), expected)
            with self.subTest(executable=cpp_name):
                self.assertEqual(self.category(cpp_name), expected)


if __name__ == '__main__':
    unittest.main()
