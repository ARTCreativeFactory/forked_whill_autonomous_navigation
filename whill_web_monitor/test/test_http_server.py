import http.client
import json
from pathlib import Path
import threading
import unittest

from whill_web_monitor.core import MapAssets
from whill_web_monitor.http_server import MonitorHTTPServer
from whill_web_monitor.state import MonitorState


class HttpServerTests(unittest.TestCase):
    def setUp(self):
        web = Path(__file__).resolve().parents[1] / 'web'
        assets = MapAssets({'width':1,'height':1,'origin':[0,0,0]}, b'pngbytes')
        self.server = MonitorHTTPServer(('127.0.0.1',0), MonitorState([]), assets, [], web, 2.0, 1)
        self.thread = threading.Thread(target=self.server.serve_forever,daemon=True)
        self.thread.start()
        self.port = self.server.server_address[1]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def request(self, path, method='GET'):
        client = http.client.HTTPConnection('127.0.0.1',self.port,timeout=2)
        client.request(method,path)
        response=client.getresponse()
        result=(response.status,response.read(),dict(response.getheaders()))
        client.close()
        return result

    def test_static_and_json(self):
        status,body,headers=self.request('/api/map')
        self.assertEqual(status,200)
        self.assertIn(b'"width":1',body)
        self.assertEqual(headers['X-Content-Type-Options'],'nosniff')
        self.assertEqual(self.request('/map.png')[1],b'pngbytes')
        self.assertEqual(self.request('/api/route')[1],b'{"waypoints":[]}')

    def test_read_only(self):
        self.assertEqual(self.request('/unknown')[0],404)
        self.assertEqual(self.request('/',method='POST')[0],405)

    def test_sse_event(self):
        performance = {'system': {'cpu_pct': 32.5}, 'processes': {}, 'topics': {}}
        self.server.state.put('performance', performance)
        client = http.client.HTTPConnection('127.0.0.1',self.port,timeout=2)
        client.request('GET','/api/events')
        response=client.getresponse()
        self.assertEqual(response.status,200)
        self.assertEqual(response.fp.readline(), b'retry: 3000\n')
        self.assertEqual(response.fp.readline(), b'\n')
        event = response.fp.readline()
        self.assertTrue(event.startswith(b'data: {'))
        payload = json.loads(event[len(b'data: '):])
        self.assertEqual(payload['performance'], performance)
        self.assertEqual(payload['performance_status'], 'ok')
        client.close()


if __name__=='__main__':
    unittest.main()
