"""Unit and HTTP tests for WebUIStateStore and static/API HTTP server endpoints."""

import json
from pathlib import Path
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from ur5e_pick_place.web_ui.web_ui_core import (
    QuietThreadingHTTPServer,
    WebUIStateStore,
    make_request_handler,
)


WEB_UI_DIR = Path(__file__).resolve().parent.parent / 'web_ui'


class TestWebUIDashboard(unittest.TestCase):
    """Tests Web UI state store updates and HTTP static/API endpoints without ROS."""

    def test_state_store_tracks_gripper_pick_place_and_events(self) -> None:
        store = WebUIStateStore()
        store.update_gripper({
            'state': 'GRIP_VERIFIED',
            'gripper_closed': 1,
            'part_gripped': 1,
            'cycle_counter': 3,
            'gripping_force': 75,
            'mqtt_connected': True,
        })
        store.update_pick_place({
            'previous_state': 'VERIFY_GRIP',
            'state': 'LIFT_OBJECT',
            'reason': 'Lifting grasped object',
            'object_id': 'obj_valid_01',
            'grasp_attempt': 1,
        })
        snap = store.snapshot()
        self.assertEqual(snap['gripper']['cycle_counter'], 3)
        self.assertEqual(snap['gripper']['gripping_force'], 75)
        self.assertEqual(snap['pick_place']['state'], 'LIFT_OBJECT')
        self.assertEqual(len(snap['events']), 1)

    def test_http_server_serves_assets_state_and_post_actions(self) -> None:
        store = WebUIStateStore()
        store.update_gripper({'state': 'IDLE', 'cycle_counter': 2, 'mqtt_connected': True})
        triggered = []
        actions = {
            '/api/pick_place/trigger': lambda body: (
                triggered.append(body) or True,
                {'ok': True, 'triggered': True},
            ),
        }
        handler_cls = make_request_handler(store, WEB_UI_DIR, actions)
        srv = QuietThreadingHTTPServer(('127.0.0.1', 0), handler_cls)
        port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        try:
            with urlopen(f'http://127.0.0.1:{port}/', timeout=3.0) as r:
                html = r.read().decode('utf-8')
                self.assertIn('UR5e Pick &amp; Place HMI', html)

            with urlopen(f'http://127.0.0.1:{port}/api/state', timeout=3.0) as r:
                snap = json.loads(r.read().decode('utf-8'))
                self.assertEqual(snap['gripper']['cycle_counter'], 2)

            req = Request(
                f'http://127.0.0.1:{port}/api/pick_place/trigger',
                data=b'{}',
                headers={'Content-Type': 'application/json'},
                method='POST',
            )
            with urlopen(req, timeout=3.0) as r:
                res = json.loads(r.read().decode('utf-8'))
                self.assertTrue(res['ok'])
                self.assertEqual(len(triggered), 1)

            with self.assertRaises(HTTPError) as ctx:
                urlopen(f'http://127.0.0.1:{port}/../setup.py', timeout=3.0)
            self.assertEqual(ctx.exception.code, 404)
        finally:
            srv.shutdown()
            srv.server_close()


if __name__ == '__main__':
    unittest.main()
