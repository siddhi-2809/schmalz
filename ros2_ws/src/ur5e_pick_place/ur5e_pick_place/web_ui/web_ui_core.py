"""Pure Python state store and HTTP/SSE request handler for the UR5e Web UI."""

from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple


UR5E_JOINTS = (
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
)

STATIC_FILES: Dict[str, Tuple[str, str]] = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/index.html': ('index.html', 'text/html; charset=utf-8'),
    '/style.css': ('style.css', 'text/css; charset=utf-8'),
    '/app.js': ('app.js', 'application/javascript; charset=utf-8'),
}


class WebUIStateStore:
    """Thread-safe telemetry aggregator for the UR5e pick-and-place HMI."""

    def __init__(self, max_events: int = 50) -> None:
        self._lock = threading.RLock()
        self._condition = threading.Condition(self._lock)
        self._seq: int = 0

        self.gripper: Dict[str, Any] = {
            'state': 'DISCONNECTED',
            'gripper_closed': 0,
            'part_gripped': 0,
            'fault': 0,
            'gripping_force': 50,
            'cycle_counter': 0,
            'mqtt_connected': False,
            'iodd_loaded': False,
            'iodd_source': 'none',
            'mode': 'unknown',
            'last_error': '',
        }
        self.process_data_out: Dict[str, Any] = {
            'open_cmd': False,
            'close_cmd': False,
            'gripping_force': 50,
            'process_data_out_hex': '',
            'process_data_out_bits': 0,
        }
        self.pick_place: Dict[str, Any] = {
            'previous_state': 'HOME',
            'state': 'HOME',
            'reason': 'Waiting for pick_place_node telemetry',
            'object_id': None,
            'grasp_attempt': 0,
            'timestamp': 0.0,
        }
        self.vision: Dict[str, Any] = {
            'scenario': 'all',
            'confidence_threshold': 0.70,
            'base_frame_id': 'base_link',
            'camera_frame_id': 'camera_color_optical_frame',
            'detections': [],
        }
        self.joints: Dict[str, float] = {name: 0.0 for name in UR5E_JOINTS}
        self.tcp_pose: Optional[Dict[str, float]] = None
        self.sim_part_present: bool = True
        self.place_pose: Dict[str, float] = {'x': 0.35, 'y': -0.35, 'z': 0.16}
        self.max_grasp_retries: int = 1
        self.last_mqtt_status: Optional[Dict[str, Any]] = None
        self.last_param_response: Optional[Dict[str, Any]] = None
        self.events: Deque[Dict[str, Any]] = deque(maxlen=max_events)

    def _notify(self) -> None:
        self._seq += 1
        self._condition.notify_all()

    def record_event(self, source: str, level: str, message: str) -> None:
        with self._lock:
            self.events.appendleft({
                'seq': self._seq + 1,
                'time': time.strftime('%H:%M:%S'),
                'source': source,
                'level': level,
                'message': message,
            })
            self._notify()

    def update_gripper(self, data: Dict[str, Any]) -> None:
        with self._lock:
            self.gripper.update(data)
            self._notify()

    def update_process_data_out(self, data: Dict[str, Any]) -> None:
        with self._lock:
            self.process_data_out.update(data)
            self._notify()

    def update_pick_place(self, data: Dict[str, Any]) -> None:
        with self._lock:
            changed = (
                data.get('state') != self.pick_place.get('state')
                or data.get('reason') != self.pick_place.get('reason')
            )
            self.pick_place.update(data)
            if changed:
                st = str(data.get('state', 'UNKNOWN'))
                lvl = 'error' if st in ('ERROR', 'ABORTED') else (
                    'warn' if st == 'RETRY_GRASP' else (
                        'ok' if st == 'COMPLETED' else 'info'
                    )
                )
                self.events.appendleft({
                    'seq': self._seq + 1,
                    'time': time.strftime('%H:%M:%S'),
                    'source': 'pick_place',
                    'level': lvl,
                    'message': f"{data.get('previous_state')} -> {st}: {data.get('reason', '')}",
                })
            self._notify()

    def update_vision(self, data: Dict[str, Any]) -> None:
        with self._lock:
            self.vision.update(data)
            self._notify()

    def update_joints(self, names: List[str], positions: List[float]) -> None:
        with self._lock:
            for name, pos in zip(names, positions):
                if name in self.joints:
                    self.joints[name] = round(float(pos), 4)
            self._notify()

    def update_tcp_pose(self, x: float, y: float, z: float) -> None:
        with self._lock:
            self.tcp_pose = {'x': round(x, 4), 'y': round(y, 4), 'z': round(z, 4)}
            self._notify()

    def update_mqtt_status(self, data: Dict[str, Any]) -> None:
        with self._lock:
            self.last_mqtt_status = data
            ok = bool(data.get('ok', False))
            msg = data.get('reason') or data.get('error') or json.dumps(data)
            self.events.appendleft({
                'seq': self._seq + 1,
                'time': time.strftime('%H:%M:%S'),
                'source': 'mqtt_cmd',
                'level': 'ok' if ok else 'warn',
                'message': str(msg),
            })
            self._notify()

    def update_param_response(self, data: Dict[str, Any]) -> None:
        with self._lock:
            self.last_param_response = data
            ok = bool(data.get('ok', False))
            idx = data.get('index')
            sub = data.get('subindex', 0)
            reason = data.get('reason') or data.get('error')
            msg = f"Param {idx}.{sub}: {reason} (val={data.get('value')})"
            self.events.appendleft({
                'seq': self._seq + 1,
                'time': time.strftime('%H:%M:%S'),
                'source': 'iodd_param',
                'level': 'ok' if ok else 'warn',
                'message': msg,
            })
            self._notify()

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return {
                'seq': self._seq,
                'server_time': time.strftime('%H:%M:%S'),
                'gripper': dict(self.gripper),
                'process_data_out': dict(self.process_data_out),
                'pick_place': dict(self.pick_place),
                'vision': dict(self.vision),
                'joints': dict(self.joints),
                'tcp_pose': dict(self.tcp_pose) if self.tcp_pose else None,
                'sim_part_present': self.sim_part_present,
                'place_pose': dict(self.place_pose),
                'max_grasp_retries': self.max_grasp_retries,
                'last_mqtt_status': self.last_mqtt_status,
                'last_param_response': self.last_param_response,
                'events': list(self.events),
            }

    def wait_for_update(self, last_seq: int, timeout: float = 1.0) -> Tuple[int, Dict[str, Any]]:
        with self._condition:
            if self._seq == last_seq:
                self._condition.wait(timeout=timeout)
            return self._seq, self.snapshot()


def make_request_handler(
    store: WebUIStateStore,
    static_dir: Path,
    actions: Dict[str, Callable[[Dict[str, Any]], Tuple[bool, Dict[str, Any]]]],
):
    """Create a thread-safe HTTP/SSE request handler bound to store and actions."""

    class DashboardHandler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
            raw = json.dumps(payload).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(raw)

        def _read_json_body(self) -> Optional[Dict[str, Any]]:
            length_hdr = self.headers.get('Content-Length', '0')
            try:
                length = int(length_hdr)
            except ValueError:
                return None
            if length < 0 or length > 65536:
                return None
            if length == 0:
                return {}
            body = self.rfile.read(length)
            try:
                data = json.loads(body.decode('utf-8'))
                return data if isinstance(data, dict) else None
            except Exception:
                return None

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split('?', 1)[0]
            if path in STATIC_FILES:
                fname, ctype = STATIC_FILES[path]
                fpath = static_dir / fname
                if not fpath.is_file():
                    self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': f'Missing {fname}'})
                    return
                content = fpath.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(content)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(content)
                return

            if path == '/api/state':
                self._send_json(HTTPStatus.OK, store.snapshot())
                return

            if path == '/api/events':
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()
                last_seq = -1
                try:
                    while True:
                        last_seq, snap = store.wait_for_update(last_seq, timeout=1.0)
                        frame = f"data: {json.dumps(snap)}\n\n".encode('utf-8')
                        self.wfile.write(frame)
                        self.wfile.flush()
                        time.sleep(0.08)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Unknown endpoint'})

        def do_POST(self) -> None:  # noqa: N802
            path = self.path.split('?', 1)[0]
            handler = actions.get(path)
            if handler is None:
                self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'error': 'Unknown endpoint'})
                return
            body = self._read_json_body()
            if body is None:
                self._send_json(HTTPStatus.BAD_REQUEST, {'ok': False, 'error': 'Invalid JSON body'})
                return
            try:
                ok, result = handler(body)
                self._send_json(HTTPStatus.OK if ok else HTTPStatus.BAD_REQUEST, result)
            except Exception as exc:
                self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {'ok': False, 'error': str(exc)})

    return DashboardHandler


class QuietThreadingHTTPServer(ThreadingHTTPServer):
    """Multi-threaded HTTP server with address reuse and daemon worker threads."""

    allow_reuse_address = True
    daemon_threads = True
