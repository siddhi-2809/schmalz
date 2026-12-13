# MQTT Protocol Specification — `gripper_iodd_node`

Broker: Eclipse Mosquitto 2.x running inside `ur5e_pick_place_app` (`127.0.0.1:1883` in-container, `localhost:1883` also mapped to host).

## Cyclic Process Data Topics

### `twogrip/process_data/out` (Controller -> Gripper)
Published cyclically (default `10 Hz`) with current command flags and gripping force:

```json
{
  "command_id": "pp-close-a1b2c3d4",
  "open_cmd": false,
  "close_cmd": true,
  "gripping_force": 50,
  "iodd_loaded": false,
  "mode": "simulation_adapter",
  "timestamp": 1234.5678
}
```

### `twogrip/process_data/in` (Gripper -> Controller)
Published cyclically (`10 Hz`) with physical gripper status, state machine state, and diagnostics:

```json
{
  "state": "GRIP_VERIFIED",
  "gripper_closed": 1,
  "part_gripped": 1,
  "fault": 0,
  "gripping_force": 50,
  "cycle_counter": 1,
  "mqtt_connected": true,
  "iodd_loaded": false,
  "mode": "simulation_adapter",
  "last_error": "",
  "timestamp": 1234.6012
}
```

> **Note:** `part_gripped` is never hardcoded to `1` merely because `CLOSE` was published. When `gripper_closed == 1` and `part_gripped == 0`, the state remains `CLOSED` (empty grasp) rather than `GRIP_VERIFIED`.

### `twogrip/process_data/in/external` (Optional External IO-Link Master Feed)
Accepts external `ProcessDataIn` JSON updates (`{"gripper_closed": 0|1, "part_gripped": 0|1, "fault": 0|1}`) when integrating with an external IO-Link master gateway.

## Command & Status Topics

### `twogrip/command` (Incoming JSON Command)
```json
{
  "command": "OPEN | CLOSE | RESET",
  "command_id": "unique-id-001",
  "open_cmd": false,
  "close_cmd": false
}
```
- Rejects simultaneous `open_cmd: true` and `close_cmd: true`.
- Rejects `OPEN` while `CLOSING` and `CLOSE` while `OPENING`.
- Deduplicates repeated `command_id` values without double-incrementing `CycleCounter`.

### `twogrip/status` (Command Acknowledgement / Error Response)
```json
{
  "ok": true,
  "duplicate": false,
  "reason": "Closing gripper",
  "state": "CLOSING",
  "command": "CLOSE",
  "command_id": "unique-id-001"
}
```
Malformed JSON payloads receive `{"ok": false, "error": "Malformed JSON payload: ...", "topic": "..."}`.

## Acyclic Parameter Topics

### `twogrip/param/read/request` -> `twogrip/param/read/response`
Request:
```json
{"index": 64, "subindex": 0, "request_id": "req-read-64"}
```
Response:
```json
{"ok": true, "request_id": "req-read-64", "index": 64, "subindex": 0, "value": 50, "reason": "OK"}
```

### `twogrip/param/write/request` -> `twogrip/param/write/response`
Valid write (`GrippingForce`, index `64`, `rw`):
```json
{"index": 64, "subindex": 0, "value": 75, "request_id": "req-write-64"}
```
Response:
```json
{"ok": true, "request_id": "req-write-64", "index": 64, "subindex": 0, "value": 75, "reason": "OK"}
```

Read-only rejection (`CycleCounter`, index `65`, `ro`):
```json
{"index": 65, "subindex": 0, "value": 99, "request_id": "req-write-65"}
```
Response:
```json
{"ok": false, "request_id": "req-write-65", "index": 65, "subindex": 0, "value": 1, "reason": "Write rejected: parameter CycleCounter (65.0) is read-only"}
```
