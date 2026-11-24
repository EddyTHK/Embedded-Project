"""No broker or hardware: exercise HTTP validation and published MQTT payloads."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

root = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("dashboard", root / "tools/dashboard.py")
dashboard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dashboard)
client = Mock()
client.publish.return_value = SimpleNamespace(rc=0)
dashboard._client = client

def post(path):
    handler = dashboard.Handler.__new__(dashboard.Handler)
    handler.path = path
    handler._send = Mock()
    handler.do_POST()
    return handler._send.call_args.args[0]

try:
    assert dashboard.state["map_applied"] == ""
    assert post("/mapping?c=QHMX") == 200
    client.publish.assert_called_with("robot/barcode/map", bytes([0x8A, 0x1B, 0x80]), qos=1, retain=False)
    assert dashboard.snapshot()["map_requested"] == "QHMX"
    assert dashboard.snapshot()["map_applied"] == ""  # publish is not an acknowledgement
    dashboard.on_message(None, None, SimpleNamespace(topic="robot/barcode/map/status", payload=bytes([0x8A, 0x1B, 0x80])))
    assert dashboard.snapshot()["map_applied"] == "QHMX"
    for bad in (dashboard.pack_mapping("QQMX"), b"\xff\xff\xff", b"\x8a\x1b\x81", b"QHMX", b"\x8a\x1b"):
        dashboard.on_message(None, None, SimpleNamespace(topic="robot/barcode/map/status", payload=bad))
        assert dashboard.snapshot()["map_applied"] == "QHMX"
    count = client.publish.call_count
    for bad in ("", "AAAQ", "aBCD", "ABC", "ABCDE", "AB1D"):
        assert post("/mapping?c=" + bad) == 400
    assert client.publish.call_count == count
    count = client.publish.call_count
    for symbol in ["A", "Z", "", "a", "AF", "%FF"]:
        assert post(f"/barcode?c={symbol}") == 404
    assert client.publish.call_count == count
    for command in dashboard.REMOTE_CMD[1:]:
        assert post(f"/cmd?c={command}") == 200
        assert client.publish.call_args.args[0] == "robot/cmd"
        assert len(client.publish.call_args.args[1]) == 3
    client.publish.return_value = SimpleNamespace(rc=4)
    assert post("/mapping?c=ABCD") == 503
    assert dashboard.snapshot()["map_requested"] == "QHMX"
    dashboard.on_message(None, None, SimpleNamespace(topic="robot/barcode/map/status", payload=b"\0\0\0"))
    assert dashboard.snapshot()["map_applied"] == ""
    print("PASS: runtime mapping publication/confirmation/reset, removed barcode endpoint, invalid inputs, publish failure and all existing remote commands")
finally:
    dashboard._client = None
