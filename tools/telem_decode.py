#!/usr/bin/env python3
"""Decode / encode the car's compact binary MQTT frames (Change Requirement 1).

Mirrors app_program/car/common/telem_codec.c bit-for-bit.

  python3 tools/telem_decode.py --selftest
  python3 tools/telem_decode.py --hex 21c801e2405e2b3b8445c3ffee95097ff81cd42000
  python3 tools/telem_decode.py --cmd EMERGENCY_STOP --seq 1      # prints payload hex
  python3 tools/telem_decode.py --broker 192.168.1.10             # live (needs paho-mqtt)
  python3 tools/telem_decode.py --broker 192.168.1.10 --cmd START_RUN   # send a command

Live mode also unwraps the 16-bit encoder counts and reports dropped frames
(sequence gaps) so NFR8 delivery can be measured directly.
"""
import argparse
import sys

VERSION = 1
FRAME_TELEMETRY, FRAME_HEARTBEAT, FRAME_COMMAND = 1, 2, 3

MISSION = ["INITIALISING", "READY", "OPERATIONAL", "PAUSED", "SAFE_STOP",
           "FAULT", "MISSION_COMPLETE", "STOPPED"]
NAV = ["LINE_FOLLOWING", "BARCODE_PROCESSING", "EXECUTE_NAVIGATION",
       "LINE_RECOVERY", "OBSTACLE_DETECTED", "OBSTACLE_SCANNING",
       "BYPASS_PLANNING", "OBSTACLE_BYPASS"]
TERRAIN = ["MONITORING", "HUMP_ASCENT", "HUMP_PEAK", "HUMP_DESCENT"]
COMMS = ["DISCONNECTED", "CONNECTING_WIFI", "CONNECTING_MQTT", "CONNECTED",
         "BACKOFF"]
NAV_CMD = ["NONE", "TURN_LEFT", "TURN_RIGHT", "STRAIGHT", "U_TURN"]
REMOTE_CMD = ["NONE", "START_RUN", "PAUSE", "RESUME", "EMERGENCY_STOP",
              "CLEAR_FAULT"]
FAULTS = ["MOTOR_STALL_L", "MOTOR_STALL_R", "ENCODER_L", "ENCODER_R", "IMU",
          "LIFT", "US_NO_ECHO", "SERVO", "NO_BYPASS_ROUTE",
          "LINE_RECOVERY_TMO", "IR_SENSOR", "WIFI_LOSS", "MQTT_LOSS"]
CODE39 = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. $/+%"

# (name, bits, signed) - order and widths identical to telem_codec.c
TELEM_FIELDS = [("seq", 8, False), ("time_ms", 24, False), ("mission", 3, False),
                ("nav", 3, False), ("terrain", 2, False),
                ("speed_l_mm_s", 11, True), ("speed_r_mm_s", 11, True),
                ("enc_l_mod16", 16, False), ("enc_r_mod16", 16, False),
                ("ir_raw", 3, False), ("barcode_symbol", 6, False),
                ("last_nav_cmd", 3, False), ("hump_peak_mm", 8, False),
                ("obstacle_cm", 9, False), ("distance_mm", 17, False),
                ("faults", 13, False)]
HEARTBEAT_FIELDS = [("seq", 8, False), ("uptime_ms", 32, False),
                    ("comms", 3, False), ("mission", 3, False),
                    ("faults", 13, False)]
SIZES = {FRAME_TELEMETRY: 21, FRAME_HEARTBEAT: 9, FRAME_COMMAND: 3}


class BitReader:
    def __init__(self, data):
        self.value = int.from_bytes(data, "big")
        self.nbits = len(data) * 8
        self.pos = 0

    def get(self, n, signed=False):
        shift = self.nbits - self.pos - n
        if shift < 0:
            raise ValueError("frame too short")
        v = (self.value >> shift) & ((1 << n) - 1)
        self.pos += n
        if signed and v & (1 << (n - 1)):
            v -= 1 << n
        return v


def _header(r, expect):
    ver, typ = r.get(3), r.get(5)
    if ver != VERSION or typ != expect:
        raise ValueError(f"bad header version={ver} type={typ}")


def faults_to_names(mask):
    return [n for i, n in enumerate(FAULTS) if mask & (1 << i)] or ["none"]


def decode(data):
    if len(data) < 1:
        raise ValueError("empty payload")
    typ = data[0] & 0x1F
    if SIZES.get(typ) != len(data):
        raise ValueError(f"type {typ} with wrong length {len(data)}")
    r = BitReader(data)
    _header(r, typ)
    if typ == FRAME_COMMAND:
        seq, cmd = r.get(8), r.get(3)
        return {"type": "command", "seq": seq, "cmd": REMOTE_CMD[cmd] if cmd < len(REMOTE_CMD) else cmd}
    fields = TELEM_FIELDS if typ == FRAME_TELEMETRY else HEARTBEAT_FIELDS
    out = {"type": "telemetry" if typ == FRAME_TELEMETRY else "heartbeat"}
    for name, bits, signed in fields:
        out[name] = r.get(bits, signed)
    out["mission"] = MISSION[out["mission"]]
    out["fault_names"] = faults_to_names(out["faults"])
    if typ == FRAME_TELEMETRY:
        out["nav"] = NAV[out["nav"]]
        out["terrain"] = TERRAIN[out["terrain"]]
        out["last_nav_cmd"] = NAV_CMD[out["last_nav_cmd"]] if out["last_nav_cmd"] < 5 else "INVALID"
        s = out["barcode_symbol"]
        out["barcode_char"] = CODE39[s] if s < len(CODE39) else None
        out["hump_peak_mm"] = None if out["hump_peak_mm"] == 255 else out["hump_peak_mm"]
        out["obstacle_cm"] = None if out["obstacle_cm"] == 511 else out["obstacle_cm"]
    else:
        out["comms"] = COMMS[out["comms"]] if out["comms"] < len(COMMS) else "INVALID"
    return out


def encode_command(cmd_name, seq):
    cmd = REMOTE_CMD.index(cmd_name)
    if cmd == 0:
        raise ValueError("NONE is not a sendable command")
    v = (VERSION << 21) | (FRAME_COMMAND << 16) | ((seq & 0xFF) << 8) | (cmd << 5)
    return v.to_bytes(3, "big")


class Unwrapper:
    """Rebuild full encoder counts and count dropped frames from seq gaps."""

    def __init__(self):
        self.prev = None
        self.full = [0, 0]
        self.received = 0
        self.dropped = 0

    def feed(self, t):
        self.received += 1
        raw = (t["enc_l_mod16"], t["enc_r_mod16"])
        if self.prev is not None:
            self.dropped += (t["seq"] - self.prev["seq"] - 1) & 0xFF
            for i in range(2):
                d = (raw[i] - self.prev["raw"][i]) & 0xFFFF
                self.full[i] += d - 0x10000 if d >= 0x8000 else d
        else:
            self.full = [r - 0x10000 if r >= 0x8000 else r for r in raw]
        self.prev = {"seq": t["seq"], "raw": raw}
        t["enc_l"], t["enc_r"] = self.full
        total = self.received + self.dropped
        t["delivery_pct"] = round(100.0 * self.received / total, 2)
        return t


def selftest():
    golden = bytes.fromhex("21c801e2405e2b3b8445c3ffee95097ff81cd42000")
    t = decode(golden)
    expect = {"seq": 200, "time_ms": 123456, "mission": "OPERATIONAL",
              "nav": "OBSTACLE_BYPASS", "terrain": "HUMP_PEAK",
              "speed_l_mm_s": 345, "speed_r_mm_s": -287,
              "enc_l_mod16": 70000 & 0xFFFF, "enc_r_mod16": (-5) & 0xFFFF,
              "ir_raw": 5, "barcode_char": "A", "last_nav_cmd": "U_TURN",
              "hump_peak_mm": 37, "obstacle_cm": None, "distance_mm": 98765,
              "fault_names": ["US_NO_ECHO", "WIFI_LOSS"]}
    bad = {k: (t[k], v) for k, v in expect.items() if t[k] != v}
    assert not bad, bad
    c = decode(encode_command("EMERGENCY_STOP", 42))
    assert c == {"type": "command", "seq": 42, "cmd": "EMERGENCY_STOP"}, c
    print("selftest passed: Python decoder matches the C codec golden vector")


def live(broker, port):
    import paho.mqtt.client as mqtt  # pip install paho-mqtt
    unwrap = Unwrapper()

    def on_message(_c, _u, msg):
        try:
            d = decode(msg.payload)
            if d["type"] == "telemetry":
                d = unwrap.feed(d)
            print(msg.topic, d)
        except ValueError as e:
            print(msg.topic, "undecodable:", e, msg.payload.hex())

    c = mqtt.Client()
    c.on_message = on_message
    c.connect(broker, port)
    c.subscribe([("robot/telemetry", 0), ("robot/status", 0)])
    c.loop_forever()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--hex")
    ap.add_argument("--cmd", choices=REMOTE_CMD[1:])
    ap.add_argument("--seq", type=int, default=0)
    ap.add_argument("--broker")
    ap.add_argument("--port", type=int, default=1883)
    a = ap.parse_args()
    if a.selftest:
        selftest()
    elif a.hex:
        print(decode(bytes.fromhex(a.hex)))
    elif a.cmd and a.broker:
        import paho.mqtt.publish as publish  # pip install paho-mqtt
        payload = encode_command(a.cmd, a.seq)
        publish.single("robot/cmd", payload, hostname=a.broker, port=a.port)
        print(f"sent {a.cmd} (seq {a.seq}) = {payload.hex()} to robot/cmd")
    elif a.cmd:
        print(encode_command(a.cmd, a.seq).hex())
    elif a.broker:
        live(a.broker, a.port)
    else:
        ap.print_help()
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
