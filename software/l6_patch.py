# -*- coding: utf-8 -*-
"""
Runtime patch: overrides several LinkerHandL6Can methods after import, without modifying the official SDK submodule.

Measured behavior of this L6 firmware (2026-08-28):
  * empty 0x01/0x64/0xC0/0xC2 queries get no reply; only 0x09 is answered (request-all: 0x01 positions / 0x02 / 0x03)
  * speed/torque limits are accepted only as 5+2 split-frame writes (0x05x5 + 0x06x2; 0x02x5 + 0x03x2), echoed on acceptance;
    6-value single frames are rejected; queries always return 0; limits reset to 0 on power loss -> without writing them no joint moves
  * 0x20-0x23 pressure queries are answered (all 0 without sensors); 0x33/0x35/0x36 get no reply

Non-Linux (macOS): the official SDK only supports Linux socketcan / Windows pcan; here can_port.open_bus() is used instead
to open the USB-CAN adapter serial port directly via python-can's slcan interface; bus_stats() replaces the /sys/class/net counters.

Usage (must be called before creating LinkerHandApi):
    import l6_patch; l6_patch.apply(sdk_root)
"""
import os
import sys
import time


def apply(sdk_root: str):
    sdk_root = os.path.abspath(sdk_root)
    for p in (sdk_root, os.path.join(sdk_root, "LinkerHand")):
        if p not in sys.path:
            sys.path.insert(0, p)
    # import under the same module name as linker_hand_api.py so the same class object is patched
    from core.can.linker_hand_l6_can import LinkerHandL6Can as Cls

    if getattr(Cls, "_openarm_patched", False):
        return Cls

    orig_init = Cls.__init__
    orig_process = Cls.process_response
    orig_init_bus = Cls.init_can_bus
    orig_send = Cls.send_frame

    def __init__(self, *a, **k):
        self.x03 = [-1] * 2
        self.x04 = []
        self.x06 = []
        self.last_frames = {}
        self.rx_count = 0
        self.last_rx_time = 0.0
        self.last_request_time = 0.0
        self.last_latency_ms = -1.0
        self.speed_set = None
        self.torque_set = None
        self.bus_desc = None
        self.rx_all = 0          # all frames received on the bus (including other hands' IDs)
        self.tx_frames = 0
        self.tx_errors = 0
        orig_init(self, *a, **k)

    def init_can_bus(self, channel, baudrate):
        if sys.platform == "linux":
            bus = orig_init_bus(self, channel, baudrate)
            self.bus_desc = f"socketcan:{channel}"
            return bus
        from can_port import open_bus
        bus, self.bus_desc = open_bus(channel, baudrate)
        return bus

    def send_frame(self, frame_property, data_list, sleep=0.003):
        if sys.platform == "linux":
            self.tx_frames += 1
            return orig_send(self, frame_property, data_list, sleep=sleep)
        import can
        v = int(frame_property.value) if hasattr(frame_property, "value") else int(frame_property)
        msg = can.Message(arbitration_id=self.can_id, data=[v] + [int(x) for x in data_list], is_extended_id=False)
        try:
            self.bus.send(msg)
            self.tx_frames += 1
        except Exception as e:           # slcan has no socketcan-style rebuild procedure; count and continue
            self.tx_errors += 1
            print(f"Failed to send message: {e}")
        time.sleep(sleep)

    def bus_stats(self):
        """Same keys as /sys/class/net/<if>/statistics, for link statistics on non-Linux."""
        return {"operstate": "up" if getattr(self, "running", False) else "down",
                "rx_packets": self.rx_all, "tx_packets": self.tx_frames,
                "rx_errors": 0, "tx_errors": self.tx_errors, "rx_dropped": 0, "tx_dropped": 0}

    def process_response(self, msg):
        self.rx_all += 1
        try:
            if msg.arbitration_id in (self.can_id, self.can_id + 8) and len(msg.data) >= 2:
                ft = msg.data[0]
                data = list(msg.data[1:])
                now = time.time()
                self.rx_count += 1
                self.last_rx_time = now
                self.last_frames[ft] = (now, data)
                if self.last_request_time and self.last_latency_ms < 0:
                    self.last_latency_ms = (now - self.last_request_time) * 1000.0
                if ft == 0x03:
                    self.x03 = data
                elif ft == 0x04:
                    self.x04 = data
                elif ft == 0x06:
                    self.x06 = data
        except Exception:
            pass
        return orig_process(self, msg)

    def get_current_status(self):
        self.last_request_time = time.time()
        self.last_latency_ms = -1.0
        self.send_frame(0x09, [], sleep=0.005)
        return self.x01

    def request_extras(self):
        for ft in (0x20, 0x21, 0x22, 0x23, 0x33, 0x35, 0x36):
            self.send_frame(ft, [], sleep=0.004)

    def get_all_status(self):
        self.get_current_status()
        time.sleep(0.01)
        return {
            "position": list(self.x01),
            "torque": list(self.x02) + list(self.x03),
            "speed": list(self.x05) + list(self.x06),
            "speed_set": self.speed_set,
            "torque_set": self.torque_set,
            "normal_force": list(self.normal_force),
            "tangential_force": list(self.tangential_force),
            "tangential_force_dir": list(self.tangential_force_dir),
            "approach_inc": list(self.approach_inc),
            "temperature": list(self.x33),
            "fault": list(self.x35),
            "current": list(self.x36),
            "version": self.version,
            "serial_number": list(self.serial_number),
            "latency_ms": self.last_latency_ms,
            "rx_count": self.rx_count,
            "last_rx_time": self.last_rx_time,
            "last_frames": dict(self.last_frames),
        }

    def set_torque(self, torque=[180] * 6):
        if len(torque) != 6:
            raise ValueError("Torque list must have 6 elements.")
        torque = [int(v) for v in torque]
        self.torque_set = list(torque)
        self.send_frame(0x02, torque)               # 6-value single frame (compatibility with other firmware)
        t7 = torque + [torque[-1]]                  # 5+2 split frames (this firmware)
        self.send_frame(0x02, t7[:5])
        self.send_frame(0x03, t7[5:])

    def set_speed(self, speed=[180] * 6):
        if len(speed) != 6:
            raise ValueError("Speed list must have 6 elements.")
        speed = [int(v) for v in speed]
        self.speed_set = list(speed)
        s7 = speed + [speed[-1]]
        for _ in range(2):
            time.sleep(0.001)
            self.send_frame(0x05, speed)
            self.send_frame(0x05, s7[:5])
            self.send_frame(0x06, s7[5:])

    Cls.__init__ = __init__
    Cls.process_response = process_response
    Cls.init_can_bus = init_can_bus
    Cls.send_frame = send_frame
    Cls.bus_stats = bus_stats
    Cls.get_current_status = get_current_status
    Cls.request_extras = request_extras
    Cls.get_all_status = get_all_status
    Cls.set_torque = set_torque
    Cls.set_speed = set_speed
    Cls._openarm_patched = True
    return Cls
