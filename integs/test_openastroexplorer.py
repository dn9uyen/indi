#!/usr/bin/env python3
"""Run with python3 test_openastroexplorer.py /path/to/indi_lx200generic.

The real driver talks to an OnStepX serial peer over a pseudo-terminal.
Linux tests compile a small clock interposer with cc before starting the driver.
No telescope, indiserver, saved INDI configuration or third-party modules required.
"""

import fcntl
from datetime import datetime, timezone
import os
from pathlib import Path
import queue
import re
import select
import subprocess
import sys
import tempfile
import termios
import threading
import time
import unittest
import xml.etree.ElementTree as ET

DEVICE = "LX200 OnStep OpenAstroExplorer"
DRIVER = "indi_lx200_OnStep_OpenAstroExplorer"
BINARY = sys.argv.pop(1) if __name__ == "__main__" else DRIVER
LINUX = sys.platform.startswith("linux")
CLIENT_UTC = "2026-12-31T22:30:15"
CLIENT_EPOCH = int(datetime.fromisoformat(CLIENT_UTC).replace(tzinfo=timezone.utc).timestamp())


class OnStepX:
    def __init__(self):
        self.commands = []
        self.unknown = []
        self.overrides = {}
        self.tracking = False
        self.error = 0
        self.trusted = True
        self.pier = "T"
        self.flip = "v"
        self.paused = False
        self.auto_flip = False
        self.compensation = "rs"
        self.rate = 6
        self.ra = 0.1
        self.park = "p"
        self.slewing = 0
        self.direction = 0
        self.deadline = 0
        self.position = {1: 180000, 2: 97000}
        self.targets = {}

    def reply(self, cmd):
        self.commands.append(cmd)
        if cmd in self.overrides:
            return self.overrides[cmd]
        replies = {
            ":GVP#": "On-Step#", ":GVN#": "10.29g#", ":GVD#": "Dec  4 2026#", ":GVT#": "01:02:03#",
            ":GX89#": "0", ":GX81#": "07/17/26#", ":GX80#": "02:17:10#", ":GG#": "+07:00#",
            ":GtH#": "+37*00:00.000#", ":GgH#": "+122*00:00.000#", ":Gv#": "100.0#",
            ":%BR#": "5#", ":%BD#": "6#", ":Gh#": "-10*#", ":Go#": "90*#",
            ":GXE9#": "15#", ":GXEA#": "20#", ":GX96#": "B#", ":A?#": "900#",
            ":GXEH#": "85.000000#", ":GXEI#": "0.000000#", ":GXEJ#": "0.000000#",
            ":GX97#": "1.0#", ":GX42#": "180.000000#", ":GXE4#": "14099#", ":GXF3#": "58.745833#",
            ":GXU1#": ",,,,,,,#", ":GXU2#": "ST,,,,,,,#",
            ":GXU4#": "ST,,,,,,,#", ":GXU5#": "ST,,,,,,,#",
            ":W?#": "0#", ":GM#": "Main#", ":GN#": "Travel#",
            ":GX9A#": " 8.7#", ":GX9B#": "1002.1#", ":GX9C#": "67#", ":GX9E#": "-1.0#",
            ":GE#": "00#", ":GDH#": "+89*01:02.123#", ":CM#": "N/A#", ":hQ#": "1",
            ":F1a#": "1", ":F1u#": "0.06053#", ":F1i#": "0#", ":F1m#": "363480#",
            ":F2a#": "1", ":F2u#": "0.11241#", ":F2i#": "0#", ":F2m#": "195720#",
        }
        if cmd in replies:
            return replies[cmd]
        if cmd == ":GU#":
            if time.monotonic() > self.deadline:
                self.direction = 0
            flags = "" if self.tracking else "n"
            if self.slewing:
                self.slewing -= 1
            else:
                flags += "N"
            flags += self.park + ("g" if self.direction else "") + self.compensation
            flags += ("w" if self.paused else "") + self.flip + ("a" if self.auto_flip else "")
            flags += "E" + self.pier + "1"
            return flags + chr(ord('0') + self.rate) + chr(ord('0') + self.error) + "#"
        if cmd == ":Gu#":
            reference = 0x90 if self.trusted else 0x80
            return bytes([0x82, reference, 0x80, 0xA1, 0x80, 0x80, 0x81, 0x86, 0x80 + self.error, 35])
        if cmd in (":Tr#", ":To#", ":Tn#"):
            self.compensation = {":Tr#": "rs", ":To#": "ts", ":Tn#": ""}[cmd]
            return "1"
        if cmd in (":T1#", ":T2#"):
            if self.compensation:
                self.compensation = self.compensation[0] + ("s" if cmd == ":T1#" else "")
            return "1"
        if cmd.startswith(":SX94,"):
            self.flip = ("", "v", "u")[int(cmd[6])]
            return "1"
        if cmd.startswith(":SX95,"):
            self.auto_flip = cmd == ":SX95,1#"
            return "1"
        if cmd.startswith(":SX98,"):
            self.flip = "u" if cmd == ":SX98,1#" else ""
            return "1"
        if cmd == ":SX99,1#":
            self.paused = False
            return "1"
        if cmd == ":GRH#":
            self.ra = (self.ra + self.direction * 0.01) % 24
            seconds = round(self.ra * 3600)
            return f"{seconds // 3600:02}:{seconds // 60 % 60:02}:{seconds % 60:02}.0000#"
        if cmd in (":Te#", ":Td#"):
            self.tracking = cmd == ":Te#"
            return "1"
        if cmd in (":TQ#", ":TL#", ":TS#", ":W1#"):
            return ""
        if cmd.startswith((":SX", ":Sr", ":Sd", ":SG", ":SC", ":SL", ":St", ":Sg", ":Sv", ":SN", ":MG", ":$B")):
            return "1"
        if cmd == ":MS#":
            self.slewing = 1
            return "0"
        if re.fullmatch(r":R[0-9]#", cmd):
            self.rate = int(cmd[2])
            return ""
        if cmd in (":Mw#", ":Me#"):
            self.direction = -1 if cmd == ":Mw#" else 1
            self.deadline = time.monotonic() + 10
            return ""
        if cmd.startswith(":Q"):
            self.direction = 0
            self.slewing = 0
            return ""
        if cmd == ":hP#":
            self.park = "I"
            self.tracking = False
            return "1"
        if cmd == ":hR#":
            self.park = "p"
            return "1"
        if cmd.startswith((":F1", ":F2")):
            axis = int(cmd[2])
            if cmd[3] == "H":
                self.position[axis] = 181740 if axis == 1 else 97860
                return ""
            if cmd[3] == "s":
                self.targets[axis] = int(cmd[4:-1])
                return "1"
            if cmd[3] == "Q":
                self.targets.pop(axis, None)
                return ""
            if cmd[3] == "T":
                return "M3#" if axis in self.targets else "S3#"
            if cmd[3] == "g":
                if axis in self.targets:
                    self.position[axis] = self.targets.pop(axis)
                return f"{self.position[axis]}#"
        self.unknown.append(cmd)
        return "0"


class DriverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if LINUX:
            folder = tempfile.TemporaryDirectory()
            cls.addClassCleanup(folder.cleanup)
            cls.interposer = os.path.join(folder.name, "clock.so")
            subprocess.run(["cc", "-shared", "-fPIC", "-o", cls.interposer,
                            Path(__file__).with_name("oae_test_clock.c")], check=True)

    def setUp(self):
        self.home = tempfile.TemporaryDirectory()
        self.addCleanup(self.home.cleanup)
        self.mount = OnStepX()
        self.port, self.slave = os.openpty()
        self.addCleanup(os.close, self.port)
        self.addCleanup(os.close, self.slave)
        self.config = os.path.join(self.home.name, "driver.xml")
        self.start_driver()
        self.addCleanup(self.shutdown)

    def start_driver(self):
        self.events = queue.Queue()
        self.messages = []
        self.properties = {}
        self.finished = threading.Event()
        env = dict(os.environ, HOME=self.home.name, INDICONFIG=self.config)
        if LINUX:
            self.writes = Path(self.home.name, "writes")
            self.writes.unlink(missing_ok=True)
            self.fake_time = Path(self.home.name, "time")
            self.host_clock()
            env.update(LD_PRELOAD=self.interposer, OAE_TEST_TIME=str(self.fake_time),
                       OAE_TEST_WRITES=str(self.writes))
        self.process = subprocess.Popen([DRIVER], executable=BINARY, stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        env=env)
        self.threads = [threading.Thread(target=task, daemon=True) for task in (self.serial, self.output)]
        for thread in self.threads:
            thread.start()
        self.write('<getProperties version="1.7"/>')
        self.wait("DEVICE_PORT_SCAN")
        if LINUX and not self.writes.exists():
            self.shutdown()
            self.fail("Clock interposer did not load, refusing to send TIME_UTC")
        self.switch("DEVICE_AUTO_SEARCH", INDI_DISABLED="On")
        self.send("Text", "DEVICE_PORT", PORT=os.ttyname(self.slave))

    def shutdown(self):
        self.finished.set()
        self.process.terminate()
        self.process.wait(timeout=3)
        for thread in self.threads:
            thread.join(timeout=1)
        self.process.stdin.close()
        self.process.stdout.close()
        self.process.stderr.close()
        self.assertEqual(self.mount.unknown, [])

    def serial(self):
        buffer = b""
        while not self.finished.is_set():
            if not select.select([self.port], [], [], 0.1)[0]:
                continue
            buffer += os.read(self.port, 1024)
            while b"#" in buffer:
                command, buffer = buffer.split(b"#", 1)
                reply = self.mount.reply(command.decode() + "#")
                if reply:
                    os.write(self.port, reply if isinstance(reply, bytes) else reply.encode())

    def output(self):
        stream = ET.XMLPullParser(events=["end"])
        stream.feed("<indi>")
        pending = bytearray()
        for line in self.process.stdout:
            if line.startswith(b"<?xml"):
                continue
            # Debian 12 Python lacks XMLPullParser.flush(). Feed complete tags
            # so Expat does not wait for more output after the last vector.
            pending.extend(line)
            if not line.rstrip().endswith(b">"):
                continue
            stream.feed(bytes(pending))
            pending.clear()
            if hasattr(stream, "flush"):
                stream.flush()  # Expat may otherwise defer delivery of the last frame.
            for _, node in stream.read_events():
                if node.tag.endswith("Vector") or node.tag in ("message", "delProperty"):
                    self.events.put(node)

    def write(self, xml):
        self.process.stdin.write((xml + "\n").encode())
        self.process.stdin.flush()

    def send(self, kind, prop, **items):
        vector = ET.Element(f"new{kind}Vector", device=DEVICE, name=prop)
        for name, value in items.items():
            ET.SubElement(vector, "one" + kind, name=name).text = str(value)
        self.write(ET.tostring(vector, encoding="unicode"))

    def switch(self, prop, **items):
        self.send("Switch", prop, **items)

    def wait(self, prop, state=None, timeout=4):
        deadline = time.monotonic() + timeout
        while True:
            try:
                node = self.events.get(timeout=max(0, deadline - time.monotonic()))
            except queue.Empty:
                self.fail(f"Missing {prop} {state}, commands {self.mount.commands[-15:]}, "
                          f"messages {self.messages[-5:]}, exit {self.process.poll()}")
            if node.get("message"):
                self.messages.append(node.get("message"))
            name = node.get("name")
            if node.tag == "delProperty":
                self.properties.pop(name, None)
            elif name:
                self.properties[name] = {child.get("name"): child.text.strip() for child in node}
            if name == prop and (state is None or (node.tag.startswith("set") and node.get("state") == state)):
                return self.properties.get(prop)

    def connect(self, simulated=False):
        if simulated:
            self.switch("SIMULATION", ENABLE="On")
        self.switch("CONNECTION", CONNECT="On")
        self.wait("CONNECTION", "Ok")
        self.wait("WEATHER_PARAMETERS", "Ok")
        if not simulated:
            # We keep the PTY slave open between connects, so release the
            # exclusive bit that the OS normally clears on last close.
            fcntl.ioctl(self.slave, termios.TIOCNXCL)

    def track(self):
        self.switch("TELESCOPE_TRACK_STATE", TRACK_ON="On")
        self.wait("TELESCOPE_TRACK_STATE", "Busy")

    def refresh(self):
        self.switch("OAE_REFRESH", REFRESH="On")
        self.wait("OAE_REFRESH", "Ok")

    def test_readiness_and_rejections(self):
        self.mount.overrides[":GX89#"] = "1"
        self.mount.trusted = False
        self.connect()
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["READINESS"], "Set date and time")
        self.mount.overrides.clear()
        self.refresh()
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["REFERENCE"], "Untrusted")
        self.mount.overrides[":Gu#"] = "short#"
        self.refresh()
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["REFERENCE"], "Unknown")
        self.mount.trusted = True
        self.mount.overrides.clear()
        self.mount.error = 15
        self.refresh()
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["NV"], "Initialization error")
        self.mount.error = 0
        self.mount.overrides.update({":GXEH#": "82.5#", ":GXEI#": "1.25#", ":MS#": "7"})
        self.refresh()
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["READINESS"], "Ready for target checks")
        self.assertEqual(self.properties["OAE_MOUNT_SETTINGS"],
                         {"POLE": "82.5 deg", "RA": "1.25 deg", "DEC": "Off", "SPEED": "1 deg/s"})
        self.switch("ON_COORD_SET", TRACK="On")
        self.send("Number", "EQUATORIAL_EOD_COORD", RA=6.4, DEC=78)
        self.wait("EQUATORIAL_EOD_COORD", "Alert")
        self.assertEqual(self.properties["OAE_LAST_REJECTION"], {"COMMAND": "GoTo", "REASON": "Motor fault"})
        self.mount.overrides[":CM#"] = "E6#"
        self.switch("ON_COORD_SET", SYNC="On")
        self.send("Number", "EQUATORIAL_EOD_COORD", RA=6.4, DEC=83)
        self.wait("EQUATORIAL_EOD_COORD", "Alert")
        self.assertIn("82.500", self.properties["OAE_LAST_REJECTION"]["REASON"])

    def test_driver_flags(self):
        self.mount.overrides.update({":GXU1#": ",OA,OB,,,,,#", ":GXU2#": "ST,OA,,,,,,#",
                                     ":GXU4#": ",,,GA,GB,OT,PW,GF#", ":GXU5#": "0"})
        self.connect()
        self.assertEqual(self.properties["OAE_MOTOR_HEALTH"],
                         {"RA": "Alert", "DEC": "Ok", "ALTITUDE": "Alert", "AZIMUTH": "Idle"})
        details = self.properties["OAE_MOTOR_STATUS"]
        self.assertIn("unconfirmed", details["DEC"])
        self.assertEqual(details["RA"], "Open A, Open B")
        self.assertIn("Short A, Short B, Overtemperature, Temperature warning, Driver fault", details["ALTITUDE"])
        self.assertIn("unavailable", details["AZIMUTH"])
        self.mount.overrides[":GXU5#"] = "ST,garbage#"
        self.mount.overrides[":GXU1#"] = "ST,OA,OB,GA,GB,OT,PW,GF#"
        self.refresh()
        self.assertEqual(self.properties["OAE_MOTOR_STATUS"]["AZIMUTH"], "Invalid status")
        self.assertIn("UART", self.properties["OAE_MOTOR_STATUS"]["RA"])
        self.mount.overrides.clear()
        self.refresh()
        self.assertEqual(set(self.properties["OAE_MOTOR_HEALTH"].values()), {"Ok"})
        self.assertEqual(self.properties["OAE_MOTOR_STATUS"]["AZIMUTH"], "Standstill")
        self.mount.overrides[":GU#"] = "bad#"
        self.switch("OAE_REFRESH", REFRESH="On")
        self.wait("OAE_REFRESH", "Alert")
        self.assertEqual(set(self.properties["OAE_MOTOR_HEALTH"].values()), {"Alert"})
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["LINK"], "Status unavailable")
        self.mount.overrides.clear()
        self.refresh()
        self.assertEqual(set(self.properties["OAE_MOTOR_HEALTH"].values()), {"Ok"})

    def test_optional_timeout_and_recovery(self):
        self.mount.overrides[":GXU1#"] = ""
        self.connect()
        self.assertEqual(self.properties["OAE_MOTOR_STATUS"]["RA"], "No reply")
        self.assertNotIn(":GXU2#", self.mount.commands)
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["LINK"], "Responding")
        self.mount.overrides.clear()
        self.refresh()
        self.assertEqual(set(self.properties["OAE_MOTOR_HEALTH"].values()), {"Ok"})

    def test_previous_firmware(self):
        self.mount.overrides.update({":GVN#": "10.28q#", ":GXU4#": "0", ":GXU5#": "0"})
        self.mount.flip = ""
        self.connect()
        self.assertNotIn(":GXEH#", self.mount.commands)
        self.assertEqual(self.properties["OAE_MOUNT_HEALTH"]["REFERENCE"], "Trusted")
        self.assertEqual(self.properties["OAE_FLIP_MODE"]["VISIT"], "On")
        self.switch("OAE_FLIP_MODE", DIRECT="On")
        self.wait("OAE_FLIP_MODE", "Alert")
        self.assertNotIn(":SX94,0#", self.mount.commands)
        self.switch("OAE_FLIP_MODE", PAUSE="On")
        self.wait("OAE_FLIP_MODE", "Ok")
        self.assertIn(":SX98,1#", self.mount.commands)

    def test_refraction(self):
        self.connect()
        inputs = self.properties["OAE_REFRACTION"]
        self.assertEqual(inputs["MODE"], "Refraction (RA)")
        self.assertIn("1002.1 hPa", inputs["PRESSURE"])
        timestamp = float(self.properties["WEATHER_PARAMETERS"]["OAE_SAMPLE_TIME"])
        self.assertLess(abs(time.time() - timestamp), 10)
        self.switch("Compensation", **{"3": "On"})
        self.wait("Compensation", "Ok")
        self.switch("Multi-Axis", **{"2": "On"})
        self.wait("Multi-Axis", "Ok")
        self.assertNotIn(":T2#", self.mount.commands)
        self.switch("Compensation", **{"2": "On"})
        self.wait("Compensation", "Ok")
        self.assertEqual(self.mount.commands[-2:], [":Tr#", ":T2#"])
        self.refresh()
        self.assertEqual(self.properties["OAE_REFRACTION"]["MODE"], "Refraction (RA and Dec)")
        self.switch("Compensation", **{"1": "On"})
        self.wait("Compensation", "Ok")
        self.assertEqual(self.mount.compensation, "t")
        self.switch("Multi-Axis", **{"1": "On"})
        self.wait("Multi-Axis", "Ok")
        self.assertEqual(self.mount.compensation, "ts")
        self.mount.overrides[":GX9B#"] = "nan#"
        self.switch("WEATHER_REFRESH", REFRESH="On")
        self.wait("WEATHER_PARAMETERS", "Alert")
        self.assertEqual(timestamp, float(self.properties["WEATHER_PARAMETERS"]["OAE_SAMPLE_TIME"]))
        self.assertEqual(self.properties["OAE_REFRACTION"]["PRESSURE"], "1010 hPa (fallback)")
        self.assertIn("BME280", self.properties["OAE_REFRACTION"]["TEMPERATURE"])
        self.mount.overrides.update({":GX9A#": "nan#", ":GX9B#": "bad#"})
        self.switch("WEATHER_REFRESH", REFRESH="On")
        self.wait("WEATHER_PARAMETERS", "Alert")
        self.assertEqual(self.properties["OAE_REFRACTION"]["TEMPERATURE"], "10 C (fallback)")
        self.assertEqual(self.properties["OAE_REFRACTION"]["PRESSURE"], "Unavailable")
        self.mount.overrides.clear()
        self.switch("WEATHER_REFRESH", REFRESH="On")
        self.wait("WEATHER_PARAMETERS", "Ok")
        self.assertEqual(self.properties["OAE_REFRACTION"]["PRESSURE"], inputs["PRESSURE"])

    def test_dual_axis_failure_recovers_controller_state(self):
        self.connect()
        self.switch("Multi-Axis", **{"2": "On"})
        self.wait("Multi-Axis", "Ok")
        self.mount.overrides[":T2#"] = "0"
        self.switch("Compensation", **{"1": "On"})
        self.wait("Compensation", "Alert")
        self.refresh()
        self.assertEqual(self.properties["Multi-Axis"]["1"], "On")
        self.assertEqual(self.properties["Compensation"]["1"], "On")
        self.assertEqual(self.properties["OAE_REFRACTION"]["MODE"], "Model + refraction (RA)")

    def test_meridian_flip(self):
        self.mount.pier = "W"
        self.connect()
        self.assertEqual(self.properties["OAE_FLIP_MODE"]["VISIT"], "On")
        self.assertFalse(any(cmd.startswith(":SX95,") for cmd in self.mount.commands))
        self.track()
        self.refresh()
        self.assertEqual(self.properties["OAE_FLIP_STATUS"]["REMAINING"], "00:20:00")
        self.mount.overrides[":GXEA#"] = "10#"
        self.refresh()
        self.assertEqual(self.properties["OAE_FLIP_STATUS"]["REMAINING"], "00:10:00")
        self.mount.overrides[":GX42#"] = "bad#"
        self.refresh()
        self.assertEqual(self.properties["OAE_FLIP_STATUS"]["STATE"], "Axis data unavailable")
        self.mount.overrides[":GX42#"] = "185.2#"
        self.refresh()
        self.assertEqual(self.properties["OAE_FLIP_STATUS"]["REMAINING"], "At or past limit")
        self.mount.pier = "T"
        self.mount.overrides[":GX42#"] = "1#"
        self.refresh()
        self.assertEqual(self.properties["OAE_FLIP_STATUS"]["REMAINING"], "Moving away")
        self.mount.overrides[":GXF3#"] = "-58.745833#"
        self.refresh()
        self.assertEqual(self.properties["OAE_FLIP_STATUS"]["REMAINING"], "00:19:00")
        self.switch("OAE_FLIP_RESUME", RESUME="On")
        self.wait("OAE_FLIP_RESUME", "Alert")
        self.assertNotIn(":SX99,1#", self.mount.commands)
        for index, mode in enumerate(("DIRECT", "VISIT", "PAUSE")):
            self.switch("OAE_FLIP_MODE", **{mode: "On"})
            self.wait("OAE_FLIP_MODE", "Ok")
            self.assertIn(f":SX94,{index}#", self.mount.commands)
        self.switch("AutoFlip", **{"2": "On"})
        self.wait("AutoFlip", "Ok")
        self.assertTrue(self.mount.auto_flip)
        self.mount.paused = True
        self.refresh()
        self.assertEqual(self.properties["OAE_FLIP_STATUS"]["STATE"], "Paused at home")
        self.switch("OAE_FLIP_RESUME", RESUME="On")
        self.assertEqual(self.wait("OAE_FLIP_RESUME", "Ok")["RESUME"], "Off")
        self.assertEqual(self.mount.commands.count(":SX99,1#"), 1)
        self.assertFalse(self.mount.paused)

    def test_ekos_rotations(self):
        self.connect()
        self.assertEqual(len(self.properties["TELESCOPE_SLEW_RATE"]), 10)
        self.assertFalse(any("FOCUS" in prop or "ROTATOR" in prop for prop in self.properties))
        self.assertEqual(float(self.properties["GEOGRAPHIC_COORD"]["LONG"]), 238)
        self.assertEqual(float(self.properties["TIME_UTC"]["OFFSET"]), -7)
        self.assertEqual(float(self.properties["WEATHER_PARAMETERS"]["WEATHER_TEMPERATURE"]), 8.7)
        self.track()
        # Two successive rotations in one direction, as in the assistant,
        # followed by a shorter check of the opposite direction.
        for index, direction, sign, angle in [(9, "WEST", -1, 10), (9, "WEST", -1, 10), (8, "EAST", 1, 1)]:
            self.switch("TELESCOPE_SLEW_RATE", **{str(index): "On"})
            self.wait("TELESCOPE_SLEW_RATE", "Ok")
            self.assertEqual(self.mount.rate, index)
            self.switch("TELESCOPE_MOTION_WE", **{"MOTION_" + direction: "On"})
            self.wait("TELESCOPE_MOTION_WE", "Busy")
            start = time.monotonic()
            prev = origin = float(self.wait("EQUATORIAL_EOD_COORD", "Ok")["RA"])
            samples = 0
            # Ekos stops at 90% of the requested displacement. Check RA wrap
            # and require each westward leg to outlast GUIDE_TIME_LIMIT.
            while abs((prev - origin + 12) % 24 - 12) * 15 < 0.90 * angle:
                self.assertLess(time.monotonic() - start, 20)
                ra = float(self.wait("EQUATORIAL_EOD_COORD", "Ok", timeout=1)["RA"])
                self.assertGreater(((ra - prev + 12) % 24 - 12) * sign, 0)
                samples += 1
                prev = ra
            self.assertGreaterEqual(samples, 3)
            begin = len(self.mount.commands) - 1 - self.mount.commands[::-1].index(":Mw#" if sign < 0 else ":Me#")
            self.assertFalse(any(cmd.startswith((":GXU", ":Gu#", ":GX42#")) for cmd in self.mount.commands[begin:]))
            if sign < 0:
                self.assertGreater(time.monotonic() - start, 10)
            self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="Off", MOTION_EAST="Off")
            self.wait("TELESCOPE_MOTION_WE", "Idle")
            self.assertEqual(self.mount.direction, 0)
            self.assertIn(":Q" + direction[0].lower() + "#", self.mount.commands)
        self.assertGreaterEqual(self.mount.commands.count(":Mw#"), 6)
        self.assertTrue(self.mount.tracking)

    def test_polar_controls(self):
        self.connect()
        self.send("Number", "OAE_ALTITUDE_JOG", ALTITUDE_OFFSET=-0.01)
        self.wait("OAE_ALTITUDE_JOG", "Ok")
        self.assertNotIn(":F1s", "".join(self.mount.commands))
        self.switch("OAE_ALTITUDE_JOG_COMMAND", JOG="On")
        busy = self.wait("OAE_ALTITUDE_JOG_COMMAND", "Busy")
        self.assertEqual(set(busy.values()), {"Off"})
        self.wait("OAE_ALTITUDE_JOG_COMMAND", "Ok")
        self.assertEqual(self.mount.position[1], 180000 - round(36 / 0.06053))
        self.switch("OAE_POLAR_REVERSE", AZIMUTH="On")
        self.wait("OAE_POLAR_REVERSE", "Ok")
        self.send("Number", "OAE_POLAR_STEP", ARCSECONDS=5)
        self.wait("OAE_POLAR_STEP", "Ok")
        self.switch("OAE_AZIMUTH_JOG_COMMAND", PLUS="On")
        self.wait("OAE_AZIMUTH_JOG_COMMAND", "Ok")
        self.assertEqual(self.mount.position[2], 97000 - round(5 / 0.11241))
        config = ET.parse(self.config)
        self.assertEqual(config.find(".//oneSwitch[@name='AZIMUTH']").text.strip(), "On")
        self.assertEqual(float(config.find(".//oneNumber[@name='ARCSECONDS']").text), 5)
        self.assertIsNone(config.find(".//oneSwitch[@name='JOG']"))
        self.mount.position[2] = 1
        self.switch("OAE_AZIMUTH_JOG_COMMAND", PLUS="On")
        self.wait("OAE_AZIMUTH_JOG_COMMAND", "Alert")
        self.assertEqual(sum(c.startswith(":F2s") for c in self.mount.commands), 1)
        self.switch("OAE_ALTITUDE_JOG_COMMAND", PLUS="On")
        self.wait("OAE_ALTITUDE_JOG_COMMAND", "Busy")
        self.switch("OAE_POLAR_STOP", STOP="On")
        self.wait("OAE_POLAR_STOP", "Ok")
        self.assertIn(":F1Q#", self.mount.commands)
        self.assertIn(":F2Q#", self.mount.commands)
        self.switch("OAE_POLAR_CENTER", AZIMUTH="On")
        self.wait("OAE_POLAR_CENTER", "Ok")
        travel = self.properties["OAE_AZIMUTH_TRAVEL"]
        self.assertEqual(float(travel["MINUS"]), float(travel["PLUS"]))
        self.assertIn(":F2H#", self.mount.commands)

    def test_bad_calibration_and_reconnect(self):
        self.mount.overrides[":F1u#"] = "nan#"
        self.connect()
        self.switch("OAE_ALTITUDE_JOG_COMMAND", PLUS="On")
        self.wait("OAE_ALTITUDE_JOG_COMMAND", "Alert")
        self.assertFalse(any(cmd.startswith(":F1s") for cmd in self.mount.commands))
        self.switch("OAE_AZIMUTH_JOG_COMMAND", PLUS="On")
        self.wait("OAE_AZIMUTH_JOG_COMMAND", "Ok")
        self.switch("CONNECTION", DISCONNECT="On")
        self.wait("OAE_POLAR_REVERSE")
        self.assertNotIn("OAE_ALTITUDE_JOG", self.properties)
        self.mount.overrides.clear()
        self.connect()
        self.switch("OAE_ALTITUDE_JOG_COMMAND", PLUS="On")
        self.wait("OAE_ALTITUDE_JOG_COMMAND", "Ok")
        self.assertGreater(self.mount.position[1], 180000)

    def test_polar_preferences_survive_restart(self):
        self.connect()
        self.switch("OAE_POLAR_REVERSE", ALTITUDE="On", AZIMUTH="Off")
        self.wait("OAE_POLAR_REVERSE", "Ok")
        self.send("Number", "OAE_POLAR_STEP", ARCSECONDS=12)
        self.wait("OAE_POLAR_STEP", "Ok")
        self.switch("CONNECTION", DISCONNECT="On")
        self.wait("CONNECTION", "Idle")
        self.shutdown()
        self.start_driver()
        self.connect()
        self.assertEqual(self.properties["OAE_POLAR_REVERSE"], {"ALTITUDE": "On", "AZIMUTH": "Off"})
        self.assertEqual(float(self.properties["OAE_POLAR_STEP"]["ARCSECONDS"]), 12)
        self.assertFalse(any(cmd.startswith((":F1s", ":F2s")) for cmd in self.mount.commands))
        self.switch("OAE_ALTITUDE_JOG_COMMAND", PLUS="On")
        self.wait("OAE_ALTITUDE_JOG_COMMAND", "Ok")
        self.assertEqual(self.mount.position[1], 180000 - round(12 / 0.06053))

    def test_mount_operations(self):
        self.connect()
        self.track()
        self.send("Number", "TELESCOPE_TIMED_GUIDE_NS", TIMED_GUIDE_N=80)
        self.wait("TELESCOPE_TIMED_GUIDE_NS", "Busy")
        self.wait("TELESCOPE_TIMED_GUIDE_NS", "Idle")
        self.assertIn(":MGn80#", self.mount.commands)
        self.switch("ON_COORD_SET", SYNC="On")
        self.send("Number", "EQUATORIAL_EOD_COORD", RA=23.5, DEC=-0.25)
        self.wait("EQUATORIAL_EOD_COORD", "Ok")
        self.assertIn(":Sd-00*15:00.000#", self.mount.commands)
        self.switch("ON_COORD_SET", TRACK="On")
        self.send("Number", "EQUATORIAL_EOD_COORD", RA=0.1, DEC=89)
        self.wait("EQUATORIAL_EOD_COORD", "Busy")
        self.wait("EQUATORIAL_EOD_COORD", "Ok")
        self.switch("TELESCOPE_PARK", PARK="On")
        self.wait("TELESCOPE_PARK", "Busy")
        self.mount.park = "P"
        self.wait("TELESCOPE_PARK", "Ok")
        self.switch("TELESCOPE_PARK", UNPARK="On")
        self.wait("TELESCOPE_PARK", "Ok")
        self.assertIn(":hR#", self.mount.commands)

    def test_weather_error_slew_only(self):
        self.connect()
        self.track()
        self.mount.error = 13
        status = self.wait("OnStep Status", "Alert")
        self.assertEqual(status["Error"], "Weather initialization")
        self.switch("ON_COORD_SET", SLEW="On")
        self.send("Number", "EQUATORIAL_EOD_COORD", RA=6.4, DEC=78)
        self.wait("EQUATORIAL_EOD_COORD", "Busy")
        self.wait("EQUATORIAL_EOD_COORD", "Idle")
        self.assertIn(":Td#", self.mount.commands)
        self.assertFalse(self.mount.tracking)

    def test_sync_pole_limit(self):
        self.connect()
        self.mount.overrides[":CM#"] = "E6#"
        self.switch("ON_COORD_SET", SYNC="On")
        self.send("Number", "EQUATORIAL_EOD_COORD", RA=6.4, DEC=89)
        self.wait("EQUATORIAL_EOD_COORD", "Alert")
        self.assertTrue(any("Sync pole limit" in m for m in self.messages), self.messages[-5:])

    def host_clock(self, delta=40, synced=False, denied=False):
        self.fake_time.write_text(f"{CLIENT_EPOCH - delta} {int(synced)} {int(denied)}")

    def client_time(self, utc=CLIENT_UTC, offset="5.75", mount="Ok", host="Ok"):
        self.send("Text", "TIME_UTC", UTC=utc, OFFSET=offset)
        self.wait("TIME_UTC", mount)
        return self.wait("OAE_CLOCK_STATUS", host)["RESULT"]

    @unittest.skipUnless(LINUX, "Linux clock")
    def test_clock_once_and_reconnect(self):
        self.connect()
        self.assertEqual(self.properties["OAE_CLOCK_MODE"]["ONCE"], "On")
        self.assertEqual(float(self.properties["OAE_CLOCK_THRESHOLD"]["SECONDS"]), 2)
        self.assertEqual(self.writes.read_text(), "")
        self.assertEqual(self.client_time(utc=CLIENT_UTC + ".125Z"), "Synchronized")
        self.assertAlmostEqual(float(self.writes.read_text()), CLIENT_EPOCH + .125, delta=1)
        self.assertAlmostEqual(float(self.properties["OAE_CLOCK_OFFSET"]["SECONDS"]), 40.125, delta=1)
        self.assertTrue(self.properties["OAE_CLOCK_STATUS"]["LAST_SYNC"].endswith("Z"))
        self.assertIn("Already checked", self.client_time())
        self.assertEqual(len(self.writes.read_text().splitlines()), 1)
        self.switch("CONNECTION", DISCONNECT="On")
        self.wait("CONNECTION", "Idle")
        self.connect()
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Alert")
        self.assertIn("fresh", self.properties["OAE_CLOCK_STATUS"]["RESULT"])
        self.host_clock(delta=-180)
        self.assertEqual(self.client_time(), "Synchronized")
        self.assertEqual(len(self.writes.read_text().splitlines()), 2)

    @unittest.skipUnless(LINUX, "Linux clock")
    def test_clock_safeguards(self):
        self.connect()
        self.host_clock(synced=True)
        self.assertIn("already synchronized", self.client_time())
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Ok")
        self.host_clock(denied=True)
        self.assertIn("CAP_SYS_TIME", self.client_time(host="Alert"))
        self.host_clock(delta=1)
        self.assertEqual(self.client_time(), "Within tolerance")
        self.host_clock()
        self.assertIn("Already checked", self.client_time())
        self.switch("OAE_CLOCK_MODE", ALWAYS="On")
        self.wait("OAE_CLOCK_MODE", "Ok")
        self.host_clock(delta=400 * 86400)
        self.assertIn("one year", self.client_time(host="Alert"))
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Alert")
        self.host_clock(delta=150 * 86400)
        self.assertIn("Sync now", self.client_time(host="Alert"))
        self.assertEqual(self.writes.read_text(), "")
        time.sleep(.25)
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Ok")
        self.assertGreaterEqual(float(self.writes.read_text()), CLIENT_EPOCH + .25)
        self.host_clock()
        self.assertEqual(self.client_time(), "Synchronized")
        self.assertEqual(len(self.writes.read_text().splitlines()), 2)

    @unittest.skipUnless(LINUX, "Linux clock")
    def test_clock_busy_and_invalid_time(self):
        self.connect()
        self.write('<setNumberVector device="GPhoto CCD" name="CCD_EXPOSURE" state="Busy"/>')
        self.assertIn("busy", self.client_time(host="Alert"))
        self.send("Text", "OAE_CLOCK_CAMERAS", GUIDE="Guide")
        self.wait("OAE_CLOCK_CAMERAS", "Ok")
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Alert")
        self.write('<setSwitchVector device="Guide" name="CCD_VIDEO_STREAM" state="Busy"/>')
        self.write('<setNumberVector device="GPhoto CCD" name="CCD_EXPOSURE" state="Ok"/>')
        self.assertIn("busy", self.client_time(host="Alert"))
        self.write('<setSwitchVector device="Guide" name="CCD_VIDEO_STREAM" state="Idle"/>')
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="On")
        self.wait("TELESCOPE_MOTION_WE", "Busy")
        self.assertIn("busy", self.client_time(host="Alert"))
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="Off")
        self.wait("TELESCOPE_MOTION_WE", "Idle")
        for utc, offset in [("2026-02-29T13:40:16", "0"), (CLIENT_UTC + "+03:00", "0"),
                            (CLIENT_UTC, "NaN"), (CLIENT_UTC, "5:30")]:
            self.assertIn("Invalid", self.client_time(utc, offset, "Alert", "Alert"))
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Alert")
        self.mount.overrides[":SG-05:45#"] = "0"
        self.assertIn("rejected", self.client_time(mount="Alert", host="Alert"))
        self.assertEqual(self.writes.read_text(), "")
        self.mount.overrides.clear()
        self.assertEqual(self.client_time(), "Synchronized")

    @unittest.skipUnless(LINUX, "Linux clock")
    def test_clock_source_and_threshold(self):
        self.connect()
        self.send("Number", "OAE_CLOCK_THRESHOLD", SECONDS=60)
        self.wait("OAE_CLOCK_THRESHOLD", "Ok")
        self.send("Number", "OAE_CLOCK_THRESHOLD", SECONDS=-1)
        self.wait("OAE_CLOCK_THRESHOLD", "Alert")
        self.assertEqual(float(self.properties["OAE_CLOCK_THRESHOLD"]["SECONDS"]), 60)
        self.refresh()
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Alert")
        self.assertIn("fresh", self.properties["OAE_CLOCK_STATUS"]["RESULT"])
        self.assertEqual(self.client_time(), "Within tolerance")
        self.send("Text", "TIME_UTC", UTC=CLIENT_UTC)
        self.wait("TIME_UTC", "Alert")
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Alert")
        self.assertEqual(self.writes.read_text(), "")

    @unittest.skipUnless(LINUX, "Linux clock")
    def test_clock_preferences(self):
        self.connect()
        self.switch("OAE_CLOCK_MODE", OFF="On")
        self.wait("OAE_CLOCK_MODE", "Ok")
        self.send("Number", "OAE_CLOCK_THRESHOLD", SECONDS=12)
        self.wait("OAE_CLOCK_THRESHOLD", "Ok")
        self.send("Text", "OAE_CLOCK_CAMERAS", MAIN="Primary")
        self.wait("OAE_CLOCK_CAMERAS", "Ok")
        self.switch("CONNECTION", DISCONNECT="On")
        self.wait("CONNECTION", "Idle")
        self.shutdown()
        self.start_driver()
        self.connect()
        self.assertEqual(self.properties["OAE_CLOCK_MODE"]["OFF"], "On")
        self.assertEqual(float(self.properties["OAE_CLOCK_THRESHOLD"]["SECONDS"]), 12)
        self.assertEqual(self.properties["OAE_CLOCK_CAMERAS"]["MAIN"], "Primary")
        self.assertEqual(self.client_time(host="Idle"), "Disabled")
        self.switch("OAE_CLOCK_SYNC", SYNC="On")
        self.wait("OAE_CLOCK_SYNC", "Alert")
        self.assertEqual(self.writes.read_text(), "")

    def test_site_and_time(self):
        self.connect()
        self.switch("Sites", **{"Site 2": "On"})
        self.wait("Sites", "Ok")
        self.assertEqual(self.properties["Site Name"]["Name"], "Travel")
        self.send("Text", "Site Name", Name="Camp")
        self.wait("Site Name", "Ok")
        self.assertIn(":SNCamp#", self.mount.commands)
        self.send("Number", "GEOGRAPHIC_COORD", LAT=-0.5, LONG=12.25, ELEV=123)
        self.wait("GEOGRAPHIC_COORD", "Ok")
        self.assertIn(":St-00*30:00.000#", self.mount.commands)
        self.assertIn(":Sg-012*15:00.000#", self.mount.commands)
        self.send("Text", "TIME_UTC", UTC="2026-12-31T22:30:15", OFFSET="5.75")
        self.wait("TIME_UTC", "Ok")
        self.assertIn(":SG-05:45#", self.mount.commands)
        self.assertIn(":SC01/01/27#", self.mount.commands)
        self.assertIn(":SL04:15:15#", self.mount.commands)

    def test_invalid_motion_and_recovery(self):
        self.connect()
        self.send("Number", "OAE_ALTITUDE_JOG", ALTITUDE_OFFSET=4)
        self.wait("OAE_ALTITUDE_JOG", "Alert")
        self.switch("OAE_ALTITUDE_JOG_COMMAND", JOG="On")
        self.wait("OAE_ALTITUDE_JOG_COMMAND", "Alert")
        self.assertFalse(any(cmd.startswith(":F1s") for cmd in self.mount.commands))
        self.mount.overrides[":Te#"] = "0"
        self.switch("TELESCOPE_TRACK_STATE", TRACK_ON="On")
        rejected = self.wait("TELESCOPE_TRACK_STATE", "Alert")
        self.assertEqual(rejected["TRACK_OFF"], "On")
        self.mount.overrides.clear()
        self.track()
        self.switch("TELESCOPE_MOTION_WE", MOTION_EAST="On")
        self.wait("TELESCOPE_MOTION_WE", "Busy")
        self.mount.overrides[":GRH#"] = "not-a-coordinate#"
        self.wait("TELESCOPE_MOTION_WE", "Alert")
        self.wait("EQUATORIAL_EOD_COORD", "Alert")
        self.mount.overrides.clear()
        self.wait("EQUATORIAL_EOD_COORD", "Ok")
        self.assertEqual(self.mount.direction, 0)
        self.assertEqual(self.mount.commands.count(":Me#"), 1)

    def test_missing_initial_status_and_custom_rate(self):
        self.mount.overrides[":GU#"] = "bad#"
        self.connect()
        self.switch("TELESCOPE_PARK", PARK="On")
        self.wait("TELESCOPE_PARK", "Alert")
        self.assertNotIn(":hP#", self.mount.commands)
        self.mount.rate = 10
        self.mount.overrides.clear()
        self.wait("TELESCOPE_SLEW_RATE", "Idle")
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="On")
        self.wait("TELESCOPE_MOTION_WE", "Busy")
        self.assertEqual(self.mount.rate, 6)
        self.assertLess(self.mount.commands.index(":R6#"), self.mount.commands.index(":Mw#"))
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="Off")
        self.wait("TELESCOPE_MOTION_WE", "Idle")

    def test_rejection_and_abort(self):
        self.connect()
        self.mount.overrides[":GE#"] = "17#"
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="On")
        self.wait("TELESCOPE_MOTION_WE", "Alert")
        self.assertEqual(self.mount.direction, 0)
        self.mount.overrides.clear()
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="On")
        self.wait("TELESCOPE_MOTION_WE", "Busy")
        self.switch("TELESCOPE_ABORT_MOTION", ABORT="On")
        self.wait("TELESCOPE_ABORT_MOTION", "Ok")
        self.assertEqual(self.mount.direction, 0)
        self.assertIn(":Q#", self.mount.commands)

    def test_stopped_motion_is_not_restarted(self):
        self.connect()
        self.track()
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="On")
        self.wait("TELESCOPE_MOTION_WE", "Busy")
        self.mount.direction = 0
        self.wait("TELESCOPE_MOTION_WE", "Alert")
        self.assertEqual(self.mount.commands.count(":Mw#"), 1)
        self.switch("TELESCOPE_MOTION_WE", MOTION_EAST="On")
        self.wait("TELESCOPE_MOTION_WE", "Busy")
        self.switch("CONNECTION", DISCONNECT="On")
        self.wait("CONNECTION", "Idle")
        self.assertEqual(self.mount.direction, 0)

    def test_simulation(self):
        self.connect(simulated=True)
        if LINUX:
            self.assertEqual(self.client_time(host="Idle"), "Simulation")
            self.assertEqual(self.writes.read_text(), "")
        self.track()
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="On")
        self.wait("TELESCOPE_MOTION_WE", "Busy")
        ra = float(self.wait("EQUATORIAL_EOD_COORD", "Ok")["RA"])
        after = float(self.wait("EQUATORIAL_EOD_COORD", "Ok")["RA"])
        self.assertLess((after - ra + 12) % 24 - 12, 0)
        self.switch("TELESCOPE_MOTION_WE", MOTION_WEST="Off")
        self.wait("TELESCOPE_MOTION_WE", "Idle")
        self.switch("OAE_ALTITUDE_JOG_COMMAND", PLUS="On")
        self.wait("OAE_ALTITUDE_JOG_COMMAND", "Ok")
        self.assertFalse(self.mount.commands)


if __name__ == "__main__":
    unittest.main()
