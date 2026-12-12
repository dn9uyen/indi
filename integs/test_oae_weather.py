"""Ekos weather hook tests without a D-Bus session or real camera."""

import json
import runpy
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

hook = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts/oae-capture-weather.py"))


class WeatherTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.image = Path(directory.name) / "Light 01.fits"
        self.image.write_bytes(b"unchanged")
        self.event = {"script_type": "POST_CAPTURE", "fits": {
            "filename": str(self.image), "headers": {"EXPTIME": 45, "DATE-OBS": "2026-12-12T06:00:00"}}}
        self.api = Mock()
        self.api.getPropertyState.return_value = "Ok"

    def run_hook(self, numbers):
        self.api.getNumber.side_effect = numbers
        dbus = Mock()
        dbus.Interface.return_value = self.api
        with patch.dict("sys.modules", dbus=dbus):
            hook["capture"](self.event)
        self.assertEqual(self.image.read_bytes(), b"unchanged")
        result = json.loads(self.image.with_suffix(".fits.weather.json").read_text())
        self.assertEqual(result["image"], self.image.name)
        self.assertEqual(result["exposure_s"], 45)
        return result["weather"]

    def test_update_during_read(self):
        now = int(time.time())
        weather = self.run_hook([now - 1, 1, 2, 3, 4, now, now, 8.7, 67, 1002.1, -1, now])
        self.assertEqual(weather["status"], "ok")
        self.assertEqual(weather["temperature_c"], 8.7)
        self.assertEqual(weather["dew_point_c"], -1)

    def test_stale(self):
        old = int(time.time()) - 300
        self.assertEqual(self.run_hook([old, 8, 64, 1000, -2, old])["status"], "stale")

    def test_failed_sensor(self):
        now = int(time.time())
        self.api.getPropertyState.return_value = "Alert"
        weather = self.run_hook([now, 8, 64, 1000, -2, now])
        self.assertEqual(weather["status"], "unavailable")
        self.assertNotIn("temperature_c", weather)

    def test_missing_driver_timestamp(self):
        self.assertEqual(self.run_hook([float("nan")])["status"], "unavailable")


if __name__ == "__main__":
    unittest.main()
