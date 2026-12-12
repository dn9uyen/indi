#!/usr/bin/env python3
"""Ekos post-capture hook. Save one BME280 sample beside each local image."""

import json
import math
import os
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

DEVICE = "LX200 OnStep OpenAstroExplorer"
GROUP = "WEATHER_PARAMETERS"
FIELDS = {
    "temperature_c": "WEATHER_TEMPERATURE",
    "relative_humidity_pct": "WEATHER_HUMIDITY",
    "pressure_hpa": "WEATHER_BAROMETER",
    "dew_point_c": "WEATHER_DEWPOINT",
}


def utc(seconds):
    return datetime.fromtimestamp(seconds, timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def read_weather(api, device):
    def number(name):
        return float(api.getNumber(device, GROUP, name, timeout=2))

    # Each D-Bus read returns one element. Retry if a new vector arrived mid-read.
    for _ in range(2):
        stamp = number("OAE_SAMPLE_TIME")
        if not math.isfinite(stamp) or stamp <= 0:
            raise ValueError("No timestamped weather sample from the mount")
        values = {key: number(name) for key, name in FIELDS.items()}
        if stamp != number("OAE_SAMPLE_TIME"):
            continue
        state = str(api.getPropertyState(device, GROUP, timeout=2))
        if state != "Ok":
            raise ValueError(f"Weather state is {state}")
        if not all(map(math.isfinite, values.values())) or values["pressure_hpa"] <= 0 or not (
                0 <= values["relative_humidity_pct"] <= 100):
            raise ValueError("Invalid weather reading")
        age = time.time() - stamp
        if age < -5:
            raise ValueError("Mount driver clock is ahead of KStars")
        return {"status": "stale" if age > 120 else "ok", "sample_utc": utc(stamp),
                "age_at_capture_end_s": round(age, 1), **values}
    raise ValueError("Weather changed during both reads")


def capture(event):
    if event.get("script_type") != "POST_CAPTURE":
        raise ValueError("Select this script under Ekos Post-Capture")
    fits = event["fits"]
    image = Path(fits["filename"])
    if not image.is_absolute() or not image.is_file():
        raise ValueError(f"No local capture at {image}")
    headers = fits.get("headers", {})
    job = event.get("job", {})
    device = os.environ.get("OAE_MOUNT", DEVICE)
    record = {"image": image.name, "exposure_start_utc": headers.get("DATE-OBS"),
              "exposure_s": headers.get("EXPTIME", job.get("exposure")),
              "filter": headers.get("FILTER", job.get("filter")), "mount": device,
              "recorded_utc": utc(time.time())}
    try:
        import dbus
        bus = dbus.SessionBus()
        obj = bus.get_object("org.kde.kstars", "/KStars/INDI", introspect=False)
        api = dbus.Interface(obj, "org.kde.kstars.INDI")
        record["weather"] = read_weather(api, device)
    except Exception as error:
        # Keep the association with the frame even during a sensor or D-Bus outage.
        record["weather"] = {"status": "unavailable", "reason": str(error)}

    output = image.with_name(image.name + ".weather.json")
    with tempfile.NamedTemporaryFile(dir=image.parent, mode="w", delete=False) as temp:
        try:
            json.dump(record, temp, indent=2, allow_nan=False)
            temp.write("\n")
            temp.close()
            os.replace(temp.name, output)
        finally:
            Path(temp.name).unlink(missing_ok=True)
    return record["weather"]["status"]


if __name__ == "__main__":
    try:
        status = capture(json.load(sys.stdin))
    except (OSError, ValueError, KeyError, TypeError) as error:
        sys.exit(f"Weather file failed: {error}")
    if status != "ok":
        sys.exit(f"Weather {status}. See the image's .weather.json file.")
