# LX200 OnStep OpenAstroExplorer

Select **LX200 OnStep OpenAstroExplorer** in the Ekos equipment profile.
Version 2.2 keeps the existing executable name
`indi_lx200_OnStep_OpenAstroExplorer`. It targets the OpenAstroExplorer
OnStepX German equatorial mount with F1 driving polar altitude, F2 driving
polar azimuth, and a BME280. These motors are reserved for polar adjustment
and are hidden from autofocus clients.

The checked-in firmware defaults to 9600 baud on serial A and 115200 on
serial B. The driver's TCP default is port 9998 for a serial bridge. Let
KStars supply the time and geographic location after a cold start. The
controller has no independent time source in this configuration.

OnStepX 10.29g aborts an active GoTo and turns off tracking if the clock
correction exceeds 60 seconds. Wait for the time and location update before
starting. A `v` in the controller status means visit home during a flip.
Only `w` indicates a pause waiting for the operator.

## Linux clock on the tracker

Set KStars to real time and select **KStars updates all devices** in the
INDI time and location settings. Connect the mount, then open **Mount Health**.
When OnStepX accepts a direct `TIME_UTC` update, the driver compares the
client's UTC with the clock on the machine running the driver. The time zone
offset applies only to OnStepX. A positive difference means Linux is behind.
Coordinate Sync, a change of location and controller readback do not set Linux time.

* **Once per connection** checks until the clock is within tolerance or a
  correction succeeds. **Every update** checks each accepted client time.
  **Off** disables both automatic and manual writes. These choices, the
  tolerance (default 2 seconds) and the camera names persist across restarts.
* For a difference over one hour, verify **Client UTC** and press **Sync now**
  within two minutes. The driver adds elapsed time since receipt. After two
  minutes send a new time from KStars. Differences over 366 days are rejected.
  **Measured difference** shows the value before the last decision. **Last
  sync UTC** shows the last successful Linux clock write this connection.
* The driver skips writes in INDI simulation, while the kernel reports
  synchronized time, during slews, parking, homing, guide pulses and polar
  motion, and when a monitored exposure or video stream reports Busy.
  **Watch exposures** must match the exact INDI device names. The defaults
  are `GPhoto CCD` and `V4L2 CCD`. Unreported exposures and cameras outside
  this INDI server cannot be detected. Sync before starting capture.
* A blocked write is never queued. Retry when idle. **Sync now** rechecks
  the same limits and can retry after the once-per-connection check.
  The Linux result is independent of the mount's `TIME_UTC` result.

Linux requires `CAP_SYS_TIME` to change the clock. The installer grants no
capabilities and leaves time services running. Use a trusted INDI network.
The driver cannot distinguish KStars from other clients or detect simulated
planetarium time in a valid UTC message. Select **Off** before experimenting
with other dates. Changing Linux time affects every process on that machine.

## Mount Health and Motor Diagnostics

**Mount Health** shows the controller state, date/time readiness, site,
position reference, EEPROM initialization, current Sync limits, GoTo speed
and the last rejected command. A trusted reference means OnStepX accepts
the current coordinates. On this encoderless mount, confirm the physical
starting position yourself. The EEPROM field reports startup errors and
cannot verify the stored contents. A higher-priority limit or motor error
can hide an EEPROM error.

**Motor Diagnostics** shows the TMC2209 flags for RA, Dec, F1 altitude and
F2 azimuth. An unavailable monitor is gray. A malformed or missing reply,
a short, a temperature warning or a driver fault is red. An open-load flag
at standstill is marked unconfirmed. If every flag appears together, check
the TMC UART connection and address first. OnStepX reports that pattern
when the driver's checksum fails.

Diagnostics update about every five seconds. **Refresh diagnostics** on
Mount Health requests a new reading. Additional queries wait during manual
rotation, guide pulses and polar adjustments, so the last motor reading can
predate an active move. The normal coordinate and fault polls continue.

## Refraction

The updated 10.29g firmware boots with **Refraction** on RA only. Select
**RA and Dec** for dual-axis compensation, **Model + refraction** to also
apply the pointing model, or **Off** for uncompensated tracking. The
controller computes the correction. The driver reads its active mode on
connection and leaves the selection in effect until it changes or the
controller restarts. If compensation is off, selecting axes prepares the
next correction mode.

The panel shows the latest temperature and pressure from the Weather poll.
OnStepX substitutes 10 °C for missing temperature and 1010 hPa for missing
pressure independently. A failed serial read displays **Unavailable**.
The Weather tab continues to flag incomplete readings. Use its refresh
button to request a new sample. `WEATHER_PARAMETERS.OAE_SAMPLE_TIME` records
the host read time of the last complete sample in Unix seconds.

## Meridian Flip

Keep **OnStepX automatic flip** off when Ekos schedules flips. Enabling it
lets the controller initiate a flip at a configured limit. Choose one
scheduler to avoid competing commands.

* **Visit home** is the startup path. The mount passes through home.
* **Direct** skips the home waypoint. Check instrument and cable clearance
  before selecting it.
* **Pause at home** waits for **Continue from home**. Continue is a separate
  action and only sends a command when OnStepX reports a pause.

The time estimate uses the active pier side, configured meridian limit,
instrument angle, axis scale and signed RA step rate. It assumes a steady
rate. It can show **Moving away**, **Stationary** or **At or past limit**.
It does not predict when Ekos will choose to flip or account for other
travel limits. A missing reference, clock or pier side suppresses the estimate.

For INDI scripts, `OAE_FLIP_MODE` (DIRECT, VISIT, PAUSE) and
`OAE_FLIP_RESUME` (RESUME) replace the old `HomePause` switch. The previous
10.28q board build supports Visit and Pause. The updated firmware adds
Direct, Sync limit readback and polar motor diagnostics.

## Ekos Polar Alignment Assistant

1. Check the mount's starting position, time, location and **OnStep Status**.
   Unpark and enable sidereal tracking. Check that both rotations have room
   to complete without hitting a travel limit or winding up a cable.
2. In Ekos Align, start with **12,000 ms** of settling time. The assistant
   starts that timer when it sends Stop. The configured maximum rate of
   1°/s and acceleration distance of 5° allow about 10 seconds for a
   full-speed stop. Adjust the delay after observing the actual mount.
3. In the Polar Alignment Assistant, turn off manual slewing, select **Max**
   and choose an unobstructed direction. The first solve should be followed
   by an RA rotation, a pause, a second capture and solve, then another
   rotation and a third capture. Check that RA decreases going west and
   increases going east, allowing for wraparound at 24 hours.
4. Use **Polar Adjustment** to apply the measured corrections while watching
   Ekos refresh. The driver never applies a plate solution automatically.
   **Star Alignment** is the separate OnStepX pointing model.

Ekos holds `TELESCOPE_MOTION_WE` until the RA change reaches about 90% of
the selected angle. OnStepX expires a single manual move after 10 seconds.
During a held move the driver polls at 200 ms and renews the direction every
4 seconds while the controller reports motion and valid coordinates. It
stops renewing if motion ends, communication fails, a limit trips, or the
gap since the last command reaches 9 seconds. Each hold has a two-minute
limit in case the client disappears. Timed guide pulses are never renewed.

### Diagnosing a failed rotation or GoTo

Enable driver debug logging before starting the operation. Compare the
INDI log with the timestamps in Ekos Align.

* After the first solve, look for `:Mw#` (west) or `:Me#` (east), changing
  RA in `:GRH#` replies and a matching `:Qw#` or `:Qe#` at Stop. For a
  long rotation, check for renewals about four seconds apart. If motion
  ends early, check **OnStep Status** for a limit or controller fault.
* For a coordinate GoTo, check that both target commands (`:Sr`, `:Sd`)
  return `1` and that `:MS#` returns `0`. Sync uses the same target commands
  followed by `:CM#`, which returns `N/A#` on success. Check time, site,
  park state and any rejection in the driver log before retrying.
* A Sync rejection of `E6#` indicates a limit. On 10.29g, check the stored
  pole limit with `:GXEH#`. The default blocks Sync and alignment points
  above 85° absolute declination. Manual polar rotation is separate.
* If Ekos starts a second exposure but cannot solve it, check for trails
  and compare the start of the exposure with the last change in RA.
  The mount may still be slowing down after Stop.

In a KStars 3.8.6 test with a serial emulator and CCD Simulator, two
30° west rotations at Max each needed about 33 seconds before Stop and
eight renewals. The modeled mount traveled about 33° per leg including
deceleration. Allow room beyond the selected angle on the tracker.

## Polar Adjustment

* Start with a small step on each axis. Positive altitude means **up** and
  positive azimuth means **right**. Under **Reverse direction**, toggle
  either axis independently if the physical movement is reversed. The
  setting applies to corrections, step buttons and the remaining travel display.
* Set **Fine adjustment** to 1–600 arcseconds (default 10). Each press of
  **Step up**, **Step down**, **Step right** or **Step left** moves one step.
  The driver saves step size and both reversals across sessions.
* Enter a signed correction of up to 3° in degrees, minutes and seconds.
  For example, `-0:01:30` on altitude requests 90 arcseconds down. Set the
  value and then press **Apply correction** for that axis. Wait for the
  move to finish before applying another correction on the same axis.
* **Stop both axes** stops the polar motors. The mount's global Abort also
  stops active adjustments.
* **Mark altitude center** and **Mark azimuth center** assign the current
  position as the controller's midpoint without moving the motor. Use them
  **only when the corresponding adjuster is physically centered**. The
  displayed travel comes from the controller's position and software limits.
  This hardware has no polar home or limit switches.
* Leave the controller powered with the polar motors idle for more than
  60 seconds after changing position so the AT24C32 can save the result.
  Verify the reported positions after the next power cycle.

The driver reads each motor's scale, limits and position independently.
One virtual micron represents one arcsecond. Each move is calculated from
the current position, rounded to whole motor steps and checked against the
reported limits. A missing or invalid calibration disables that axis until
reconnect.

## Building the tracker driver on Linux

Run the script as the checkout owner from the INDI source directory. These
commands build only, build and test, or build, test and install, respectively.

```sh
./scripts/build-openastroexplorer.sh
./scripts/build-openastroexplorer.sh --test
./scripts/build-openastroexplorer.sh --install
```

The script uses one compile job by default. It reuses a matching Ninja
`build` tree or uses `build-oae`. Use `--build-dir DIR` to select another
tree and `--jobs N` to adjust parallelism. The target is `indi_lx200generic`
because INDI builds the LX200 family together. The staged driver and its
matching INDI libraries are under `openastroexplorer/` in the build tree.

With `--install`, the script copies a private release into
`/usr/local/lib/indi-openastroexplorer/`, verifies library resolution,
then replaces only the `/usr/local/bin/indi_lx200_OnStep_OpenAstroExplorer`
symlink. It prints the previous target for rollback, keeps old releases,
and leaves the global INDI libraries, camera drivers, driver registry and
running server untouched. Restart the driver when idle to pick up the change.
Use `--install --prefix DIR` for a writable test prefix without sudo.

## Testing without hardware

From the INDI source directory, with the build dependencies and GoogleTest
available, run

```sh
cmake -S . -B build -DINDI_BUILD_INTEGTESTS=ON
cmake --build build --target indi_lx200generic
ctest --test-dir build -R '^OpenAstroExplorer$' --output-on-failure
```

The test can also run directly with Python 3 on a Unix host. On Linux it
uses `cc` to compile a temporary library that intercepts the clock calls.
The test checks that the library loaded before sending any client times.

```sh
python3 integs/test_openastroexplorer.py build/drivers/telescope/indi_lx200generic -v
```

The tests run the actual driver against an emulated serial controller and
use a temporary INDI configuration. They exercise the assistant's motion
sequence. Camera capture, plate solving, motor direction and mechanical
settling still require a hardware check.
