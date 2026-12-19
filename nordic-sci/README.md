# YACHT nRF52840 SCI bench firmware

This Nordic nRF Connect SDK 3.3.0 application targets the Seeed XIAO nRF52840
Sense. It reads the onboard IMU at 200 Hz, uses YACHT's axis signs and
six-axis fusion gain, and sends FrSky-compatible PARA trainer frames over
GATT service FFF0 and characteristic FFF6. The default axis mapping is roll,
pitch, and yaw on channels 1 through 3. Keep the board still for the one-second
gyro bias calibration at startup. D2 or the `CENTER` CDC command recenters.

The firmware uses fixed settings and a startup bias calibration.

## Bench status

Bench hardware negotiated an 875 µs connection interval with LE 2M and
70 µs ACL inter-frame spacing. YACHT reported an active trainer subscription
and ANCHOR forwarded valid frames. The first firmware trials enumerated over
USB, but the CDC receiver stalled until interrupt-driven receive was enabled.
The targeted virtual USB regression reproduces the stall and checks the fix.

## Optional magnetometer heading reference

Connect the BMM350 breakout to 3.3 V and GND, with SDA on D4 and SCL on D5.
Earlier QMC5883L breakouts use the same connections. Attach it rigidly to the XIAO in the final mounting
position. The external I²C bus runs in a separate thread. The onboard IMU
and trainer path continue if the compass is missing.

The USB `MAG` command reports the chip ID, I²C address, read error, sample
age and axes. Expect `id=33` for a BMM350 at `0x14` or `0x15` and `id=ff`
for a QMC5883L at `0x0d`, with `err=0` and an increasing sequence.
BMM350 axes are reported in hundredths of a microtesla and QMC5883L axes
use the sensor's raw counts.

Flash a regular build and install the host tool dependencies with
`python3 -m pip install numpy pyserial`. With the tracker away from
steel, magnets and large currents, start a capture on its USB serial port:

```sh
python3 nordic-sci/tools/calibrate_magnetometer.py calibration.csv \
  --port /dev/ttyACM0 --seconds 75 --header /absolute/path/yacht-mag.h
```

Turn the entire assembly slowly. Pause with each face up for a few seconds
and include tilted poses with varied roll, pitch and yaw. The tool uses
the paired gravity readings to learn the compass mounting rotation into
the IMU frame. It fits hard-iron offset and a full soft-iron matrix, and
rejects sparse or inconsistent data. To re-fit saved readings, omit
`--port`. Recalibrate after replacing or moving the sensor or changing nearby hardware.
The firmware applies the header only to the matching sensor type.

To install the calibration, append
`-- -DYACHT_MAG_CALIBRATION=/absolute/path/yacht-mag.h` to the build command
below. The calibrated build enables magnetic assistance at startup.
Use `MAGOFF` to disable it and `MAGON` to re-enable it for the current boot.
`MAGSTAT` shows whether a calibration is present, whether assistance is
enabled, how many compass samples passed the checks, and the heading in
centidegrees for the recentered forward axis when the reference is established.

D2 and `CENTER` still set the user's forward direction for trainer yaw.
Once the tracker is steady, the first valid compass sample anchors that
direction to the local magnetic field. The gyro still tracks fast turns at
200 Hz. The compass steers yaw up to 2°/s near the centered pose. Its
authority fades between 6° and 20° of tilt from center, between 12°/s
and 40°/s of rotation, and between 1.5° and 5° of disagreement with the
predicted gravity direction. Stale readings and unexpected field strength,
inclination, or acceleration suspend correction. Clean samples restore
authority gradually with a 0.25 s time constant. Heading is relative to
magnetic north and can be wrong near local magnetic interference.

### Measure yaw drift and correction

Capture the compass bearing, the IMU-only yaw estimate, and the fused trainer
bearing on the same time base:

```sh
python3 nordic-sci/tools/measure_heading.py heading.csv \
  --port /dev/ttyACM0 --seconds 180 --recover-after 120
```

Leave the assembly still in a magnetically clean spot. In this example
correction is off for two minutes and on for one minute. The tool restores
the original setting at the end. `CENTER` resets the comparison reference.
A capture without `--recover-after` observes the current setting.

The IMU-only yaw reconstructs the six-axis estimate by removing the
accumulated world-yaw correction. The compass bearing uses the calibrated
field projected using the current IMU tilt. The CSV records the remaining
heading error, the cumulative correction and the requested correction slew.
Positive angles and slew are clockwise. Invalid or disturbed field readings
do not enter the heading comparison. Samples taken during fast motion can
still be observed when they pass the field and gravity checks. The motion
trace reports the currently applied compass weight in percent and counts
otherwise good samples held back by the weighting.

The timestamp skew is the IMU state time minus the magnetometer bus-read
time. It measures the alignment of measurements on YACHT's clock.
Characterizing sensor conversion lag or end-to-end trainer latency
requires a separate timing test.

### Measure recovery from a known yaw error

In a calibrated bench build, add `-DYACHT_MAG_STEP_TEST=ON` to the CMake
options. With YACHT stationary and accepting compass samples, run:

```sh
python3 nordic-sci/tools/measure_heading_step.py heading-step.csv --port /dev/ttyACM0
```

The command starts a second estimator at a known 45° offset. The shadow
estimator uses the same live sensors, quality gates and correction code as
the trainer estimator. The trainer channels continue using the live
estimator. The tool records about 65 seconds and reports the peak slew,
time to reach several thresholds, and the residual near one minute.

### Compare sensor corrections during head movement

In a calibrated bench build, add `-DYACHT_MOTION_TRACE=ON` to the CMake options.
Pick a visible center mark, then start the USB capture:

```sh
python3 nordic-sci/tools/measure_head_motion.py head-motion.csv --port /dev/ttyACM0
```

Hold still until 10 s, turn left/right until 35 s, pitch up/down until
60 s, roll until 80 s, mix the axes until 105 s, then hold the original
center until 120 s. Return to the mark between moves. The trace aggregates
all IMU updates between USB polls. The acceleration correction columns
sum absolute angular increments about the world roll and pitch axes in
microdegrees. The compass counts identify why each new validly read
sample was applied or skipped. Heading and angular rate columns are in
centidegrees and centidegrees per second respectively. Record whether
the tracker physically returned to the mark when interpreting center
error. This USB trace is for tuning the estimator, and it uses extra
processing that should be disabled for link latency measurements.

### Align the tracker to the goggles

Use the motion-trace firmware with `YACHT_HEAD_MOUNT_CALIBRATION` empty for
the capture. Pick a mark straight ahead and keep still for the gyro zero.
Hold forward for 8 s, repeat upward nods until 23 s, hold forward until
28 s, repeat right-ear-down rolls until 44 s, then return forward until
53 s. Each gesture should begin at neutral.

```sh
python3 nordic-sci/tools/measure_head_motion.py mount.csv --port /dev/ttyACM0 --head-mount
python3 nordic-sci/tools/calibrate_head_mount.py mount.csv --header /absolute/path/yacht-goggles.h
```

Build and flash with `-DYACHT_HEAD_MOUNT_CALIBRATION=/absolute/path/yacht-goggles.h`.
This aligns the leveled pitch and roll axes to the actual goggles. Repeat
the capture if the tracker mount rotates relative to the goggles. The
compass fit describes the installed compass's orientation relative to the IMU.

### BMM350 hardware check

The calibrated goggle-mounted tracker detected the BMM350 at `0x14`
(`id=33`). Yacht accepted more than 2,100 compass samples with zero I²C
errors during the yaw, pitch and roll confirmation run. The fused heading
finished 0.12° from the onboard compass reading at center. This figure
measures agreement with the compass.

### Earlier QMC5883L hardware results

The XIAO nRF52840 Sense bench build was tested with a QMC5883L soldered to
D4/D5 and then mounted on goggles. The calibrated configuration uses
device-specific headers from the procedures above.

| Check | Result |
| --- | --- |
| Stationary drift with correction off | IMU-only yaw changed 0.29° over two minutes, with a 0.24° change relative to the compass. |
| Known 45° offset, live sensors and shadow estimator | 5° remaining after 23.5 s, 1° after 36.2 s, and peak slew of 2°/s. |
| Goggle-axis alignment | About 95% of the recorded nod and roll motion landed on the intended axis in the hardware verification. |
| Tilt-aware correction on powered goggles | The 24° right and 31° left roll holds received zero compass yaw correction. Weight recovered to 95% in 0.56 s once the head was near level and moving slowly. |
| Quick glances | Peak measured speed was 133°/s. Compass correction was zero in all 132 trace windows above 60°/s. |

The final forward hold after the roll-and-glance test read 2.8° from the
starting yaw. The return was guided by a visual mark. An independent head
pose reference is needed to establish absolute return-to-center accuracy.
YACHT's trainer connection negotiated 875 µs. The QMC5883L tests used
on-device traces over USB. A fresh receiver latency comparison is pending.

## Status LEDs

The XIAO Sense RGB LEDs use the same colors and cadence as Nordic ANCHOR.
Blue breathes while the application runs. Green breathes slowly while
advertising, breathes faster while the peer subscribes, and is solid once
trainer notifications are enabled. Red breathes on a sensor or startup
error and pulses quickly while handing off to the USB bootloader.

## Build

From an nRF Connect SDK 3.3.0 workspace with its toolchain active:

```sh
west build --no-sysbuild -b xiao_ble/nrf52840/sense -d build-yacht-sci /path/to/yacht/nordic-sci
```

To build with the calibrated internal LF oscillator, add
`-- -DEXTRA_CONF_FILE=/path/to/yacht/nordic-sci/rc-clock.conf`.

The UF2 starts at application address `0x27000`. Copy `build-yacht-sci/zephyr/zephyr.uf2`
to the head tracker's XIAO-SENSE drive while it is in UF2 mode.

The connection initially uses the central's legacy interval. YACHT requests
LE 2M first, negotiates the ACL inter-frame space, then requests Shorter
Connection Intervals from the central. The firmware reports the actual
interval in its connection-rate callback and continues sending trainer
frames if the peer uses a legacy interval.

Open the YACHT CDC port for these commands:

| Command | Effect |
| --- | --- |
| `STATUS` | Report interval, PHY, subscription, sample and notification counts, and current channels |
| `LEGACY` | Reconnect and use LE 2M with the central's ordinary interval |
| `SCI` | Reconnect and request SCI after LE 2M and the frame-space update |
| `CENTER` | Recenter orientation |
| `CAL` | Recalibrate gyro bias and recenter after one stationary second |
| `UF2` | Enter the Adafruit UF2 bootloader |

## Virtual USB regression

On a Linux host with the SDK workspace and a native C compiler:

```sh
ZEPHYR_TOOLCHAIN_VARIANT=host west build --no-sysbuild -b native_sim/native/64 -d build-usb-rx /path/to/yacht/nordic-sci/tests/usb_rx
./build-usb-rx/zephyr/zephyr.exe
```

The virtual USB host submits the first CDC command before receive is armed
and checks that interrupt-driven receive delivers all command bytes to the
production receiver after it starts.

## Motion capture

Use an ANCHOR central with SCI enabled and a TX15 EdgeTX build with the
`bttime` and `btlat` USB CLI commands. The harness uses USB clock exchanges
before and after capture to align timestamps. It matches events by
sequence number, which temporarily uses trainer channel 8 during a capture.
Use a bench model with trainer channel 8 unmapped and no live outputs.

```sh
python3 nordic-sci/tools/measure_motion.py start /tmp/sci.json --yacht /dev/ttyACM0 --tx15 /dev/ttyACM2
# Keep YACHT still for at least one second between 12 to 20 short rotations.
python3 nordic-sci/tools/measure_motion.py finish /tmp/sci.json --yacht /dev/ttyACM0 --tx15 /dev/ttyACM2
```

A trial starts at the first sampled gyro magnitude of at least 0.20 rad/s
after 30 samples below 0.13 rad/s. The frame qualifies when any orientation channel
moves at least three trainer counts from its quiet value. The two reported
latencies end when EdgeTX decodes that marked trainer frame. One starts at
the gyro detection and the other at the qualifying IMU sample. The capture
includes the USB clock alignment interval. An independent physical motion
reference is needed to include movement before the first sampled gyro
detection.

With `--first-count`, the harness tags the first one-count change. The
`DETAIL` USB command then reports the first one-count and three-count
crossing, fusion time on the detection sample, and rejected notification
attempts for the same event. Its rows contain the sequence ID, gyro detection
time, both crossing times, fusion duration in microseconds, and rejection
count. A zero crossing timestamp means the threshold was never reached
during the event. Both thresholds refer to the largest change across the
three orientation channels relative to the quiet baseline.

## Synthetic gyro link capture

Use the same wired CRSF bench receiver and a TX15 bench model with no
actuators attached. The model routes trainer channel 8 to ELRS channel 11
for the sequence marker and trainer roll to ELRS channel 12. Both mixer
lines use the ordinary channel scaling. The receiver UART is read at 420000.

```sh
python3 nordic-sci/tools/measure_gyro_link.py /tmp/gyro-link.json --count 100
```

Each USB `INJECT` request substitutes one signed 4 rad/s roll gyro sample
before fusion, with alternating signs and the live accelerometer sample.
Fusion and the normal trainer notification path run once for that sample.
YACHT records the sampled input timestamp and the timestamp immediately
before notification submission. The harness matches the TX15 decoder
sequence and the first CRC-valid receiver frame with the expected marker
and roll. The receiver timestamp is taken when the frame is read from the
host UART. Software timing and USB clock alignment contribute uncertainty.

## nRF54L15 reference bench

The Mk3 bench port uses `xiao_nrf54l15/nrf54l15/cpuapp` on SDK 3.4.3 and an external BMM350. Use the bench source that adds this board, program the matching HEX through the onboard CMSIS-DAP, and check `MAG` and `STATUS` after startup. The current main workflow builds the nRF52840 Sense image above. The historical 875 µs measurement is a short-interval result. The mixed-link Mk3 reference is 2.5 ms SCI on LE 2M. [Hardware comparison and wiring](../BOM.md)
