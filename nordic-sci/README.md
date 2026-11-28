# YACHT nRF52840 SCI bench firmware

This Nordic nRF Connect SDK 3.3.0 application targets the Seeed XIAO nRF52840
Sense. It reads the onboard IMU at 200 Hz, uses YACHT's axis signs and
six-axis fusion gain, and sends FrSky-compatible PARA trainer frames over
GATT service FFF0 and characteristic FFF6. The default axis mapping is roll,
pitch, and yaw on channels 1 through 3. Keep the board still for the one-second
gyro bias calibration at startup. D2 or the `CENTER` CDC command recenters.

The bench build uses fixed settings and a startup bias calibration. The
TinyGo application remains the production build with saved settings, dynamic
bias calibration, and PPM operation.

## Bench status

Bench hardware negotiated an 875 µs connection interval with LE 2M and
70 µs ACL inter-frame spacing. YACHT reported an active trainer subscription
and ANCHOR forwarded valid frames. The first firmware trials enumerated over
USB, but the CDC receiver stalled until interrupt-driven receive was enabled.
The targeted virtual USB regression reproduces the stall and checks the fix.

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
