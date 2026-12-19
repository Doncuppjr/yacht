# YACHT repository guide

YACHT is the Nordic Bluetooth LE head tracker. ANCHOR is the separate
trainer bridge and EdgeTX runs on the radio. Supported firmware uses
Shorter Connection Intervals (SCI). Use the Seeed XIAO nRF52840 Sense
for its onboard IMU. A XIAO nRF54L15 Sense with an external BMM350 is
bench-tested with Anchor on NCS 3.4.3. Check the shipped CI target list
before assuming a bench target has a release build.

## Build and flash

Use an initialized nRF Connect SDK 3.3.0 workspace with its toolchain active.
Run the build from the repository root.

```sh
west build --no-sysbuild -b xiao_ble/nrf52840/sense -d build/yacht nordic-sci
```

Double-tap reset and copy `build/yacht/zephyr/zephyr.uf2` to the
`XIAO-SENSE` drive. Keep the tracker still through its startup gyro bias
calibration. `D2` and the USB `CENTER` command recenter it.

[GitHub Actions](.github/workflows/firmware.yml) verifies
`CONFIG_BT_SHORTER_CONNECTION_INTERVALS=y` and publishes UF2 and HEX artifacts.
Use `west update --narrow -o=--depth=1` for a shallow SDK checkout that
fetches the manifest's pinned revisions. Keep compiled firmware and
per-device calibration outputs out of Git history.

## Firmware and hardware checks

- Keep the 200 Hz IMU and trainer path independent of the external compass
  thread. The current BMM350 and earlier QMC5883L use `D4` for SDA,
  `D5` for SCL, 3V3 and ground.
  The driver currently polls for new compass samples over I²C. `D3` is the
  proposed GPIO for DRDY interrupt support.
- Keep compass and goggle alignment calibration specific to the assembled
  tracker. Use `YACHT_MAG_CALIBRATION` and
  `YACHT_HEAD_MOUNT_CALIBRATION` to provide the headers. Enable diagnostic
  timing and motion traces only for the bench runs that use them.
- When changing the trainer path, check `STATUS` for active subscription,
  LE 2M and a negotiated 2.5 ms SCI interval with ANCHOR for the standard
  Mk3/RIO combined-load bench. Use 875 µs only for deliberate short-interval
  experiments.
  Preserve the trainer frame format and the separation between trainer
  channels and diagnostics used by the Head Tracker App.
- For USB receive changes, run the documented
  [virtual USB regression](nordic-sci/README.md#virtual-usb-regression).
  Record hardware and simulation results with their build, board and test setup.
  [Nordic firmware and calibration guide](nordic-sci/README.md) ·
  [BOM and assembly photos](BOM.md) ·
  [EdgeTX integration guide](https://github.com/Doncuppjr/edgetx/blob/main/docs/demos/TX15-ANCHOR-YACHT-PIPELINE.md)

## RIO and mixed-link decisions

- Keep the tracker cadence independent of phone BLE, audio, trainer and GPS.
  Use negotiated SCI and PHY readback. Report accepted poses and matched
  mixer samples separately when measuring loss.
- The standard Mk3 regression uses Yacht at 2.5 ms SCI on LE 2M and an
  independent 200 Hz radio-to-RIO Monitor feed. Faster phone-side test
  intervals consumed overlapping Anchor radio slots. Work on phone pacing
  without changing the reference Yacht interval.
- Keep each pose's source timing through the pipeline. A missed send can
  recover with the newest available pose without replaying stale motions.
  Verify link recovery and mixer freshness with the actual tracker and
  Anchor builds. Record the clock-alignment error and sample count.
- Validate the IMU-to-magnetometer axes and calibration after changing
  the sensor or mounting. Keep the installed assembly's calibration with
  that device. Use the exact documented breakout and wiring in the BOM.

[Anchor scheduling and UART bench findings](https://github.com/Doncuppjr/anchor/blob/main/AGENT.md)

## Hardware direction

Use the XIAO nRF54L15 Sense and external BMM350 as the bring-up reference. The manufacturing proposal calls for a sealed nRF54L15 WLCSP tracker with an LSM6DSV16X, BMM350 and a separate inductive charging cradle. The nRF54L15 port was exercised on the Mk3 bench with SDK 3.4.3. Keep main's published nRF52840 image and the bench port clearly labeled until CI builds both. Compare the existing IMU with faster candidates using timestamps, pose age, stationary noise and power before changing the 2.5 ms SCI reference.

Keep DRDY provision and independent magnetometer sampling in new designs. Before changing magnetic correction, validate the mounted IMU-to-magnetometer transform and repeat the assembled calibration. Update the BOM and proposal whenever production assumptions change. [Hardware brief and first-article checks](doc/hardware-proposal.md)
