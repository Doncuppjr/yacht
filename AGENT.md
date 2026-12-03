# YACHT repository guide

YACHT is the Nordic Bluetooth LE head tracker. ANCHOR is the separate
trainer bridge and EdgeTX runs on the radio. Supported firmware uses
Shorter Connection Intervals (SCI). Use the Seeed XIAO nRF52840 Sense
for its onboard IMU. nRF54L15 and nRF54LM20A support is planned.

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
  LE 2M and the negotiated 875 µs interval with a compatible ANCHOR.
  Preserve the trainer frame format and the separation between trainer
  channels and diagnostics used by the Head Tracker App.
- For USB receive changes, run the documented
  [virtual USB regression](nordic-sci/README.md#virtual-usb-regression).
  Record hardware and simulation results with their build, board and test setup.
  [Nordic firmware and calibration guide](nordic-sci/README.md) ·
  [BOM and assembly photos](BOM.md) ·
  [EdgeTX integration guide](https://github.com/Doncuppjr/edgetx/blob/main/docs/demos/TX15-ANCHOR-YACHT-PIPELINE.md)
