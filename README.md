# YACHT

YACHT is a head tracker for the Seeed Studio XIAO nRF52840 Sense. Its onboard
gyro and accelerometer track head motion. A calibrated BMM350 provides an optional
long-term heading reference. Earlier QMC5883L builds are also supported. YACHT sends FrSky-compatible trainer frames
to ANCHOR over Bluetooth LE with Shorter Connection Intervals (SCI).

- [Bill of materials, wiring and assembly photos](BOM.md)
- [Custom tracker and wireless cradle proposal for 7Semi](doc/7semi-proposal.md)
- [Build, flash and calibrate YACHT](nordic-sci/README.md)
- [Set up the TX15 and the Head Tracker App](https://github.com/Doncuppjr/edgetx/blob/main/docs/demos/TX15-ANCHOR-YACHT-PIPELINE.md)
- [ANCHOR radio module](https://github.com/Doncuppjr/anchor)

## Build and flash

With the nRF Connect SDK 3.3.0 toolchain active in an initialized SDK
workspace, run the following command from the YACHT repository.

```sh
west build --no-sysbuild -b xiao_ble/nrf52840/sense -d build/yacht nordic-sci
```

Double-tap reset and copy `build/yacht/zephyr/zephyr.uf2` onto the
`XIAO-SENSE` drive. After reboot, keep the tracker still for its startup gyro
calibration. D2 or the USB `CENTER` command recenters it.

The nRF54L15 and nRF54LM20A are planned targets.

YACHT builds on [ysoldak/HeadTracker](https://github.com/ysoldak/HeadTracker).
