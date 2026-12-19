# YACHT

YACHT tracks head orientation and sends it to [ANCHOR](https://github.com/Doncuppjr/anchor) over Bluetooth LE. The onboard gyro and accelerometer handle motion. An optional calibrated BMM350 supplies a long-term heading reference. ANCHOR maintains the radio link to EdgeTX, which exposes the tracking channels to the mixer.

| Hardware | Status |
| --- | --- |
| XIAO nRF52840 Sense with 7Semi BMM350 | Supported on main. GitHub builds UF2 and HEX with nRF Connect SDK 3.3.0. Earlier QMC5883L breakouts remain supported. |
| XIAO nRF54L15 Sense with external BMM350 | Current Mk3 reference bench on SDK 3.4.3. The port lives in bench source. Main does not yet publish an nRF54L15 image. |

The released firmware uses legacy trainer frames. Matching bench firmware can negotiate pose frames and retain trainer compatibility. The reference Mk3 bench uses LE 2M and 2.5 ms SCI. The nRF52840 firmware reads the IMU at 200 Hz. Faster IMU sampling and fusion are separate experiments from Bluetooth cadence.

- [BOM, wiring and calibration](BOM.md)
- [Build, flash and validate](nordic-sci/README.md)
- [Enclosure prototypes](case/README.md)
- [Hardware proposal for prototyping and quotation](doc/hardware-proposal.md)
- [EdgeTX and RIO integration](https://github.com/Doncuppjr/edgetx/blob/main/docs/demos/TX15-ANCHOR-YACHT-PIPELINE.md)

## Build and flash

With the nRF Connect SDK 3.3.0 toolchain active in an initialized workspace, run the command from the YACHT repository.

```sh
west build --no-sysbuild -b xiao_ble/nrf52840/sense -d build/yacht nordic-sci
```

Double-tap reset and copy `build/yacht/zephyr/zephyr.uf2` onto `XIAO-SENSE`. Keep the tracker still through startup gyro calibration. D2 or the USB `CENTER` command recenters it.

YACHT builds on [ysoldak/HeadTracker](https://github.com/ysoldak/HeadTracker).
