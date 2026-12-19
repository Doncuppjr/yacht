# YACHT bill of materials

The original nRF52840 release assembly and the current nRF54L15 bench use an external BMM350. Select the matching firmware and confirm the board revision before wiring.

| Qty | Part | Specification and source |
| ---: | --- | --- |
| 1 | Seeed Studio XIAO nRF52840 **Sense** | [Seeed SKU `102010469`](https://www.seeedstudio.com/Seeed-XIAO-BLE-Sense-nRF52840-p-5253.html). The onboard IMU supplies the gyro and accelerometer data used by YACHT. |
| 1 alternative | Seeed Studio XIAO nRF54L15 **Sense** | Current Mk3 bench, with onboard six-axis IMU and external BMM350. Use the pin map for the actual board revision and the matching bench firmware. [Seeed hardware guide](https://wiki.seeedstudio.com/xiao_nrf54l15_sense_getting_started/) |
| 1 | 7Semi BMM350 compass breakout | [7Semi SKU `ES-12268`](https://7semi.com/7semi-bmm350-3-axis-magnetometer-sensor-breakout-for-ar-vr/). Use 3.3 V power and I²C. YACHT detected this board at `0x14` with chip ID `0x33`. Confirm the address on the installed revision with the USB `MAG` command. Firmware probes `0x14` and `0x15`. |
| 1 | 302020 1S Li‑Po pouch cell | 3.7 V nominal, 4.2 V charge termination. Select the **302020** size at the [specified battery listing, ASIN `B0GZ98JRZ2`](https://www.amazon.com/dp/B0GZ98JRZ2). The nominal cell body is **3 × 20 × 20 mm**. Check the selected variant's capacity and the finished size with its leads and protection circuit. [302020 size reference](https://www.dnkpower.com/lithium-polymer-battery-lipo-battery/). |
| 1 | Printed enclosure prototype | [Enclosure STL](case/nordic-yacht-enclosure-prototype.stl). See the fit checks below. |
| 1 set | Stack pins and hookup wire | Use short wires or matching headers for the chosen breakout. Attach the compass rigidly to the XIAO. |

## Compass and battery connections

| XIAO Sense | Connection |
| --- | --- |
| `D4` | Compass `SDA` |
| `D5` | Compass `SCL` |
| `D3` | Reserved for a future compass DRDY interrupt. The released driver polls. |
| `3V3` | Compass supply |
| `GND` | Compass ground |
| `BAT+` and `BAT−` | Cell positive and negative respectively |

Check the pad labels and battery lead polarity before soldering. Keep the compass
on 3.3 V logic and align the signal labels before joining the two boards.

The battery listing contains several models. Confirm the selected cell's charger
compatibility from its supplier or datasheet before charging on the XIAO.
The [Seeed charger guide](https://wiki.seeedstudio.com/XIAO_BLE/#battery-charging-current)
specifies approximately 50 mA or 100 mA depending on `P0.13`. Use a setting
within the selected cell's specified limits. If the cell's charge rating is
unavailable, confirm it before plugging in USB with the cell attached.

The firmware polls the compass over I²C, so the breakout’s `INT` pin can be
left unconnected. After swapping a compass, [recalibrate the assembled tracker](nordic-sci/README.md#optional-magnetometer-heading-reference).

## Earlier QMC5883L assembly photos

These photos show the earlier AITRIP GY-271 breakout. The firmware still
supports the QMC5883L at `0x0D`. Use the pin labels and dimensions of your
BMM350 breakout when assembling the current stack.

<img src="doc/images/nordic-yacht/compass-stack-top.jpg" alt="GY-271 compass above the XIAO Sense with the pad labels and USB-C port visible" width="460">

The compass sits over the XIAO Sense, with `SDA` and `SCL` at the edge of the stack.

<img src="doc/images/nordic-yacht/compass-stack-side.jpg" alt="Side view of the stacked PCBs and the compass power leads" width="460">

The side view shows the spacing between boards and the short supply wires.

<img src="doc/images/nordic-yacht/xiao-pads-underside.jpg" alt="Underside of the XIAO Sense showing the soldered pins and labeled battery pads" width="460">

The underside shows the soldered `D4` and `D5` connections and the separate `BAT+` and `BAT−` pads.

## Enclosure prototype

The STL has external bounds of **16.5 × 31 × 24 mm** when imported in
millimeters. Test-fit the board stack and the actual cell, including its
protection board and wire exit. Check USB-C and reset access, wire strain relief,
and how the enclosure is retained on the goggles. Leave clearance around the
battery pouch to avoid compression or pinching. The prototype was sized for the earlier GY-271 stack. Fit depends on the dimensions of the chosen BMM350 breakout.

Build and calibrate with the [Nordic YACHT guide](nordic-sci/README.md).
See the [ANCHOR BOM](https://github.com/Doncuppjr/anchor/blob/main/BOM.md) for the radio-side module.

The [hardware proposal](doc/hardware-proposal.md) describes the proposed sealed Nordic tracker and its wireless charging cradle.
