# YACHT sensor hardware proposal

**Open for prototyping and quotation.** We are looking for 7Semi or another manufacturer to design and assemble a compact sensor board for a goggle-mounted head tracker. Quote the XIAO-compatible board first. Quote the integrated tracker separately if your team can validate RF and battery charging.

## Reference hardware

YACHT currently runs on a XIAO nRF54L15 Sense with an external 7Semi BMM350 breakout. The XIAO's LSM6DS3TR-C provides the six-axis motion data and the BMM350 supplies the magnetic heading reference. The Mk3 bench tracks over LE 2M with 2.5 ms SCI. The earlier XIAO nRF52840 Sense remains the released target and provides a useful reference assembly. The tested compass was 7Semi ES-12268, detected at I²C address `0x14` with chip ID `0x33`. [Current BOM](../BOM.md) · [7Semi breakout](https://7semi.com/7semi-bmm350-3-axis-magnetometer-sensor-breakout-for-ar-vr/) · [Seeed XIAO nRF54L15 Sense](https://wiki.seeedstudio.com/xiao_nrf54l15_sense_getting_started/)

## Quote A · XIAO-compatible BMM350 board

- Use a Bosch BMM350 with a 3.3 V input and 3.3 V I²C interface at the carrier boundary. Design the sensor core supply within Bosch's specified 1.72–1.98 V range. Include decoupling and a way to configure or omit pull-ups for a shared bus.
- Use D4 for SDA, D5 for SCL, and GND. Bring DRDY to an optional D3 connection. Document its electrical levels and operating polarity. The current driver polls, so the board must also operate with DRDY open. Strap the default address to `0x14` and document the option for `0x15`.
- Suggest a short, rigid, low-profile connection to the XIAO. Provide pad spacing, tolerances, USB-C and reset clearance, and complete assembled height. Minimize volume while leaving enough access for assembly and rework. The 7Semi breakout is a reference for size and function.
- Publish the installed sensor X/Y/Z axes, pin-one marking and transform to the XIAO IMU in the assembly drawing. Keep the compass away from steel fasteners, magnets, speaker drivers, high-current battery paths and switching inductors. Allow mounted yaw and tilt calibration on the assembled goggles.

## Quote B · Integrated Nordic nine-axis tracker

- Prefer nRF54L15 for SCI compatibility. A module with an antenna is acceptable if it meets the enclosure and RF needs. Include SWD and reset pads accessible in a fixture. Maintain USB-C access for data, charging and development.
- Pair a six-axis IMU with the BMM350. Quote the current IMU as a compatibility option and identify any lower-noise or faster candidate. For a faster candidate, document sustained host readout around 1 kHz, interrupt or FIFO timing, bus choice and bandwidth, delay, noise, current and software support. Keep the magnetometer on its own cadence. Bosch specifies a 400 Hz maximum BMM350 output rate in normal mode.
- Provide a 1S Li-Po power design with charge current selected against the actual cell rating and a usable hardware power control. Keep charging current away from the compass and characterize charging interference. Leave enough clearance for the pouch and leads without compressing them. The current printed case work uses a 20 mm wide, approximately 2.7 mm thick strap as a reference. The enclosure and board outline should be agreed before layout.

## First articles and quote details

- Quote 5 and 20 assembled prototypes and 100 units for a follow-up run. These quantities are for comparison. Include design or setup charges, lead times, component substitutions, assembly yield assumptions and shipping separately.
- Include the schematic, PCB source or agreed editable deliverables, BOM with manufacturer part numbers, fabrication and placement files, assembly drawings, STEP model, and a simple programming and test fixture plan. Identify any deliverables or licenses that affect reproduction.
- Check I²C detection, chip ID, DRDY, independent gyro and compass timing, orientation, supply current, and magnetic drift before and during charging. For the integrated board, verify USB and SWD recovery, battery operation and LE 2M link behavior with Anchor. Compare assembled tracking and reacquisition at 2.5 ms SCI against the existing bench.
- Report the exact PCB revision and fitted parts with each first article. Use the acceptance criteria to propose substitutions. Agree revised geometry, sensors, radio options and battery limits before production.

[7Semi ES-12268](https://7semi.com/7semi-bmm350-3-axis-magnetometer-sensor-breakout-for-ar-vr/) · [Bosch BMM350 specifications and data sheet](https://www.bosch-sensortec.com/en/products/motion-sensors/magnetometers/bmm350) · [Seeed hardware and pinout](https://wiki.seeedstudio.com/xiao_nrf54l15_sense_getting_started/) · [YACHT firmware and calibration](../nordic-sci/README.md)
