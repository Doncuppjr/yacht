# Yacht tracker and wireless charging cradle RFQ

Yacht is a compact wireless head tracker for RC pilots. We are seeking a manufacturing partner to assess feasibility, design the hardware, build prototypes, and quote production of the sealed tracker and its companion cradle. Working tracking firmware is available for prototype testing. This brief reflects the request sent to 7Semi on December 18, 2026. Other manufacturers are welcome to quote the same design.

## Form factor and layout

- Target a finished tracker of roughly **27 × 27 × 5–6 mm**. The starting layout places a **25 × 10 mm PCB** beside a nominal **25 × 15 × 4 mm, 110 mAh Li-Po**. Mount the charging receiver coil over the electronics if the layout permits.
- Recommend a protected cell and the smallest practical assembled dimensions. Include battery tabs, swelling allowance, antenna clearance, the coil, and the enclosure. A smaller battery is an option if it materially reduces size and the resulting runtime is reported.

## Preferred hardware

- Use a **Nordic nRF54L15 WLCSP** with a tuned 2.4 GHz PCB antenna, an **ST LSM6DSV16X** six-axis IMU, and a **Bosch BMM350** magnetometer.
- Design a sealed, buttonless tracker with IMU tap wake, low-power standby, battery-voltage and charge sensing, internal SWD pads, and BLE firmware updates. Keep development pads inside the enclosure and the exterior free of connectors. The cradle supplies USB-C power.
- Evaluate inductive charging at **25 mA** with an **LTC4124** and a receiver coil around **10 mm**, or propose an alternative. Use mechanical cradle alignment without magnets. Include battery protection, temperature monitoring, and charging limits appropriate to the recommended cell.

## Prototype performance and validation

- The firmware prototype delivers **200 pose updates per second** over BLE with **2.5 ms SCI** and **LE 2M PHY**. Target at least **16 hours of continuous tracking**. Estimate battery-side current and quote prototype measurements for tracking, standby, and charging.
- Heading measurements can pause on the cradle. Verify heading accuracy off the cradle with the battery and coil installed, RF performance near the head, and charging temperature through the enclosure.
- The current XIAO nRF54L15 Sense and external BMM350 assembly is the [bench reference](../BOM.md). The size, enclosure, battery life and charging figures above are design targets for the new hardware.

## Quote and deliverables

- Provide a feasibility assessment, recommended changes, estimated lead times, and minimum order quantity.
- Quote engineering, **10 prototypes**, and production at **100, 500, and 1,000 units**. Price the tracker and cradle separately. Identify any enclosure or certification work excluded.
- Confirm ownership terms and delivery of editable schematics, PCB source, BOM, and manufacturing files. Include a prototype build and validation plan.

[Public quotation request](https://github.com/Doncuppjr/yacht/issues/2) · [Firmware and calibration](../nordic-sci/README.md)
