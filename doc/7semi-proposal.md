# YACHT custom tracker and charging cradle

We asked 7Semi for a feasibility review and quote on 18 December 2026.
These are design targets pending supplier feedback and prototype tests.
For the existing tracker, see the [assembly guide](../BOM.md).

## Can the tracker fit in 27 × 27 × 5–6 mm?

Place a nominal 110 mAh single-cell LiPo beside the board to keep the
tracker flat. The first layout uses a 25 × 25 mm internal footprint.

| Part | Starting dimensions | What to check |
| --- | --- | --- |
| LiPo | 25 × 15 × 4 mm | Confirm maximum protected pack dimensions, tabs, routing and swelling allowance. |
| PCB | 25 × 10 mm | Reserve one end for the printed 2.4 GHz antenna. Keep the cell and coil clear of its RF keep-out. |
| Receiver | 10 mm diameter | Try the coil and ferrite under the electronics. Verify total stack height and lateral tolerance. |

Ask for the smallest practical sealed enclosure and finished weight. A
smaller cell is worth considering if it reduces size and still delivers
16 hours of continuous tracking.

## Proposed electronics

- Nordic nRF54L15 WLCSP with RF matching, clocks and a tuned PCB antenna.
  Provide BLE updates and internal SWD pads for programming and recovery.
- ST LSM6DSV16X six-axis IMU and Bosch BMM350 magnetometer. Keep the
  200 Hz motion path independent of compass reads. Check the sensor axes
  and calibrate each assembled unit on its intended mount.
- Evaluate a 1.8 V supply using a TPS62840 buck regulator. Include cell
  protection, temperature sensing, switched voltage measurement and charge
  detection. Confirm voltage margins during startup and radio bursts.
- No exposed ports or buttons. Use the IMU for tap wake from standby.
  Test deliberate shutdown, accidental wake in transit and recovery from
  deep shutdown on the charger.

## Wireless charging

Start with the [LTC4124 reference circuit, page 25](https://www.analog.com/media/en/technical-documentation/data-sheets/LTC4124.pdf#page=25)
at 25 mA with the Würth 760308101208 receiver. Use a USB-C powered cradle
with mechanical alignment and no retention magnets. Verify the charge
settings against the selected cell. Measure charge time and temperature
through the enclosure at nominal and worst-case alignment.

Suspend heading measurements while charging. Compare heading errors over
multiple orientations off the cradle before and after charging. Check for
bias from ferrite, cell wiring and regulator currents during tracking.

## Runtime and prototype checks

The existing Mk3 bench observed 661 additional valid poses in 3.30 seconds
with ANCHOR reporting 2.5 ms SCI and LE 2M. That establishes the workload.
Battery current remains unmeasured. Seeed's [advertising and sleep tests](https://wiki.seeedstudio.com/xiao_nrf54l15_sense_power_consumptions/)
do not establish a tracking current limit.

With 15% held in reserve, 110 mAh gives 93.5 mAh usable. The 16-hour
target allows **5.84 mA average at the battery**. At 3 mA the same budget
would last about 31 hours. Both calculations depend on actual usable capacity.

1. Measure at the battery with USB disconnected. Log advertising, connected
   tracking during motion, stationary tracking, standby and storage separately.
2. Record firmware revisions, cell, supply voltage, negotiated interval,
   PHY and accepted pose rate. Repeat RF and reconnect tests near the head
   in the finished enclosure with the standard Mk3/RIO workload.
3. Run a full discharge test and verify low-battery warning, cutoff and
   cradle recovery. Record results separately for the XIAO and custom board.

## Requested quote

Ask for feasibility, layout alternatives, engineering costs, lead times,
minimum order and separate tracker and cradle pricing for 10 prototypes
and production runs of 100, 500 and 1,000. Identify enclosure, tooling,
test and certification exclusions. Confirm ownership and delivery of
editable schematics, PCB sources, BOM and manufacturing files.
