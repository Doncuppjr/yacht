#include "orientation.h"
#include "magnetometer.h"
#include "usb_rx.h"

#include <hal/nrf_power.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>

#define SAMPLE_PERIOD_US 5000
#define LED_PERIOD PWM_USEC(1000)
#define NEUTRAL 1500
#define MOTION_THRESHOLD 0.20f
#define QUIET_THRESHOLD 0.13f
#define QUIET_SAMPLES 30
#define MOTION_WINDOW_US 250000
#define CHANNEL_THRESHOLD 3
#define TRACE_SIZE 32

enum link_phase { LINK_IDLE, LINK_PHY, LINK_FRAME_SPACE, LINK_RATE, LINK_ACTIVE };

struct trace {
    uint32_t onset_us;
    uint32_t sample_us;
    uint16_t channels[3];
    uint8_t sequence;
    uint32_t first_count_us;
    uint32_t three_counts_us;
    uint32_t onset_fusion_us;
    uint16_t rejected_notifications;
};

static const struct i2c_dt_spec imu = I2C_DT_SPEC_GET(DT_NODELABEL(lsm6ds3tr_c));
static const struct device *const console = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
static const struct device *const gpio0 = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static atomic_t phase, interval_us, phy_2m, subscribed, in_flight, recenter;
static atomic_t advertise_requested, recalibrate, sci_enabled = ATOMIC_INIT(1);
static bool boot_sent, exchange_requested;
static atomic_t sample_count, sensor_errors, notifications, skipped;
static uint32_t phase_deadline;

static uint16_t channels[8] = {NEUTRAL, NEUTRAL, NEUTRAL, NEUTRAL,
                               NEUTRAL, NEUTRAL, NEUTRAL, NEUTRAL};
static uint16_t stationary[3];
static uint32_t quiet_samples, onset_us, motion_triggers;
static bool armed, moving, inject_pending;
static unsigned trace_threshold = CHANNEL_THRESHOLD;
static uint32_t first_count_us, three_counts_us, onset_fusion_us;
static unsigned rejected_notifications;
static struct trace *active_trace;
static uint8_t next_sequence;
static struct trace traces[TRACE_SIZE];
static uint32_t trace_count;

static uint32_t now_us(void) { return (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks()); }

/* XIAO Sense RGB PWM channel order matches ANCHOR. */
static const struct device *const led_pwm = DEVICE_DT_GET(DT_NODELABEL(pwm0));

static unsigned breathe(uint32_t time_ms, unsigned period_ms, unsigned peak)
{
    unsigned phase_ms = time_ms % period_ms;
    unsigned half_period = period_ms / 2;
    return peak * (phase_ms > half_period ? period_ms - phase_ms : phase_ms) / half_period;
}

static void show_status(bool bluetooth_ready, bool error, bool updating)
{
    if (!device_is_ready(led_pwm)) {
        return;
    }

    uint32_t now = k_uptime_get_32();
    unsigned red = 0, green = 0;
    if (atomic_get(&subscribed)) {
        green = 255;
    } else if (bluetooth_ready) {
        green = breathe(now, atomic_get(&phase) == LINK_IDLE ? 300 : 100, 0x8f);
    }
    if (updating) {
        red = breathe(now, 100, 0x4f);
    } else if (error) {
        red = breathe(now, 300, 0x4f);
    }
    const unsigned brightness[] = {red, green, breathe(now, 3000, 0x8f)};
    for (unsigned i = 0; i < ARRAY_SIZE(brightness); i++) {
        pwm_set(led_pwm, i, LED_PERIOD, LED_PERIOD * brightness[i] / 255, PWM_POLARITY_INVERTED);
    }
}

static ssize_t command_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                             const void *data, uint16_t len, uint16_t offset, uint8_t flags)
{
    ARG_UNUSED(conn);
    ARG_UNUSED(attr);
    ARG_UNUSED(flags);
    if (!offset && len == 1 && *(const char *)data == 'R') {
        atomic_set(&recenter, 1);
    }
    return len;
}

static void ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    atomic_set(&subscribed, value == BT_GATT_CCC_NOTIFY);
}

/* Four 24-bit counters and the build ID fit a default-MTU ATT read. */
static ssize_t read_diagnostics(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                void *buf, uint16_t len, uint16_t offset)
{
    uint8_t value[16];

    sys_put_le32(TRAINER_BUILD_ID, value);
    sys_put_le24((uint32_t)atomic_get(&sample_count), value + 4);
    sys_put_le24((uint32_t)atomic_get(&sensor_errors), value + 7);
    sys_put_le24((uint32_t)atomic_get(&notifications), value + 10);
    sys_put_le24((uint32_t)atomic_get(&skipped), value + 13);
    return bt_gatt_attr_read(conn, attr, buf, len, offset, value, sizeof(value));
}

BT_GATT_SERVICE_DEFINE(trainer, BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_16(0xfff0)),
                       BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_16(0xfff6),
                                              BT_GATT_CHRC_NOTIFY | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                                              BT_GATT_PERM_WRITE, NULL, command_write, NULL),
                       BT_GATT_CCC(ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
                       BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_16(0xffc1), BT_GATT_CHRC_WRITE,
                                              BT_GATT_PERM_WRITE, NULL, command_write, NULL),
                       BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_16(0xaff2), BT_GATT_CHRC_WRITE,
                                              BT_GATT_PERM_WRITE, NULL, command_write, NULL),
                       BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
                                                  BT_UUID_128_ENCODE(0x8642b24a, 0xbe7c, 0x4ec0,
                                                                     0xabc6, 0x065c43920001)),
                                              BT_GATT_CHRC_READ, BT_GATT_PERM_READ,
                                              read_diagnostics, NULL, NULL));

static const struct bt_data advertising[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
    BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xf0, 0xff),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static void connected(struct bt_conn *conn, uint8_t status)
{
    if (status) {
        atomic_set(&advertise_requested, 1);
        return;
    }
    struct bt_conn_info info;
    if (!bt_conn_get_info(conn, &info)) {
        atomic_set(&interval_us, info.le.interval_us);
    }
    phase_deadline = k_uptime_get_32() + 250;
    atomic_clear(&phy_2m);
    atomic_set(&phase, LINK_PHY);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    ARG_UNUSED(conn);
    ARG_UNUSED(reason);
    atomic_clear(&phase);
    atomic_clear(&subscribed);
    atomic_clear(&phy_2m);
    atomic_clear(&interval_us);
    atomic_set(&advertise_requested, 1);
}

static void phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *info)
{
    ARG_UNUSED(conn);
    atomic_set(&phy_2m, info->tx_phy == BT_GAP_LE_PHY_2M && info->rx_phy == BT_GAP_LE_PHY_2M);
}

static void rate_changed(struct bt_conn *conn, uint8_t status,
                         const struct bt_conn_le_conn_rate_changed *params)
{
    ARG_UNUSED(conn);
    if (!status) {
        atomic_set(&interval_us, params->interval_us);
    }
    printk("YSCI status=%u interval_us=%u\n", status,
           status ? (unsigned)atomic_get(&interval_us) : params->interval_us);
}

static void spacing_updated(struct bt_conn *conn,
                            const struct bt_conn_le_frame_space_updated *params)
{
    ARG_UNUSED(conn);
    printk("YIFS status=%u space_us=%u\n", params->status, params->frame_space);
    atomic_cas(&phase, LINK_FRAME_SPACE, params->status ? LINK_ACTIVE : LINK_RATE);
}

BT_CONN_CB_DEFINE(callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
    .le_phy_updated = phy_updated,
    .conn_rate_changed = rate_changed,
    .frame_space_updated = spacing_updated,
};

static uint16_t minimum_us;

static void update_link(struct bt_conn *conn)
{
    switch (atomic_get(&phase)) {
    case LINK_PHY:
        if (atomic_get(&phy_2m)) {
            if (!atomic_get(&sci_enabled) || !minimum_us) {
                atomic_cas(&phase, LINK_PHY, LINK_ACTIVE);
                break;
            }
            const struct bt_conn_le_frame_space_update_param spacing = {
                .phys = BT_HCI_LE_FRAME_SPACE_UPDATE_PHY_2M_MASK,
                .spacing_types = BT_CONN_LE_FRAME_SPACE_TYPES_MASK_ACL_IFS,
                .frame_space_max = 150,
            };
            atomic_set(&phase, LINK_FRAME_SPACE);
            int err = bt_conn_le_frame_space_update(conn, &spacing);
            if (err) {
                atomic_cas(&phase, LINK_FRAME_SPACE, LINK_ACTIVE);
                printk("YIFS request=%d\n", err);
            }
        } else if ((int32_t)(k_uptime_get_32() - phase_deadline) >= 0) {
            int err = bt_conn_le_phy_update(conn, BT_CONN_LE_PHY_PARAM_2M);
            phase_deadline = k_uptime_get_32() + 2000;
            if (err && err != -EALREADY && err != -EBUSY) {
                atomic_cas(&phase, LINK_PHY, LINK_ACTIVE);
                printk("YPHY request=%d\n", err);
            }
        }
        break;
    case LINK_RATE: {
        const struct bt_conn_le_conn_rate_param rate = {
            .interval_min_125us = minimum_us / 125,
            .interval_max_125us = 60,
            .subrate_min = 1,
            .subrate_max = 1,
            .supervision_timeout_10ms = 400,
            .min_ce_len_125us = BT_HCI_LE_SCI_CE_LEN_MIN_125US,
            .max_ce_len_125us = BT_HCI_LE_SCI_CE_LEN_MAX_125US,
        };
        atomic_set(&phase, LINK_ACTIVE);
        printk("YSCI request=%d min_us=%u\n", bt_conn_le_conn_rate_request(conn, &rate),
               minimum_us);
        break;
    }
    default:
        break;
    }
}

/* ST LSM6DS3TR-C, datasheet sections 4.2 and 9. */
enum imu_register {
    WHO_AM_I = 0x0f,
    CTRL1_XL = 0x10,
    CTRL2_G = 0x11,
    CTRL3_C = 0x12,
    OUTX_L_G = 0x22,
};

static int motion_init(void)
{
    if (!i2c_is_ready_dt(&imu)) {
        return -ENODEV;
    }
    uint8_t id;
    int err = i2c_reg_read_byte_dt(&imu, WHO_AM_I, &id);
    if (err || id != 0x6a) {
        return err ? err : -ENODEV;
    }

    /* Block data update, address auto-increment, 208 Hz at 4 g and 500 dps. */
    err = i2c_reg_write_byte_dt(&imu, CTRL3_C, 0x44);
    if (!err) {
        err = i2c_reg_write_byte_dt(&imu, CTRL1_XL, 0x58);
    }
    if (!err) {
        err = i2c_reg_write_byte_dt(&imu, CTRL2_G, 0x54);
    }
    return err;
}

static int read_motion(struct vector *gyro, struct vector *accel)
{
    uint8_t sample[12];
    int err = i2c_burst_read_dt(&imu, OUTX_L_G, sample, sizeof(sample));
    if (err) {
        return err;
    }
    const float gyro_scale = 0.0175f * (3.14159265359f / 180.0f);
    const float accel_scale = 0.000122f;
    *gyro = (struct vector){
        (int16_t)sys_get_le16(sample) * gyro_scale,
        -(int16_t)sys_get_le16(sample + 2) * gyro_scale,
        -(int16_t)sys_get_le16(sample + 4) * gyro_scale,
    };
    *accel = (struct vector){
        -(int16_t)sys_get_le16(sample + 6) * accel_scale,
        (int16_t)sys_get_le16(sample + 8) * accel_scale,
        (int16_t)sys_get_le16(sample + 10) * accel_scale,
    };
    return 0;
}

static void push_byte(uint8_t b, uint8_t *buf, size_t *length)
{
    if (b == 0x7e || b == 0x7d) {
        buf[(*length)++] = 0x7d;
        b ^= 0x20;
    }
    buf[(*length)++] = b;
}

static size_t encode(uint8_t *buf)
{
    uint8_t raw[13] = {0x80};
    for (size_t i = 0, j = 1; i < 8; i += 2, j += 3) {
        uint16_t a = channels[i], b = channels[i + 1];
        raw[j] = a;
        raw[j + 1] = ((a >> 4) & 0xf0) | ((b >> 4) & 0xf);
        raw[j + 2] = ((b << 4) & 0xf0) | (b >> 8);
    }
    uint8_t checksum = 0;
    size_t length = 0;
    buf[length++] = 0x7e;
    for (size_t i = 0; i < ARRAY_SIZE(raw); i++) {
        checksum ^= raw[i];
        push_byte(raw[i], buf, &length);
    }
    push_byte(checksum, buf, &length);
    buf[length++] = 0x7e;
    return length;
}

static void notified(struct bt_conn *conn, void *user_data)
{
    ARG_UNUSED(conn);
    ARG_UNUSED(user_data);
    atomic_clear(&in_flight);
}

static int notify(struct bt_conn *conn, const uint8_t *data, size_t length)
{
    if (length > bt_gatt_get_mtu(conn) - 3U) {
        return -EMSGSIZE;
    }
    if (!atomic_cas(&in_flight, 0, 1)) {
        return -EAGAIN;
    }
    struct bt_gatt_notify_params params = {
        .attr = &trainer.attrs[2],
        .data = data,
        .len = length,
        .func = notified,
    };
    int err = bt_gatt_notify_cb(conn, &params);
    if (err) {
        atomic_clear(&in_flight);
    }
    return err;
}

static void exchanged(struct bt_conn *conn, uint8_t err, struct bt_gatt_exchange_params *params)
{
    ARG_UNUSED(conn);
    ARG_UNUSED(err);
    ARG_UNUSED(params);
}

static struct bt_gatt_exchange_params exchange = {.func = exchanged};

static unsigned channel_displacement(void)
{
    unsigned displacement = 0;
    for (size_t i = 0; i < ARRAY_SIZE(stationary); i++) {
        displacement = MAX(displacement, (unsigned)abs((int)channels[i] - stationary[i]));
    }
    return displacement;
}

static void motion_response(uint32_t sample_us, uint32_t fusion_us)
{
    if (!moving) {
        return;
    }
    if (sample_us == onset_us) {
        onset_fusion_us = fusion_us;
    }
    unsigned displacement = channel_displacement();
    if (displacement >= 1 && !first_count_us) {
        first_count_us = sample_us;
    }
    if (displacement >= CHANNEL_THRESHOLD && !three_counts_us) {
        three_counts_us = sample_us;
        if (active_trace) {
            active_trace->three_counts_us = sample_us;
            moving = false;
        }
    }
}

static void send_channels(struct bt_conn *conn, uint32_t sample_us, bool injected)
{
    if (!atomic_get(&subscribed)) {
        return;
    }
    if (!exchange_requested) {
        exchange_requested = true;
        bt_gatt_exchange_mtu(conn, &exchange);
    }
    if (!boot_sent) {
        const uint8_t crlf[] = {'\r', '\n'};
        boot_sent = notify(conn, crlf, sizeof(crlf)) == 0;
        return;
    }
    bool tag = moving && !active_trace && channel_displacement() >= trace_threshold;
    uint8_t sequence = next_sequence % 255 + 1;
    if (tag || injected) {
        channels[7] = 1000 + sequence;
    }
    uint8_t buffer[30];
    size_t size = encode(buffer);
    channels[7] = NEUTRAL;
    uint32_t notify_us = injected ? now_us() : 0;
    int result = notify(conn, buffer, size);
    if (injected) {
        next_sequence = sequence;
        printk("YINJECT %u %u %u %u %d\n", sequence, sample_us, notify_us, channels[0], result);
    }
    if (result) {
        atomic_inc(&skipped);
        if (tag) {
            rejected_notifications++;
        }
        return;
    }
    atomic_inc(&notifications);
    if (tag) {
        next_sequence = sequence;
        active_trace = &traces[trace_count++ % TRACE_SIZE];
        *active_trace = (struct trace){
            .onset_us = onset_us,
            .sample_us = sample_us,
            .sequence = sequence,
            .channels = {channels[0], channels[1], channels[2]},
            .first_count_us = first_count_us,
            .three_counts_us = three_counts_us,
            .onset_fusion_us = onset_fusion_us,
            .rejected_notifications = rejected_notifications,
        };
        moving = !three_counts_us;
        quiet_samples = 0;
    }
}

static void motion_trace(struct vector gyro, uint32_t sample_us)
{
    if (!armed) {
        return;
    }
    if (moving && sample_us - onset_us > MOTION_WINDOW_US) {
        moving = false;
        quiet_samples = 0;
    }
    if (moving) {
        return;
    }
    float speed = orientation_speed(gyro);
    if (speed < QUIET_THRESHOLD) {
        if (quiet_samples < QUIET_SAMPLES) {
            quiet_samples++;
        }
        if (quiet_samples == QUIET_SAMPLES) {
            memcpy(stationary, channels, sizeof(stationary));
        }
    } else if (quiet_samples == QUIET_SAMPLES && speed >= MOTION_THRESHOLD) {
        moving = true;
        onset_us = sample_us;
        first_count_us = 0;
        three_counts_us = 0;
        onset_fusion_us = 0;
        rejected_notifications = 0;
        active_trace = NULL;
        motion_triggers++;
    } else if (quiet_samples < QUIET_SAMPLES) {
        quiet_samples = 0;
    }
}

static void disconnect_peer(struct bt_conn *conn, void *unused)
{
    ARG_UNUSED(unused);
    bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static struct vector latest_accel;
#ifdef YACHT_MAG_CALIBRATED
static bool magnetic_assist = true;
static uint32_t magnetic_used;
static uint32_t mag_trace_start;
static bool mag_trace_requested;
#ifdef YACHT_MAG_STEP_TEST
static uint32_t step_started_ms, step_sample_ms, step_last_valid_ms;
static bool step_running;

static void stop_step(void)
{
    step_running = false;
    orientation_stop_yaw_step();
}
#endif
static struct {
    struct heading_comparison angles;
    uint32_t sequence, mag_ms, imu_ms;
    bool slow;
} heading_trace;
#ifdef YACHT_MOTION_TRACE
static uint32_t last_motion_poll_ms;
static bool motion_trace_running;
static struct {
    uint32_t applied, fast, stale, field, acceleration, dip, held, inactive;
} magnetic_window;
#endif
#endif

static void usb_commands(void)
{
    static char command[24];
    static size_t length;
    unsigned char ch;
    while (yacht_usb_rx_read(&ch)) {
        if (ch != '\r' && ch != '\n') {
            if (length < sizeof(command) - 1) {
                command[length++] = ch;
            }
            continue;
        }
        command[length] = 0;
        length = 0;
        if (!strcmp(command, "T")) {
            printk("YTIME %u\n", now_us());
        } else if (!strcmp(command, "MAG")) {
            struct magnetic_sample sample = magnetometer_latest();
            printk("YMAG id=%02x addr=%02x err=%d seq=%u age=%u x=%d y=%d z=%d ax=%d ay=%d az=%d\n",
                   sample.id, sample.address, sample.error, sample.sequence,
                   k_uptime_get_32() - sample.time_ms, sample.x, sample.y, sample.z,
                   (int)(latest_accel.x * 1000), (int)(latest_accel.y * 1000),
                   (int)(latest_accel.z * 1000));
        } else if (!strcmp(command, "MAGSTAT")) {
#ifdef YACHT_MAG_CALIBRATED
            printk("YMAGSTAT calibrated=1 enabled=%d used=%u heading_cd=%d\n",
                   magnetic_assist, magnetic_used, orientation_magnetic_heading());
#else
            printk("YMAGSTAT calibrated=0 enabled=0 used=0 heading_cd=-1\n");
#endif
#ifdef YACHT_MAG_CALIBRATED
        } else if (!strcmp(command, "MAGDIAG")) {
            uint32_t now_ms = k_uptime_get_32();
            mag_trace_start = now_ms;
            mag_trace_requested = true;
            uint32_t age = now_ms - heading_trace.mag_ms;
            bool valid = heading_trace.sequence && age <= 100 &&
                         heading_trace.angles.fused_cd >= 0;
            const struct heading_comparison *angles = &heading_trace.angles;
            printk("YMAGDIAG enabled=%d valid=%d slow=%d seq=%u mag_ms=%u imu_ms=%u "
                   "age_ms=%u mag_cd=%d imu_cd=%d fused_cd=%d residual_cd=%d "
                   "imu_error_cd=%d correction_cd=%d slew_cdps=%d\n",
                   magnetic_assist, valid, heading_trace.slow, heading_trace.sequence,
                   heading_trace.mag_ms, heading_trace.imu_ms, age,
                   angles->magnetic_cd, angles->imu_cd, angles->fused_cd,
                   angles->residual_cd, angles->imu_error_cd, angles->correction_cd,
                   angles->slew_cdps);
#ifdef YACHT_MAG_STEP_TEST
        } else if (!strcmp(command, "MAGSTEP")) {
            uint32_t now_ms = k_uptime_get_32();
            if (!step_running && magnetic_assist && step_last_valid_ms &&
                now_ms - step_last_valid_ms < 100 && orientation_start_yaw_step()) {
                step_started_ms = now_ms;
                step_sample_ms = now_ms;
                step_running = true;
                printk("YMAGSTEP started=1 offset_cd=4500\n");
            } else {
                printk("YMAGSTEP started=0 offset_cd=0\n");
            }
        } else if (!strcmp(command, "MAGSTEP?")) {
            struct yaw_step_reading reading = orientation_read_yaw_step();
            printk("YMAGSTEPSAMPLE active=%d sample_ms=%u samples=%u residual_cd=%d "
                   "live_residual_cd=%d slew_cdps=%d\n",
                   step_running, step_sample_ms - step_started_ms, reading.samples,
                   reading.residual_cd, reading.live_residual_cd, reading.slew_cdps);
        } else if (!strcmp(command, "MAGSTEPSTOP")) {
            stop_step();
            printk("YMAGSTEP stopped=1\n");
#endif
#ifdef YACHT_MOTION_TRACE
        } else if (!strcmp(command, "HTTRACE") || !strcmp(command, "HTSTOP")) {
            bool enable = !strcmp(command, "HTTRACE");
            motion_trace_running = enable;
            last_motion_poll_ms = k_uptime_get_32();
            struct motion_reading motion = orientation_read_motion(enable);
            const struct heading_comparison *angles = &heading_trace.angles;
            bool heading_valid = heading_trace.sequence &&
                                 last_motion_poll_ms - heading_trace.mag_ms <= 100 &&
                                 angles->fused_cd >= 0;
            printk("YHT ms=%u imu=%u peak=%u gx=%d gy=%d gz=%d accel=%d gravity=%d "
                   "roll=%d pitch=%d yaw=%d ar=%d ap=%d mag_used=%u mag_fast=%u "
                   "mag_stale=%u mag_field=%u mag_accel=%u mag_dip=%u mag_held=%u mag_other=%u "
                   "heading_valid=%d mag=%d imu_yaw=%d fused=%d residual=%d slew=%d mag_weight=%d\n",
                   last_motion_poll_ms, motion.samples, motion.gyro_peak_cdps,
                   motion.gyro_x_cdps, motion.gyro_y_cdps, motion.gyro_z_cdps,
                   motion.accel_mg, motion.gravity_error_milli, motion.roll_cd,
                   motion.pitch_cd, motion.yaw_cd, motion.accel_roll_corr_udeg,
                   motion.accel_pitch_corr_udeg, magnetic_window.applied, magnetic_window.fast,
                   magnetic_window.stale, magnetic_window.field, magnetic_window.acceleration,
                   magnetic_window.dip, magnetic_window.held, magnetic_window.inactive,
                   heading_valid, angles->magnetic_cd, angles->imu_cd, angles->fused_cd,
                   angles->residual_cd, angles->slew_cdps, angles->weight_pct);
            memset(&magnetic_window, 0, sizeof(magnetic_window));
#endif
        } else if (!strcmp(command, "MAGON") || !strcmp(command, "MAGOFF")) {
            magnetic_assist = !strcmp(command, "MAGON");
#ifdef YACHT_MAG_STEP_TEST
            if (!magnetic_assist) {
                stop_step();
            }
#endif
            printk("YMAGSTAT calibrated=1 enabled=%d used=%u heading_cd=%d\n",
                   magnetic_assist, magnetic_used, orientation_magnetic_heading());
#endif
        } else if (!strcmp(command, "STATUS")) {
            printk("YACHT interval_us=%ld phy2m=%ld sci=%ld phase=%ld ccc=%ld "
                   "samples=%u errors=%u sent=%u skipped=%u channels=%u,%u,%u events=%u "
                   "triggers=%u quiet=%u\n",
                   (long)atomic_get(&interval_us), (long)atomic_get(&phy_2m),
                   (long)atomic_get(&sci_enabled), (long)atomic_get(&phase),
                   (long)atomic_get(&subscribed), (unsigned)atomic_get(&sample_count),
                   (unsigned)atomic_get(&sensor_errors), (unsigned)atomic_get(&notifications),
                   (unsigned)atomic_get(&skipped), channels[0], channels[1], channels[2], trace_count, motion_triggers,
                   quiet_samples);
        } else if (!strcmp(command, "ARM") || !strcmp(command, "ARM1") ||
                   !strcmp(command, "STOP")) {
            armed = strcmp(command, "STOP") != 0;
            trace_threshold = !strcmp(command, "ARM1") ? 1 : CHANNEL_THRESHOLD;
            moving = false;
            quiet_samples = 0;
            printk("YTRACE armed=%d\n", armed);
        } else if (!strcmp(command, "DETAIL")) {
            uint32_t first = trace_count > TRACE_SIZE ? trace_count - TRACE_SIZE : 0;
            for (uint32_t i = first; i < trace_count; i++) {
                const struct trace *e = &traces[i % TRACE_SIZE];
                printk("D %u %u %u %u %u %u\n", e->sequence, e->onset_us, e->first_count_us,
                       e->three_counts_us, e->onset_fusion_us, e->rejected_notifications);
            }
            printk("YDETAIL END\n");
        } else if (!strcmp(command, "TRACE")) {
            uint32_t first = trace_count > TRACE_SIZE ? trace_count - TRACE_SIZE : 0;
            for (uint32_t i = first; i < trace_count; i++) {
                const struct trace *event = &traces[i % TRACE_SIZE];
                printk("Y %u %u %u %u %u %u\n", event->sequence, event->onset_us, event->sample_us,
                       event->channels[0], event->channels[1], event->channels[2]);
            }
            printk("YTRACE END\n");
        } else if (!strcmp(command, "LEGACY") || !strcmp(command, "SCI")) {
            atomic_set(&sci_enabled, !strcmp(command, "SCI"));
            bt_conn_foreach(BT_CONN_TYPE_LE, disconnect_peer, NULL);
        } else if (!strcmp(command, "INJECT")) {
            inject_pending = !armed && boot_sent && atomic_get(&subscribed);
            if (!inject_pending) {
                printk("YINJECT BUSY\n");
            }
        } else if (!strcmp(command, "CAL")) {
            atomic_set(&recalibrate, 1);
        } else if (!strcmp(command, "CENTER")) {
            atomic_set(&recenter, 1);
        } else if (!strcmp(command, "UF2")) {
            for (int i = 0; i < 10; i++) {
                show_status(true, false, true);
                k_sleep(K_MSEC(10));
            }
            NRF_POWER->GPREGRET = 0x57;
            sys_reboot(SYS_REBOOT_COLD);
        }
    }
}

static void find_connected(struct bt_conn *candidate, void *data)
{
    struct bt_conn **result = data;
    struct bt_conn_info info;
    if (!*result && !bt_conn_get_info(candidate, &info) && info.state == BT_CONN_STATE_CONNECTED) {
        *result = bt_conn_ref(candidate);
    }
}

int main(void)
{
    int usb_error = yacht_usb_rx_start(console);
    if (usb_error) {
        printk("YACHT USB setup=%d\n", usb_error);
    }
    struct vector accumulated = {0}, gyro, accel;
    uint32_t calibration_samples = 0;
    for (int i = 0; i < 400; i++) {
        show_status(false, false, false);
        usb_commands();
        k_sleep(K_MSEC(5));
    }
    printk("YACHT boot\n");
    int err = bt_enable(NULL);
    if (err) {
        printk("YACHT Bluetooth startup err=%d\n", err);
        while (true) {
            show_status(false, true, false);
            usb_commands();
            k_sleep(K_MSEC(10));
        }
    }
    err = bt_conn_le_read_min_conn_interval(&minimum_us);
    printk("YACHT SCI minimum_us=%u result=%d\n", minimum_us, err);
    gpio_pin_configure(gpio0, 28, GPIO_INPUT | GPIO_PULL_UP);
    int imu_error = motion_init();
    printk("YACHT IMU startup=%d\n", imu_error);
    atomic_set(&advertise_requested, 1);

    int64_t next = k_uptime_ticks();
    uint32_t last_sample = now_us();
    uint32_t next_led_ms = 0;
    bool sensor_failed = false;
    while (true) {
        usb_commands();
        if (atomic_cas(&recalibrate, 1, 0)) {
            accumulated = (struct vector){0};
            calibration_samples = 0;
            moving = false;
            quiet_samples = 0;
        }
        if (atomic_cas(&advertise_requested, 1, 0)) {
            boot_sent = false;
            exchange_requested = false;
            err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, advertising, ARRAY_SIZE(advertising), NULL,
                                  0);
            if (err && err != -EALREADY) {
                atomic_set(&advertise_requested, 1);
            }
        }

        struct bt_conn *conn = NULL;
        if (atomic_get(&phase)) {
            bt_conn_foreach(BT_CONN_TYPE_LE, find_connected, &conn);
        }
        if (conn) {
            update_link(conn);
        }
        bool injected = false;
        if (!imu_error && !read_motion(&gyro, &accel)) {
            latest_accel = accel;
            sensor_failed = false;
            uint32_t sample_us = now_us();
            float dt = CLAMP(sample_us - last_sample, 1000, 20000) / 1.0e6f;
            last_sample = sample_us;
            atomic_inc(&sample_count);
            if (calibration_samples < 200) {
                accumulated.x += gyro.x;
                accumulated.y += gyro.y;
                accumulated.z += gyro.z;
                if (++calibration_samples == 200) {
                    orientation_calibrate((struct vector){
                        accumulated.x / 200,
                        accumulated.y / 200,
                        accumulated.z / 200,
                    });
                    orientation_recenter(accel);
#ifdef YACHT_MAG_CALIBRATED
                    heading_trace.sequence = 0;
#ifdef YACHT_MAG_STEP_TEST
                    step_last_valid_ms = 0;
                    stop_step();
#endif
#endif
                }
            } else {
                static bool reset_pressed;
                bool pressed = gpio_pin_get(gpio0, 28) == 0;
                if (atomic_cas(&recenter, 1, 0) || (pressed && !reset_pressed)) {
                    orientation_recenter(accel);
#ifdef YACHT_MAG_CALIBRATED
                    heading_trace.sequence = 0;
#ifdef YACHT_MAG_STEP_TEST
                    step_last_valid_ms = 0;
                    stop_step();
#endif
#endif
                    moving = false;
                    quiet_samples = 0;
                }
                reset_pressed = pressed;
                if (inject_pending) {
                    inject_pending = false;
                    injected = conn && atomic_get(&subscribed);
                    if (injected) {
                        gyro = orientation_simulated_gyro(next_sequence % 2 ? -4.0f : 4.0f);
                    } else {
                        printk("YINJECT BUSY\n");
                    }
                }
                motion_trace(gyro, sample_us);
                uint32_t fusion_start_us = moving && sample_us == onset_us ? now_us() : 0;
#ifdef YACHT_MAG_CALIBRATED
                static uint32_t magnetic_sequence;
                static uint32_t orientation_ms;
                uint32_t current_ms = k_uptime_get_32();
                bool trace = mag_trace_requested && current_ms - mag_trace_start <= 2000;
#ifdef YACHT_MOTION_TRACE
                if (motion_trace_running && current_ms - last_motion_poll_ms > 1000) {
                    motion_trace_running = false;
                    orientation_read_motion(false);
                    memset(&magnetic_window, 0, sizeof(magnetic_window));
                }
                trace = trace || motion_trace_running;
#endif
                if ((magnetic_assist || trace) && !injected) {
                    struct vector field;
                    float magnetic_dt;
                    uint32_t field_ms;
                    enum magnetic_sample_result result = magnetometer_heading_sample(
                        accel, &magnetic_sequence, &field, &magnetic_dt, &field_ms);
#ifdef YACHT_MOTION_TRACE
                    if (motion_trace_running) {
                        switch (result) {
                        case MAG_STALE: magnetic_window.stale++; break;
                        case MAG_FIELD: magnetic_window.field++; break;
                        case MAG_ACCELERATION: magnetic_window.acceleration++; break;
                        case MAG_DIP: magnetic_window.dip++; break;
                        default: break;
                        }
                    }
#endif
                    if (result != MAG_NO_SAMPLE && result != MAG_VALID) {
                        orientation_suspend_compass();
                    }
                    if (result == MAG_VALID) {
                        float speed = orientation_speed(gyro);
                        bool slow = speed < 0.6981317f;
                        float weight = orientation_compass_weight(accel, speed);
                        struct heading_comparison *angles = trace && (slow || heading_trace.sequence)
                                                                 ? &heading_trace.angles : NULL;
                        if (angles) {
                            angles->fused_cd = -1;
                            heading_trace.sequence = magnetic_sequence;
                            heading_trace.mag_ms = field_ms;
                            heading_trace.imu_ms = orientation_ms;
                            heading_trace.slow = slow;
                        }
                        float applied = orientation_correct_heading(field, magnetic_dt,
                                                                   magnetic_assist, weight, angles);
#ifdef YACHT_MOTION_TRACE
                        if (motion_trace_running) {
                            if (!slow) {
                                magnetic_window.fast++;
                            } else if (applied > 0.0f) {
                                magnetic_window.applied++;
                            } else if (magnetic_assist) {
                                magnetic_window.held++;
                            } else {
                                magnetic_window.inactive++;
                            }
                        }
#endif
                        if (applied > 0.0f) {
                            magnetic_used++;
#ifdef YACHT_MAG_STEP_TEST
                            step_last_valid_ms = current_ms;
                            if (step_running) {
                                step_sample_ms = current_ms;
                            }
#endif
                        }
                    }
                }
#ifdef YACHT_MAG_STEP_TEST
                if (step_running && current_ms - step_started_ms >= 75000) {
                    stop_step();
                }
#endif
                orientation_ms = current_ms;
#endif
                orientation_update(gyro, accel, dt, channels);
                if (moving) {
                    motion_response(sample_us, fusion_start_us ? now_us() - fusion_start_us : 0);
                }
            }
            if (conn) {
                send_channels(conn, sample_us, injected);
            }
        } else {
            atomic_inc(&sensor_errors);
            sensor_failed = true;
        }
        uint32_t now_ms = k_uptime_get_32();
        if ((int32_t)(now_ms - next_led_ms) >= 0) {
            show_status(true, sensor_failed, false);
            next_led_ms = now_ms + 10;
        }
        if (conn) {
            bt_conn_unref(conn);
        }
        next += k_us_to_ticks_near64(SAMPLE_PERIOD_US);
        if (next < k_uptime_ticks()) {
            next = k_uptime_ticks();
        }
        k_sleep(K_TIMEOUT_ABS_TICKS(next));
    }
}
