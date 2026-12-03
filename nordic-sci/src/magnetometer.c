#include "magnetometer.h"
#include "bmm350.h"

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#define QMC_ADDRESS 0x0d
#define QMC_DATA 0x00
#define QMC_STATUS 0x06
#define QMC_CONTROL_1 0x09
#define QMC_SET_RESET 0x0b
#define QMC_CHIP_ID 0x0d
#define QMC_EXPECTED_ID 0xff
#define QMC_READY BIT(0)
#define QMC_OVERFLOW BIT(1)
/* OSR 512, +/- 2 G, 50 Hz, continuous measurement. */
#define QMC_CONTINUOUS 0x05
#define BMM_COUNTS_PER_MICROTESLA 100

static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(xiao_i2c));
static uint8_t bmm_address;
static struct k_spinlock sample_lock;
static struct magnetic_sample latest = {.error = -EAGAIN};

struct magnetic_sample magnetometer_latest(void)
{
    k_spinlock_key_t key = k_spin_lock(&sample_lock);
    struct magnetic_sample sample = latest;
    k_spin_unlock(&sample_lock, key);
    return sample;
}

static void publish(const struct magnetic_sample *sample)
{
    k_spinlock_key_t key = k_spin_lock(&sample_lock);
    latest = *sample;
    k_spin_unlock(&sample_lock, key);
}

static int configure_qmc(uint8_t *id)
{
    if (!device_is_ready(bus)) {
        return -ENODEV;
    }
    int err = i2c_reg_read_byte(bus, QMC_ADDRESS, QMC_CHIP_ID, id);
    if (err) {
        return err;
    }
    if (*id != QMC_EXPECTED_ID) {
        return -ENODEV;
    }
    err = i2c_reg_write_byte(bus, QMC_ADDRESS, QMC_SET_RESET, 0x01);
    return err ? err : i2c_reg_write_byte(bus, QMC_ADDRESS, QMC_CONTROL_1, QMC_CONTINUOUS);
}

static int read_qmc(struct magnetic_sample *sample)
{
    uint8_t status;
    int err = i2c_reg_read_byte(bus, QMC_ADDRESS, QMC_STATUS, &status);
    if (err) {
        return err;
    }
    if (!(status & (QMC_READY | QMC_OVERFLOW))) {
        return -EAGAIN;
    }
    uint8_t raw[6];
    err = i2c_burst_read(bus, QMC_ADDRESS, QMC_DATA, raw, sizeof(raw));
    if (err) {
        return err;
    }
    if (status & QMC_OVERFLOW) {
        return -ERANGE;
    }
    sample->x = (int16_t)sys_get_le16(&raw[0]);
    sample->y = (int16_t)sys_get_le16(&raw[2]);
    sample->z = (int16_t)sys_get_le16(&raw[4]);
    return 0;
}

/* SensorAPI handles the BMM350's two I2C dummy bytes and factory compensation. */
static BMM350_INTF_RET_TYPE bmm_read(uint8_t reg, uint8_t *data, uint32_t len, void *context)
{
    return i2c_write_read(bus, *(const uint8_t *)context, &reg, 1, data, len) ? -1 : 0;
}

static BMM350_INTF_RET_TYPE bmm_write(uint8_t reg, const uint8_t *data, uint32_t len, void *context)
{
    uint8_t buffer[8];
    if (len >= sizeof(buffer)) {
        return -1;
    }
    buffer[0] = reg;
    memcpy(&buffer[1], data, len);
    return i2c_write(bus, buffer, len + 1, *(const uint8_t *)context) ? -1 : 0;
}

static void bmm_delay(uint32_t us, void *context)
{
    ARG_UNUSED(context);
    k_usleep(us);
}

static struct bmm350_dev bmm = {
    .read = bmm_read, .write = bmm_write, .delay_us = bmm_delay, .intf_ptr = &bmm_address,
};

static int configure_compass(struct magnetic_sample *sample)
{
    if (!device_is_ready(bus)) {
        return -ENODEV;
    }
    const uint8_t addresses[] = {BMM350_I2C_ADSEL_SET_LOW, BMM350_I2C_ADSEL_SET_HIGH};
    for (size_t i = 0; i < ARRAY_SIZE(addresses); i++) {
        bmm_address = addresses[i];
        uint8_t id;
        if (bmm350_get_regs(BMM350_REG_CHIP_ID, &id, 1, &bmm) || id != BMM350_CHIP_ID) {
            continue;
        }
        sample->id = id;
        sample->address = bmm_address;
        int err = bmm350_init(&bmm);
        if (!err) {
            err = bmm350_set_odr_performance(BMM350_DATA_RATE_100HZ, BMM350_AVERAGING_2, &bmm);
        }
        if (!err) {
            err = bmm350_set_powermode(BMM350_NORMAL_MODE, &bmm);
        }
        return err ? -EIO : 0;
    }
    sample->id = 0;
    sample->address = QMC_ADDRESS;
    return configure_qmc(&sample->id);
}

static int read_bmm(struct magnetic_sample *sample)
{
    struct bmm350_mag_temp_data data;
    if (bmm350_get_compensated_mag_xyz_temp_data(&data, &bmm)) {
        return -EIO;
    }
    sample->x = data.x * BMM_COUNTS_PER_MICROTESLA;
    sample->y = data.y * BMM_COUNTS_PER_MICROTESLA;
    sample->z = data.z * BMM_COUNTS_PER_MICROTESLA;
    return 0;
}

static void read_magnetometer(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);
    struct magnetic_sample sample = {0};
    bool configured = false;
    while (true) {
        if (!configured) {
            sample.error = configure_compass(&sample);
            if (sample.error) {
                publish(&sample);
                k_sleep(K_SECONDS(1));
                continue;
            }
            configured = true;
        }

        bool is_bmm = sample.id == BMM350_CHIP_ID;
        int err = is_bmm ? read_bmm(&sample) : read_qmc(&sample);
        if (err != -EAGAIN) {
            sample.error = err;
            if (!err) {
                sample.sequence++;
                sample.time_ms = k_uptime_get_32();
            }
            publish(&sample);
        }
        if (err && err != -EAGAIN && err != -ERANGE) {
            configured = false;
            k_sleep(K_SECONDS(1));
        } else {
            k_sleep(K_MSEC(is_bmm ? 20 : 10));
        }
    }
}

/* The IMU and BLE trainer path never wait on the external bus. */
K_THREAD_DEFINE(yacht_magnetometer, 2048, read_magnetometer, NULL, NULL, NULL,
                K_LOWEST_APPLICATION_THREAD_PRIO, 0, 3000);

#ifdef YACHT_MAG_CALIBRATED
#include "yacht_mag_calibration.h"
#include <math.h>

/* Headers generated before sensor tagging were for the QMC5883L. */
#ifndef YACHT_MAG_CALIBRATION_SENSOR_ID
#define YACHT_MAG_CALIBRATION_SENSOR_ID QMC_EXPECTED_ID
#endif

enum magnetic_sample_result magnetometer_heading_sample(struct vector accel, uint32_t *sequence,
                                 struct vector *field, float *dt, uint32_t *time_ms)
{
    struct magnetic_sample sample = magnetometer_latest();
    if (!sample.sequence || sample.sequence == *sequence) {
        return MAG_NO_SAMPLE;
    }
    uint32_t samples_elapsed = sample.sequence - *sequence;
    *sequence = sample.sequence;
    if (sample.error || sample.id != YACHT_MAG_CALIBRATION_SENSOR_ID ||
        k_uptime_get_32() - sample.time_ms > 40) {
        return MAG_STALE;
    }

    const float raw[] = {
        sample.x - magnetic_bias[0],
        sample.y - magnetic_bias[1],
        sample.z - magnetic_bias[2],
    };
    float corrected[3];
    for (int i = 0; i < 3; i++) {
        corrected[i] = magnetic_transform[i][0] * raw[0] +
                       magnetic_transform[i][1] * raw[1] +
                       magnetic_transform[i][2] * raw[2];
    }
    float field_length = sqrtf(corrected[0] * corrected[0] + corrected[1] * corrected[1] +
                               corrected[2] * corrected[2]);
    float gravity = sqrtf(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);
    if (field_length < 0.8f || field_length > 1.2f) {
        return MAG_FIELD;
    }
    if (gravity < 0.94f || gravity > 1.06f) {
        return MAG_ACCELERATION;
    }
    float dip = (corrected[0] * accel.x + corrected[1] * accel.y + corrected[2] * accel.z) /
                (field_length * gravity);
    if (fabsf(dip - magnetic_dip) > 0.12f) {
        return MAG_DIP;
    }
    *field = (struct vector){corrected[0], corrected[1], corrected[2]};
    *dt = MIN(samples_elapsed, 2U) * 0.020f;
    *time_ms = sample.time_ms;
    return MAG_VALID;
}
#endif
