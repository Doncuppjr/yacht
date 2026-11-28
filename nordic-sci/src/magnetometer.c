#include "magnetometer.h"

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

static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(xiao_i2c));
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

static int configure(uint8_t *id)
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

static void read_magnetometer(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);
    struct magnetic_sample sample = {0};
    bool configured = false;
    while (true) {
        if (!configured) {
            sample.error = configure(&sample.id);
            if (sample.error) {
                publish(&sample);
                k_sleep(K_SECONDS(1));
                continue;
            }
            configured = true;
        }

        uint8_t status;
        int err = i2c_reg_read_byte(bus, QMC_ADDRESS, QMC_STATUS, &status);
        if (!err && (status & (QMC_READY | QMC_OVERFLOW))) {
            uint8_t raw[6];
            err = i2c_burst_read(bus, QMC_ADDRESS, QMC_DATA, raw, sizeof(raw));
            if (!err && (status & QMC_OVERFLOW)) {
                sample.error = -ERANGE;
                publish(&sample);
            } else if (!err) {
                sample.x = (int16_t)sys_get_le16(&raw[0]);
                sample.y = (int16_t)sys_get_le16(&raw[2]);
                sample.z = (int16_t)sys_get_le16(&raw[4]);
                sample.error = 0;
                sample.sequence++;
                sample.time_ms = k_uptime_get_32();
                publish(&sample);
            }
        }

        if (err) {
            sample.error = err;
            publish(&sample);
            configured = false;
            k_sleep(K_SECONDS(1));
        } else {
            k_sleep(K_MSEC(10));
        }
    }
}

/* The IMU and BLE trainer path never wait on the external bus. */
K_THREAD_DEFINE(yacht_magnetometer, 1024, read_magnetometer, NULL, NULL, NULL,
                K_LOWEST_APPLICATION_THREAD_PRIO, 0, 3000);

#ifdef YACHT_MAG_CALIBRATED
#include "yacht_mag_calibration.h"
#include <math.h>

enum magnetic_sample_result magnetometer_heading_sample(struct vector accel, uint32_t *sequence,
                                 struct vector *field, float *dt, uint32_t *time_ms)
{
    struct magnetic_sample sample = magnetometer_latest();
    if (!sample.sequence || sample.sequence == *sequence) {
        return MAG_NO_SAMPLE;
    }
    uint32_t samples_elapsed = sample.sequence - *sequence;
    *sequence = sample.sequence;
    if (sample.error || k_uptime_get_32() - sample.time_ms > 40) {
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
