#include "orientation.h"

#include <math.h>
#include <zephyr/sys/util.h>

#ifdef YACHT_HEAD_MOUNT_CALIBRATED
#include "yacht_head_mount.h"
#endif

struct quaternion {
    float w, x, y, z;
};

static struct quaternion q = {1, 0, 0, 0};
static struct quaternion offset = {1, 0, 0, 0};
static struct vector bias;

#ifdef YACHT_MOTION_TRACE
static struct motion_reading motion_reading;
static bool trace_motion;

struct motion_reading orientation_read_motion(bool enabled)
{
    struct motion_reading reading = motion_reading;
    motion_reading = (struct motion_reading){0};
    trace_motion = enabled;
    return reading;
}
#endif

#ifdef YACHT_MAG_CALIBRATED
static struct vector heading_reference;
static bool heading_ready;
static float applied_heading_correction;
static float heading_weight;
#ifdef YACHT_MAG_STEP_TEST
static struct quaternion test_attitude;
static struct yaw_step_reading test_reading;
static bool test_active;
static void measure_yaw_step(struct vector field, float dt, float live_error, float weight);
#endif
#endif

static struct quaternion normalized(struct quaternion a)
{
    float norm = sqrtf(a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z);
    if (norm > 0.00001f) {
        a.w /= norm;
        a.x /= norm;
        a.y /= norm;
        a.z /= norm;
    }
    return a;
}

static struct vector rotate(struct quaternion a, struct vector v)
{
    struct vector t = {
        2 * (a.y * v.z - a.z * v.y),
        2 * (a.z * v.x - a.x * v.z),
        2 * (a.x * v.y - a.y * v.x),
    };
    return (struct vector){
        v.x + a.w * t.x + a.y * t.z - a.z * t.y,
        v.y + a.w * t.y + a.z * t.x - a.x * t.z,
        v.z + a.w * t.z + a.x * t.y - a.y * t.x,
    };
}

void orientation_calibrate(struct vector value) { bias = value; }

void orientation_recenter(struct vector a)
{
    float norm = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    if (norm <= 0.00001f) {
        return;
    }
    float w = 1 + a.z / norm;
    offset = w < 0.00001f ? (struct quaternion){0, 1, 0, 0}
                          : normalized((struct quaternion){w, a.y / norm, -a.x / norm, 0});
#ifdef YACHT_HEAD_MOUNT_CALIBRATED
    /* Align the leveled pitch and roll axes to the goggles before fusion. */
    const struct quaternion level = offset;
    offset = (struct quaternion){
        head_mount_half_cos * level.w - head_mount_half_sin * level.z,
        head_mount_half_cos * level.x - head_mount_half_sin * level.y,
        head_mount_half_cos * level.y + head_mount_half_sin * level.x,
        head_mount_half_cos * level.z + head_mount_half_sin * level.w,
    };
#endif
    q = (struct quaternion){1, 0, 0, 0};
#ifdef YACHT_MAG_CALIBRATED
    orientation_clear_heading();
#endif
}

static struct vector corrected(struct vector g)
{
    return (struct vector){g.x - bias.x, g.y - bias.y, g.z - bias.z};
}

struct vector orientation_simulated_gyro(float roll_rate)
{
    return (struct vector){bias.x + roll_rate, bias.y, bias.z};
}

float orientation_speed(struct vector g)
{
    g = corrected(g);
    return sqrtf(g.x * g.x + g.y * g.y + g.z * g.z);
}

static uint16_t channel(float angle)
{
    return CLAMP((int)(1500.0f + angle * (512.0f / 3.14159265359f)), 988, 2012);
}

static struct quaternion integrate(struct quaternion attitude, struct vector g,
                                   struct vector a, float dt, bool observe)
{
#ifndef YACHT_MOTION_TRACE
    ARG_UNUSED(observe);
#endif
    const float w = attitude.w, x = attitude.x, y = attitude.y, z = attitude.z;
    struct quaternion rate = {
        -(x * g.x + y * g.y + z * g.z) / 2,
        (w * g.x + y * g.z - z * g.y) / 2,
        (w * g.y - x * g.z + z * g.x) / 2,
        (w * g.z + x * g.y - y * g.x) / 2,
    };

    /* Six-axis Madgwick correction with YACHT's beta of 0.025. */
    float norm = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    if (norm > 0.00001f) {
        float ex = 2 * (x * z - w * y) - a.x / norm;
        float ey = 2 * (w * x + y * z) - a.y / norm;
        float ez = 1 - 2 * (x * x + y * y) - a.z / norm;
        struct quaternion gradient = normalized((struct quaternion){
            -2 * y * ex + 2 * x * ey,
            2 * z * ex + 2 * w * ey - 4 * x * ez,
            -2 * w * ex + 2 * z * ey - 4 * y * ez,
            2 * x * ex + 2 * y * ey,
        });
#ifdef YACHT_MOTION_TRACE
        if (observe) {
            /* Convert the acceleration correction quaternion derivative to
             * world angular velocity and accumulate its absolute rotation. */
            const float scale = 2.0f * 0.025f * (180000000.0f / 3.14159265359f) * dt;
            float roll = -gradient.w * x + gradient.x * w - gradient.y * z + gradient.z * y;
            float pitch = -gradient.w * y + gradient.x * z + gradient.y * w - gradient.z * x;
            motion_reading.accel_roll_corr_udeg += (int)lroundf(fabsf(roll) * scale);
            motion_reading.accel_pitch_corr_udeg += (int)lroundf(fabsf(pitch) * scale);
            motion_reading.gravity_error_milli = (int)lroundf(1000 * sqrtf(ex*ex + ey*ey + ez*ez));
        }
#endif
        rate.w -= 0.025f * gradient.w;
        rate.x -= 0.025f * gradient.x;
        rate.y -= 0.025f * gradient.y;
        rate.z -= 0.025f * gradient.z;
    }
    return normalized((struct quaternion){
        w + rate.w * dt,
        x + rate.x * dt,
        y + rate.y * dt,
        z + rate.z * dt,
    });
}

void orientation_update(struct vector g, struct vector a, float dt, uint16_t channels[3])
{
    g = rotate(offset, corrected(g));
    a = rotate(offset, a);
#ifdef YACHT_MOTION_TRACE
    q = integrate(q, g, a, dt, trace_motion);
#else
    q = integrate(q, g, a, dt, false);
#endif
#ifdef YACHT_MAG_STEP_TEST
    if (test_active) {
        test_attitude = integrate(test_attitude, g, a, dt, false);
    }
#endif
    float roll = atan2f(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
    float pitch = asinf(CLAMP(2 * (q.w * q.y - q.x * q.z), -1.0f, 1.0f));
    float yaw = atan2f(2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y * q.y + q.z * q.z));
    channels[0] = channel(roll);
    channels[1] = channel(pitch);
    channels[2] = channel(yaw);
#ifdef YACHT_MOTION_TRACE
    if (trace_motion) {
        const float scale = 18000.0f / 3.14159265359f;
        motion_reading.samples++;
        motion_reading.gyro_peak_cdps = MAX(motion_reading.gyro_peak_cdps,
            (uint32_t)lroundf(sqrtf(g.x*g.x + g.y*g.y + g.z*g.z) * scale));
        motion_reading.gyro_x_cdps = (int)lroundf(g.x * scale);
        motion_reading.gyro_y_cdps = (int)lroundf(g.y * scale);
        motion_reading.gyro_z_cdps = (int)lroundf(g.z * scale);
        motion_reading.accel_mg = (int)lroundf(1000 * sqrtf(a.x*a.x + a.y*a.y + a.z*a.z));
        motion_reading.roll_cd = (int)lroundf(roll * scale);
        motion_reading.pitch_cd = (int)lroundf(pitch * scale);
        motion_reading.yaw_cd = (int)lroundf(yaw * scale);
    }
#endif
}

#ifdef YACHT_MAG_CALIBRATED
void orientation_clear_heading(void)
{
    heading_ready = false;
    applied_heading_correction = 0.0f;
    heading_weight = 0.0f;
#ifdef YACHT_MAG_STEP_TEST
    orientation_stop_yaw_step();
#endif
}

#define CENTIDEGREES_PER_RAD (18000.0f / 3.14159265359f)

static int bearing_cd(float radians)
{
    int wrapped = (int)lroundf(radians * CENTIDEGREES_PER_RAD) % 36000;
    return wrapped < 0 ? wrapped + 36000 : wrapped;
}

static int difference_cd(int first, int second)
{
    return (first - second + 54000) % 36000 - 18000;
}

static float heading_angle(struct vector forward)
{
    /* Compass bearings increase clockwise about the up axis. */
    return atan2f(heading_reference.y, heading_reference.x) - atan2f(forward.y, forward.x);
}

/* Magnetic heading in centidegrees, or -1 before the reference is acquired. */
int orientation_magnetic_heading(void)
{
    struct vector forward = rotate(q, (struct vector){1, 0, 0});
    if (!heading_ready || forward.x * forward.x + forward.y * forward.y < 0.01f) {
        return -1;
    }
    return bearing_cd(heading_angle(forward));
}

static float magnetic_error(struct vector world)
{
    return atan2f(world.x * heading_reference.y - world.y * heading_reference.x,
                  world.x * heading_reference.x + world.y * heading_reference.y);
}

static float correction_rate(float error)
{
    /* 8 s time constant, capped at 2 degrees/s. The gyro handles motion. */
    return CLAMP(error / 8.0f, -0.0349066f, 0.0349066f);
}

static struct quaternion yaw_correction(struct quaternion attitude, float half_step)
{
    return normalized((struct quaternion){
        attitude.w - half_step * attitude.z,
        attitude.x - half_step * attitude.y,
        attitude.y + half_step * attitude.x,
        attitude.z + half_step * attitude.w,
    });
}

void orientation_suspend_compass(void)
{
    heading_weight = 0.0f;
}

static float confidence_between(float value, float zero, float full)
{
    float fraction = CLAMP((value - zero) / (full - zero), 0.0f, 1.0f);
    return fraction * fraction * (3.0f - 2.0f * fraction);
}

float orientation_compass_weight(struct vector accel, float speed)
{
    /* Compass-to-horizontal projection becomes sensitive to tilt and
     * acceleration errors. Preserve full authority near the centered pose. */
    const float tilt_cos = 1 - 2 * (q.x * q.x + q.y * q.y);
    float tilt = confidence_between(tilt_cos, 0.9396926f, 0.9945219f); /* 20 to 6 degrees */
    float turn = confidence_between(speed, 0.6981317f, 0.2094395f); /* 40 to 12 degrees/s */
    float horizontal_weight = tilt * turn;
    if (horizontal_weight <= 0.0f) {
        return 0.0f;
    }
    struct vector up = rotate(q, rotate(offset, accel));
    float length = sqrtf(up.x * up.x + up.y * up.y + up.z * up.z);
    float agreement = length > 0.0f ? up.z / length : 0.0f;
    /* Gravity disagreement from 1.5 to 5 degrees fades the compass out. */
    return horizontal_weight * confidence_between(agreement, 0.9961947f, 0.9996573f);
}

float orientation_correct_heading(struct vector field, float dt, bool assist, float weight,
                                  struct heading_comparison *comparison)
{
    /* Work in the recentered world frame and correct about gravity only. */
    struct vector world = rotate(q, rotate(offset, field));
    if (world.x * world.x + world.y * world.y < 0.15f * 0.15f) {
        heading_weight = 0.0f;
        return 0.0f;
    }
    /* Drop authority immediately; restore it over several clean samples. */
    heading_weight = weight <= heading_weight ? weight
                   : heading_weight + (weight - heading_weight) * dt / (0.25f + dt);
    if (!heading_ready) {
        if (heading_weight < 0.8f || (!assist && !comparison)) {
            return 0.0f;
        }
        heading_reference = world;
        heading_ready = true;
    }
    float applied_weight = assist ? heading_weight : 0.0f;
    float error = magnetic_error(world);
    float rate = applied_weight * correction_rate(error);
#ifdef YACHT_MAG_STEP_TEST
    if (assist && test_active) {
        measure_yaw_step(field, dt, error, applied_weight);
    }
#endif
    if (comparison) {
        struct vector forward = rotate(q, (struct vector){1, 0, 0});
        if (forward.x * forward.x + forward.y * forward.y >= 0.01f) {
            float bearing = heading_angle(forward);
            comparison->fused_cd = bearing_cd(bearing);
            comparison->magnetic_cd = bearing_cd(bearing - error);
            /* The six-axis integration is invariant under a world-Z rotation.
             * Removing the accumulated yaw feedback reconstructs the IMU-only yaw. */
            comparison->imu_cd = bearing_cd(bearing - applied_heading_correction);
            comparison->residual_cd = difference_cd(comparison->magnetic_cd, comparison->fused_cd);
            comparison->imu_error_cd = difference_cd(comparison->magnetic_cd, comparison->imu_cd);
            comparison->correction_cd = (int)lroundf(applied_heading_correction * CENTIDEGREES_PER_RAD);
            comparison->slew_cdps = (int)lroundf(-rate * CENTIDEGREES_PER_RAD);
            comparison->weight_pct = (int)lroundf(applied_weight * 100);
        }
    }
    if (rate != 0.0f) {
        q = yaw_correction(q, 0.5f * dt * rate);
        applied_heading_correction -= dt * rate;
    }
    return applied_weight;
}
#ifdef YACHT_MAG_STEP_TEST
bool orientation_start_yaw_step(void)
{
    if (!heading_ready) {
        return false;
    }
    /* A clockwise 45-degree bearing offset in a shadow estimator only.
     * tan(-45 degrees / 2) sets the exact rotation after normalization. */
    test_attitude = yaw_correction(q, -0.41421356237f);
    test_reading = (struct yaw_step_reading){0};
    test_active = true;
    return true;
}

void orientation_stop_yaw_step(void)
{
    test_active = false;
}

static void measure_yaw_step(struct vector field, float dt, float live_error, float weight)
{
    struct vector leveled = rotate(offset, field);
    float error = magnetic_error(rotate(test_attitude, leveled));
    float rate = weight * correction_rate(error);
    test_reading.samples++;
    test_reading.residual_cd = (int)lroundf(-error * CENTIDEGREES_PER_RAD);
    test_reading.live_residual_cd = (int)lroundf(-live_error * CENTIDEGREES_PER_RAD);
    test_reading.slew_cdps = (int)lroundf(-rate * CENTIDEGREES_PER_RAD);
    test_attitude = yaw_correction(test_attitude, 0.5f * dt * rate);
}

struct yaw_step_reading orientation_read_yaw_step(void)
{
    return test_reading;
}
#endif
#endif
