#include "orientation.h"

#include <math.h>
#include <zephyr/sys/util.h>

struct quaternion {
    float w, x, y, z;
};

static struct quaternion q = {1, 0, 0, 0};
static struct quaternion offset = {1, 0, 0, 0};
static struct vector bias;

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
    q = (struct quaternion){1, 0, 0, 0};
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

void orientation_update(struct vector g, struct vector a, float dt, uint16_t channels[3])
{
    g = rotate(offset, corrected(g));
    a = rotate(offset, a);

    const float w = q.w, x = q.x, y = q.y, z = q.z;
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
        rate.w -= 0.025f * gradient.w;
        rate.x -= 0.025f * gradient.x;
        rate.y -= 0.025f * gradient.y;
        rate.z -= 0.025f * gradient.z;
    }
    q = normalized((struct quaternion){
        w + rate.w * dt,
        x + rate.x * dt,
        y + rate.y * dt,
        z + rate.z * dt,
    });

    channels[0] = channel(atan2f(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)));
    channels[1] = channel(asinf(CLAMP(2 * (q.w * q.y - q.x * q.z), -1.0f, 1.0f)));
    channels[2] = channel(atan2f(2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y * q.y + q.z * q.z)));
}
