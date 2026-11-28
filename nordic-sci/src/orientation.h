#ifndef YACHT_ORIENTATION_H
#define YACHT_ORIENTATION_H

#include <stdint.h>

struct vector {
    float x, y, z;
};

void orientation_calibrate(struct vector bias);
void orientation_recenter(struct vector acceleration);
void orientation_update(struct vector gyro, struct vector acceleration, float dt,
                        uint16_t channels[3]);
float orientation_speed(struct vector gyro);

#endif
