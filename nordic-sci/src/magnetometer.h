#ifndef YACHT_MAGNETOMETER_H
#define YACHT_MAGNETOMETER_H

#include <stdint.h>

#include "orientation.h"

struct magnetic_sample {
    uint32_t sequence;
    uint32_t time_ms;
    int error;
    uint8_t id, address;
    int32_t x, y, z;
};

struct magnetic_sample magnetometer_latest(void);

#ifdef YACHT_MAG_CALIBRATED
enum magnetic_sample_result {
    MAG_NO_SAMPLE, MAG_VALID, MAG_STALE, MAG_FIELD, MAG_ACCELERATION, MAG_DIP,
};
enum magnetic_sample_result magnetometer_heading_sample(struct vector accel, uint32_t *sequence,
                                 struct vector *field, float *dt, uint32_t *time_ms);
#endif

#endif
