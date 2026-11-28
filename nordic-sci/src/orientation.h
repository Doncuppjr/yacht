#ifndef YACHT_ORIENTATION_H
#define YACHT_ORIENTATION_H

#include <stdbool.h>
#include <stdint.h>

struct vector {
    float x, y, z;
};

void orientation_calibrate(struct vector bias);
void orientation_recenter(struct vector acceleration);
void orientation_update(struct vector gyro, struct vector acceleration, float dt,
                        uint16_t channels[3]);
#ifdef YACHT_MAG_CALIBRATED
struct heading_comparison {
    int fused_cd;
    int magnetic_cd;
    int imu_cd;
    int residual_cd;
    int imu_error_cd;
    int correction_cd;
    int slew_cdps;
};

bool orientation_correct_heading(struct vector field, float dt, bool assist,
                                 struct heading_comparison *comparison);
void orientation_clear_heading(void);
int orientation_magnetic_heading(void);
#endif
struct vector orientation_simulated_gyro(float roll_rate);
float orientation_speed(struct vector gyro);

#endif
