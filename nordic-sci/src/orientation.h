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
    int weight_pct;
};

float orientation_compass_weight(struct vector accel, float speed);
void orientation_suspend_compass(void);
float orientation_correct_heading(struct vector field, float dt, bool assist, float weight,
                                  struct heading_comparison *comparison);
void orientation_clear_heading(void);
int orientation_magnetic_heading(void);
#ifdef YACHT_MAG_STEP_TEST
struct yaw_step_reading {
    uint32_t samples;
    int residual_cd;
    int live_residual_cd;
    int slew_cdps;
};
bool orientation_start_yaw_step(void);
void orientation_stop_yaw_step(void);
struct yaw_step_reading orientation_read_yaw_step(void);
#endif
#endif
#ifdef YACHT_MOTION_TRACE
struct motion_reading {
    uint32_t samples;
    uint32_t gyro_peak_cdps;
    int gyro_x_cdps, gyro_y_cdps, gyro_z_cdps;
    int accel_mg, gravity_error_milli;
    int roll_cd, pitch_cd, yaw_cd;
    int accel_roll_corr_udeg, accel_pitch_corr_udeg;
};
struct motion_reading orientation_read_motion(bool enabled);
#endif
struct vector orientation_simulated_gyro(float roll_rate);
float orientation_speed(struct vector gyro);

#endif
