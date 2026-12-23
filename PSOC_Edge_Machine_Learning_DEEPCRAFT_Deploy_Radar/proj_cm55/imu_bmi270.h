/******************************************************************************
 * File Name:   imu_bmi270.h
 *
 * Description: BMI270 6-axis IMU initialization, read, and RTT telemetry helper
 *              on KIT_PSE84_AI 1.8V I2C bus (SCB0: P8[0] SCL, P8[1] SDA, 0x68).
 ******************************************************************************/

#ifndef IMU_BMI270_H
#define IMU_BMI270_H

#include <stdbool.h>
#include <stdint.h>
#include "cy_result.h"

typedef struct
{
    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;
    int16_t raw_temp;
    float   ax_mps2, ay_mps2, az_mps2;
    float   gx_dps, gy_dps, gz_dps;
    float   acc_norm_mps2;
    float   temp_c;
    bool    temp_valid;
} imu_sample_t;

cy_rslt_t imu_bmi270_init(void);
bool      imu_bmi270_is_ready(void);
cy_rslt_t imu_bmi270_read(imu_sample_t *out);
void      imu_bmi270_print_rtt(uint32_t frame_cnt, const imu_sample_t *s);

#endif /* IMU_BMI270_H */
