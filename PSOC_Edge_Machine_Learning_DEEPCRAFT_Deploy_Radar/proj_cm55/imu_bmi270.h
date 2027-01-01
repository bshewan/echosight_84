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
#include "mtb_hal.h"

typedef struct
{
    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;
    int16_t raw_temp;
    float   ax_mps2, ay_mps2, az_mps2;
    float   gx_dps, gy_dps, gz_dps;
    float    acc_norm_mps2;
    float    temp_c;
    bool     temp_valid;
    uint16_t fifo_samples;    /* Number of 200Hz FIFO samples fused (0 = direct fallback) */
    uint16_t fifo_dt_10us;    /* Exact hardware dt in 10 us units (fifo_samples * 500) */
} imu_sample_t;

mtb_hal_i2c_t *imu_bmi270_get_i2c_hal(void);
cy_rslt_t      imu_bmi270_init(void);
bool           imu_bmi270_is_ready(void);
mtb_hal_i2c_t *imu_bmi270_get_i2c_hal(void);
cy_rslt_t      imu_bmi270_read(imu_sample_t *out);
void           imu_bmi270_print_rtt(uint32_t frame_cnt, const imu_sample_t *s);

#endif /* IMU_BMI270_H */
