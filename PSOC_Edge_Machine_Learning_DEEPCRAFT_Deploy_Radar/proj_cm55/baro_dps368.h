/******************************************************************************
 * File Name:   baro_dps368.h
 *
 * Description: DPS368 barometric pressure & temperature sensor driver for CM55
 *              on KIT_PSE84_AI, sharing SCB0 1.8V I2C bus (P8[0]/P8[1]) with
 *              the BMI270 IMU.
 ******************************************************************************/

#ifndef BARO_DPS368_H
#define BARO_DPS368_H

#include <stdbool.h>
#include <stdint.h>
#include "cy_result.h"
#include "mtb_hal.h"

typedef struct
{
    float    press_pa;
    float    temp_c;
    uint32_t press_dpa; /* 0.1 Pa/LSB */
    int32_t  temp_cd;   /* 0.01 C/LSB */
} baro_sample_t;

cy_rslt_t baro_dps368_init(mtb_hal_i2c_t *i2c_hal);
bool      baro_dps368_is_ready(void);
cy_rslt_t baro_dps368_read(baro_sample_t *out);
void      baro_dps368_print_rtt(uint32_t frame_cnt, const baro_sample_t *s);

#endif /* BARO_DPS368_H */
