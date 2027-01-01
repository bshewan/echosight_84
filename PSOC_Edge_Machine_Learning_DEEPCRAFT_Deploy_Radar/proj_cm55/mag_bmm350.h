/******************************************************************************
 * File Name:   mag_bmm350.h
 *
 * Description: BMM350 3-axis magnetometer driver wrapper for CM55 on
 *              KIT_PSE84_AI over I3C0 (P3[0] SCL, P3[1] SDA, ADSEL HIGH = 0x15).
 ******************************************************************************/

#ifndef MAG_BMM350_H
#define MAG_BMM350_H

#include <stdbool.h>
#include <stdint.h>
#include "cy_result.h"

typedef struct
{
    float   mx_ut, my_ut, mz_ut;
    float   temp_c;
    int16_t mx_dut;   /* 0.1 uT/LSB */
    int16_t my_dut;
    int16_t mz_dut;
    int16_t temp_dc;  /* 0.1 C/LSB */
} mag_sample_t;

cy_rslt_t mag_bmm350_init(void);
bool      mag_bmm350_is_ready(void);
cy_rslt_t mag_bmm350_read(mag_sample_t *out);
void      mag_bmm350_print_rtt(uint32_t frame_cnt, const mag_sample_t *s);
void      mag_bmm350_print_status_rtt(uint32_t frame_cnt);

#endif /* MAG_BMM350_H */
