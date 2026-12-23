/******************************************************************************
 * File Name:   imu_bmi270.c
 *
 * Description: BMI270 6-axis IMU driver wrapper for CM55 on KIT_PSE84_AI.
 *              Initializes ONLY SCB0 (P8[0] SCL, P8[1] SDA) so other CM33 /
 *              MicroPython peripherals remain untouched.
 ******************************************************************************/

#include "imu_bmi270.h"
#include "cybsp.h"
#include "cycfg.h"
#include "cy_pdl.h"
#include "mtb_hal.h"
#include "mtb_bmi270.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* Default mtb_bmi270_config_default() full-scale ranges:
 *   Accel: +/-2g      -> 16384 LSB/g
 *   Gyro:  +/-2000dps -> 16.384 LSB/(deg/s) (32768 / 2000) */
#define IMU_GRAVITY_MPS2        (9.80665f)
#define IMU_ACC_2G_LSB_PER_G    (16384.0f)
#define IMU_GYR_2000_LSB_PER_DPS (16.384f)
#define IMU_ACC_TO_MPS2         (IMU_GRAVITY_MPS2 / IMU_ACC_2G_LSB_PER_G)
#define IMU_GYR_TO_DPS          (1.0f / IMU_GYR_2000_LSB_PER_DPS)
#define IMU_TEMP_INVALID_RAW    ((uint16_t)0x8000U)

static cy_stc_scb_i2c_context_t s_i2c_ctx;
static mtb_hal_i2c_t            s_i2c_hal;
static mtb_bmi270_t             s_bmi270;
static bool                     s_imu_ready = false;

static void format_scaled(char *buf, size_t len, float val, int32_t scale, int decimals)
{
    int32_t scaled = (int32_t)lroundf(val * (float)scale);
    const char *sign = (scaled < 0) ? "-" : "+";
    long abs_val = labs((long)scaled);
    long ipart = abs_val / scale;
    long fpart = abs_val % scale;

    if (decimals == 2)
    {
        snprintf(buf, len, "%s%ld.%02ld", sign, ipart, fpart);
    }
    else
    {
        snprintf(buf, len, "%s%ld.%01ld", sign, ipart, fpart);
    }
}

cy_rslt_t imu_bmi270_init(void)
{
    s_imu_ready = false;

#if defined(CYBSP_I2C_CONTROLLER_HW) && defined(CYBSP_I2C_SCL_1V8_PORT)
    /* Configure ONLY SCB0 peripheral clock, divider, and 1.8V I2C pins (P8[0], P8[1]) */
    Cy_SysClk_PeriGroupSlaveInit(CY_MMIO_SCB0_PERI_NR,
                                 CY_MMIO_SCB0_GROUP_NR,
                                 CY_MMIO_SCB0_SLAVE_NR,
                                 CY_MMIO_SCB0_CLK_HF_NR);

    Cy_SysClk_PeriPclkDisableDivider((en_clk_dst_t)CYBSP_I2C_CONTROLLER_CLK_DIV_GRP_NUM,
                                     CYBSP_I2C_CONTROLLER_CLK_DIV_HW,
                                     CYBSP_I2C_CONTROLLER_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkSetDivider((en_clk_dst_t)CYBSP_I2C_CONTROLLER_CLK_DIV_GRP_NUM,
                                 CYBSP_I2C_CONTROLLER_CLK_DIV_HW,
                                 CYBSP_I2C_CONTROLLER_CLK_DIV_NUM,
                                 9UL);
    Cy_SysClk_PeriPclkEnableDivider((en_clk_dst_t)CYBSP_I2C_CONTROLLER_CLK_DIV_GRP_NUM,
                                    CYBSP_I2C_CONTROLLER_CLK_DIV_HW,
                                    CYBSP_I2C_CONTROLLER_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkAssignDivider(PCLK_SCB0_CLOCK_SCB_EN,
                                    CYBSP_I2C_CONTROLLER_CLK_DIV_HW,
                                    CYBSP_I2C_CONTROLLER_CLK_DIV_NUM);

    Cy_GPIO_Pin_Init(CYBSP_I2C_SCL_1V8_PORT, CYBSP_I2C_SCL_1V8_PIN, &CYBSP_I2C_SCL_1V8_config);
    Cy_GPIO_Pin_Init(CYBSP_I2C_SDA_1V8_PORT, CYBSP_I2C_SDA_1V8_PIN, &CYBSP_I2C_SDA_1V8_config);

    cy_rslt_t rslt = (cy_rslt_t)Cy_SCB_I2C_Init(CYBSP_I2C_CONTROLLER_HW,
                                                &CYBSP_I2C_CONTROLLER_config,
                                                &s_i2c_ctx);
    if (rslt != CY_RSLT_SUCCESS)
    {
        printf("IMU: Cy_SCB_I2C_Init failed (0x%lx)\r\n", (unsigned long)rslt);
        fflush(stdout);
        return rslt;
    }

    Cy_SCB_I2C_Enable(CYBSP_I2C_CONTROLLER_HW);

    rslt = mtb_hal_i2c_setup(&s_i2c_hal, &CYBSP_I2C_CONTROLLER_hal_config, &s_i2c_ctx, NULL);
    if (rslt != CY_RSLT_SUCCESS)
    {
        printf("IMU: mtb_hal_i2c_setup failed (0x%lx)\r\n", (unsigned long)rslt);
        fflush(stdout);
        return rslt;
    }

    /* Probe BMI270 on 0x68 and upload Bosch config blob (~200-400 ms) */
    rslt = mtb_bmi270_init_i2c(&s_bmi270, &s_i2c_hal, MTB_BMI270_ADDRESS_DEFAULT);
    if ((rslt != CY_RSLT_SUCCESS) || (s_bmi270.sensor.chip_id != BMI270_CHIP_ID))
    {
        printf("IMU: BMI270 init failed (rslt=0x%lx chip_id=0x%02x)\r\n",
               (unsigned long)rslt,
               (unsigned)s_bmi270.sensor.chip_id);
        fflush(stdout);
        return (rslt != CY_RSLT_SUCCESS) ? rslt : CY_RSLT_TYPE_ERROR;
    }

    rslt = mtb_bmi270_config_default(&s_bmi270);
    if (rslt != CY_RSLT_SUCCESS)
    {
        printf("IMU: mtb_bmi270_config_default failed (0x%lx)\r\n", (unsigned long)rslt);
        fflush(stdout);
        return rslt;
    }

    s_imu_ready = true;
    printf("IMU: BMI270 ready (addr=0x%02x id=0x%02x, 100Hz +/-2g +/-2000dps)\r\n",
           (unsigned)MTB_BMI270_ADDRESS_DEFAULT,
           (unsigned)s_bmi270.sensor.chip_id);
    fflush(stdout);
    return CY_RSLT_SUCCESS;
#else
    printf("IMU: SCB0/I2C1V8 not defined for this target\r\n");
    fflush(stdout);
    return CY_RSLT_TYPE_ERROR;
#endif
}

bool imu_bmi270_is_ready(void)
{
    return s_imu_ready;
}

cy_rslt_t imu_bmi270_read(imu_sample_t *out)
{
    if (!s_imu_ready || (out == NULL))
    {
        return CY_RSLT_TYPE_ERROR;
    }

    mtb_bmi270_data_t data;
    cy_rslt_t rslt = mtb_bmi270_read(&s_bmi270, &data);
    if (rslt != CY_RSLT_SUCCESS)
    {
        return rslt;
    }

    out->raw_ax = data.sensor_data.acc.x;
    out->raw_ay = data.sensor_data.acc.y;
    out->raw_az = data.sensor_data.acc.z;
    out->raw_gx = data.sensor_data.gyr.x;
    out->raw_gy = data.sensor_data.gyr.y;
    out->raw_gz = data.sensor_data.gyr.z;

    out->ax_mps2 = (float)out->raw_ax * IMU_ACC_TO_MPS2;
    out->ay_mps2 = (float)out->raw_ay * IMU_ACC_TO_MPS2;
    out->az_mps2 = (float)out->raw_az * IMU_ACC_TO_MPS2;

    out->gx_dps  = (float)out->raw_gx * IMU_GYR_TO_DPS;
    out->gy_dps  = (float)out->raw_gy * IMU_GYR_TO_DPS;
    out->gz_dps  = (float)out->raw_gz * IMU_GYR_TO_DPS;

    out->acc_norm_mps2 = sqrtf((out->ax_mps2 * out->ax_mps2) +
                               (out->ay_mps2 * out->ay_mps2) +
                               (out->az_mps2 * out->az_mps2));

    uint16_t raw_temp = IMU_TEMP_INVALID_RAW;
    if ((mtb_bmi270_read_temp(&s_bmi270, &raw_temp) == CY_RSLT_SUCCESS) &&
        (raw_temp != IMU_TEMP_INVALID_RAW))
    {
        out->raw_temp   = (int16_t)raw_temp;
        out->temp_c     = 23.0f + ((float)((int16_t)raw_temp) / 512.0f);
        out->temp_valid = true;
    }
    else
    {
        out->raw_temp   = (int16_t)IMU_TEMP_INVALID_RAW;
        out->temp_c     = 0.0f;
        out->temp_valid = false;
    }

    return CY_RSLT_SUCCESS;
}

void imu_bmi270_print_rtt(uint32_t frame_cnt, const imu_sample_t *s)
{
    if (s == NULL)
    {
        return;
    }

    char ax[12], ay[12], az[12], an[12];
    char gx[12], gy[12], gz[12], tc[12];

    format_scaled(ax, sizeof(ax), s->ax_mps2, 100, 2);
    format_scaled(ay, sizeof(ay), s->ay_mps2, 100, 2);
    format_scaled(az, sizeof(az), s->az_mps2, 100, 2);
    format_scaled(an, sizeof(an), s->acc_norm_mps2, 100, 2);
    format_scaled(gx, sizeof(gx), s->gx_dps, 10, 1);
    format_scaled(gy, sizeof(gy), s->gy_dps, 10, 1);
    format_scaled(gz, sizeof(gz), s->gz_dps, 10, 1);

    if (s->temp_valid)
    {
        format_scaled(tc, sizeof(tc), s->temp_c, 10, 1);
        printf("IMU f=%lu acc=(%s,%s,%s)m/s2 |a|=%s gyr=(%s,%s,%s)dps T=%sC\r\n",
               (unsigned long)frame_cnt, ax, ay, az, an, gx, gy, gz, tc);
    }
    else
    {
        printf("IMU f=%lu acc=(%s,%s,%s)m/s2 |a|=%s gyr=(%s,%s,%s)dps T=n/a\r\n",
               (unsigned long)frame_cnt, ax, ay, az, an, gx, gy, gz);
    }
    fflush(stdout);
}
