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
#define IMU_GRAVITY_MPS2         (9.80665f)
#define IMU_ACC_2G_LSB_PER_G     (16384.0f)
#define IMU_GYR_2000_LSB_PER_DPS (16.384f)
#define IMU_ACC_TO_MPS2          (IMU_GRAVITY_MPS2 / IMU_ACC_2G_LSB_PER_G)
#define IMU_GYR_TO_DPS           (1.0f / IMU_GYR_2000_LSB_PER_DPS)
#define IMU_DEG_TO_RAD           (0.017453292519943295f)
#define IMU_RAD_TO_DEG           (57.29577951308232f)
#define IMU_TEMP_INVALID_RAW     ((uint16_t)0x8000U)

#define IMU_FIFO_ODR_HZ          (200.0f)
#define IMU_FIFO_DT_S            (1.0f / IMU_FIFO_ODR_HZ) /* 5.0 ms */
#define IMU_FIFO_DT_10US_PER_SAMP (500U)                  /* 5.0 ms = 500 * 10 us */
#define IMU_FIFO_BYTES_PER_FRAME (12U)                    /* 6B gyro + 6B accel (header-less) */
#define IMU_FIFO_MAX_FRAMES      (24U)                    /* Up to 120 ms buffered */
#define IMU_FIFO_BUF_SIZE        (IMU_FIFO_MAX_FRAMES * IMU_FIFO_BYTES_PER_FRAME)

static cy_stc_scb_i2c_context_t   s_i2c_ctx;
static mtb_hal_i2c_t              s_i2c_hal;
static mtb_bmi270_t               s_bmi270;
static bool                       s_imu_ready = false;
static bool                       s_fifo_enabled = false;
static uint8_t                    s_fifo_buf[IMU_FIFO_BUF_SIZE];
static struct bmi2_sens_axes_data s_acc_frames[IMU_FIFO_MAX_FRAMES];
static struct bmi2_sens_axes_data s_gyr_frames[IMU_FIFO_MAX_FRAMES];
static uint32_t                   s_temp_div = 0U;
static int16_t                    s_cached_raw_temp = (int16_t)IMU_TEMP_INVALID_RAW;
static float                      s_cached_temp_c = 0.0f;
static bool                       s_cached_temp_valid = false;

static int16_t clamp_i16(float v)
{
    long iv = lroundf(v);
    if (iv > 32767L)  return 32767;
    if (iv < -32768L) return -32768;
    return (int16_t)iv;
}

static void quat_rotate_vec(float qw, float qx, float qy, float qz,
                            float vx, float vy, float vz,
                            float *ox, float *oy, float *oz)
{
    float tx = 2.0f * (qy * vz - qz * vy);
    float ty = 2.0f * (qz * vx - qx * vz);
    float tz = 2.0f * (qx * vy - qy * vx);
    *ox = vx + qw * tx + (qy * tz - qz * ty);
    *oy = vy + qw * ty + (qz * tx - qx * tz);
    *oz = vz + qw * tz + (qx * ty - qy * tx);
}

static cy_rslt_t imu_configure_200hz_fifo(void)
{
    struct bmi2_sens_config cfg[2] = { {0}, {0} };
    cfg[0].type = BMI2_ACCEL;
    cfg[1].type = BMI2_GYRO;
    int8_t st = bmi2_get_sensor_config(cfg, 2U, &s_bmi270.sensor);
    if (st != BMI2_OK)
    {
        return (cy_rslt_t)st;
    }

    cfg[0].cfg.acc.odr         = BMI2_ACC_ODR_200HZ;
    cfg[0].cfg.acc.range       = BMI2_ACC_RANGE_2G;
    cfg[0].cfg.acc.bwp         = BMI2_ACC_NORMAL_AVG4;
    cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;

    cfg[1].cfg.gyr.odr         = BMI2_GYR_ODR_200HZ;
    cfg[1].cfg.gyr.range       = BMI2_GYR_RANGE_2000;
    cfg[1].cfg.gyr.bwp         = BMI2_GYR_NORMAL_MODE;
    cfg[1].cfg.gyr.noise_perf  = BMI2_PERF_OPT_MODE;
    cfg[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;

    st = bmi2_set_sensor_config(cfg, 2U, &s_bmi270.sensor);
    if (st != BMI2_OK)
    {
        return (cy_rslt_t)st;
    }

    /* Header-less FIFO: 12 bytes/frame (6B gyro + 6B accel), exact 200 Hz pairs */
    st = bmi2_set_fifo_config(BMI2_FIFO_ALL_EN, BMI2_DISABLE, &s_bmi270.sensor);
    if (st == BMI2_OK)
    {
        st = bmi2_set_fifo_config(BMI2_FIFO_ACC_EN | BMI2_FIFO_GYR_EN, BMI2_ENABLE, &s_bmi270.sensor);
    }
    if (st == BMI2_OK)
    {
        (void)bmi2_set_command_register(BMI2_FIFO_FLUSH_CMD, &s_bmi270.sensor);
    }
    return (st == BMI2_OK) ? CY_RSLT_SUCCESS : (cy_rslt_t)st;
}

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
    s_fifo_enabled = (imu_configure_200hz_fifo() == CY_RSLT_SUCCESS);
    printf("IMU: BMI270 ready (addr=0x%02x id=0x%02x, %s +/-2g +/-2000dps)\r\n",
           (unsigned)MTB_BMI270_ADDRESS_DEFAULT,
           (unsigned)s_bmi270.sensor.chip_id,
           s_fifo_enabled ? "200Hz FIFO" : "100Hz direct");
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

mtb_hal_i2c_t *imu_bmi270_get_i2c_hal(void)
{
    return s_imu_ready ? &s_i2c_hal : NULL;
}

cy_rslt_t imu_bmi270_read(imu_sample_t *out)
{
    if (!s_imu_ready || (out == NULL))
    {
        return CY_RSLT_TYPE_ERROR;
    }

    bool used_fifo = false;
    uint16_t fifo_n = 0U;

    if (s_fifo_enabled)
    {
        uint16_t fifo_len = 0U;
        if (bmi2_get_fifo_length(&fifo_len, &s_bmi270.sensor) == BMI2_OK)
        {
            if (fifo_len >= IMU_FIFO_BUF_SIZE)
            {
                /* Overflow/stale backlog (e.g. first read after init): flush & read fresh */
                (void)bmi2_set_command_register(BMI2_FIFO_FLUSH_CMD, &s_bmi270.sensor);
            }
            else if (fifo_len >= IMU_FIFO_BYTES_PER_FRAME)
            {
                uint16_t read_len = (uint16_t)(fifo_len - (fifo_len % IMU_FIFO_BYTES_PER_FRAME));
                struct bmi2_fifo_frame fifo = {0};
                fifo.data   = s_fifo_buf;
                fifo.length = read_len;

                if (bmi2_read_fifo_data(&fifo, &s_bmi270.sensor) == BMI2_OK)
                {
                    uint16_t n_acc = IMU_FIFO_MAX_FRAMES;
                    uint16_t n_gyr = IMU_FIFO_MAX_FRAMES;
                    if ((bmi2_extract_accel(s_acc_frames, &n_acc, &fifo, &s_bmi270.sensor) == BMI2_OK) &&
                        (bmi2_extract_gyro(s_gyr_frames, &n_gyr, &fifo, &s_bmi270.sensor) == BMI2_OK))
                    {
                        uint16_t n = (n_acc < n_gyr) ? n_acc : n_gyr;
                        if (n > 0U)
                        {
                            /* Integrate 200 Hz samples into a coning-corrected relative delta
                             * quaternion and sculling-corrected average accel for this frame. */
                            float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
                            float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
                            const float gyro_lsb_to_rads = IMU_GYR_TO_DPS * IMU_DEG_TO_RAD;

                            for (uint16_t i = 0U; i < n; i++)
                            {
                                float wx = (float)s_gyr_frames[i].x * gyro_lsb_to_rads;
                                float wy = (float)s_gyr_frames[i].y * gyro_lsb_to_rads;
                                float wz = (float)s_gyr_frames[i].z * gyro_lsb_to_rads;

                                float dth_x = wx * IMU_FIFO_DT_S;
                                float dth_y = wy * IMU_FIFO_DT_S;
                                float dth_z = wz * IMU_FIFO_DT_S;
                                float angle = sqrtf((dth_x * dth_x) + (dth_y * dth_y) + (dth_z * dth_z));
                                float dw, dx, dy, dz;
                                if (angle > 1e-6f)
                                {
                                    float half = 0.5f * angle;
                                    float s = sinf(half) / angle;
                                    dw = cosf(half);
                                    dx = dth_x * s;
                                    dy = dth_y * s;
                                    dz = dth_z * s;
                                }
                                else
                                {
                                    dw = 1.0f;
                                    dx = 0.5f * dth_x;
                                    dy = 0.5f * dth_y;
                                    dz = 0.5f * dth_z;
                                }

                                /* dq_total = dq_total * dq_i */
                                float nw = (qw * dw) - (qx * dx) - (qy * dy) - (qz * dz);
                                float nx = (qw * dx) + (qx * dw) + (qy * dz) - (qz * dy);
                                float ny = (qw * dy) - (qx * dz) + (qy * dw) + (qz * dx);
                                float nz = (qw * dz) + (qx * dy) - (qy * dx) + (qz * dw);
                                float qn = sqrtf((nw * nw) + (nx * nx) + (ny * ny) + (nz * nz));
                                if (qn > 1e-9f)
                                {
                                    float inv_q = 1.0f / qn;
                                    qw = nw * inv_q;
                                    qx = nx * inv_q;
                                    qy = ny * inv_q;
                                    qz = nz * inv_q;
                                }

                                float rax, ray, raz;
                                quat_rotate_vec(qw, qx, qy, qz,
                                                (float)s_acc_frames[i].x,
                                                (float)s_acc_frames[i].y,
                                                (float)s_acc_frames[i].z,
                                                &rax, &ray, &raz);
                                sum_ax += rax;
                                sum_ay += ray;
                                sum_az += raz;
                            }

                            /* Shortest-arc rotation vector -> effective angular velocity (LSB) */
                            if (qw < 0.0f)
                            {
                                qw = -qw;
                                qx = -qx;
                                qy = -qy;
                                qz = -qz;
                            }

                            float dt_frame = (float)n * IMU_FIFO_DT_S;
                            float vnorm = sqrtf((qx * qx) + (qy * qy) + (qz * qz));
                            float eff_gx_rads = 0.0f, eff_gy_rads = 0.0f, eff_gz_rads = 0.0f;
                            if (vnorm > 1e-7f)
                            {
                                float scale = (2.0f * atan2f(vnorm, qw)) / (vnorm * dt_frame);
                                eff_gx_rads = qx * scale;
                                eff_gy_rads = qy * scale;
                                eff_gz_rads = qz * scale;
                            }

                            float rads_to_lsb = IMU_RAD_TO_DEG * IMU_GYR_2000_LSB_PER_DPS;
                            float inv_n = 1.0f / (float)n;

                            out->raw_ax = clamp_i16(sum_ax * inv_n);
                            out->raw_ay = clamp_i16(sum_ay * inv_n);
                            out->raw_az = clamp_i16(sum_az * inv_n);
                            out->raw_gx = clamp_i16(eff_gx_rads * rads_to_lsb);
                            out->raw_gy = clamp_i16(eff_gy_rads * rads_to_lsb);
                            out->raw_gz = clamp_i16(eff_gz_rads * rads_to_lsb);

                            fifo_n = n;
                            used_fifo = true;
                        }
                    }
                }
            }
        }
    }

    if (!used_fifo)
    {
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
    }

    out->fifo_samples = fifo_n;
    out->fifo_dt_10us = (uint16_t)(fifo_n * IMU_FIFO_DT_10US_PER_SAMP);

    out->ax_mps2 = (float)out->raw_ax * IMU_ACC_TO_MPS2;
    out->ay_mps2 = (float)out->raw_ay * IMU_ACC_TO_MPS2;
    out->az_mps2 = (float)out->raw_az * IMU_ACC_TO_MPS2;

    out->gx_dps  = (float)out->raw_gx * IMU_GYR_TO_DPS;
    out->gy_dps  = (float)out->raw_gy * IMU_GYR_TO_DPS;
    out->gz_dps  = (float)out->raw_gz * IMU_GYR_TO_DPS;

    out->acc_norm_mps2 = sqrtf((out->ax_mps2 * out->ax_mps2) +
                               (out->ay_mps2 * out->ay_mps2) +
                               (out->az_mps2 * out->az_mps2));

    /* Refresh BMI270 die temperature every 10th call (~3 Hz) to save I2C time */
    if ((s_temp_div++ % 10U) == 0U)
    {
        uint16_t raw_temp = IMU_TEMP_INVALID_RAW;
        if ((mtb_bmi270_read_temp(&s_bmi270, &raw_temp) == CY_RSLT_SUCCESS) &&
            (raw_temp != IMU_TEMP_INVALID_RAW))
        {
            s_cached_raw_temp   = (int16_t)raw_temp;
            s_cached_temp_c     = 23.0f + ((float)((int16_t)raw_temp) / 512.0f);
            s_cached_temp_valid = true;
        }
        else
        {
            s_cached_raw_temp   = (int16_t)IMU_TEMP_INVALID_RAW;
            s_cached_temp_c     = 0.0f;
            s_cached_temp_valid = false;
        }
    }

    out->raw_temp   = s_cached_raw_temp;
    out->temp_c     = s_cached_temp_c;
    out->temp_valid = s_cached_temp_valid;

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
        printf("IMU f=%lu n=%u acc=(%s,%s,%s)m/s2 |a|=%s gyr=(%s,%s,%s)dps T=%sC\r\n",
               (unsigned long)frame_cnt, (unsigned)s->fifo_samples,
               ax, ay, az, an, gx, gy, gz, tc);
    }
    else
    {
        printf("IMU f=%lu n=%u acc=(%s,%s,%s)m/s2 |a|=%s gyr=(%s,%s,%s)dps T=n/a\r\n",
               (unsigned long)frame_cnt, (unsigned)s->fifo_samples,
               ax, ay, az, an, gx, gy, gz);
    }
    fflush(stdout);
}
