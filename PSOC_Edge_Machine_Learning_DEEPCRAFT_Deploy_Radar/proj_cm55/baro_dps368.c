/******************************************************************************
 * File Name:   baro_dps368.c
 *
 * Description: Minimal zero-dependency DPS368 I2C driver sharing SCB0
 *              (P8[0] SCL, P8[1] SDA) with BMI270 on KIT_PSE84_AI.
 ******************************************************************************/

#include "baro_dps368.h"
#include "cy_pdl.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define DPS368_ADDR_DEFAULT     (0x77U)
#define DPS368_ADDR_ALT         (0x76U)
#define DPS368_I2C_TIMEOUT_MS   (50U)

#define DPS368_REG_PSR_B2       (0x00U)
#define DPS368_REG_TMP_B2       (0x03U)
#define DPS368_REG_PRS_CFG      (0x06U)
#define DPS368_REG_TMP_CFG      (0x07U)
#define DPS368_REG_MEAS_CFG     (0x08U)
#define DPS368_REG_CFG_REG      (0x09U)
#define DPS368_REG_RESET        (0x0CU)
#define DPS368_REG_PROD_ID      (0x0DU)
#define DPS368_REG_COEF         (0x10U)
#define DPS368_REG_COEF_SRCE    (0x28U)

#define DPS368_PROD_ID_EXPECTED (0x10U)
#define DPS368_CMD_SOFT_RESET   (0x89U)
#define DPS368_MEAS_COEF_RDY    (0x80U)
#define DPS368_MEAS_SENSOR_RDY  (0x40U)
#define DPS368_MEAS_TMP_RDY     (0x20U)
#define DPS368_MEAS_PRS_RDY     (0x10U)
#define DPS368_MEAS_CONT_PT     (0x07U)

/* 16 meas/s, 16x oversampling for pressure (kP = 253952);
 * 4 meas/s, 1x oversampling for temp (kT = 524288). */
#define DPS368_PRS_CFG_VAL      (0x44U)
#define DPS368_TMP_CFG_RATE     (0x20U)
#define DPS368_CFG_REG_P_SHIFT  (0x04U)
#define DPS368_KP_16X           (253952.0f)
#define DPS368_KT_1X            (524288.0f)

typedef struct
{
    int32_t c0, c1;
    int32_t c00, c10;
    int32_t c01, c11, c20, c21, c30;
} dps368_calib_t;

static mtb_hal_i2c_t  *s_i2c = NULL;
static uint8_t         s_addr = DPS368_ADDR_DEFAULT;
static bool            s_baro_ready = false;
static bool            s_have_sample = false;
static dps368_calib_t  s_calib;
static float           s_last_t_sc = 0.0f;
static baro_sample_t   s_last_sample;

static int32_t sign_extend(uint32_t val, uint8_t bits)
{
    uint32_t sign = 1UL << (bits - 1U);
    return (int32_t)((val ^ sign) - sign);
}

static cy_rslt_t dps_read_regs(uint8_t reg, uint8_t *buf, uint32_t len)
{
    cy_rslt_t r = mtb_hal_i2c_controller_write(s_i2c, s_addr, &reg, 1U, DPS368_I2C_TIMEOUT_MS, false);
    if (r == CY_RSLT_SUCCESS)
    {
        r = mtb_hal_i2c_controller_read(s_i2c, s_addr, buf, len, DPS368_I2C_TIMEOUT_MS, true);
    }
    return r;
}

static cy_rslt_t dps_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t pkt[2] = { reg, val };
    return mtb_hal_i2c_controller_write(s_i2c, s_addr, pkt, 2U, DPS368_I2C_TIMEOUT_MS, true);
}

cy_rslt_t baro_dps368_init(mtb_hal_i2c_t *i2c_hal)
{
    s_baro_ready = false;
    s_have_sample = false;
    s_i2c = i2c_hal;

    if (s_i2c == NULL)
    {
        printf("BARO: I2C HAL handle is NULL (BMI270 init must run first)\r\n");
        fflush(stdout);
        return CY_RSLT_TYPE_ERROR;
    }

    uint8_t prod_id = 0U;
    s_addr = DPS368_ADDR_DEFAULT;
    cy_rslt_t r = dps_read_regs(DPS368_REG_PROD_ID, &prod_id, 1U);
    if ((r != CY_RSLT_SUCCESS) || (prod_id != DPS368_PROD_ID_EXPECTED))
    {
        s_addr = DPS368_ADDR_ALT;
        r = dps_read_regs(DPS368_REG_PROD_ID, &prod_id, 1U);
        if ((r != CY_RSLT_SUCCESS) || (prod_id != DPS368_PROD_ID_EXPECTED))
        {
            printf("BARO: DPS368 not found (rslt=0x%lx id=0x%02x)\r\n",
                   (unsigned long)r, (unsigned)prod_id);
            fflush(stdout);
            return (r != CY_RSLT_SUCCESS) ? r : CY_RSLT_TYPE_ERROR;
        }
    }

    r = dps_write_reg(DPS368_REG_RESET, DPS368_CMD_SOFT_RESET);
    if (r != CY_RSLT_SUCCESS)
    {
        return r;
    }
    Cy_SysLib_Delay(15U);

    uint8_t meas_cfg = 0U;
    for (uint32_t i = 0U; i < 20U; i++)
    {
        r = dps_read_regs(DPS368_REG_MEAS_CFG, &meas_cfg, 1U);
        if ((r == CY_RSLT_SUCCESS) &&
            ((meas_cfg & (DPS368_MEAS_COEF_RDY | DPS368_MEAS_SENSOR_RDY)) ==
             (DPS368_MEAS_COEF_RDY | DPS368_MEAS_SENSOR_RDY)))
        {
            break;
        }
        Cy_SysLib_Delay(5U);
    }

    if ((meas_cfg & DPS368_MEAS_COEF_RDY) == 0U)
    {
        printf("BARO: DPS368 coef ready timeout (meas_cfg=0x%02x)\r\n", (unsigned)meas_cfg);
        fflush(stdout);
        return CY_RSLT_TYPE_ERROR;
    }

    uint8_t c[18];
    r = dps_read_regs(DPS368_REG_COEF, c, sizeof(c));
    if (r != CY_RSLT_SUCCESS)
    {
        return r;
    }

    s_calib.c0  = sign_extend(((uint32_t)c[0] << 4) | ((uint32_t)c[1] >> 4), 12U);
    s_calib.c1  = sign_extend((((uint32_t)c[1] & 0x0FU) << 8) | (uint32_t)c[2], 12U);
    s_calib.c00 = sign_extend(((uint32_t)c[3] << 12) | ((uint32_t)c[4] << 4) | ((uint32_t)c[5] >> 4), 20U);
    s_calib.c10 = sign_extend((((uint32_t)c[5] & 0x0FU) << 16) | ((uint32_t)c[6] << 8) | (uint32_t)c[7], 20U);
    s_calib.c01 = (int16_t)(((uint16_t)c[8] << 8) | (uint16_t)c[9]);
    s_calib.c11 = (int16_t)(((uint16_t)c[10] << 8) | (uint16_t)c[11]);
    s_calib.c20 = (int16_t)(((uint16_t)c[12] << 8) | (uint16_t)c[13]);
    s_calib.c21 = (int16_t)(((uint16_t)c[14] << 8) | (uint16_t)c[15]);
    s_calib.c30 = (int16_t)(((uint16_t)c[16] << 8) | (uint16_t)c[17]);

    uint8_t coef_srce = 0U;
    r = dps_read_regs(DPS368_REG_COEF_SRCE, &coef_srce, 1U);
    if (r != CY_RSLT_SUCCESS)
    {
        return r;
    }

    r = dps_write_reg(DPS368_REG_PRS_CFG, DPS368_PRS_CFG_VAL);
    if (r == CY_RSLT_SUCCESS)
    {
        uint8_t tmp_cfg = (coef_srce & 0x80U) | DPS368_TMP_CFG_RATE;
        r = dps_write_reg(DPS368_REG_TMP_CFG, tmp_cfg);
    }
    if (r == CY_RSLT_SUCCESS)
    {
        r = dps_write_reg(DPS368_REG_CFG_REG, DPS368_CFG_REG_P_SHIFT);
    }
    if (r == CY_RSLT_SUCCESS)
    {
        r = dps_write_reg(DPS368_REG_MEAS_CFG, DPS368_MEAS_CONT_PT);
    }
    if (r != CY_RSLT_SUCCESS)
    {
        printf("BARO: DPS368 config failed (0x%lx)\r\n", (unsigned long)r);
        fflush(stdout);
        return r;
    }

    s_baro_ready = true;
    printf("BARO: DPS368 ready (SCB0 addr=0x%02x id=0x%02x, P=16Hz/16x T=4Hz/1x)\r\n",
           (unsigned)s_addr, (unsigned)prod_id);
    fflush(stdout);
    return CY_RSLT_SUCCESS;
}

bool baro_dps368_is_ready(void)
{
    return s_baro_ready;
}

cy_rslt_t baro_dps368_read(baro_sample_t *out)
{
    if (!s_baro_ready || (out == NULL))
    {
        return CY_RSLT_TYPE_ERROR;
    }

    uint8_t meas_cfg = 0U;
    cy_rslt_t r = dps_read_regs(DPS368_REG_MEAS_CFG, &meas_cfg, 1U);
    if (r != CY_RSLT_SUCCESS)
    {
        return r;
    }

    bool got_new = false;

    if ((meas_cfg & DPS368_MEAS_TMP_RDY) != 0U)
    {
        uint8_t tb[3];
        r = dps_read_regs(DPS368_REG_TMP_B2, tb, 3U);
        if (r == CY_RSLT_SUCCESS)
        {
            uint32_t raw_u = ((uint32_t)tb[0] << 16) | ((uint32_t)tb[1] << 8) | (uint32_t)tb[2];
            int32_t raw_t = sign_extend(raw_u, 24U);
            s_last_t_sc = (float)raw_t / DPS368_KT_1X;
            s_last_sample.temp_c = ((float)s_calib.c0 * 0.5f) + ((float)s_calib.c1 * s_last_t_sc);
            s_last_sample.temp_cd = (int32_t)lroundf(s_last_sample.temp_c * 100.0f);
            got_new = true;
        }
    }

    if ((meas_cfg & DPS368_MEAS_PRS_RDY) != 0U)
    {
        uint8_t pb[3];
        r = dps_read_regs(DPS368_REG_PSR_B2, pb, 3U);
        if (r == CY_RSLT_SUCCESS)
        {
            uint32_t raw_u = ((uint32_t)pb[0] << 16) | ((uint32_t)pb[1] << 8) | (uint32_t)pb[2];
            int32_t raw_p = sign_extend(raw_u, 24U);
            float p_sc = (float)raw_p / DPS368_KP_16X;
            float t_sc = s_last_t_sc;
            float p_pa = (float)s_calib.c00
                       + p_sc * ((float)s_calib.c10 + p_sc * ((float)s_calib.c20 + p_sc * (float)s_calib.c30))
                       + t_sc * (float)s_calib.c01
                       + t_sc * p_sc * ((float)s_calib.c11 + p_sc * (float)s_calib.c21);
            if (p_pa < 0.0f)
            {
                p_pa = 0.0f;
            }
            s_last_sample.press_pa  = p_pa;
            s_last_sample.press_dpa = (uint32_t)lroundf(p_pa * 10.0f);
            s_have_sample = true;
            got_new = true;
        }
    }

    if (!s_have_sample && !got_new)
    {
        return CY_RSLT_TYPE_ERROR;
    }

    *out = s_last_sample;
    return CY_RSLT_SUCCESS;
}

void baro_dps368_print_rtt(uint32_t frame_cnt, const baro_sample_t *s)
{
    if (s == NULL)
    {
        return;
    }

    unsigned long p_dpa = (unsigned long)s->press_dpa;
    long t_cd = (long)s->temp_cd;
    long t_abs = labs(t_cd);
    printf("BARO f=%lu P=%lu.%luPa T=%s%ld.%02ldC\r\n",
           (unsigned long)frame_cnt,
           p_dpa / 10UL, p_dpa % 10UL,
           (t_cd < 0L) ? "-" : "+",
           t_abs / 100L, t_abs % 100L);
    fflush(stdout);
}
