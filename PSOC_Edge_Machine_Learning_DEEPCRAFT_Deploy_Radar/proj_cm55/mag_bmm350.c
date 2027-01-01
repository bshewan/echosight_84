/******************************************************************************
 * File Name:   mag_bmm350.c
 *
 * Description: BMM350 3-axis magnetometer wrapper for CM55 on KIT_PSE84_AI.
 *              Initializes ONLY I3C0 (P3[0] SCL, P3[1] SDA) so other CM33 /
 *              MicroPython peripherals remain untouched.
 ******************************************************************************/

#include "mag_bmm350.h"
#include "cybsp.h"
#include "cycfg.h"
#include "cy_pdl.h"
#include "mtb_bmm350.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static cy_stc_i3c_context_t s_i3c_ctx;
static mtb_bmm350_t         s_bmm350;
static bool                 s_mag_ready = false;
static const char          *s_init_stage = "not_called";
static cy_rslt_t            s_init_rslt = CY_RSLT_SUCCESS;
static cy_rslt_t            s_last_read_rslt = CY_RSLT_SUCCESS;

static int16_t clamp_s16(float val)
{
    long v = lroundf(val);
    if (v > 32767L)  return 32767;
    if (v < -32768L) return -32768;
    return (int16_t)v;
}

static void format_scaled1(char *buf, size_t len, float val)
{
    long scaled = lroundf(val * 10.0f);
    const char *sign = (scaled < 0L) ? "-" : "+";
    long av = labs(scaled);
    snprintf(buf, len, "%s%ld.%01ld", sign, av / 10L, av % 10L);
}

#if defined(CYBSP_I3C_CONTROLLER_HW) && defined(CYBSP_I3C_SCL_PORT)
static void mag_i3c_interrupt(void)
{
    Cy_I3C_Interrupt(CYBSP_I3C_CONTROLLER_HW, &s_i3c_ctx);
}
#endif

cy_rslt_t mag_bmm350_init(void)
{
    s_mag_ready = false;

#if defined(CYBSP_I3C_CONTROLLER_HW) && defined(CYBSP_I3C_SCL_PORT)
    /* Configure ONLY I3C0 peripheral clock, divider, and pins (P3[0], P3[1]).
     * CLKHF13 is 100 MHz -> div=0 (/1) gives a 100 MHz (10 ns) I3C clock so all
     * timing counts stay >= CY_I3C_SCL_I3C_TIMING_CNT_MIN (5) and open-drain
     * high meets BMM350's >= 160 ns requirement. */
    Cy_SysClk_PeriGroupSlaveInit(CY_MMIO_I3C_PERI_NR,
                                 CY_MMIO_I3C_GROUP_NR,
                                 CY_MMIO_I3C_SLAVE_NR,
                                 CY_MMIO_I3C_CLK_HF_NR);

    Cy_SysClk_PeriPclkDisableDivider((en_clk_dst_t)CYBSP_I3C_CONTROLLER_CLK_DIV_GRP_NUM,
                                     CYBSP_I3C_CONTROLLER_CLK_DIV_HW,
                                     CYBSP_I3C_CONTROLLER_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkSetDivider((en_clk_dst_t)CYBSP_I3C_CONTROLLER_CLK_DIV_GRP_NUM,
                                 CYBSP_I3C_CONTROLLER_CLK_DIV_HW,
                                 CYBSP_I3C_CONTROLLER_CLK_DIV_NUM,
                                 0UL);
    Cy_SysClk_PeriPclkEnableDivider((en_clk_dst_t)CYBSP_I3C_CONTROLLER_CLK_DIV_GRP_NUM,
                                    CYBSP_I3C_CONTROLLER_CLK_DIV_HW,
                                    CYBSP_I3C_CONTROLLER_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkAssignDivider(PCLK_I3C_CLOCK_I3C_EN,
                                    CYBSP_I3C_CONTROLLER_CLK_DIV_HW,
                                    CYBSP_I3C_CONTROLLER_CLK_DIV_NUM);

    Cy_GPIO_Pin_Init(CYBSP_I3C_SCL_PORT, CYBSP_I3C_SCL_PIN, &CYBSP_I3C_SCL_config);
    Cy_GPIO_Pin_Init(CYBSP_I3C_SDA_PORT, CYBSP_I3C_SDA_PIN, &CYBSP_I3C_SDA_config);

    cy_stc_i3c_config_t i3c_cfg = CYBSP_I3C_CONTROLLER_config;
    i3c_cfg.i3cClockHz       = 100000000U;
    i3c_cfg.manualDataRate   = true;
    i3c_cfg.openDrainHighCnt = 20U; /* 200 ns >= 160 ns BMM350 min */
    i3c_cfg.openDrainLowCnt  = 25U; /* 250 ns >= 200 ns I3C spec min */
    i3c_cfg.pushPullHighCnt  = 6U;  /* 60 ns (>= 5 min cnt) */
    i3c_cfg.pushPullLowCnt   = 6U;  /* 60 ns (>= 5 min cnt) */

    cy_en_i3c_status_t i3c_st = Cy_I3C_Init(CYBSP_I3C_CONTROLLER_HW, &i3c_cfg, &s_i3c_ctx);
    if (i3c_st != CY_I3C_SUCCESS)
    {
        s_init_stage = "Cy_I3C_Init";
        s_init_rslt  = (cy_rslt_t)i3c_st;
        printf("MAG: Cy_I3C_Init failed (0x%lx)\r\n", (unsigned long)i3c_st);
        fflush(stdout);
        return (cy_rslt_t)i3c_st;
    }

    cy_stc_sysint_t irq_cfg =
    {
        .intrSrc      = CYBSP_I3C_CONTROLLER_IRQ,
        .intrPriority = 3UL,
    };
    cy_en_sysint_status_t sys_st = Cy_SysInt_Init(&irq_cfg, &mag_i3c_interrupt);
    if (sys_st != CY_SYSINT_SUCCESS)
    {
        s_init_stage = "Cy_SysInt_Init";
        s_init_rslt  = (cy_rslt_t)sys_st;
        printf("MAG: Cy_SysInt_Init failed (0x%lx)\r\n", (unsigned long)sys_st);
        fflush(stdout);
        return (cy_rslt_t)sys_st;
    }

    NVIC_EnableIRQ((IRQn_Type)irq_cfg.intrSrc);
    Cy_I3C_Enable(CYBSP_I3C_CONTROLLER_HW, &s_i3c_ctx);

    static cy_stc_i3c_device_t s_i3c_dev =
    {
        .staticAddress = MTB_BMM350_ADDRESS_SEC,
    };

    cy_rslt_t rslt = mtb_bmm350_init_i3c(&s_bmm350,
                                         CYBSP_I3C_CONTROLLER_HW,
                                         &s_i3c_ctx,
                                         &s_i3c_dev);
    if (rslt != CY_RSLT_SUCCESS)
    {
        s_init_stage = "mtb_bmm350_init_i3c";
        s_init_rslt  = rslt;
        printf("MAG: mtb_bmm350_init_i3c failed (0x%lx)\r\n", (unsigned long)rslt);
        fflush(stdout);
        return rslt;
    }

    /* Match/exceed Preset P1 ~33 Hz radar cadence */
    rslt = mtb_bmm350_set_odr_performance(BMM350_DATA_RATE_50HZ,
                                          BMM350_AVERAGING_4,
                                          &s_bmm350);
    if (rslt != CY_RSLT_SUCCESS)
    {
        printf("MAG: ODR config warning (0x%lx), keeping 25Hz default\r\n", (unsigned long)rslt);
        fflush(stdout);
    }

    s_init_stage = "ok";
    s_init_rslt  = CY_RSLT_SUCCESS;
    s_mag_ready = true;
    printf("MAG: BMM350 ready (I3C0 100MHz addr=0x%02x, 50Hz avg4)\r\n",
           (unsigned)MTB_BMM350_ADDRESS_SEC);
    fflush(stdout);
    return CY_RSLT_SUCCESS;
#else
    s_init_stage = "no_i3c_defs";
    s_init_rslt  = CY_RSLT_TYPE_ERROR;
    printf("MAG: I3C0 not defined for this target\r\n");
    fflush(stdout);
    return CY_RSLT_TYPE_ERROR;
#endif
}

bool mag_bmm350_is_ready(void)
{
    return s_mag_ready;
}

cy_rslt_t mag_bmm350_read(mag_sample_t *out)
{
    if (!s_mag_ready || (out == NULL))
    {
        return CY_RSLT_TYPE_ERROR;
    }

    mtb_bmm350_data_t data;
    cy_rslt_t rslt = mtb_bmm350_read(&s_bmm350, &data);
    s_last_read_rslt = rslt;
    if (rslt != CY_RSLT_SUCCESS)
    {
        return rslt;
    }

    out->mx_ut   = data.sensor_data.x;
    out->my_ut   = data.sensor_data.y;
    out->mz_ut   = data.sensor_data.z;
    out->temp_c  = data.sensor_data.temperature;
    out->mx_dut  = clamp_s16(out->mx_ut * 10.0f);
    out->my_dut  = clamp_s16(out->my_ut * 10.0f);
    out->mz_dut  = clamp_s16(out->mz_ut * 10.0f);
    out->temp_dc = clamp_s16(out->temp_c * 10.0f);
    return CY_RSLT_SUCCESS;
}

void mag_bmm350_print_rtt(uint32_t frame_cnt, const mag_sample_t *s)
{
    if (s == NULL)
    {
        return;
    }

    char mx[12], my[12], mz[12], tc[12];
    format_scaled1(mx, sizeof(mx), s->mx_ut);
    format_scaled1(my, sizeof(my), s->my_ut);
    format_scaled1(mz, sizeof(mz), s->mz_ut);
    format_scaled1(tc, sizeof(tc), s->temp_c);
    printf("MAG f=%lu B=(%s,%s,%s)uT T=%sC\r\n",
           (unsigned long)frame_cnt, mx, my, mz, tc);
    fflush(stdout);
}

void mag_bmm350_print_status_rtt(uint32_t frame_cnt)
{
    printf("MAG f=%lu UNAVAIL stage=%s init=0x%lx read=0x%lx\r\n",
           (unsigned long)frame_cnt,
           s_init_stage,
           (unsigned long)s_init_rslt,
           (unsigned long)s_last_read_rslt);
    fflush(stdout);
}
