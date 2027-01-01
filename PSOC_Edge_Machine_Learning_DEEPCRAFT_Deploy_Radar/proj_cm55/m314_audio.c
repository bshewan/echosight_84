#include "m314_audio.h"
#include "m314_blip_pcm.h"
#include "cy_pdl.h"
#include "cybsp.h"
#include "cycfg.h"
#include <math.h>
#include <stdio.h>

/* Set to match your BSP TDM sample rate (16000U or 48000U) */
#define M314_SAMPLE_RATE_HZ     (16000U)
/* MXTDM TX FIFO holds 128 words; fill strictly above the trigger level so
 * TX_FIFO_TRIGGER de-asserts cleanly after each ISR service. */
#define M314_TX_FIFO_TRIGGER    (32U)
#define M314_TX_FIFO_FILL_LEVEL (96U)
/* Exact ambient scan cadence measured from Balcoran's 478187 blip (~1085 ms) */
#define M314_IDLE_PERIOD_MS     (1085U)
/* Clean 210 ms slapback echo matching Balcoran's 478186 beep (6.7 KB DTCM) */
#define M314_ECHO_LEN           ((M314_SAMPLE_RATE_HZ * 210U) / 1000U)
/* Hold a detection across brief 1-2+ frame dropouts and prevent threshold
 * chatter from re-triggering constantly. */
#define M314_HOLD_SAMPLES       ((M314_SAMPLE_RATE_HZ * 350U) / 1000U)

/* 256-entry Q15 sine lookup table (fast, ISR-safe) */
static int16_t s_sin_lut[256];

/* Live target distance written by radar_ipc_bridge, read by TDM ISR */
static volatile uint16_t s_target_mm = 0U;

/* Scan loop & lock-hold state */
static uint32_t s_loop_cnt      = 0U;
static uint32_t s_loop_period   = (M314_SAMPLE_RATE_HZ * M314_IDLE_PERIOD_MS) / 1000U;
static uint32_t s_pulse2_at     = 0U;
static uint16_t s_hold_dist     = 0U;
static uint32_t s_hold_cnt      = 0U;
static uint8_t  s_was_locked    = 0U;

/* Layer 1: Exact CC0 478187 ambient radar blip PCM playback */
static uint32_t s_blip_pos      = M314_BLIP_PCM_LEN;
static uint16_t s_blip_gain_q8  = 160U; /* ~0.625 */

/* Layer 2: Pure 1438 Hz (+ subtle proximity lift) double-pulse beep (478186) */
static uint32_t s_beep_acc      = 0U;
static uint32_t s_beep_inc      = 0U;
static uint32_t s_beep_env      = 0U;
static uint32_t s_beep_peak     = 20000U;
static uint32_t s_beep_atk_step = 0U;
static uint8_t  s_beep_in_atk   = 0U;
static uint32_t s_beep_decay    = 32741U;
static uint32_t s_pulse2_peak   = 20000U;
static uint32_t s_pulse2_step   = 0U;

/* Layer 3: Clean 210 ms feedback echo */
static int16_t  s_echo_buf[M314_ECHO_LEN];
static uint32_t s_echo_idx      = 0U;

#define TLV320_I2C_ADDR     (0x18U)
#define TLV320_I2C_TIMEOUT  (50UL)

static cy_rslt_t tlv320_write_reg(mtb_hal_i2c_t *i2c, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    cy_rslt_t rslt = mtb_hal_i2c_controller_write(i2c, TLV320_I2C_ADDR, buf, sizeof(buf),
                                                  TLV320_I2C_TIMEOUT, true);
    if (rslt != CY_RSLT_SUCCESS)
    {
        printf("AUDIO: TLV320 write reg 0x%02x=0x%02x failed (0x%lx)\r\n",
               (unsigned)reg, (unsigned)val, (unsigned long)rslt);
        fflush(stdout);
    }
    return rslt;
}

static cy_rslt_t tlv320_init_speaker(mtb_hal_i2c_t *i2c, int8_t vol_db)
{
    cy_rslt_t rslt;

    if (i2c == NULL)
    {
        printf("AUDIO: I2C HAL handle is NULL (BMI270 init must succeed first)\r\n");
        fflush(stdout);
        return CY_RSLT_TYPE_ERROR;
    }

    /* Page 0: Software reset */
    rslt = tlv320_write_reg(i2c, 0x00U, 0x00U);
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x01U, 0x01U);
    if (rslt != CY_RSLT_SUCCESS) return rslt;
    Cy_SysLib_Delay(10UL);

    /* Clocking: PLL_CLKIN = MCLK (2.048 MHz), CODEC_CLKIN = PLL_CLK
     * P=1, R=3, J=16, D=0 -> PLL_CLK = 98.304 MHz (within 80..110 MHz spec)
     * NDAC=6 (16.384 MHz), MDAC=8 (2.048 MHz), DOSR=128 -> Fs = 16 kHz */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x04U, 0x03U);
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x06U, 0x10U); /* J=16 */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x07U, 0x00U); /* D MSB=0 */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x08U, 0x00U); /* D LSB=0 */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x05U, 0x93U); /* PLL ON, P=1, R=3 */
    if (rslt != CY_RSLT_SUCCESS) return rslt;
    Cy_SysLib_Delay(10UL); /* Typical PLL lock time per SLAS671C */

    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x0BU, 0x86U); /* NDAC = 6 */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x0CU, 0x88U); /* MDAC = 8 */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x0DU, 0x00U); /* DOSR MSB */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x0EU, 0x80U); /* DOSR = 128 */

    /* Audio Interface: Standard I2S, 16-bit, Slave mode */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x1BU, 0x00U);
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x3CU, 0x01U); /* PRB_P1 */

    /* Page 1: Route Left DAC -> Class-D Speaker Driver (J8) */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x00U, 0x01U);
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x23U, 0x40U); /* Left DAC -> Mixer */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x20U, 0x86U); /* Power up Class-D amp */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x26U, 0x80U); /* Analog volume = 0 dB */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x2AU, 0x1CU); /* Unmute Class-D driver */

    /* Page 0: Power up DAC & set digital volume (0.5 dB steps) */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x00U, 0x00U);
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x3FU, 0xD4U); /* Power up L/R DAC */
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x40U, 0x00U); /* Unmute DAC */

    int32_t v = (int32_t)vol_db * 2;
    if (v < -127) v = -127;
    if (v > 48)   v = 48;
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x41U, (uint8_t)(v & 0xFF));
    if (rslt == CY_RSLT_SUCCESS) rslt = tlv320_write_reg(i2c, 0x42U, (uint8_t)(v & 0xFF));

    return rslt;
}

static inline uint32_t m314_hz_to_inc(uint32_t hz)
{
    return (uint32_t)(((uint64_t)hz << 32) / M314_SAMPLE_RATE_HZ);
}

static inline int16_t m314_soft_clip(int32_t x)
{
    const int32_t knee = 28000;
    if (x > knee)
    {
        x = knee + ((x - knee) >> 2);
        if (x > 32700) x = 32700;
    }
    else if (x < -knee)
    {
        x = -knee + ((x + knee) >> 2);
        if (x < -32700) x = -32700;
    }
    return (int16_t)x;
}

static inline uint32_t m314_dist_frac(uint16_t dist)
{
    uint32_t d = (dist < 350U) ? 350U : ((dist > 1200U) ? 1200U : dist);
    return ((d - 350U) * 1000U) / 850U; /* 0 (close) .. 1000 (far) */
}

static inline uint32_t m314_period_samples(uint32_t frac)
{
    /* Tempo: 280 ms (close/urgent) -> 1085 ms (far, matching 478187 cadence) */
    uint32_t period_ms = 280U + (frac * (M314_IDLE_PERIOD_MS - 280U)) / 1000U;
    return (M314_SAMPLE_RATE_HZ * period_ms) / 1000U;
}

static inline void m314_start_beep_env(uint32_t peak, uint32_t atk_ms, uint32_t decay_q15)
{
    uint32_t atk_samp = (M314_SAMPLE_RATE_HZ * atk_ms) / 1000U;
    s_beep_peak     = peak;
    s_beep_atk_step = (peak + atk_samp - 1U) / atk_samp;
    s_beep_in_atk   = 1U;
    s_beep_decay    = decay_q15;
}

static inline int16_t m314_next_sample(void)
{
    uint16_t dist = s_target_mm;

    /* Sample s_target_mm EVERY audio sample so even a brief radar detection
     * triggers immediately instead of waiting for the 1.085 s idle cycle. */
    if (dist > 0U)
    {
        s_hold_dist = dist;
        s_hold_cnt  = M314_HOLD_SAMPLES;

        if (s_was_locked == 0U)
        {
            s_was_locked = 1U;
            s_loop_cnt   = 0U; /* Fire beep immediately on new lock */
        }
        else
        {
            /* Speed up immediately if the target jumps closer */
            uint32_t target_period = m314_period_samples(m314_dist_frac(dist));
            if (s_loop_cnt >= target_period)
            {
                s_loop_cnt = 0U;
            }
        }
    }
    else if (s_hold_cnt > 0U)
    {
        s_hold_cnt--;
        dist = s_hold_dist; /* Bridge brief frame dropouts */
    }
    else
    {
        s_was_locked = 0U;
    }

    /* Start of each scan cycle */
    if (s_loop_cnt == 0U)
    {
        /* Always play the exact CC0 478187 ambient blip on the scan beat */
        s_blip_pos = 0U;

        if (dist > 0U)
        {
            uint32_t frac = m314_dist_frac(dist);
            s_loop_period  = m314_period_samples(frac);
            s_blip_gain_q8 = 120U; /* Slightly softer under active beep */

            /* Pure sine wave matching Balcoran's 478186 (1438 Hz, -60 dB harmonics)
             * with a subtle upward lift as the target gets very close. */
            uint32_t freq_hz = 1438U + ((1000U - frac) * 120U) / 1000U; /* 1438..1558 Hz */
            s_beep_inc = m314_hz_to_inc(freq_hz);

            if (s_loop_period >= ((M314_SAMPLE_RATE_HZ * 480U) / 1000U))
            {
                /* Iconic 478186 double-pulse: p1 (0.75x) @ 0 ms, p2 (1.00x) @ +150 ms */
                s_beep_env    = 0U;
                m314_start_beep_env(15000U, 55U, 32734U); /* ~60 ms tau */
                s_pulse2_at   = (M314_SAMPLE_RATE_HZ * 150U) / 1000U;
                s_pulse2_peak = 20000U;
                s_pulse2_step = (20000U + ((M314_SAMPLE_RATE_HZ * 50U) / 1000U) - 1U)
                                / ((M314_SAMPLE_RATE_HZ * 50U) / 1000U);
            }
            else
            {
                /* Close-range urgent single pulse so rapid hits stay crisp */
                s_pulse2_at = 0U;
                s_beep_env  = 0U;
                m314_start_beep_env(20500U, 28U, 32722U); /* ~45 ms tau */
            }
        }
        else
        {
            /* Idle ambient scanner: exact 478187 blip every 1085 ms */
            s_loop_period  = (M314_SAMPLE_RATE_HZ * M314_IDLE_PERIOD_MS) / 1000U;
            s_pulse2_at    = 0U;
            s_blip_gain_q8 = 185U; /* Clear, punchy ambient pulse */
        }
    }
    else if ((s_pulse2_at != 0U) && (s_loop_cnt == s_pulse2_at))
    {
        /* Second, louder pulse of the 478186 double-beep (ramps from current env) */
        s_beep_peak     = s_pulse2_peak;
        s_beep_atk_step = s_pulse2_step;
        s_beep_in_atk   = 1U;
        s_beep_decay    = 32741U; /* ~75 ms tau */
    }

    s_loop_cnt++;
    if (s_loop_cnt >= s_loop_period)
    {
        s_loop_cnt = 0U;
    }

    int32_t mix = 0;

    /* Layer 1: CC0 478187 ambient radar blip PCM */
    if (s_blip_pos < M314_BLIP_PCM_LEN)
    {
        mix += ((int32_t)s_m314_blip_pcm[s_blip_pos++] * (int32_t)s_blip_gain_q8) >> 8;
    }

    /* Layer 2: Pure 1438 Hz (+ subtle lift) contact beep */
    int32_t beep = 0;
    if ((s_beep_in_atk != 0U) || (s_beep_env > 16U))
    {
        uint8_t idx = (uint8_t)(s_beep_acc >> 24);
        beep = ((int32_t)s_sin_lut[idx] * (int32_t)s_beep_env) >> 15;
        s_beep_acc += s_beep_inc;

        if (s_beep_in_atk != 0U)
        {
            s_beep_env += s_beep_atk_step;
            if (s_beep_env >= s_beep_peak)
            {
                s_beep_env    = s_beep_peak;
                s_beep_in_atk = 0U;
            }
        }
        else
        {
            /* Truncate (no +16384 rounding) so fixed-point decay reaches 0 cleanly */
            s_beep_env = (s_beep_env * s_beep_decay) >> 15;
        }
    }

    /* Layer 3: Clean 210 ms echo applied to the beep only (matches 478186 tail) */
    int32_t delayed = (int32_t)s_echo_buf[s_echo_idx];
    int32_t fb = beep + ((delayed * 72) >> 8); /* ~0.28 feedback */
    s_echo_buf[s_echo_idx] = m314_soft_clip(fb);
    if (++s_echo_idx >= M314_ECHO_LEN)
    {
        s_echo_idx = 0U;
    }

    mix += beep + ((delayed * 84) >> 8); /* ~0.33 wet echo */
    return m314_soft_clip(mix);
}

static void tdm_tx_isr(void)
{
    uint32_t status = Cy_AudioTDM_GetTxInterruptStatusMasked(CYBSP_TDM_CONTROLLER_0_TX_HW);

    if (0U != (status & CY_TDM_INTR_TX_FIFO_TRIGGER))
    {
        /* Top up TX FIFO with stereo pairs (Left = Right = mono M314 sample)
         * well past M314_TX_FIFO_TRIGGER so the trigger condition clears.
         * Bounded by max pairs so a hardware/clock fault cannot hang the ISR. */
        uint32_t max_pairs = (M314_TX_FIFO_FILL_LEVEL + 1U) / 2U;
        while ((max_pairs-- > 0U) &&
               (Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW) < M314_TX_FIFO_FILL_LEVEL))
        {
            int16_t s = m314_next_sample();
            Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, (uint32_t)(uint16_t)s);
            Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, (uint32_t)(uint16_t)s);
        }
    }

    Cy_AudioTDM_ClearTxInterrupt(CYBSP_TDM_CONTROLLER_0_TX_HW, status);
}

void m314_audio_set_target(uint16_t dist_mm)
{
    s_target_mm = dist_mm;
}

void m314_audio_init(mtb_hal_i2c_t *i2c_hal)
{
    /* 1. Build 256-entry Q15 sine LUT */
    for (uint32_t i = 0U; i < 256U; i++)
    {
        float rad = (2.0f * 3.14159265f * (float)i) / 256.0f;
        s_sin_lut[i] = (int16_t)(sinf(rad) * 32767.0f);
    }

    /* 2. Configure ONLY TDM0 peripheral clock, divider, and assignment
     *    (safe alongside CM33/MicroPython; mirrors radar/IMU/mag init). */
    if (!Cy_SysClk_ClkHfIsEnabled(7UL))
    {
        printf("AUDIO: WARNING CLK_HF7 (49.152 MHz audio source) is disabled\r\n");
        fflush(stdout);
    }

    Cy_SysClk_PeriGroupSlaveInit(CY_MMIO_TDM0_PERI_NR,
                                 CY_MMIO_TDM0_GROUP_NR,
                                 CY_MMIO_TDM0_SLAVE_NR,
                                 CY_MMIO_TDM0_CLK_HF_NR);

    Cy_SysClk_PeriPclkDisableDivider((en_clk_dst_t)CYBSP_TDM_CONTROLLER_0_CLK_DIV_GRP_NUM,
                                     CY_SYSCLK_DIV_16_5_BIT,
                                     0U);
    Cy_SysClk_PeriPclkSetFracDivider((en_clk_dst_t)CYBSP_TDM_CONTROLLER_0_CLK_DIV_GRP_NUM,
                                     CY_SYSCLK_DIV_16_5_BIT,
                                     0U,
                                     23U,
                                     0U);
    Cy_SysClk_PeriPclkEnableDivider((en_clk_dst_t)CYBSP_TDM_CONTROLLER_0_CLK_DIV_GRP_NUM,
                                    CY_SYSCLK_DIV_16_5_BIT,
                                    0U);
    Cy_SysClk_PeriPclkAssignDivider(PCLK_TDM0_CLK_IF_SRSS0,
                                    CY_SYSCLK_DIV_16_5_BIT,
                                    0U);

    /* 3. Configure ONLY the 4 TDM TX pins (never call init_cycfg_pins) */
    Cy_GPIO_Pin_FastInit(CYBSP_I2S_TX_FSYNC_PORT, CYBSP_I2S_TX_FSYNC_PIN,
                         CYBSP_I2S_TX_FSYNC_DRIVEMODE, CYBSP_I2S_TX_FSYNC_INIT_DRIVESTATE,
                         CYBSP_I2S_TX_FSYNC_HSIOM);
    Cy_GPIO_Pin_FastInit(CYBSP_I2S_TX_SD_PORT, CYBSP_I2S_TX_SD_PIN,
                         CYBSP_I2S_TX_SD_DRIVEMODE, CYBSP_I2S_TX_SD_INIT_DRIVESTATE,
                         CYBSP_I2S_TX_SD_HSIOM);
    Cy_GPIO_Pin_FastInit(CYBSP_I2S_TX_SCK_PORT, CYBSP_I2S_TX_SCK_PIN,
                         CYBSP_I2S_TX_SCK_DRIVEMODE, CYBSP_I2S_TX_SCK_INIT_DRIVESTATE,
                         CYBSP_I2S_TX_SCK_HSIOM);
    Cy_GPIO_Pin_FastInit(CYBSP_I2S_TX_MCK_PORT, CYBSP_I2S_TX_MCK_PIN,
                         CYBSP_I2S_TX_MCK_DRIVEMODE, CYBSP_I2S_TX_MCK_INIT_DRIVESTATE,
                         CYBSP_I2S_TX_MCK_HSIOM);

    /* 4. Initialize TDM_STRUCT0 with a trigger level strictly below our fill level */
    cy_stc_tdm_config_tx_t tx_cfg = CYBSP_TDM_CONTROLLER_0_tx_config;
    tx_cfg.fifoTriggerLevel = M314_TX_FIFO_TRIGGER;
    const cy_stc_tdm_config_t tdm_cfg = {
        .tx_config = &tx_cfg,
        .rx_config = CYBSP_TDM_CONTROLLER_0_config.rx_config,
    };

    cy_en_tdm_status_t tdm_st = Cy_AudioTDM_Init(CYBSP_TDM_CONTROLLER_0_HW, &tdm_cfg);
    if (tdm_st != CY_TDM_SUCCESS)
    {
        printf("AUDIO: Cy_AudioTDM_Init failed (0x%lx)\r\n", (unsigned long)tdm_st);
        fflush(stdout);
        return;
    }

    /* 5. Register TX FIFO trigger interrupt */
    const cy_stc_sysint_t tdm_irq_cfg = {
        .intrSrc      = CYBSP_TDM_CONTROLLER_0_TX_IRQ,
        .intrPriority = 5U
    };
    cy_en_sysint_status_t sys_st = Cy_SysInt_Init(&tdm_irq_cfg, tdm_tx_isr);
    if (sys_st != CY_SYSINT_SUCCESS)
    {
        printf("AUDIO: Cy_SysInt_Init failed (0x%lx)\r\n", (unsigned long)sys_st);
        fflush(stdout);
        return;
    }

    /* 6. Enable TX FIRST so MXTDM releases TX_FIFO_STATUS from reset
     *    (per cy_tdm.h: EnableTx -> WriteTxData -> ActivateTx).
     *    ACTIVE is still 0, so nothing shifts out yet. */
    Cy_AudioTDM_EnableTx(CYBSP_TDM_CONTROLLER_0_TX_HW);

    /* Prime TX FIFO with silence ABOVE trigger level before enabling IRQ/Activate */
    for (uint32_t i = 0U; i < (M314_TX_FIFO_FILL_LEVEL / 2U); i++)
    {
        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
    }

    uint8_t fifo_used = Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW);
    if (fifo_used <= M314_TX_FIFO_TRIGGER)
    {
        printf("AUDIO: TX FIFO failed to prime (used=%u, trig=%u)\r\n",
               (unsigned)fifo_used, (unsigned)M314_TX_FIFO_TRIGGER);
        fflush(stdout);
        return;
    }

    Cy_AudioTDM_ClearTxInterrupt(CYBSP_TDM_CONTROLLER_0_TX_HW, CY_TDM_INTR_TX_MASK);
    Cy_AudioTDM_SetTxInterruptMask(CYBSP_TDM_CONTROLLER_0_TX_HW, CY_TDM_INTR_TX_FIFO_TRIGGER);
    NVIC_EnableIRQ(CYBSP_TDM_CONTROLLER_0_TX_IRQ);
    Cy_AudioTDM_ActivateTx(CYBSP_TDM_CONTROLLER_0_TX_HW);

    /* 7. Configure TLV320DAC3100 over the shared 1.8V I2C bus (MCLK is now live) */
    cy_rslt_t codec_st = tlv320_init_speaker(i2c_hal, -12);
    if (codec_st != CY_RSLT_SUCCESS)
    {
        printf("AUDIO: TDM TX running, but TLV320 init failed (0x%lx)\r\n",
               (unsigned long)codec_st);
        fflush(stdout);
        return;
    }

    printf("AUDIO: M314 ready (TDM0 16kHz trig=%u fill=%u, TLV320 addr=0x%02x PLL=98.304MHz)\r\n",
           (unsigned)M314_TX_FIFO_TRIGGER,
           (unsigned)M314_TX_FIFO_FILL_LEVEL,
           (unsigned)TLV320_I2C_ADDR);
    fflush(stdout);
}