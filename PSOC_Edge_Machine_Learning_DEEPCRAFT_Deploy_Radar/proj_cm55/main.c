/******************************************************************************
* File Name:   main.c
*
* Description: CM55 Radar acquisition, DSP (Range-FFT + MTI + Monopulse AoA),
*              shared-SRAM IPC producer, and optional DEEPCRAFT ML inference.
*
* Related Document: See README.md
*
*******************************************************************************
* (c) 2025-2026, Infineon Technologies AG, or an affiliate of Infineon
* Technologies AG. All rights reserved.
* This software, associated documentation and materials ("Software") is
* owned by Infineon Technologies AG or one of its affiliates ("Infineon")
* and is protected by and subject to worldwide patent protection, worldwide
* copyright laws, and international treaty provisions. Therefore, you may use
* this Software only as provided in the license agreement accompanying the
* software package from which you obtained this Software. If no license
* agreement applies, then any use, reproduction, modification, translation, or
* compilation of this Software is prohibited without the express written
* permission of Infineon.
*******************************************************************************/

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <float.h>
#include "cybsp.h"
#include "cycfg.h"
#include "mtb_hal.h"
#include "xensiv_bgt60trxx_mtb.h"
#include "xensiv_bgt60trxx_platform.h"
#include "xensiv_bgt60trxx_regs.h"
#include "radar_settings.h"
#include "cy_scb_spi.h"
#include "radar_ipc_bridge.h"
#include "imu_bmi270.h"
#include "mag_bmm350.h"
#include "baro_dps368.h"
#include "m314_audio.h"
#include "cy_pdl.h"
#include "SEGGER_RTT.h"

/* Set to 1 to enable DEEPCRAFT ML inference (requires matching model.c/h and preset).
 * Default 0 runs the radar DSP + CM33 shared-SRAM IPC pipeline cleanly without invoking IMAI. */
#ifndef ENABLE_DEEPCRAFT_ML
#define ENABLE_DEEPCRAFT_ML                     (0)
#endif

#if ENABLE_DEEPCRAFT_ML
#include "model.h"
#endif

#ifdef _SEMIHOSTING
static void semihost_write0(const char *str)
{
    register uint32_t r0 __asm("r0") = 0x04; /* ARM Semihosting SYS_WRITE0 */
    register const char *r1 __asm("r1") = str;
    __asm volatile ("bkpt #0xAB" : "+r"(r0) : "r"(r1) : "memory");
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    char buf[65];
    int remaining = len;

    while (remaining > 0)
    {
        int chunk = (remaining > 64) ? 64 : remaining;
        memcpy(buf, ptr, (size_t)chunk);
        buf[chunk] = '\0';
        semihost_write0(buf);
        ptr += chunk;
        remaining -= chunk;
    }
    return len;
}
#else
static void rtt_clean_dcache(const void *addr, size_t size)
{
    uintptr_t start = ((uintptr_t)addr) & ~(uintptr_t)31U;
    uintptr_t end   = (((uintptr_t)addr + size) + 31U) & ~(uintptr_t)31U;
    SCB_CleanDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    if ((ptr == NULL) || (len <= 0))
    {
        return 0;
    }

    (void)SEGGER_RTT_Write(0U, ptr, (unsigned)len);

    /* Flush both the up-buffer data and the RTT control block (WrOff) */
    rtt_clean_dcache(_SEGGER_RTT.aUp[0].pBuffer, _SEGGER_RTT.aUp[0].SizeOfBuffer);
    rtt_clean_dcache(&_SEGGER_RTT, sizeof(_SEGGER_RTT));

    /* Always report len written in non-blocking mode so stdio does not flag an error
     * when no RTT host viewer is attached. */
    return len;
}
#endif

/*******************************************************************************
* Macros
********************************************************************************/
/* SPI controller */
#ifdef USE_KIT_PSE84_HMI
#define RADAR_SPI_CONTROLLER_HW             CYBSP_SPI_RADAR_CONTROLLER_HW
#define RADAR_SPI_CONTROLLER_IRQ            CYBSP_SPI_RADAR_CONTROLLER_IRQ
#define RADAR_SPI_CONTROLLER_config         CYBSP_SPI_RADAR_CONTROLLER_config
#define RADAR_SPI_SLAVE_SELECT              CY_SCB_SPI_SLAVE_SELECT0
#else
#define RADAR_SPI_CONTROLLER_HW             CYBSP_SPI_CONTROLLER_HW
#define RADAR_SPI_CONTROLLER_IRQ            CYBSP_SPI_CONTROLLER_IRQ
#define RADAR_SPI_CONTROLLER_config         CYBSP_SPI_CONTROLLER_config
#define RADAR_SPI_SLAVE_SELECT              CY_SCB_SPI_SLAVE_SELECT1
#define RADAR_SPI_CONTROLLER_CLK_PCLK       PCLK_SCB3_CLOCK_SCB_EN
#define RADAR_SPI_CONTROLLER_CLK_DIV_GRP    ((en_clk_dst_t)CYBSP_SPI_CONTROLLER_CLK_DIV_GRP_NUM)
#define RADAR_SPI_CONTROLLER_CLK_DIV_TYPE   CY_SYSCLK_DIV_8_BIT
#define RADAR_SPI_CONTROLLER_CLK_DIV_NUM    CYBSP_SPI_CONTROLLER_CLK_DIV_NUM
#define RADAR_SPI_CONTROLLER_PERI_NR        CY_MMIO_SCB3_PERI_NR
#define RADAR_SPI_CONTROLLER_GROUP_NR       CY_MMIO_SCB3_GROUP_NR
#define RADAR_SPI_CONTROLLER_SLAVE_NR       CY_MMIO_SCB3_SLAVE_NR
#define RADAR_SPI_CONTROLLER_CLK_HF_NR      CY_MMIO_SCB3_CLK_HF_NR
#endif

/* Buffer sizing: sized to Preset P1 (6144 samples/frame) with headroom up to 8192 samples */
#define DEFAULT_FIFO_SETTING                            (6144U)
#define MAX_FIFO_READ_SAMPLES                           (8192U)
#define MAX_FRAME_SAMPLES                               (8192U)

/* Ring buffer must be a power of 2 (>= 2x frame size) */
#define RING_BUFFER_SIZE                                (0x4000U) /* 16,384 samples (32 KB) */
#define RING_BUFFER_MASK                                (RING_BUFFER_SIZE - 1U)

#define XENSIV_BGT60TRXX_SPI_BURST_MODE_CMD             (0xFF000000UL)  /* Write addr 7f<<1 | 0x01 */
#define XENSIV_BGT60TRXX_SPI_BURST_MODE_SADR_POS        (17U)
#define XENSIV_BGT60TRXX_SPI_BURST_MODE_RWB_POS         (16U)
#define XENSIV_BGT60TRXX_SPI_BURST_MODE_LEN_POS         (9U)

#define XENSIV_BGT60TRXX_GSR0_ERR_MSK                   (XENSIV_BGT60TRXX_REG_GSR0_FOU_ERR_MSK | \
                                                         XENSIV_BGT60TRXX_REG_GSR0_SPI_BURST_ERR_MSK | \
                                                         XENSIV_BGT60TRXX_REG_GSR0_CLK_NUM_ERR_MSK)

#define XENSIV_BGT60TRXX_IRQ_PRIORITY                   (1U)
#define SPI_INTR_NUM                                    ((IRQn_Type) RADAR_SPI_CONTROLLER_IRQ)
#define SPI_INTR_PRIORITY                               (2U)

/*******************************************************************************
* Module State
*******************************************************************************/
static uint16_t bgt60_tensor_ring[RING_BUFFER_SIZE];
static uint32_t bgt60_ring_next_to_write = 0U;
static uint32_t bgt60_ring_next_to_read  = 0U;
static uint32_t bgt60_ring_level         = 0U;

static cy_stc_scb_spi_context_t SPI_context;
static cy_stc_sysint_t          irq_cfg;

static volatile bool data_available = false;
static uint32_t      s_pending_diag_flags = 0UL;

static struct radar_config radar_configs;

typedef enum
{
    SPI_STATE_IDLE = 0,
    SPI_STATE_BURST_PENDING,
    SPI_STATE_FIFO_READ_PENDING
} spi_state_t;

static spi_state_t sp_state = SPI_STATE_IDLE;

typedef struct
{
    xensiv_bgt60trxx_mtb_t bgt60_obj;
    uint32_t               burst_cmd;
    uint32_t               gsr0_rx;
    uint32_t               words_to_read;
    uint16_t               bgt60_rx_buffer[MAX_FIFO_READ_SAMPLES];
    float                  bgt60_send_buffer[MAX_FRAME_SAMPLES];
} dev_bgt60trxx_t;

/* Placed in standard zero-initialized .bss (DTCM) instead of flash-backed .cy_socmem_data */
static dev_bgt60trxx_t radar;

/*******************************************************************************
* Function Prototypes
*******************************************************************************/
static void      handle_app_error(void);
static void      load_presets(void);
static void      spi_set_data_width(CySCB_Type *base, uint32_t data_width);
static uint32_t  radar_get_fifo_addr(const xensiv_bgt60trxx_t *dev);
static void      ring_buffer_reset(void);
static void      ring_buffer_push(const uint16_t *src, uint32_t count);
static cy_rslt_t radar_init(void);
static cy_rslt_t system_init(void);
static void      cm55_ml_deepcraft_task(void);

/*******************************************************************************
* Function Name: handle_app_error
*******************************************************************************/
static void handle_app_error(void)
{
    __disable_irq();
    CY_ASSERT(0);
    for (;;)
    {
        __NOP();
    }
}

/*******************************************************************************
* Function Name: mSPI_Interrupt
*******************************************************************************/
void mSPI_Interrupt(void)
{
    Cy_SCB_SPI_Interrupt(RADAR_SPI_CONTROLLER_HW, &SPI_context);
}

/*******************************************************************************
* Function Name: xensiv_bgt60trxx_interrupt_handler
*******************************************************************************/
void xensiv_bgt60trxx_interrupt_handler(void)
{
    data_available = true;
    Cy_GPIO_ClearInterrupt(CYBSP_RADAR_INT_PORT, CYBSP_RADAR_INT_NUM);
}

/*******************************************************************************
* Function Name: radar_get_fifo_addr
*******************************************************************************/
static uint32_t radar_get_fifo_addr(const xensiv_bgt60trxx_t *dev)
{
    switch (xensiv_bgt60trxx_get_device(dev))
    {
        case XENSIV_DEVICE_BGT60UTR13D:
            return XENSIV_BGT60TRXX_REG_FIFO_UTR13D;
        case XENSIV_DEVICE_BGT60UTR11:
            return XENSIV_BGT60TRXX_REG_FIFO_UTR11;
        case XENSIV_DEVICE_BGT60TR13C:
        default:
            return XENSIV_BGT60TRXX_REG_FIFO_TR13C;
    }
}

/*******************************************************************************
* Function Name: ring_buffer_reset / ring_buffer_push
*******************************************************************************/
static void ring_buffer_reset(void)
{
    bgt60_ring_next_to_write = 0U;
    bgt60_ring_next_to_read  = 0U;
    bgt60_ring_level         = 0U;
}

static void ring_buffer_push(const uint16_t *src, uint32_t count)
{
    if (count > RING_BUFFER_SIZE)
    {
        s_pending_diag_flags |= RADAR_IPC_FLAG_RING_OVERFLOW;
        ring_buffer_reset();
        return;
    }

    if ((bgt60_ring_level + count) > RING_BUFFER_SIZE)
    {
        /* Drop stale unread samples to preserve chirp/RX alignment */
        s_pending_diag_flags |= RADAR_IPC_FLAG_RING_OVERFLOW;
        ring_buffer_reset();
    }

    uint32_t first_chunk = RING_BUFFER_SIZE - bgt60_ring_next_to_write;
    if (first_chunk > count)
    {
        first_chunk = count;
    }

    memcpy(&bgt60_tensor_ring[bgt60_ring_next_to_write],
           src,
           first_chunk * sizeof(uint16_t));

    uint32_t remaining = count - first_chunk;
    if (remaining > 0U)
    {
        memcpy(&bgt60_tensor_ring[0],
               &src[first_chunk],
               remaining * sizeof(uint16_t));
    }

    bgt60_ring_next_to_write = (bgt60_ring_next_to_write + count) & RING_BUFFER_MASK;
    bgt60_ring_level += count;
}

/*******************************************************************************
* Function Name: radar_data_process
********************************************************************************
* Summary:
* Drives the asynchronous SPI FIFO read state machine, unpacks complete radar
* frames, runs DSP + CM33 shared-SRAM IPC publishing, and optionally runs
* DEEPCRAFT ML inference.
*******************************************************************************/
static void radar_data_process(void)
{
    static uint32_t frame_rtt_cnt = 0U;

    xensiv_bgt60trxx_t *p_device = &radar.bgt60_obj.dev;
    void *iface = p_device->iface;
    const xensiv_bgt60trxx_mtb_iface_t *mtb_iface = (const xensiv_bgt60trxx_mtb_iface_t *)iface;

    /* If an asynchronous SPI transfer is still in flight, wait until it completes */
    if (0UL != (CY_SCB_SPI_TRANSFER_ACTIVE &
                Cy_SCB_SPI_GetTransferStatus(mtb_iface->scb_inst, mtb_iface->spi)))
    {
        return;
    }

    switch (sp_state)
    {
        case SPI_STATE_IDLE:
        {
            if (data_available ||
                (Cy_GPIO_Read(CYBSP_RADAR_INT_PORT, CYBSP_RADAR_INT_NUM) != 0UL))
            {
                data_available = false;

                /* Assert Chip Select */
                xensiv_bgt60trxx_platform_spi_cs_set(iface, false);

                /* Prepare SPI burst-read command for FIFO register */
                uint32_t cmd = XENSIV_BGT60TRXX_SPI_BURST_MODE_CMD |
                               (radar_get_fifo_addr(p_device) << XENSIV_BGT60TRXX_SPI_BURST_MODE_SADR_POS) |
                               (0UL << XENSIV_BGT60TRXX_SPI_BURST_MODE_RWB_POS) | /* Read mode */
                               (0UL << XENSIV_BGT60TRXX_SPI_BURST_MODE_LEN_POS);  /* Read until CS high */

                radar.burst_cmd = xensiv_bgt60trxx_platform_word_reverse(cmd);
                radar.gsr0_rx   = 0UL;

                spi_set_data_width(mtb_iface->scb_inst, 8U);
                Cy_SCB_SetByteMode(mtb_iface->scb_inst, true);

                cy_en_scb_spi_status_t spi_st = Cy_SCB_SPI_Transfer(mtb_iface->scb_inst,
                                                                    &radar.burst_cmd,
                                                                    &radar.gsr0_rx,
                                                                    4U,
                                                                    mtb_iface->spi);
                if (spi_st == CY_SCB_SPI_SUCCESS)
                {
                    sp_state = SPI_STATE_BURST_PENDING;
                }
                else
                {
                    xensiv_bgt60trxx_platform_spi_cs_set(iface, true);
                    s_pending_diag_flags |= RADAR_IPC_FLAG_SPI_ERROR;
                }
            }
            break;
        }

        case SPI_STATE_BURST_PENDING:
        {
            /* Check sensor GSR0 status returned during the 4-byte burst header */
            if ((radar.gsr0_rx & XENSIV_BGT60TRXX_GSR0_ERR_MSK) != 0UL)
            {
                xensiv_bgt60trxx_platform_spi_cs_set(iface, true);
                s_pending_diag_flags |= RADAR_IPC_FLAG_FIFO_OVERFLOW;

                /* RESET_FIFO clears FIFO pointers and performs an implicit FSM reset,
                 * so we MUST call start_frame(true) afterward to resume acquisition. */
                (void)xensiv_bgt60trxx_soft_reset(p_device, XENSIV_BGT60TRXX_RESET_FIFO);
                ring_buffer_reset();
                Cy_GPIO_ClearInterrupt(CYBSP_RADAR_INT_PORT, CYBSP_RADAR_INT_NUM);
                data_available = false;
                (void)xensiv_bgt60trxx_start_frame(p_device, true);

                printf("Radar GSR0=0x%02lx: FIFO reset & restarted\r\n",
                       (unsigned long)(radar.gsr0_rx & 0xFFUL));
                fflush(stdout);

                sp_state = SPI_STATE_IDLE;
                break;
            }

            uint32_t words_to_read = radar_configs.fifo_int_level & 0xFFFFFFC0UL;
            if ((words_to_read == 0U) || (words_to_read > MAX_FIFO_READ_SAMPLES))
            {
                words_to_read = MAX_FIFO_READ_SAMPLES;
            }
            radar.words_to_read = words_to_read;

            spi_set_data_width(mtb_iface->scb_inst, 12U);
            Cy_SCB_SetByteMode(mtb_iface->scb_inst, false);

            cy_en_scb_spi_status_t spi_st = Cy_SCB_SPI_Transfer(mtb_iface->scb_inst,
                                                                NULL,
                                                                radar.bgt60_rx_buffer,
                                                                radar.words_to_read,
                                                                mtb_iface->spi);
            if (spi_st == CY_SCB_SPI_SUCCESS)
            {
                sp_state = SPI_STATE_FIFO_READ_PENDING;
            }
            else
            {
                xensiv_bgt60trxx_platform_spi_cs_set(iface, true);
                s_pending_diag_flags |= RADAR_IPC_FLAG_SPI_ERROR;
                sp_state = SPI_STATE_IDLE;
            }
            break;
        }

        case SPI_STATE_FIFO_READ_PENDING:
        {
            /* De-assert Chip Select to terminate burst read */
            xensiv_bgt60trxx_platform_spi_cs_set(iface, true);
            sp_state = SPI_STATE_IDLE;

            /* Push exactly the number of 12-bit samples received into ring buffer */
            ring_buffer_push(radar.bgt60_rx_buffer, radar.words_to_read);

            const uint32_t frame_samples = radar_configs.num_samples_per_frame;
            if ((frame_samples == 0U) || (frame_samples > MAX_FRAME_SAMPLES))
            {
                ring_buffer_reset();
                break;
            }

            while (bgt60_ring_level >= frame_samples)
            {
                for (uint32_t i = 0U; i < frame_samples; i++)
                {
                    /* BGT60TR13C ADC samples are unsigned 12-bit values (0..4095) */
                    radar.bgt60_send_buffer[i] = (float)bgt60_tensor_ring[bgt60_ring_next_to_read];
                    bgt60_ring_next_to_read = (bgt60_ring_next_to_read + 1U) & RING_BUFFER_MASK;
                }
                bgt60_ring_level -= frame_samples;

                uint32_t diag_flags = s_pending_diag_flags;
                s_pending_diag_flags = 0UL;

                imu_sample_t imu;
                bool imu_ok = false;
                cy_rslt_t imu_st = CY_RSLT_SUCCESS;
                if (imu_bmi270_is_ready())
                {
                    imu_st = imu_bmi270_read(&imu);
                    imu_ok = (imu_st == CY_RSLT_SUCCESS);
                    if (imu_ok)
                    {
                        radar_ipc_set_imu(imu.raw_ax, imu.raw_ay, imu.raw_az,
                                          imu.raw_gx, imu.raw_gy, imu.raw_gz,
                                          imu.raw_temp, imu.temp_valid, true);
                        radar_ipc_set_imu_fifo(imu.fifo_samples,
                                               imu.fifo_dt_10us,
                                               (imu.fifo_samples > 0U));
                    }
                    else
                    {
                        radar_ipc_set_imu(0, 0, 0, 0, 0, 0,
                                          RADAR_IPC_IMU_TEMP_INVALID_RAW, false, false);
                        radar_ipc_set_imu_fifo(0U, 0U, false);
                    }
                }
                else
                {
                    radar_ipc_set_imu(0, 0, 0, 0, 0, 0,
                                      RADAR_IPC_IMU_TEMP_INVALID_RAW, false, false);
                    radar_ipc_set_imu_fifo(0U, 0U, false);
                }

                mag_sample_t mag;
                bool mag_ok = false;
                if (mag_bmm350_is_ready())
                {
                    mag_ok = (mag_bmm350_read(&mag) == CY_RSLT_SUCCESS);
                    if (mag_ok)
                    {
                        radar_ipc_set_mag(mag.mx_dut, mag.my_dut, mag.mz_dut, mag.temp_dc, true);
                    }
                    else
                    {
                        radar_ipc_set_mag(0, 0, 0, 0, false);
                    }
                }
                else
                {
                    radar_ipc_set_mag(0, 0, 0, 0, false);
                }

                baro_sample_t baro;
                bool baro_ok = false;
                if (baro_dps368_is_ready())
                {
                    baro_ok = (baro_dps368_read(&baro) == CY_RSLT_SUCCESS);
                    if (baro_ok)
                    {
                        radar_ipc_set_baro(baro.press_dpa, baro.temp_cd, true);
                    }
                    else
                    {
                        radar_ipc_set_baro(0UL, 0, false);
                    }
                }
                else
                {
                    radar_ipc_set_baro(0UL, 0, false);
                }

#if defined(CYBSP_USER_BTN_PORT)
                {
                    /* Debounced active-LOW SW1 (P7[0]) sampled once per ~30 ms radar frame */
                    static bool     s_btn_stable = false;
                    static bool     s_btn_prev_raw = false;
                    static uint32_t s_btn_count = 0UL;

                    bool raw_pressed = (Cy_GPIO_Read(CYBSP_USER_BTN_PORT, CYBSP_USER_BTN_PIN) == 0UL);
                    if ((raw_pressed == s_btn_prev_raw) && (raw_pressed != s_btn_stable))
                    {
                        s_btn_stable = raw_pressed;
                        if (s_btn_stable)
                        {
                            s_btn_count++;
                        }
                    }
                    s_btn_prev_raw = raw_pressed;
                    radar_ipc_set_button(s_btn_count, s_btn_stable);
                }
#endif

                radar_process_float_frame_and_send_ipc(radar.bgt60_send_buffer,
                                                       frame_samples,
                                                       diag_flags);

                /* Heartbeat once every 30 radar frames (~1 Hz on Preset P1) */
                if ((++frame_rtt_cnt % 30U) == 0U)
                {
                    const volatile radar_ipc_mailbox_t *mb =
                        (const volatile radar_ipc_mailbox_t *)RADAR_IPC_SHARED_ADDR;
                    uint32_t bd = mb->bin_and_dist_mm;
                    uint32_t ds = mb->doppler_and_snr;
                    int32_t  az = mb->angle_decideg;
                    int32_t  el = mb->el_decideg;
                    long     az_abs = labs((long)az);
                    long     el_abs = labs((long)el);
                    uint16_t snr_d10 = RADAR_IPC_UNPACK_SNR_DB_X10(ds);
                    radar_peak_t top3[3];
                    radar_ipc_get_top_peaks(top3);
                    printf("RTT f=%lu bin=%u dist=%umm vel=%ldmm/s mag=%lu nf=%lu snr=%u.%udB az=%s%ld.%ld(%ld) el=%s%ld.%ld(%ld) flg=0x%lx top=[%u/%d:%lu,%u/%d:%lu,%u/%d:%lu]\r\n",
                           (unsigned long)frame_rtt_cnt,
                           (unsigned)RADAR_IPC_UNPACK_BIN(bd),
                           (unsigned)RADAR_IPC_UNPACK_DIST_MM(bd),
                           (long)mb->velocity_mms,
                           (unsigned long)mb->best_mag,
                           (unsigned long)radar_ipc_get_last_noise_floor(),
                           (unsigned)(snr_d10 / 10U),
                           (unsigned)(snr_d10 % 10U),
                           (az < 0) ? "-" : "",
                           az_abs / 10L,
                           az_abs % 10L,
                           (long)mb->raw_phase_mrad,
                           (el < 0) ? "-" : "",
                           el_abs / 10L,
                           el_abs % 10L,
                           (long)mb->el_phase_mrad,
                           (unsigned long)mb->status_flags,
                           (unsigned)top3[0].bin, (int)top3[0].dop_bin, (unsigned long)top3[0].mag,
                           (unsigned)top3[1].bin, (int)top3[1].dop_bin, (unsigned long)top3[1].mag,
                           (unsigned)top3[2].bin, (int)top3[2].dop_bin, (unsigned long)top3[2].mag);
                    fflush(stdout);

                    if (imu_bmi270_is_ready())
                    {
                        if (imu_ok)
                        {
                            imu_bmi270_print_rtt(frame_rtt_cnt, &imu);
                        }
                        else
                        {
                            printf("IMU f=%lu read error (0x%lx)\r\n",
                                   (unsigned long)frame_rtt_cnt,
                                   (unsigned long)imu_st);
                            fflush(stdout);
                        }
                    }

                    if (mag_ok)
                    {
                        mag_bmm350_print_rtt(frame_rtt_cnt, &mag);
                    }
                    else
                    {
                        mag_bmm350_print_status_rtt(frame_rtt_cnt);
                    }

                    if (baro_ok)
                    {
                        baro_dps368_print_rtt(frame_rtt_cnt, &baro);
                    }
                }

#if ENABLE_DEEPCRAFT_ML
                {
                    const char *class_map[] = IMAI_DATA_OUT_SYMBOLS;
                    float model_out[IMAI_DATA_OUT_COUNT];

                    printf("\033[H");
                    printf("DEEPCRAFT Radar Model Example\r\n\n");

                    int imai_result_enqueue = IMAI_enqueue(radar.bgt60_send_buffer);
                    if (IMAI_RET_SUCCESS != imai_result_enqueue)
                    {
                        CY_ASSERT(0);
                    }

                    (void)xensiv_bgt60trxx_start_frame(p_device, false);
                    int imai_result = IMAI_dequeue(model_out);
                    (void)xensiv_bgt60trxx_start_frame(p_device, true);

                    int16_t best_label = 0;
                    float max_score = -FLT_MAX;

                    switch (imai_result)
                    {
                        case IMAI_RET_SUCCESS:
                            for (uint8_t k = 0U; k < IMAI_DATA_OUT_COUNT; k++)
                            {
                                printf("label: %-10s: score: %.2f\r\n", class_map[k], model_out[k]);
                                if (model_out[k] > max_score)
                                {
                                    max_score = model_out[k];
                                    best_label = (int16_t)k;
                                }
                            }
                            printf("\r\nOutput: %-30s\r\n", class_map[best_label]);
                            break;
                        case IMAI_RET_NODATA:
                            break;
                        case IMAI_RET_ERROR:
                        default:
                            printf("Unable to perform inference. Error %d.\r\n", imai_result);
                            break;
                    }
                }
#endif /* ENABLE_DEEPCRAFT_ML */
            }
            break;
        }

        default:
            sp_state = SPI_STATE_IDLE;
            break;
    }
}

/*******************************************************************************
* Function Name: radar_init
********************************************************************************
* Summary:
* Configures ONLY the radar SPI peripheral clock, divider, and pins (leaving
* CM33/MicroPython peripherals untouched), then initializes the BGT60TR13C
* sensor and starts continuous frame generation.
*******************************************************************************/
static cy_rslt_t radar_init(void)
{
    cy_rslt_t result;

#ifndef USE_KIT_PSE84_HMI
    /* Configure ONLY the radar SPI peripheral clock, divider, and pins so
     * CM33/MicroPython peripherals remain untouched. */
    Cy_SysClk_PeriGroupSlaveInit(RADAR_SPI_CONTROLLER_PERI_NR,
                                 RADAR_SPI_CONTROLLER_GROUP_NR,
                                 RADAR_SPI_CONTROLLER_SLAVE_NR,
                                 RADAR_SPI_CONTROLLER_CLK_HF_NR);

    Cy_SysClk_PeriPclkDisableDivider(RADAR_SPI_CONTROLLER_CLK_DIV_GRP,
                                     RADAR_SPI_CONTROLLER_CLK_DIV_TYPE,
                                     RADAR_SPI_CONTROLLER_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkSetDivider(RADAR_SPI_CONTROLLER_CLK_DIV_GRP,
                                 RADAR_SPI_CONTROLLER_CLK_DIV_TYPE,
                                 RADAR_SPI_CONTROLLER_CLK_DIV_NUM, 0UL);
    Cy_SysClk_PeriPclkEnableDivider(RADAR_SPI_CONTROLLER_CLK_DIV_GRP,
                                    RADAR_SPI_CONTROLLER_CLK_DIV_TYPE,
                                    RADAR_SPI_CONTROLLER_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkAssignDivider(RADAR_SPI_CONTROLLER_CLK_PCLK,
                                    RADAR_SPI_CONTROLLER_CLK_DIV_TYPE,
                                    RADAR_SPI_CONTROLLER_CLK_DIV_NUM);
#endif

    /* Initialize ONLY the radar SPI and control pins */
    Cy_GPIO_Pin_Init(CYBSP_RSPI_MISO_PORT, CYBSP_RSPI_MISO_PIN, &CYBSP_RSPI_MISO_config);
    Cy_GPIO_Pin_Init(CYBSP_RSPI_MOSI_PORT, CYBSP_RSPI_MOSI_PIN, &CYBSP_RSPI_MOSI_config);
    Cy_GPIO_Pin_Init(CYBSP_RSPI_CLK_PORT, CYBSP_RSPI_CLK_PIN, &CYBSP_RSPI_CLK_config);
    Cy_GPIO_Pin_Init(CYBSP_RSPI_CS_PORT, CYBSP_RSPI_CS_PIN, &CYBSP_RSPI_CS_config);
    Cy_GPIO_Pin_Init(CYBSP_RADAR_RESET_PORT, CYBSP_RADAR_RESET_PIN, &CYBSP_RADAR_RESET_config);
    Cy_GPIO_Pin_Init(CYBSP_RADAR_INT_PORT, CYBSP_RADAR_INT_PIN, &CYBSP_RADAR_INT_config);

    result = (cy_rslt_t)Cy_SCB_SPI_Init(RADAR_SPI_CONTROLLER_HW, &RADAR_SPI_CONTROLLER_config, &SPI_context);
    if (result != CY_RSLT_SUCCESS)
    {
        printf("ERROR: Cy_SCB_SPI_Init failed (0x%lx)\r\n", (unsigned long)result);
        return result;
    }

    cy_stc_sysint_t spiIntrConfig =
    {
        .intrSrc      = SPI_INTR_NUM,
        .intrPriority = SPI_INTR_PRIORITY,
    };

    Cy_SysInt_Init(&spiIntrConfig, &mSPI_Interrupt);
    NVIC_EnableIRQ(SPI_INTR_NUM);

    Cy_SCB_SPI_SetActiveSlaveSelect(RADAR_SPI_CONTROLLER_HW, RADAR_SPI_SLAVE_SELECT);
    Cy_SCB_SPI_Enable(RADAR_SPI_CONTROLLER_HW);

    /* Bind SPI and GPIO handles for the XENSIV driver (driver switches CS pin to software GPIO) */
    radar.bgt60_obj.iface.scb_inst = RADAR_SPI_CONTROLLER_HW;
    radar.bgt60_obj.iface.spi      = &SPI_context;
    radar.bgt60_obj.iface.sel_port = CYBSP_RSPI_CS_PORT;
    radar.bgt60_obj.iface.sel_pin  = CYBSP_RSPI_CS_PIN;
    radar.bgt60_obj.iface.rst_port = CYBSP_RADAR_RESET_PORT;
    radar.bgt60_obj.iface.rst_pin  = CYBSP_RADAR_RESET_PIN;
    radar.bgt60_obj.iface.irq_port = CYBSP_RADAR_INT_PORT;
    radar.bgt60_obj.iface.irq_pin  = CYBSP_RADAR_INT_PIN;
    radar.bgt60_obj.iface.irq_num  = CYBSP_RADAR_INT_IRQ;

    /* Reduce SPI output drive strength (1/8) while keeping fast edge rate for high-speed SPI */
    Cy_GPIO_SetSlewRate(CYBSP_RSPI_MOSI_PORT, CYBSP_RSPI_MOSI_PIN, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(CYBSP_RSPI_MOSI_PORT, CYBSP_RSPI_MOSI_PIN, CY_GPIO_DRIVE_1_8);
    Cy_GPIO_SetSlewRate(CYBSP_RSPI_CLK_PORT, CYBSP_RSPI_CLK_PIN, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(CYBSP_RSPI_CLK_PORT, CYBSP_RSPI_CLK_PIN, CY_GPIO_DRIVE_1_8);

    result = xensiv_bgt60trxx_mtb_init(&radar.bgt60_obj,
                                       radar_configs.register_list,
                                       radar_configs.number_of_regs);
    if (result != CY_RSLT_SUCCESS)
    {
        printf("ERROR: xensiv_bgt60trxx_mtb_init failed (0x%lx)\r\n", (unsigned long)result);
        return result;
    }

    /* Configure GPIO interrupt pin and sensor FIFO threshold in a single step */
    result = xensiv_bgt60trxx_mtb_interrupt_init(&radar.bgt60_obj,
                                                 (uint16_t)radar_configs.fifo_int_level);
    if (result != CY_RSLT_SUCCESS)
    {
        printf("ERROR: xensiv_bgt60trxx_mtb_interrupt_init failed (0x%lx)\r\n", (unsigned long)result);
        return result;
    }

    if (xensiv_bgt60trxx_soft_reset(&radar.bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO) != XENSIV_BGT60TRXX_STATUS_OK)
    {
        printf("ERROR: Radar FIFO reset failed.\r\n");
        return XENSIV_BGT60TRXX_RSLT_ERR_COMM;
    }

    ring_buffer_reset();
    data_available = false;
    sp_state = SPI_STATE_IDLE;

    irq_cfg.intrSrc      = (IRQn_Type)radar.bgt60_obj.iface.irq_num;
    irq_cfg.intrPriority = XENSIV_BGT60TRXX_IRQ_PRIORITY;

    Cy_SysInt_Init(&irq_cfg, xensiv_bgt60trxx_interrupt_handler);
    Cy_GPIO_ClearInterrupt(CYBSP_RADAR_INT_PORT, CYBSP_RADAR_INT_NUM);
    NVIC_ClearPendingIRQ(irq_cfg.intrSrc);
    NVIC_EnableIRQ(irq_cfg.intrSrc);

    if (xensiv_bgt60trxx_start_frame(&radar.bgt60_obj.dev, true) != XENSIV_BGT60TRXX_STATUS_OK)
    {
        printf("ERROR: Radar start frame failed.\r\n");
        return XENSIV_BGT60TRXX_RSLT_ERR_COMM;
    }

    return CY_RSLT_SUCCESS;
}

/*******************************************************************************
* Function Name: spi_set_data_width
*******************************************************************************/
static void spi_set_data_width(CySCB_Type *base, uint32_t data_width)
{
    CY_ASSERT(CY_SCB_SPI_IS_DATA_WIDTH_VALID(data_width));

    CY_REG32_CLR_SET(SCB_TX_CTRL(base),
                     SCB_TX_CTRL_DATA_WIDTH,
                     data_width - 1U);
    CY_REG32_CLR_SET(SCB_RX_CTRL(base),
                     SCB_RX_CTRL_DATA_WIDTH,
                     data_width - 1U);
}

/*******************************************************************************
* Function Name: load_presets
********************************************************************************
* Summary:
* Loads Preset P1 radar configuration constants from radar_settings.h.
*******************************************************************************/
static void load_presets(void)
{
    radar_configs.start_freq            = P1_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ;
    radar_configs.end_freq              = P1_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ;
    radar_configs.samples_per_chirp     = P1_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP;
    radar_configs.chirps_per_frame      = P1_XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME;
    radar_configs.rx_antennas           = P1_XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS;
    radar_configs.tx_antennas           = P1_XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS;
    radar_configs.sample_rate           = P1_XENSIV_BGT60TRXX_CONF_SAMPLE_RATE;
    radar_configs.chirp_repetition_time = P1_XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S;
    radar_configs.frame_repetition_time = P1_XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S;

    radar_configs.frame_rate = (uint32_t)(0.5f + (1.0f / radar_configs.frame_repetition_time));
    radar_configs.num_samples_per_frame =
        radar_configs.samples_per_chirp *
        radar_configs.chirps_per_frame *
        radar_configs.rx_antennas;

    radar_configs.fifo_int_level = DEFAULT_FIFO_SETTING;
    radar_configs.number_of_regs = P1_XENSIV_BGT60TRXX_CONF_NUM_REGS;
    radar_configs.register_list  = register_list_p1;
}

/*******************************************************************************
* Function Name: system_init
*******************************************************************************/
static cy_rslt_t system_init(void)
{
    cy_rslt_t result;

#if ENABLE_DEEPCRAFT_ML
    if (IMAI_init() != IMAI_RET_SUCCESS)
    {
        return CY_RSLT_TYPE_ERROR;
    }
#endif

    /* Initialize IMU, barometer (shares SCB0 I2C), and magnetometer (I3C0)
     * BEFORE starting radar frames so config uploads cannot overflow radar FIFO.
     * Any individual sensor failure logs to RTT and lets the rest keep running. */
#if defined(CYBSP_USER_BTN_PORT)
    Cy_GPIO_Pin_Init(CYBSP_USER_BTN_PORT, CYBSP_USER_BTN_PIN, &CYBSP_USER_BTN_config);
#endif
    (void)imu_bmi270_init();
    (void)baro_dps368_init(imu_bmi270_get_i2c_hal());
    (void)mag_bmm350_init();
	(void)m314_audio_init(imu_bmi270_get_i2c_hal());

    result = radar_init();
    if (result == CY_RSLT_SUCCESS)
    {
        /* ANSI ESC sequence: clear screen, cursor home, hide cursor */
        printf("\x1b[2J\x1b[;H\x1b[?25l");
        fflush(stdout);
    }

    return result;
}

/*******************************************************************************
* Function Name: cm55_ml_deepcraft_task
*******************************************************************************/
static void cm55_ml_deepcraft_task(void)
{
    cy_rslt_t result = system_init();
    if (CY_RSLT_SUCCESS != result)
    {
        printf("ERROR: System initialization failed (0x%lx)\r\n", (unsigned long)result);
        fflush(stdout);
        handle_app_error();
    }

    for (;;)
    {
        radar_data_process();
    }
}

/*******************************************************************************
* Function Name: main
*******************************************************************************/
int main(void)
{
    cy_rslt_t result;

#ifdef _SEMIHOSTING
    volatile int wait_for_debugger = 1;
    while (wait_for_debugger)
    {
        __NOP();
    }
    printf("Semihosting active on PSOC Edge E84\n");
    fflush(stdout);
#endif

    /* Initialize RTT first so OpenOCD can locate the control block immediately,
     * even if a later init step reports an error. */
    SEGGER_RTT_Init();
#ifndef _SEMIHOSTING
    rtt_clean_dcache(_SEGGER_RTT.aUp[0].pBuffer, _SEGGER_RTT.aUp[0].SizeOfBuffer);
    rtt_clean_dcache(&_SEGGER_RTT, sizeof(_SEGGER_RTT));
#endif

    /* Initialize the device and board peripherals */
    result = cybsp_init();
    if (result != CY_RSLT_SUCCESS)
    {
        printf("ERROR: cybsp_init failed (0x%lx)\r\n", (unsigned long)result);
        fflush(stdout);
        handle_app_error();
    }

    load_presets();

    const radar_dsp_config_t dsp_cfg =
    {
        .num_rx                  = radar_configs.rx_antennas,
        .samples_per_chirp       = radar_configs.samples_per_chirp,
        .chirps_per_frame        = radar_configs.chirps_per_frame,
        .start_freq_hz           = radar_configs.start_freq,
        .end_freq_hz             = radar_configs.end_freq,
        .chirp_repetition_time_s = radar_configs.chirp_repetition_time,
        .cm_per_bin              = P1_XENSIV_BGT60TRXX_CONF_CM_PER_BIN_2X_ZP,
    };

    if (!radar_ipc_init(&dsp_cfg))
    {
        printf("ERROR: radar_ipc_init failed\r\n");
        fflush(stdout);
        handle_app_error();
    }

    /* Enable global interrupts */
    __enable_irq();

    cm55_ml_deepcraft_task();
}
