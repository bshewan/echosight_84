/******************************************************************************
* File Name:   radar_settings.h
*
* Description: This file contains configuration settings for radar sensor.
*
* Related Document: See README.md
*
*******************************************************************************
* Copyright 2025, Cypress Semiconductor Corporation (an Infineon company) or
* an affiliate of Cypress Semiconductor Corporation.  All rights reserved.
*
* This software, including source code, documentation and related
* materials ("Software") is owned by Cypress Semiconductor Corporation
* or one of its affiliates ("Cypress") and is protected by and subject to
* worldwide patent protection (United States and foreign),
* United States copyright laws and international treaty provisions.
* Therefore, you may use this Software only as provided in the license
* agreement accompanying the software package from which you obtained
* this Software ("EULA").
* If no EULA applies, Cypress hereby grants you a personal, non-exclusive,
* non-transferable license to copy, modify, and compile the Software
* source code solely for use in connection with Cypress's
* integrated circuit products.  Any reproduction, modification, translation,
* compilation, or representation of this Software except as specified
* above is prohibited without the express written permission of Cypress.
*
* Disclaimer: THIS SOFTWARE IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND,
* EXPRESS OR IMPLIED, INCLUDING, BUT NOT LIMITED TO, NONINFRINGEMENT, IMPLIED
* WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE. Cypress
* reserves the right to make changes to the Software without notice. Cypress
* does not assume any liability arising out of the application or use of the
* Software or any product or circuit described in the Software. Cypress does
* not authorize its products for use in any products where a malfunction or
* failure of the Cypress product may reasonably be expected to result in
* significant property damage, injury or death ("High Risk Product"). By
* including Cypress's product in a High Risk Product, the manufacturer
* of such system or application assumes all risk of such use and in doing
* so agrees to indemnify Cypress against all liability.
*******************************************************************************/

#ifndef RADAR_SETTINGS_H
#define RADAR_SETTINGS_H

#include <stdint.h>

struct radar_config {
    uint64_t start_freq;
    uint64_t end_freq;
    uint32_t samples_per_chirp;
    uint32_t chirps_per_frame;
    uint32_t rx_antennas;
    uint32_t tx_antennas;
    uint32_t sample_rate;
    float    chirp_repetition_time;
    float    frame_repetition_time;
    uint32_t frame_rate;
    uint32_t num_samples_per_frame;
    uint32_t fifo_int_level;
    uint32_t number_of_regs;
    const uint32_t *register_list;
};

/* Simple radar configuration (Preset P0) */
#define P0_XENSIV_BGT60TRXX_CONF_DEVICE                  (XENSIV_DEVICE_BGT60TR13C)
#define P0_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ           (61020099000ULL)
#define P0_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ             (61479903000ULL)
#define P0_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP   (128U)
#define P0_XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME    (1U)
#define P0_XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS         (1U)
#define P0_XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS         (1U)
#define P0_XENSIV_BGT60TRXX_CONF_SAMPLE_RATE             (2352941U)
#define P0_XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S (6.21125e-05f)
#define P0_XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S (0.00500407f)
#define P0_XENSIV_BGT60TRXX_CONF_NUM_REGS                (38U)

/* Radar configuration for room / person tracking (Preset P1, tuned for 0.3–4 m).
 * - CSU1_2 = 0x250014a5UL: HP_GAIN=30 dB, VGA_GAIN1/2/3=5 dB (+5 dB vs stock, avoids
 *   close-hand ADC clipping/harmonics), HPF_SEL1/2/3=45 kHz (tames near-field spillover).
 * - PLL1_1 (RSU1) = 0x63000159UL (345): slope = 16.846 MHz/us, ADC window (32 us)
 *   effective BW = 539.06 MHz -> 13.903 cm/bin @ 2x ZP 128-pt FFT.
 *   Places 0.4–4.0 m at 45–450 kHz, cleanly inside BGT60TR13C's 45–500 kHz passband. */
#define P1_XENSIV_BGT60TRXX_CONF_DEVICE                  (XENSIV_DEVICE_BGT60TR13C)
#define P1_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ           (58286400000ULL)
#define P1_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ             (58909700000ULL)
#define P1_XENSIV_BGT60TRXX_CONF_CM_PER_BIN_2X_ZP        (13.9034f)
#define P1_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP   (64U)
#define P1_XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME    (32U)
#define P1_XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS         (3U)
#define P1_XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS         (1U)
#define P1_XENSIV_BGT60TRXX_CONF_SAMPLE_RATE             (2000000U)
#define P1_XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S (0.000299787f)
#define P1_XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S (0.0300446f)
#define P1_XENSIV_BGT60TRXX_CONF_NUM_REGS                (38U)

/* Radar configuration for presence detection - low framerate (Preset P2) */
#define P2_XENSIV_BGT60TRXX_CONF_DEVICE                  (XENSIV_DEVICE_BGT60TR13C)
#define P2_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ           (61020100000ULL)
#define P2_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ             (61479904000ULL)
#define P2_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP   (128U)
#define P2_XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME    (16U)
#define P2_XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS         (1U)
#define P2_XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS         (1U)
#define P2_XENSIV_BGT60TRXX_CONF_SAMPLE_RATE             (2352941U)
#define P2_XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S (6.945e-05f)
#define P2_XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S (0.100049f)
#define P2_XENSIV_BGT60TRXX_CONF_NUM_REGS                (38U)

/* Radar configuration for presence detection - high framerate (Preset P3) */
#define P3_XENSIV_BGT60TRXX_CONF_DEVICE                  (XENSIV_DEVICE_BGT60TR13C)
#define P3_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ           (61020099000ULL)
#define P3_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ             (61479903000ULL)
#define P3_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP   (128U)
#define P3_XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME    (16U)
#define P3_XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS         (1U)
#define P3_XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS         (1U)
#define P3_XENSIV_BGT60TRXX_CONF_SAMPLE_RATE             (2352941U)
#define P3_XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S (6.99625e-05f)
#define P3_XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S (0.00999593f)
#define P3_XENSIV_BGT60TRXX_CONF_NUM_REGS                (38U)

extern const uint32_t register_list_p0[P0_XENSIV_BGT60TRXX_CONF_NUM_REGS];
extern const uint32_t register_list_p1[P1_XENSIV_BGT60TRXX_CONF_NUM_REGS];
extern const uint32_t register_list_p2[P2_XENSIV_BGT60TRXX_CONF_NUM_REGS];
extern const uint32_t register_list_p3[P3_XENSIV_BGT60TRXX_CONF_NUM_REGS];

#endif /* RADAR_SETTINGS_H */

/* [] END OF FILE */
