/******************************************************************************
 * File Name:   radar_ipc_mailbox.h
 *
 * Description: Shared SRAM mailbox ABI between CM55 (radar DSP producer) and
 *              CM33 (MicroPython or C consumer).
 *
 * Memory region: m33_m55_shared (0x262FC000), configured Non-Cacheable on CM55
 *                and accessible from both CM55 and CM33.
 *
 * Layout (96 bytes = 24 x uint32_t, exact 3 x 32-byte CM55 D-cache lines):
 *   Word [0]  (+0x00): magic               (0xCAFE0001 init, 0x52414452 "RADR" active)
 *   Word [1]  (+0x04): frame_counter       (monotonic frame count; written LAST)
 *   Word [2]  (+0x08): bin_and_dist_mm     ([31:16] = best_bin, [15:0] = dist_mm)
 *   Word [3]  (+0x0C): best_mag            (peak Range-Doppler magnitude)
 *   Word [4]  (+0x10): angle_decideg       (signed int32, azimuth 0.1 deg, -900..+900)
 *   Word [5]  (+0x14): raw_phase_mrad      (signed int32, azimuth raw phase diff in mrad)
 *   Word [6]  (+0x18): status_flags        (RADAR_IPC_FLAG_* bitmask)
 *   Word [7]  (+0x1C): seq_begin           (seqlock start counter; equals frame_counter
 *                                           when no write is in progress)
 *   Word [8]  (+0x20): velocity_mms        (signed int32, radial velocity in mm/s;
 *                                           negative = approaching, positive = receding)
 *   Word [9]  (+0x24): el_decideg          (signed int32, elevation 0.1 deg, -900..+900)
 *   Word [10] (+0x28): el_phase_mrad       (signed int32, elevation raw phase diff in mrad)
 *   Word [11] (+0x2C): doppler_and_snr     ([31:16] = signed int16 Doppler bin offset,
 *                                           [15:0]  = uint16 SNR in 0.1 dB units)
 *   Word [12] (+0x30): imu_acc_xy          ([31:16] = int16 raw_ay, [15:0] = int16 raw_ax;
 *                                           BMI270 +/-2g -> 16384 LSB/g)
 *   Word [13] (+0x34): imu_acc_z_temp      ([31:16] = int16 raw_temp, [15:0] = int16 raw_az;
 *                                           T_C = 23.0 + raw_temp / 512.0; 0x8000 = invalid)
 *   Word [14] (+0x38): imu_gyr_xy          ([31:16] = int16 raw_gy, [15:0] = int16 raw_gx;
 *                                           BMI270 +/-2000dps -> 16.384 LSB/(deg/s))
 *   Word [15] (+0x3C): imu_gyr_z_resv      ([31:16] = 0 reserved, [15:0] = int16 raw_gz)
 *   Word [16] (+0x40): mag_xy              ([31:16] = int16 my, [15:0] = int16 mx; 0.1 uT/LSB)
 *   Word [17] (+0x44): mag_z_temp          ([31:16] = int16 mag_temp (0.1 C/LSB), [15:0] = int16 mz)
 *   Word [18] (+0x48): baro_press_dpa      (uint32 DPS368 pressure in 0.1 Pa units)
 *   Word [19] (+0x4C): baro_temp_cd        (int32 DPS368 temperature in 0.01 C units)
 *   Word [20] (+0x50): imu_fifo_dt_cnt     ([31:16] = uint16 fifo_dt in 10 us units,
 *                                           [15:0]  = uint16 fifo_samples drained @ 200 Hz)
 *   Word [21] (+0x54): btn_press_cnt       (monotonic debounced SW1 press count)
 *   Words [22..23] (+0x58..+0x5C): reserved (0)
 *
 * MicroPython readers that only inspect words [0..5] (or [0..15]) remain 100%
 * compatible: words [2..23] are written and memory-barriered before word [1]
 * is updated. C readers on CM33 can use radar_ipc_mailbox_read() for lock-free
 * torn-read detection via (frame_counter == seq_begin).
 ******************************************************************************/

#ifndef RADAR_IPC_MAILBOX_H
#define RADAR_IPC_MAILBOX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__ARM_ARCH)
#include "cmsis_compiler.h"
#else
#ifndef __DMB
#define __DMB() ((void)0)
#endif
#endif

#if defined(CYMEM_m33_m55_shared_START)
#define RADAR_IPC_SHARED_ADDR          ((uintptr_t)CYMEM_m33_m55_shared_START)
#elif defined(CYMEM_CM55_0_m33_m55_shared_START)
#define RADAR_IPC_SHARED_ADDR          ((uintptr_t)CYMEM_CM55_0_m33_m55_shared_START)
#elif defined(CYMEM_CM33_0_m33_m55_shared_START)
#define RADAR_IPC_SHARED_ADDR          ((uintptr_t)CYMEM_CM33_0_m33_m55_shared_START)
#else
#define RADAR_IPC_SHARED_ADDR          ((uintptr_t)0x262FC000UL)
#endif

#define RADAR_IPC_MAGIC_INIT           (0xCAFE0001UL)
#define RADAR_IPC_MAGIC_ACTIVE         (0x52414452UL) /* "RADR" */

/* Status / diagnostic flag bits in word [6] */
#define RADAR_IPC_FLAG_TARGET_VALID    (1UL << 0) /* Peak exceeded CFAR & track gate */
#define RADAR_IPC_FLAG_FIFO_OVERFLOW   (1UL << 1) /* Sensor GSR0 FIFO/SPI error recovered */
#define RADAR_IPC_FLAG_RING_OVERFLOW   (1UL << 2) /* Host ring buffer overflowed & reset */
#define RADAR_IPC_FLAG_SPI_ERROR       (1UL << 3) /* SCB SPI transfer error recovered */
#define RADAR_IPC_FLAG_ANT_CROSS_WEAK  (1UL << 4) /* Azimuth cross-antenna energy too weak */
#define RADAR_IPC_FLAG_EL_CROSS_WEAK   (1UL << 5) /* Elevation cross-antenna energy too weak */
#define RADAR_IPC_FLAG_VEL_VALID       (1UL << 6) /* 2D Doppler velocity field is valid */
#define RADAR_IPC_FLAG_EL_VALID        (1UL << 7) /* 3-RX elevation angle field is valid */
#define RADAR_IPC_FLAG_IMU_VALID       (1UL << 8) /* BMI270 IMU accel/gyro words [12..15] valid */
#define RADAR_IPC_FLAG_IMU_TEMP_VALID  (1UL << 9) /* BMI270 raw_temp in word [13][31:16] valid */
#define RADAR_IPC_FLAG_MAG_VALID       (1UL << 10) /* BMM350 mag words [16..17] valid */
#define RADAR_IPC_FLAG_BARO_VALID      (1UL << 11) /* DPS368 baro words [18..19] valid */
#define RADAR_IPC_FLAG_IMU_FIFO_VALID  (1UL << 12) /* Word [20] 200Hz FIFO dt/count valid */
#define RADAR_IPC_FLAG_BTN_PRESSED     (1UL << 13) /* User button SW1 currently pressed */

#define RADAR_IPC_IMU_TEMP_INVALID_RAW ((int16_t)0x8000)

#define RADAR_IPC_PACK_BIN_DIST(bin, dist_mm) \
    ((((uint32_t)(uint16_t)(bin)) << 16) | ((uint32_t)(uint16_t)(dist_mm)))

#define RADAR_IPC_UNPACK_BIN(word)     ((uint16_t)(((uint32_t)(word)) >> 16))
#define RADAR_IPC_UNPACK_DIST_MM(word) ((uint16_t)(((uint32_t)(word)) & 0xFFFFUL))

#define RADAR_IPC_PACK_DOPPLER_SNR(dop_bin_s16, snr_db_x10) \
    ((((uint32_t)(uint16_t)(int16_t)(dop_bin_s16)) << 16) | ((uint32_t)(uint16_t)(snr_db_x10)))

#define RADAR_IPC_UNPACK_DOPPLER_BIN(word) ((int16_t)(uint16_t)(((uint32_t)(word)) >> 16))
#define RADAR_IPC_UNPACK_SNR_DB_X10(word)  ((uint16_t)(((uint32_t)(word)) & 0xFFFFUL))

#define RADAR_IPC_PACK_S16_PAIR(hi, lo) \
    ((((uint32_t)(uint16_t)(int16_t)(hi)) << 16) | ((uint32_t)(uint16_t)(int16_t)(lo)))

#define RADAR_IPC_UNPACK_S16_LO(word)  ((int16_t)(uint16_t)(((uint32_t)(word)) & 0xFFFFUL))
#define RADAR_IPC_UNPACK_S16_HI(word)  ((int16_t)(uint16_t)(((uint32_t)(word)) >> 16))

typedef struct
{
    uint32_t magic;           /* [0]  +0x00 */
    uint32_t frame_counter;   /* [1]  +0x04 */
    uint32_t bin_and_dist_mm; /* [2]  +0x08 */
    uint32_t best_mag;        /* [3]  +0x0C */
    int32_t  angle_decideg;   /* [4]  +0x10 */
    int32_t  raw_phase_mrad;  /* [5]  +0x14 */
    uint32_t status_flags;    /* [6]  +0x18 */
    uint32_t seq_begin;       /* [7]  +0x1C */
    int32_t  velocity_mms;    /* [8]  +0x20 */
    int32_t  el_decideg;      /* [9]  +0x24 */
    int32_t  el_phase_mrad;   /* [10] +0x28 */
    uint32_t doppler_and_snr; /* [11] +0x2C */
    uint32_t imu_acc_xy;      /* [12] +0x30: [31:16]=ay, [15:0]=ax (raw int16) */
    uint32_t imu_acc_z_temp;  /* [13] +0x34: [31:16]=temp, [15:0]=az (raw int16) */
    uint32_t imu_gyr_xy;      /* [14] +0x38: [31:16]=gy, [15:0]=gx (raw int16) */
    uint32_t imu_gyr_z_resv;  /* [15] +0x3C: [31:16]=0, [15:0]=gz (raw int16) */
    uint32_t mag_xy;          /* [16] +0x40: [31:16]=my, [15:0]=mx (0.1 uT/LSB) */
    uint32_t mag_z_temp;      /* [17] +0x44: [31:16]=temp (0.1 C/LSB), [15:0]=mz */
    uint32_t baro_press_dpa;  /* [18] +0x48: DPS368 pressure in 0.1 Pa */
    int32_t  baro_temp_cd;    /* [19] +0x4C: DPS368 temperature in 0.01 C */
    uint32_t imu_fifo_dt_cnt; /* [20] +0x50: [31:16]=dt(10us), [15:0]=samples */
    uint32_t btn_press_cnt;   /* [21] +0x54: monotonic SW1 press counter */
    uint32_t aux_reserved[2]; /* [22..23] +0x58..+0x5C: reserved (0) */
} radar_ipc_mailbox_t;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(radar_ipc_mailbox_t) == 96U,
               "radar_ipc_mailbox_t must be exactly 96 bytes");
_Static_assert(offsetof(radar_ipc_mailbox_t, magic)           == 0x00U, "magic offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, frame_counter)   == 0x04U, "frame_counter offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, bin_and_dist_mm) == 0x08U, "bin_and_dist_mm offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, best_mag)        == 0x0CU, "best_mag offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, angle_decideg)   == 0x10U, "angle_decideg offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, raw_phase_mrad)  == 0x14U, "raw_phase_mrad offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, status_flags)    == 0x18U, "status_flags offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, seq_begin)       == 0x1CU, "seq_begin offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, velocity_mms)    == 0x20U, "velocity_mms offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, el_decideg)      == 0x24U, "el_decideg offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, el_phase_mrad)   == 0x28U, "el_phase_mrad offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, doppler_and_snr) == 0x2CU, "doppler_and_snr offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, imu_acc_xy)      == 0x30U, "imu_acc_xy offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, imu_acc_z_temp)  == 0x34U, "imu_acc_z_temp offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, imu_gyr_xy)      == 0x38U, "imu_gyr_xy offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, imu_gyr_z_resv)  == 0x3CU, "imu_gyr_z_resv offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, mag_xy)          == 0x40U, "mag_xy offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, mag_z_temp)      == 0x44U, "mag_z_temp offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, baro_press_dpa)  == 0x48U, "baro_press_dpa offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, baro_temp_cd)    == 0x4CU, "baro_temp_cd offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, imu_fifo_dt_cnt) == 0x50U, "imu_fifo_dt_cnt offset mismatch");
_Static_assert(offsetof(radar_ipc_mailbox_t, btn_press_cnt)   == 0x54U, "btn_press_cnt offset mismatch");
#endif

/**
 * Lock-free snapshot read for CM33 C consumers.
 * Returns true if a consistent active frame ("RADR") was read into *out.
 */
static inline bool radar_ipc_mailbox_read(const volatile radar_ipc_mailbox_t *mb,
                                          radar_ipc_mailbox_t *out)
{
    if ((mb == NULL) || (out == NULL))
    {
        return false;
    }

    for (uint32_t tries = 0U; tries < 4U; tries++)
    {
        uint32_t frame_end = mb->frame_counter;
        __DMB();

        out->magic           = mb->magic;
        out->frame_counter   = frame_end;
        out->bin_and_dist_mm = mb->bin_and_dist_mm;
        out->best_mag        = mb->best_mag;
        out->angle_decideg   = mb->angle_decideg;
        out->raw_phase_mrad  = mb->raw_phase_mrad;
        out->status_flags    = mb->status_flags;
        out->velocity_mms    = mb->velocity_mms;
        out->el_decideg      = mb->el_decideg;
        out->el_phase_mrad   = mb->el_phase_mrad;
        out->doppler_and_snr = mb->doppler_and_snr;
        out->imu_acc_xy      = mb->imu_acc_xy;
        out->imu_acc_z_temp  = mb->imu_acc_z_temp;
        out->imu_gyr_xy      = mb->imu_gyr_xy;
        out->imu_gyr_z_resv  = mb->imu_gyr_z_resv;
        out->mag_xy          = mb->mag_xy;
        out->mag_z_temp      = mb->mag_z_temp;
        out->baro_press_dpa  = mb->baro_press_dpa;
        out->baro_temp_cd    = mb->baro_temp_cd;
        out->imu_fifo_dt_cnt = mb->imu_fifo_dt_cnt;
        out->btn_press_cnt   = mb->btn_press_cnt;

        __DMB();
        uint32_t seq_start = mb->seq_begin;

        if (frame_end == seq_start)
        {
            out->seq_begin = seq_start;
            return (out->magic == RADAR_IPC_MAGIC_ACTIVE);
        }
    }

    return false;
}

#endif /* RADAR_IPC_MAILBOX_H */
