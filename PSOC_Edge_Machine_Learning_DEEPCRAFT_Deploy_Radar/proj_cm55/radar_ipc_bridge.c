#include "radar_ipc_bridge.h"
#include "cy_pdl.h"
#include "cybsp.h"
#include "cycfg.h"
#include "arm_math.h"
#include "arm_const_structs.h"
#include "m314_audio.h"
#include <math.h>
#include <string.h>

#define g_shared_mailbox       ((volatile radar_ipc_mailbox_t *)RADAR_IPC_SHARED_ADDR)

#define MAX_CHIRP_SAMPLES      (128U)
#define MAX_FFT_SIZE           (MAX_CHIRP_SAMPLES * 2U) /* 2x zero-padded range FFT */
#define MAX_NUM_BINS           (MAX_FFT_SIZE / 2U)
#define MAX_RD_BINS            (48U)                    /* Active range rows buffered for 2D RD FFT */
#define DOPPLER_FFT_SIZE       (32U)                    /* Slow-time complex FFT length */
#define DOPPLER_HALF           (DOPPLER_FFT_SIZE / 2U)
#define MAX_RX                 (3U)

/* BGT60TR13C L-shape antenna indices: RX1=0, RX2=1, RX3=2.
 * RX1 & RX3 = horizontal (azimuth) pair.
 * RX2 & RX3 = vertical   (elevation) pair.
 * If your board is mounted rotated 90 deg, swap the azimuth/elevation pairs. */
#define ANT_RX1_IDX            (0U)
#define ANT_RX2_IDX            (1U)
#define ANT_RX3_IDX            (2U)
#define ANT_AZ_A_IDX           ANT_RX1_IDX
#define ANT_AZ_B_IDX           ANT_RX3_IDX
#define ANT_EL_A_IDX           ANT_RX2_IDX
#define ANT_EL_B_IDX           ANT_RX3_IDX

#define BGT60TR13C_ANT_PITCH_M (0.0025f)  /* 2.5 mm on-package RX antenna spacing */
#define SPEED_OF_LIGHT_MPS     (299792458.0f)

/* Skip the first 2 chirps of each multi-chirp burst: BGT60TR13C wakes from
 * inter-frame sleep before chirp 0, so chirps 0..1 carry a baseband HPF/PLL
 * settling transient. Remaining 30 chirps are Hann-windowed and zero-padded to 32. */
#define SETTLE_CHIRPS          (2U)

/* Range bin search window (2x zero-padded 128-pt FFT on room-tuned P1 @ 13.90 cm/bin):
 * Bins 2..40 span ~0.28 m (plus close hand skirt) to ~5.56 m. */
#define MIN_VALID_BIN          (2U)
#define MAX_VALID_BIN          (40U)

/* Doppler detection & CFAR parameters:
 * - Doppler bin 0 (0 m/s static clutter) is removed by slow-time complex mean
 *   subtraction AND excluded from peak search.
 * - Doppler bins 1..15 = receding (+v), 17..31 = approaching (-v), 16 = Nyquist.
 *   Set DOPPLER_SIGN to -1.0f if your mounting/convention expects inverted sign. */
#define DOPPLER_GUARD_BINS     (2U)       /* Guard +/-2 Doppler bins around CUT */
#define DOPPLER_SIGN           (1.0f)
#define RD_CFAR_SCALE          (4.5f)     /* Coherent RD peak-to-local-noise ratio */
#define RD_ABS_FLOOR           (80.0f)    /* Minimum absolute RD magnitude floor (+5 dB VGA) */
#define CROSS_POWER_EPS        (1.0f)     /* Minimum |Z_A * conj(Z_B)|^2 for valid AoA */

/* 2-frame track confirmation & light output smoothing (eliminates single-frame spikes):
 * - A detection must repeat within +/-TRACK_MAX_BIN_JUMP range bins on consecutive
 *   frames before publishing TARGET_VALID.
 * - While locked on the same track, smooth distance, velocity, and angles. */
#define TRACK_MAX_BIN_JUMP     (3U)
#define TRACK_SMOOTH_ALPHA     (0.35f)
#define TRACK_VEL_SMOOTH_ALPHA (0.40f)

/* Calibration offsets:
 * - PHASE_OFFSET_AZ_RAD: stand/wave dead-center (0 deg az), read raw_phase_mrad,
 *   set PHASE_OFFSET_AZ_RAD = raw_phase_mrad / 1000.0f.
 * - PHASE_OFFSET_EL_RAD: stand/wave level with sensor (0 deg el), read el_phase_mrad,
 *   set PHASE_OFFSET_EL_RAD = el_phase_mrad / 1000.0f.
 * - RANGE_OFFSET_MM: place a target at a known distance (e.g. 2000 mm), set
 *   RANGE_OFFSET_MM = measured_dist_mm - true_dist_mm. */
#define PHASE_OFFSET_AZ_RAD    (0.0f)
#define PHASE_OFFSET_EL_RAD    (0.0f)
#define RANGE_OFFSET_MM        (0.0f)

static radar_dsp_config_t      s_cfg;
static uint32_t                s_fft_size = 0U;
static uint32_t                s_num_bins = 0U;
static float32_t               s_two_pi_d_over_lambda = PI;
static float32_t               s_vel_mps_per_bin = 0.0f;
static uint32_t                s_num_active_rx = 1U;
static bool                    s_has_az = false;
static bool                    s_has_el = false;
static bool                    s_initialized = false;

static arm_rfft_fast_instance_f32 s_rfft;
static float32_t s_range_window[MAX_CHIRP_SAMPLES];
static float32_t s_dop_window[DOPPLER_FFT_SIZE];
static float32_t s_dop_win_sum = 1.0f;
static uint32_t  s_dop_win_len = 0U;

/* Fast-time scratch buffers (de-interleaved RX1, RX2, RX3 + RFFT output) */
static float32_t s_in_rx[MAX_RX][MAX_FFT_SIZE];
static float32_t s_fft_tmp[MAX_FFT_SIZE];

/* 2D Range-Doppler complex cube (overwritten in-place from range-chirp to range-Doppler):
 * [ant][r_idx][2 * d_idx + {0:re, 1:im}]
 * 3 x 48 x 32 x 2 floats = 36 KB DTCM */
static float32_t s_rd_cube[MAX_RX][MAX_RD_BINS][DOPPLER_FFT_SIZE * 2U];

/* 2D Range-Doppler combined magnitude map (averaged across active RX channels):
 * 48 x 32 floats = 6 KB DTCM */
static float32_t s_rd_mag[MAX_RD_BINS][DOPPLER_FFT_SIZE];
static float32_t s_rd_row_sum[MAX_RD_BINS];

static uint32_t     s_frame_counter = 0U;
static uint32_t     s_last_noise_floor = 0U;
static radar_peak_t s_top_peaks[3];

/* 2-frame track confirmation & smoothing state */
static bool         s_prev_cand_valid = false;
static uint16_t     s_prev_cand_bin = 0U;
static bool         s_track_active = false;
static float32_t    s_smooth_dist_mm = 0.0f;
static float32_t    s_smooth_vel_mms = 0.0f;
static float32_t    s_smooth_az_deg = 0.0f;
static float32_t    s_smooth_el_deg = 0.0f;

/* Latest BMI270 IMU snapshot published atomically with each radar frame */
static bool         s_imu_valid = false;
static bool         s_imu_temp_valid = false;
static int16_t      s_imu_raw_ax = 0;
static int16_t      s_imu_raw_ay = 0;
static int16_t      s_imu_raw_az = 0;
static int16_t      s_imu_raw_gx = 0;
static int16_t      s_imu_raw_gy = 0;
static int16_t      s_imu_raw_gz = 0;
static int16_t      s_imu_raw_temp = RADAR_IPC_IMU_TEMP_INVALID_RAW;

/* Latest BMM350 magnetometer & DPS368 barometer snapshots */
static bool         s_mag_valid = false;
static int16_t      s_mag_mx_dut = 0;
static int16_t      s_mag_my_dut = 0;
static int16_t      s_mag_mz_dut = 0;
static int16_t      s_mag_temp_dc = 0;

static bool         s_baro_valid = false;
static uint32_t     s_baro_press_dpa = 0UL;
static int32_t      s_baro_temp_cd = 0;

static bool         s_imu_fifo_valid = false;
static uint16_t     s_imu_fifo_samples = 0U;
static uint16_t     s_imu_fifo_dt_10us = 0U;

static uint32_t     s_btn_press_cnt = 0UL;
static bool         s_btn_pressed = false;

static inline int16_t doppler_idx_to_signed(uint32_t d_idx)
{
    return (d_idx <= DOPPLER_HALF) ? (int16_t)d_idx : (int16_t)((int32_t)d_idx - (int32_t)DOPPLER_FFT_SIZE);
}

static bool compute_monopulse_angle(float32_t cross_re,
                                    float32_t cross_im,
                                    float32_t phase_offset_rad,
                                    int32_t  *out_raw_mrad,
                                    float32_t *out_angle_deg)
{
    float32_t cross_mag_sq = (cross_re * cross_re) + (cross_im * cross_im);
    if (cross_mag_sq <= CROSS_POWER_EPS)
    {
        *out_raw_mrad = 0;
        *out_angle_deg = 0.0f;
        return false;
    }

    float32_t dphi_raw = atan2f(cross_im, cross_re);
    *out_raw_mrad = (int32_t)lroundf(dphi_raw * 1000.0f);

    float32_t dphi = dphi_raw - phase_offset_rad;
    while (dphi >  PI) dphi -= 2.0f * PI;
    while (dphi < -PI) dphi += 2.0f * PI;

    float32_t sin_theta = dphi / s_two_pi_d_over_lambda;
    if (sin_theta >  1.0f) sin_theta =  1.0f;
    if (sin_theta < -1.0f) sin_theta = -1.0f;

    *out_angle_deg = asinf(sin_theta) * (180.0f / PI);
    return true;
}

static void build_doppler_window(uint32_t len)
{
    if (len == 0U)
    {
        s_dop_win_len = 0U;
        s_dop_win_sum = 1.0f;
        return;
    }

    if (len > DOPPLER_FFT_SIZE)
    {
        len = DOPPLER_FFT_SIZE;
    }

    float32_t sum = 0.0f;
    if (len == 1U)
    {
        s_dop_window[0] = 1.0f;
        sum = 1.0f;
    }
    else
    {
        for (uint32_t i = 0U; i < len; i++)
        {
            float32_t w = 0.5f * (1.0f - cosf((2.0f * PI * (float32_t)i) / (float32_t)(len - 1U)));
            s_dop_window[i] = w;
            sum += w;
        }
    }

    s_dop_win_len = len;
    s_dop_win_sum = (sum > 1e-6f) ? sum : 1.0f;
}

static void insert_top3(radar_peak_t top3[3], uint16_t bin, int16_t dop_bin, uint32_t mag)
{
    if (mag > top3[0].mag)
    {
        top3[2] = top3[1];
        top3[1] = top3[0];
        top3[0].bin = bin;
        top3[0].dop_bin = dop_bin;
        top3[0].mag = mag;
    }
    else if (mag > top3[1].mag)
    {
        top3[2] = top3[1];
        top3[1].bin = bin;
        top3[1].dop_bin = dop_bin;
        top3[1].mag = mag;
    }
    else if (mag > top3[2].mag)
    {
        top3[2].bin = bin;
        top3[2].dop_bin = dop_bin;
        top3[2].mag = mag;
    }
}

uint32_t radar_ipc_get_last_noise_floor(void)
{
    return s_last_noise_floor;
}

void radar_ipc_get_top_peaks(radar_peak_t out[3])
{
    if (out != NULL)
    {
        memcpy(out, s_top_peaks, sizeof(s_top_peaks));
    }
}

void radar_ipc_set_imu(int16_t raw_ax,
                       int16_t raw_ay,
                       int16_t raw_az,
                       int16_t raw_gx,
                       int16_t raw_gy,
                       int16_t raw_gz,
                       int16_t raw_temp,
                       bool    temp_valid,
                       bool    imu_valid)
{
    s_imu_valid      = imu_valid;
    s_imu_temp_valid = imu_valid && temp_valid;
    s_imu_raw_ax     = imu_valid ? raw_ax : 0;
    s_imu_raw_ay     = imu_valid ? raw_ay : 0;
    s_imu_raw_az     = imu_valid ? raw_az : 0;
    s_imu_raw_gx     = imu_valid ? raw_gx : 0;
    s_imu_raw_gy     = imu_valid ? raw_gy : 0;
    s_imu_raw_gz     = imu_valid ? raw_gz : 0;
    s_imu_raw_temp   = (imu_valid && temp_valid) ? raw_temp : RADAR_IPC_IMU_TEMP_INVALID_RAW;
}

void radar_ipc_set_mag(int16_t mx_dut,
                       int16_t my_dut,
                       int16_t mz_dut,
                       int16_t temp_dc,
                       bool    mag_valid)
{
    s_mag_valid   = mag_valid;
    s_mag_mx_dut  = mag_valid ? mx_dut : 0;
    s_mag_my_dut  = mag_valid ? my_dut : 0;
    s_mag_mz_dut  = mag_valid ? mz_dut : 0;
    s_mag_temp_dc = mag_valid ? temp_dc : 0;
}

void radar_ipc_set_baro(uint32_t press_dpa,
                        int32_t  temp_cd,
                        bool     baro_valid)
{
    s_baro_valid     = baro_valid;
    s_baro_press_dpa = baro_valid ? press_dpa : 0UL;
    s_baro_temp_cd   = baro_valid ? temp_cd : 0;
}

void radar_ipc_set_imu_fifo(uint16_t fifo_samples,
                            uint16_t fifo_dt_10us,
                            bool     fifo_valid)
{
    s_imu_fifo_valid   = fifo_valid;
    s_imu_fifo_samples = fifo_valid ? fifo_samples : 0U;
    s_imu_fifo_dt_10us = fifo_valid ? fifo_dt_10us : 0U;
}

void radar_ipc_set_button(uint32_t press_cnt,
                          bool     pressed)
{
    s_btn_press_cnt = press_cnt;
    s_btn_pressed   = pressed;
}

bool radar_ipc_init(const radar_dsp_config_t *cfg)
{
    s_initialized = false;

    if ((cfg == NULL) ||
        (cfg->num_rx == 0U) ||
        (cfg->samples_per_chirp < 16U) ||
        (cfg->samples_per_chirp > MAX_CHIRP_SAMPLES) ||
        (cfg->chirps_per_frame == 0U) ||
        (cfg->cm_per_bin <= 0.0f))
    {
        return false;
    }

    uint32_t fft_size = cfg->samples_per_chirp * 2U;
    if (arm_rfft_fast_init_f32(&s_rfft, (uint16_t)fft_size) != ARM_MATH_SUCCESS)
    {
        return false;
    }

    s_cfg = *cfg;
    s_fft_size = fft_size;
    s_num_bins = fft_size / 2U;
    s_num_active_rx = (cfg->num_rx > MAX_RX) ? MAX_RX : cfg->num_rx;
    s_has_az = (s_num_active_rx > ANT_AZ_B_IDX) && (s_num_active_rx > ANT_AZ_A_IDX);
    s_has_el = (s_num_active_rx > ANT_EL_B_IDX) && (s_num_active_rx > ANT_EL_A_IDX);

    /* Derive wavelength, 2*pi*d/lambda, and Doppler velocity scale from active preset */
    float32_t lambda_m = SPEED_OF_LIGHT_MPS / 60.0e9f;
    if ((cfg->start_freq_hz > 0ULL) && (cfg->end_freq_hz >= cfg->start_freq_hz))
    {
        float32_t f_center_hz = 0.5f * ((float32_t)cfg->start_freq_hz + (float32_t)cfg->end_freq_hz);
        lambda_m = SPEED_OF_LIGHT_MPS / f_center_hz;
    }
    s_two_pi_d_over_lambda = (2.0f * PI * BGT60TR13C_ANT_PITCH_M) / lambda_m;

    if (cfg->chirp_repetition_time_s > 0.0f)
    {
        s_vel_mps_per_bin = lambda_m / (2.0f * (float32_t)DOPPLER_FFT_SIZE * cfg->chirp_repetition_time_s);
    }
    else
    {
        s_vel_mps_per_bin = 0.0f;
    }

    for (uint32_t i = 0U; i < cfg->samples_per_chirp; i++)
    {
        s_range_window[i] = 0.5f * (1.0f - cosf((2.0f * PI * (float32_t)i) /
                                                (float32_t)(cfg->samples_per_chirp - 1U)));
    }

    uint32_t expected_used_chirps = (cfg->chirps_per_frame > SETTLE_CHIRPS)
                                        ? (cfg->chirps_per_frame - SETTLE_CHIRPS)
                                        : cfg->chirps_per_frame;
    build_doppler_window(expected_used_chirps);

    s_frame_counter = 0U;
    s_last_noise_floor = 0U;
    s_prev_cand_valid = false;
    s_prev_cand_bin = 0U;
    s_track_active = false;
    s_smooth_dist_mm = 0.0f;
    s_smooth_vel_mms = 0.0f;
    s_smooth_az_deg = 0.0f;
    s_smooth_el_deg = 0.0f;
    s_imu_valid = false;
    s_imu_temp_valid = false;
    s_imu_raw_ax = 0;
    s_imu_raw_ay = 0;
    s_imu_raw_az = 0;
    s_imu_raw_gx = 0;
    s_imu_raw_gy = 0;
    s_imu_raw_gz = 0;
    s_imu_raw_temp = RADAR_IPC_IMU_TEMP_INVALID_RAW;
    s_mag_valid = false;
    s_mag_mx_dut = 0;
    s_mag_my_dut = 0;
    s_mag_mz_dut = 0;
    s_mag_temp_dc = 0;
    s_baro_valid = false;
    s_baro_press_dpa = 0UL;
    s_baro_temp_cd = 0;
    s_imu_fifo_valid = false;
    s_imu_fifo_samples = 0U;
    s_imu_fifo_dt_10us = 0U;
    s_btn_press_cnt = 0UL;
    s_btn_pressed = false;
    memset(s_top_peaks, 0, sizeof(s_top_peaks));

    /* Initialize 96-byte shared SRAM mailbox with consistent seqlock state */
    volatile radar_ipc_mailbox_t *mb = g_shared_mailbox;
    mb->seq_begin       = 0UL;
    __DMB();
    mb->magic           = RADAR_IPC_MAGIC_INIT;
    mb->bin_and_dist_mm = 0UL;
    mb->best_mag        = 0UL;
    mb->angle_decideg   = 0;
    mb->raw_phase_mrad  = 0;
    mb->status_flags    = 0UL;
    mb->velocity_mms    = 0;
    mb->el_decideg      = 0;
    mb->el_phase_mrad   = 0;
    mb->doppler_and_snr = 0UL;
    mb->imu_acc_xy      = 0UL;
    mb->imu_acc_z_temp  = RADAR_IPC_PACK_S16_PAIR(RADAR_IPC_IMU_TEMP_INVALID_RAW, 0);
    mb->imu_gyr_xy      = 0UL;
    mb->imu_gyr_z_resv  = 0UL;
    mb->mag_xy          = 0UL;
    mb->mag_z_temp      = 0UL;
    mb->baro_press_dpa  = 0UL;
    mb->baro_temp_cd    = 0;
    mb->imu_fifo_dt_cnt = 0UL;
    mb->btn_press_cnt   = 0UL;
    mb->aux_reserved[0] = 0UL;
    mb->aux_reserved[1] = 0UL;
    __DMB();
    mb->frame_counter   = 0UL;
    __DMB();
    SCB_CleanDCache_by_Addr((uint32_t *)RADAR_IPC_SHARED_ADDR, (int32_t)sizeof(*mb));

    s_initialized = true;
    return true;
}

void radar_process_float_frame_and_send_ipc(const float *samples,
                                            uint32_t num_samples,
                                            uint32_t diag_flags)
{
    if (!s_initialized || (samples == NULL))
    {
        return;
    }

    const uint32_t num_rx = s_cfg.num_rx;
    const uint32_t active_rx = s_num_active_rx;
    const uint32_t chirp_samples = s_cfg.samples_per_chirp;
    const uint32_t samples_per_chirp_all_rx = chirp_samples * num_rx;

    const uint32_t available_chirps = num_samples / samples_per_chirp_all_rx;
    if (available_chirps == 0U)
    {
        return;
    }

    uint32_t total_chirps = (available_chirps < s_cfg.chirps_per_frame)
                                ? available_chirps
                                : s_cfg.chirps_per_frame;
    uint32_t start_chirp  = (total_chirps > SETTLE_CHIRPS) ? SETTLE_CHIRPS : 0U;
    uint32_t used_chirps  = total_chirps - start_chirp;
    if (used_chirps > DOPPLER_FFT_SIZE)
    {
        used_chirps = DOPPLER_FFT_SIZE;
    }
    if (used_chirps != s_dop_win_len)
    {
        build_doppler_window(used_chirps);
    }

    /* Search range [min_bin, max_bin); store [calc_min, calc_max) so sub-bin
     * interpolation and 3-bin mainlobe AoA always have valid neighbors. */
    const uint32_t min_bin  = (MIN_VALID_BIN < (s_num_bins - 2U)) ? MIN_VALID_BIN : 2U;
    uint32_t       max_bin  = (MAX_VALID_BIN < (s_num_bins - 1U)) ? MAX_VALID_BIN : (s_num_bins - 1U);
    const uint32_t calc_min = min_bin - 1U;
    uint32_t       calc_max = max_bin + 1U;
    if ((calc_max - calc_min) > MAX_RD_BINS)
    {
        calc_max = calc_min + MAX_RD_BINS;
        max_bin  = calc_max - 1U;
    }
    const uint32_t num_rd_bins = calc_max - calc_min;

    const float32_t inv_chirp_samples = 1.0f / (float32_t)chirp_samples;
    const float32_t inv_used_chirps   = 1.0f / (float32_t)used_chirps;
    const float32_t inv_dop_win_sum   = 1.0f / s_dop_win_sum;
    const float32_t inv_active_rx     = 1.0f / (float32_t)active_rx;
    const bool      use_doppler       = (used_chirps >= 4U);

    /* ------------------------------------------------------------------------
     * Stage 1: Fast-time Range FFT across all active RX antennas & chirps
     * ------------------------------------------------------------------------ */
    for (uint32_t c_idx = 0U; c_idx < used_chirps; c_idx++)
    {
        const float *chirp_ptr = &samples[(start_chirp + c_idx) * samples_per_chirp_all_rx];
        float32_t mean_rx[MAX_RX] = { 0.0f, 0.0f, 0.0f };

        for (uint32_t i = 0U; i < chirp_samples; i++)
        {
            const uint32_t base = i * num_rx;
            for (uint32_t a = 0U; a < active_rx; a++)
            {
                float32_t v = chirp_ptr[base + a];
                s_in_rx[a][i] = v;
                mean_rx[a] += v;
            }
        }

        for (uint32_t a = 0U; a < active_rx; a++)
        {
            float32_t mean = mean_rx[a] * inv_chirp_samples;
            for (uint32_t i = 0U; i < chirp_samples; i++)
            {
                s_in_rx[a][i] = (s_in_rx[a][i] - mean) * s_range_window[i];
            }
            for (uint32_t i = chirp_samples; i < s_fft_size; i++)
            {
                s_in_rx[a][i] = 0.0f;
            }

            arm_rfft_fast_f32(&s_rfft, s_in_rx[a], s_fft_tmp, 0);

            for (uint32_t r_idx = 0U; r_idx < num_rd_bins; r_idx++)
            {
                uint32_t b = calc_min + r_idx;
                s_rd_cube[a][r_idx][2U * c_idx]      = s_fft_tmp[2U * b];
                s_rd_cube[a][r_idx][2U * c_idx + 1U] = s_fft_tmp[2U * b + 1U];
            }
        }
    }

    /* ------------------------------------------------------------------------
     * Stage 2: Slow-time static clutter removal + 32-pt complex Doppler FFT
     *          (in-place on s_rd_cube, preserves complex phase for 3D AoA)
     * ------------------------------------------------------------------------ */
    float32_t global_mag_sum = 0.0f;
    uint32_t  global_cell_cnt = 0U;

    for (uint32_t r_idx = 0U; r_idx < num_rd_bins; r_idx++)
    {
        for (uint32_t a = 0U; a < active_rx; a++)
        {
            float32_t *vec = s_rd_cube[a][r_idx];

            /* Remove per-range-bin complex slow-time mean (zero-lag static clutter removal) */
            float32_t mean_re = 0.0f;
            float32_t mean_im = 0.0f;
            for (uint32_t c_idx = 0U; c_idx < used_chirps; c_idx++)
            {
                mean_re += vec[2U * c_idx];
                mean_im += vec[2U * c_idx + 1U];
            }
            mean_re *= inv_used_chirps;
            mean_im *= inv_used_chirps;

            for (uint32_t c_idx = 0U; c_idx < used_chirps; c_idx++)
            {
                float32_t w = s_dop_window[c_idx];
                vec[2U * c_idx]      = (vec[2U * c_idx]      - mean_re) * w;
                vec[2U * c_idx + 1U] = (vec[2U * c_idx + 1U] - mean_im) * w;
            }
            for (uint32_t c_idx = used_chirps; c_idx < DOPPLER_FFT_SIZE; c_idx++)
            {
                vec[2U * c_idx]      = 0.0f;
                vec[2U * c_idx + 1U] = 0.0f;
            }

            if (use_doppler)
            {
                arm_cfft_f32(&arm_cfft_sR_f32_len32, vec, 0, 1);
            }
        }

        /* Combine magnitude across all active RX antennas, normalized by Hann coherent gain */
        float32_t row_sum = 0.0f;
        uint32_t  b = calc_min + r_idx;
        bool      in_search = (b >= min_bin) && (b < max_bin);

        for (uint32_t d = 0U; d < DOPPLER_FFT_SIZE; d++)
        {
            float32_t mag_sum = 0.0f;
            for (uint32_t a = 0U; a < active_rx; a++)
            {
                float32_t re = s_rd_cube[a][r_idx][2U * d];
                float32_t im = s_rd_cube[a][r_idx][2U * d + 1U];
                mag_sum += sqrtf((re * re) + (im * im));
            }
            float32_t m = mag_sum * inv_active_rx * inv_dop_win_sum;
            s_rd_mag[r_idx][d] = m;

            if (d != 0U)
            {
                row_sum += m;
                if (in_search)
                {
                    global_mag_sum += m;
                    global_cell_cnt++;
                }
            }
        }
        s_rd_row_sum[r_idx] = row_sum;
    }

    float32_t global_noise = (global_cell_cnt > 0U)
                                 ? (global_mag_sum / (float32_t)global_cell_cnt)
                                 : 0.0f;
    s_last_noise_floor = (global_noise > 0.0f) ? (uint32_t)(global_noise + 0.5f) : 0U;

    /* ------------------------------------------------------------------------
     * Stage 3: 2D Range-Doppler peak search with per-row Doppler CFAR
     * ------------------------------------------------------------------------ */
    uint16_t     best_bin = 0U;
    uint32_t     best_dop_idx = 0U;
    float32_t    best_mag = 0.0f;
    float32_t    best_noise = global_noise;
    bool         target_valid = false;
    radar_peak_t top3[3] = { {0U, 0, 0UL}, {0U, 0, 0UL}, {0U, 0, 0UL} };

    if (use_doppler)
    {
        for (uint32_t b = min_bin; b < max_bin; b++)
        {
            uint32_t r_idx = b - calc_min;

            /* Find strongest non-zero Doppler bin for this range row */
            uint32_t  row_best_d = 1U;
            float32_t row_best_m = 0.0f;
            for (uint32_t d = 1U; d < DOPPLER_FFT_SIZE; d++)
            {
                float32_t m = s_rd_mag[r_idx][d];
                if (m > row_best_m)
                {
                    row_best_m = m;
                    row_best_d = d;
                }
            }

            /* Require local peak in range (at min_bin, allow close-range hand skirt) */
            float32_t m_prev = s_rd_mag[r_idx - 1U][row_best_d];
            float32_t m_next = s_rd_mag[r_idx + 1U][row_best_d];
            if ((row_best_m < m_next) || ((b > min_bin) && (row_best_m < m_prev)))
            {
                continue;
            }

            /* Track top-3 local range-Doppler peaks for RTT diagnostics */
            uint32_t m_u32 = (row_best_m > 0.0f) ? (uint32_t)(row_best_m + 0.5f) : 0UL;
            insert_top3(top3, (uint16_t)b, doppler_idx_to_signed(row_best_d), m_u32);

            if (row_best_m < RD_ABS_FLOOR)
            {
                continue;
            }

            /* Fast per-row Doppler CA-CFAR: exclude d=0 and +/-DOPPLER_GUARD_BINS around peak */
            float32_t excl_sum = 0.0f;
            uint32_t  excl_cnt = 0U;
            for (int32_t k = -(int32_t)DOPPLER_GUARD_BINS; k <= (int32_t)DOPPLER_GUARD_BINS; k++)
            {
                uint32_t dk = (uint32_t)(((int32_t)row_best_d + k + (int32_t)DOPPLER_FFT_SIZE) &
                                         (int32_t)(DOPPLER_FFT_SIZE - 1U));
                if (dk != 0U)
                {
                    excl_sum += s_rd_mag[r_idx][dk];
                    excl_cnt++;
                }
            }

            uint32_t  ref_cnt = (DOPPLER_FFT_SIZE - 1U) - excl_cnt;
            float32_t row_ref_sum = s_rd_row_sum[r_idx] - excl_sum;
            float32_t local_noise = (ref_cnt > 0U) ? (row_ref_sum / (float32_t)ref_cnt) : global_noise;
            if (local_noise < global_noise)
            {
                local_noise = global_noise;
            }

            float32_t threshold = RD_CFAR_SCALE * local_noise;
            if (threshold < RD_ABS_FLOOR)
            {
                threshold = RD_ABS_FLOOR;
            }

            if ((row_best_m >= threshold) && (row_best_m > best_mag))
            {
                best_mag = row_best_m;
                best_bin = (uint16_t)b;
                best_dop_idx = row_best_d;
                best_noise = local_noise;
                target_valid = true;
            }
        }
    }
    memcpy(s_top_peaks, top3, sizeof(s_top_peaks));

    if (target_valid)
    {
        s_last_noise_floor = (best_noise > 0.0f) ? (uint32_t)(best_noise + 0.5f) : 0U;
    }

    /* ------------------------------------------------------------------------
     * Stage 4: 2-frame range consistency gate
     * ------------------------------------------------------------------------ */
    bool confirmed_valid = false;
    if (target_valid && (best_bin > 0U))
    {
        if (s_prev_cand_valid)
        {
            uint32_t diff = (best_bin >= s_prev_cand_bin)
                                ? (uint32_t)(best_bin - s_prev_cand_bin)
                                : (uint32_t)(s_prev_cand_bin - best_bin);
            if (diff <= TRACK_MAX_BIN_JUMP)
            {
                confirmed_valid = true;
            }
        }
        s_prev_cand_valid = true;
        s_prev_cand_bin = best_bin;
    }
    else
    {
        s_prev_cand_valid = false;
        s_prev_cand_bin = 0U;
    }

    /* ------------------------------------------------------------------------
     * Stage 5: Sub-bin range, sub-bin velocity, and 3-RX Azimuth + Elevation AoA
     * ------------------------------------------------------------------------ */
    uint16_t dist_mm = 0U;
    int32_t  az_decideg = 0;
    int32_t  az_phase_mrad = 0;
    int32_t  el_decideg = 0;
    int32_t  el_phase_mrad = 0;
    int32_t  vel_mms = 0;
    int16_t  dop_bin_signed = 0;
    uint16_t snr_db_x10 = 0U;
    uint32_t status_flags = diag_flags;
    float32_t report_mag = 0.0f;

    if (confirmed_valid)
    {
        uint32_t r_idx = (uint32_t)best_bin - calc_min;
        status_flags |= RADAR_IPC_FLAG_TARGET_VALID;
        report_mag = best_mag;

        /* SNR in 0.1 dB units */
        float32_t snr_denom = (best_noise > 1e-3f) ? best_noise : 1.0f;
        float32_t snr_db = 20.0f * log10f(best_mag / snr_denom);
        if (snr_db > 0.0f)
        {
            float32_t snr_scaled = snr_db * 10.0f;
            snr_db_x10 = (snr_scaled > 65535.0f) ? 65535U : (uint16_t)(snr_scaled + 0.5f);
        }

        /* 5a. Sub-bin log-quadratic range interpolation */
        float32_t y_m = s_rd_mag[r_idx - 1U][best_dop_idx];
        float32_t y_0 = s_rd_mag[r_idx][best_dop_idx];
        float32_t y_p = s_rd_mag[r_idx + 1U][best_dop_idx];
        bool is_interior_peak = (y_0 >= y_m) && (y_0 >= y_p);
        float32_t r_delta = 0.0f;

        if (is_interior_peak && (y_m > 1e-3f) && (y_0 > 1e-3f) && (y_p > 1e-3f))
        {
            float32_t lm = logf(y_m);
            float32_t l0 = logf(y_0);
            float32_t lp = logf(y_p);
            float32_t denom = lm - (2.0f * l0) + lp;
            if (denom < -1e-6f)
            {
                r_delta = 0.5f * (lm - lp) / denom;
                if (r_delta >  0.5f) r_delta =  0.5f;
                if (r_delta < -0.5f) r_delta = -0.5f;
            }
        }

        float32_t d_mm = (((float32_t)best_bin + r_delta) * s_cfg.cm_per_bin * 10.0f) - RANGE_OFFSET_MM;
        if (d_mm < 0.0f)
        {
            d_mm = 0.0f;
        }
        else if (d_mm > 65535.0f)
        {
            d_mm = 65535.0f;
        }

        /* 5b. Sub-bin Doppler velocity interpolation */
        dop_bin_signed = doppler_idx_to_signed(best_dop_idx);
        float32_t raw_vel_mms = 0.0f;
        bool vel_ok = false;

        if (use_doppler && (s_vel_mps_per_bin > 0.0f))
        {
            uint32_t d_prev = (best_dop_idx - 1U) & (DOPPLER_FFT_SIZE - 1U);
            uint32_t d_next = (best_dop_idx + 1U) & (DOPPLER_FFT_SIZE - 1U);
            float32_t d_delta = 0.0f;

            /* Only interpolate when both neighbors are non-zero Doppler bins */
            if ((d_prev != 0U) && (d_next != 0U))
            {
                float32_t dm = s_rd_mag[r_idx][d_prev];
                float32_t d0 = s_rd_mag[r_idx][best_dop_idx];
                float32_t dp = s_rd_mag[r_idx][d_next];
                if ((d0 >= dm) && (d0 >= dp) && (dm > 1e-3f) && (d0 > 1e-3f) && (dp > 1e-3f))
                {
                    float32_t lm = logf(dm);
                    float32_t l0 = logf(d0);
                    float32_t lp = logf(dp);
                    float32_t denom = lm - (2.0f * l0) + lp;
                    if (denom < -1e-6f)
                    {
                        d_delta = 0.5f * (lm - lp) / denom;
                        if (d_delta >  0.5f) d_delta =  0.5f;
                        if (d_delta < -0.5f) d_delta = -0.5f;
                    }
                }
            }

            raw_vel_mms = DOPPLER_SIGN * ((float32_t)dop_bin_signed + d_delta) *
                          s_vel_mps_per_bin * 1000.0f;
            status_flags |= RADAR_IPC_FLAG_VEL_VALID;
            vel_ok = true;
        }

        /* 5c. 3-bin mainlobe coherent cross-spectrum AoA (Azimuth: RX1*RX3*, Elevation: RX2*RX3*) */
        float32_t az_deg = 0.0f;
        float32_t el_deg = 0.0f;
        bool az_ok = false;
        bool el_ok = false;

        uint32_t r_start = is_interior_peak ? (r_idx - 1U) : r_idx;
        uint32_t r_end   = r_idx + 1U;

        if (s_has_az)
        {
            float32_t cross_re = 0.0f;
            float32_t cross_im = 0.0f;
            for (uint32_t rr = r_start; rr <= r_end; rr++)
            {
                float32_t a_re = s_rd_cube[ANT_AZ_A_IDX][rr][2U * best_dop_idx];
                float32_t a_im = s_rd_cube[ANT_AZ_A_IDX][rr][2U * best_dop_idx + 1U];
                float32_t b_re = s_rd_cube[ANT_AZ_B_IDX][rr][2U * best_dop_idx];
                float32_t b_im = s_rd_cube[ANT_AZ_B_IDX][rr][2U * best_dop_idx + 1U];
                cross_re += (a_re * b_re) + (a_im * b_im);
                cross_im += (a_im * b_re) - (a_re * b_im);
            }
            float32_t scale = inv_dop_win_sum * inv_dop_win_sum;
            az_ok = compute_monopulse_angle(cross_re * scale,
                                            cross_im * scale,
                                            PHASE_OFFSET_AZ_RAD,
                                            &az_phase_mrad,
                                            &az_deg);
            if (!az_ok)
            {
                status_flags |= RADAR_IPC_FLAG_ANT_CROSS_WEAK;
            }
        }

        if (s_has_el)
        {
            float32_t cross_re = 0.0f;
            float32_t cross_im = 0.0f;
            for (uint32_t rr = r_start; rr <= r_end; rr++)
            {
                float32_t a_re = s_rd_cube[ANT_EL_A_IDX][rr][2U * best_dop_idx];
                float32_t a_im = s_rd_cube[ANT_EL_A_IDX][rr][2U * best_dop_idx + 1U];
                float32_t b_re = s_rd_cube[ANT_EL_B_IDX][rr][2U * best_dop_idx];
                float32_t b_im = s_rd_cube[ANT_EL_B_IDX][rr][2U * best_dop_idx + 1U];
                cross_re += (a_re * b_re) + (a_im * b_im);
                cross_im += (a_im * b_re) - (a_re * b_im);
            }
            float32_t scale = inv_dop_win_sum * inv_dop_win_sum;
            el_ok = compute_monopulse_angle(cross_re * scale,
                                            cross_im * scale,
                                            PHASE_OFFSET_EL_RAD,
                                            &el_phase_mrad,
                                            &el_deg);
            if (el_ok)
            {
                status_flags |= RADAR_IPC_FLAG_EL_VALID;
            }
            else
            {
                status_flags |= RADAR_IPC_FLAG_EL_CROSS_WEAK;
            }
        }

        /* 5d. Light EMA smoothing while locked on a continuous track */
        if (!s_track_active)
        {
            s_smooth_dist_mm = d_mm;
            s_smooth_vel_mms = vel_ok ? raw_vel_mms : 0.0f;
            s_smooth_az_deg  = az_ok ? az_deg : 0.0f;
            s_smooth_el_deg  = el_ok ? el_deg : 0.0f;
            s_track_active   = true;
        }
        else
        {
            s_smooth_dist_mm += TRACK_SMOOTH_ALPHA * (d_mm - s_smooth_dist_mm);
            if (vel_ok)
            {
                s_smooth_vel_mms += TRACK_VEL_SMOOTH_ALPHA * (raw_vel_mms - s_smooth_vel_mms);
            }
            if (az_ok)
            {
                s_smooth_az_deg += TRACK_SMOOTH_ALPHA * (az_deg - s_smooth_az_deg);
            }
            if (el_ok)
            {
                s_smooth_el_deg += TRACK_SMOOTH_ALPHA * (el_deg - s_smooth_el_deg);
            }
        }

        dist_mm    = (uint16_t)(s_smooth_dist_mm + 0.5f);
        vel_mms    = vel_ok ? (int32_t)lroundf(s_smooth_vel_mms) : 0;
        az_decideg = az_ok  ? (int32_t)lroundf(s_smooth_az_deg * 10.0f) : 0;
        el_decideg = el_ok  ? (int32_t)lroundf(s_smooth_el_deg * 10.0f) : 0;
    }
    else
    {
        best_bin = 0U;
        s_track_active = false;
    }

    /* ------------------------------------------------------------------------
     * Stage 6: Publish to 96-byte Shared SRAM mailbox (0x262FC000..0x262FC05F)
     * Seqlock write order preserves backwards compatibility for [0..5]/[0..15] readers.
     * ------------------------------------------------------------------------ */
    if (s_imu_valid)
    {
        status_flags |= RADAR_IPC_FLAG_IMU_VALID;
        if (s_imu_temp_valid)
        {
            status_flags |= RADAR_IPC_FLAG_IMU_TEMP_VALID;
        }
    }
    if (s_mag_valid)
    {
        status_flags |= RADAR_IPC_FLAG_MAG_VALID;
    }
    if (s_baro_valid)
    {
        status_flags |= RADAR_IPC_FLAG_BARO_VALID;
    }
    if (s_imu_fifo_valid)
    {
        status_flags |= RADAR_IPC_FLAG_IMU_FIFO_VALID;
    }
    if (s_btn_pressed)
    {
        status_flags |= RADAR_IPC_FLAG_BTN_PRESSED;
    }

    uint32_t next_frame = s_frame_counter + 1U;
    s_frame_counter = next_frame;

    volatile radar_ipc_mailbox_t *mb = g_shared_mailbox;
    mb->seq_begin       = next_frame;
    __DMB();
    mb->magic           = RADAR_IPC_MAGIC_ACTIVE;
    mb->bin_and_dist_mm = RADAR_IPC_PACK_BIN_DIST(best_bin, dist_mm);
    mb->best_mag        = (report_mag > 0.0f) ? (uint32_t)report_mag : 0UL;
    mb->angle_decideg   = az_decideg;
    mb->raw_phase_mrad  = az_phase_mrad;
    mb->status_flags    = status_flags;
    mb->velocity_mms    = vel_mms;
    mb->el_decideg      = el_decideg;
    mb->el_phase_mrad   = el_phase_mrad;
    mb->doppler_and_snr = RADAR_IPC_PACK_DOPPLER_SNR(dop_bin_signed, snr_db_x10);
    mb->imu_acc_xy      = RADAR_IPC_PACK_S16_PAIR(s_imu_raw_ay, s_imu_raw_ax);
    mb->imu_acc_z_temp  = RADAR_IPC_PACK_S16_PAIR(s_imu_raw_temp, s_imu_raw_az);
    mb->imu_gyr_xy      = RADAR_IPC_PACK_S16_PAIR(s_imu_raw_gy, s_imu_raw_gx);
    mb->imu_gyr_z_resv  = RADAR_IPC_PACK_S16_PAIR(0, s_imu_raw_gz);
    mb->mag_xy          = RADAR_IPC_PACK_S16_PAIR(s_mag_my_dut, s_mag_mx_dut);
    mb->mag_z_temp      = RADAR_IPC_PACK_S16_PAIR(s_mag_temp_dc, s_mag_mz_dut);
    mb->baro_press_dpa  = s_baro_press_dpa;
    mb->baro_temp_cd    = s_baro_temp_cd;
    mb->imu_fifo_dt_cnt = RADAR_IPC_PACK_S16_PAIR(s_imu_fifo_dt_10us, s_imu_fifo_samples);
    mb->btn_press_cnt   = s_btn_press_cnt;
    mb->aux_reserved[0] = 0UL;
    mb->aux_reserved[1] = 0UL;
    __DMB();
    mb->frame_counter   = next_frame;
    __DMB();
    SCB_CleanDCache_by_Addr((uint32_t *)RADAR_IPC_SHARED_ADDR, (int32_t)sizeof(*mb));

	/* Update CM55 M314 audio synthesizer with live smoothed distance (0 = idle sweep) */
    m314_audio_set_target(dist_mm);
}
