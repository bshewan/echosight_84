#ifndef RADAR_IPC_BRIDGE_H
#define RADAR_IPC_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>
#include "radar_ipc_mailbox.h"

typedef struct
{
    uint32_t num_rx;
    uint32_t samples_per_chirp;
    uint32_t chirps_per_frame;
    uint64_t start_freq_hz;
    uint64_t end_freq_hz;
    float    chirp_repetition_time_s;
    float    cm_per_bin;
} radar_dsp_config_t;

typedef struct
{
    uint16_t bin;
    int16_t  dop_bin;
    uint32_t mag;
} radar_peak_t;

bool radar_ipc_init(const radar_dsp_config_t *cfg);
void radar_ipc_set_imu(int16_t raw_ax,
                       int16_t raw_ay,
                       int16_t raw_az,
                       int16_t raw_gx,
                       int16_t raw_gy,
                       int16_t raw_gz,
                       int16_t raw_temp,
                       bool    temp_valid,
                       bool    imu_valid);
void radar_ipc_set_mag(int16_t mx_dut,
                       int16_t my_dut,
                       int16_t mz_dut,
                       int16_t temp_dc,
                       bool    mag_valid);
void radar_ipc_set_baro(uint32_t press_dpa,
                        int32_t  temp_cd,
                        bool     baro_valid);
void radar_ipc_set_imu_fifo(uint16_t fifo_samples,
                            uint16_t fifo_dt_10us,
                            bool     fifo_valid);
void radar_ipc_set_button(uint32_t press_cnt,
                          bool     pressed);
void radar_process_float_frame_and_send_ipc(const float *samples,
                                            uint32_t num_samples,
                                            uint32_t diag_flags);
uint32_t radar_ipc_get_last_noise_floor(void);
void radar_ipc_get_top_peaks(radar_peak_t out[3]);

#endif /* RADAR_IPC_BRIDGE_H */
