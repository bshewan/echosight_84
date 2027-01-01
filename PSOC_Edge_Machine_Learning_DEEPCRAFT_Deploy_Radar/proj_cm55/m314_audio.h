#ifndef M314_AUDIO_H
#define M314_AUDIO_H

#include <stdint.h>
#include "mtb_hal.h"

/* Initializes ONLY the TDM TX pins and TDM_STRUCT0_TX ISR (safe alongside M33) */
void m314_audio_init(mtb_hal_i2c_t *i2c_hal);

/* Updates the live radar target distance (0 = no motion / idle sweep loop) */
void m314_audio_set_target(uint16_t dist_mm);

#endif /* M314_AUDIO_H */