/* ---------- buzzer.h ---------- */
#include "stm32f1xx_hal.h"

void buzzer_init(void);                       // call after MX_TIM3_Init and GPIO init
void buzzer_set_frequency(uint32_t freq_hz);  // change frequency on the fly
void buzzer_start(void);                      // start steady tone
void buzzer_stop(void);                       // stop steady tone

// non-blocking pattern API
void buzzer_pattern_start(void);              // start default pattern (3 beeps)
void buzzer_task(void);  