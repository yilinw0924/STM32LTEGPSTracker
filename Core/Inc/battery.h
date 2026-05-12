#include "stm32f1xx_hal.h"

float read_battery_voltage(void);
uint16_t read_adc_raw(void);
int battery_percent(void);