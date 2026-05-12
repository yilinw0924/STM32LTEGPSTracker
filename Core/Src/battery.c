#include "adc.h"
#include "battery.h"

#define ADC_REF_VOLT     3.3f
#define ADC_MAX          4095.0f
#define BAT_DIV_FACTOR   3.13f    // (147k + 47k) / 47k
#define BAT_ALPHA        0.1f     // EMA coefficient

static float batt_voltage_filtered = 0.0f;

uint16_t read_adc_raw(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint16_t raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return raw;
}

float read_battery_voltage(void)
{
    uint16_t raw = read_adc_raw();

    float v_adc  = (ADC_REF_VOLT * raw) / ADC_MAX;
    float v_batt = v_adc * BAT_DIV_FACTOR;

    // ---- EMA filtering ----
    if (batt_voltage_filtered == 0.0f)
    {
        // First sample initialization
        batt_voltage_filtered = v_batt;
    }
    else
    {
        batt_voltage_filtered =
            (BAT_ALPHA * v_batt) +
            ((1.0f - BAT_ALPHA) * batt_voltage_filtered);
    }

    return batt_voltage_filtered;
}

int battery_percent(void)
{
    float vbatt = read_battery_voltage();

    if (vbatt >= 4.15f) return 100;
    if (vbatt >= 3.95f) return 80;
    if (vbatt >= 3.80f) return 60;
    if (vbatt >= 3.70f) return 40;
    if (vbatt >= 3.60f) return 20;
    if (vbatt >= 3.50f) return 10;
    return 5;
}