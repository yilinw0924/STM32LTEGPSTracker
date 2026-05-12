/* ---------- buzzer.c ---------- */
#include "buzzer.h"

extern TIM_HandleTypeDef htim3; // defined elsewhere (MX_TIM3_Init)
extern void enter_deep_sleep(void);
static const uint32_t TIMER_CLK = 1000000UL; // 1 MHz timer tick (Prescaler set appropriately)

typedef enum {
    BUZ_IDLE = 0,
    BUZ_ON,
    BUZ_OFF,
    BUZ_DONE
} buz_state_t;

typedef struct {
    buz_state_t state;
    uint32_t on_ms;
    uint32_t off_ms;
    uint8_t  beeps_target;
    uint8_t  beeps_done;
    uint32_t timestamp;
    uint32_t freq_hz;
    uint16_t duty_percent;  // 0..100
} buz_ctx_t;

static buz_ctx_t ctx;

void buzzer_init(void)
{
    ctx.state = BUZ_IDLE;
    ctx.on_ms = 200;
    ctx.off_ms = 200;
    ctx.beeps_target = 10;
    ctx.beeps_done = 0;
    ctx.timestamp = HAL_GetTick();
    ctx.freq_hz = 3000;    // default 3 kHz
    ctx.duty_percent = 40; // moderate loudness
    // ensure timer already configured (one-time init elsewhere)
    buzzer_set_frequency(ctx.freq_hz);
}

void buzzer_set_frequency(uint32_t freq_hz)
{
    if (freq_hz == 0) return;
    ctx.freq_hz = freq_hz;

    uint32_t period = TIMER_CLK / freq_hz;
    if (period < 3) period = 3; // safety
    uint32_t arr = period - 1;
    uint32_t ccr = (period * ctx.duty_percent) / 100;
    if (ccr == 0) ccr = 1;

    __HAL_TIM_DISABLE(&htim3);
    __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr);
    __HAL_TIM_ENABLE(&htim3);
}

void buzzer_start(void)
{
    // ensure compare has been set
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

void buzzer_stop(void)
{
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
}

/* Start the default pattern: 3 beeps of on_ms / off_ms */
void buzzer_pattern_start(void)
{
    ctx.state = BUZ_ON;
    ctx.beeps_done = 0;
    ctx.timestamp = HAL_GetTick();
    buzzer_set_frequency(ctx.freq_hz); // ensure timer params match
    buzzer_start();
}

/* non-blocking tick; call frequently from main loop or scheduler */
void buzzer_task(void)
{
    uint32_t now = HAL_GetTick();

    switch (ctx.state)
    {
        case BUZ_IDLE:
						break;
        case BUZ_DONE:
            // nothing to do
						enter_deep_sleep();
						ctx.state = BUZ_IDLE;
            break;

        case BUZ_ON:
            if ((now - ctx.timestamp) >= ctx.on_ms)
            {
                buzzer_stop();
                ctx.timestamp = now;
                ctx.state = BUZ_OFF;
                ctx.beeps_done++;
                if (ctx.beeps_done >= ctx.beeps_target)
                {
                    // complete after the last on (optionally skip final off)
                    ctx.state = BUZ_DONE;
                }
            }
            break;

        case BUZ_OFF:
            if ((now - ctx.timestamp) >= ctx.off_ms)
            {
                // start next beep
                ctx.timestamp = now;
                buzzer_set_frequency(ctx.freq_hz);
                buzzer_start();
                ctx.state = BUZ_ON;
            }
            break;
    }
}
