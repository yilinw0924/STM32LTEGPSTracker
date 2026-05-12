/* ---------- a7670c.h ---------- */
#include "stm32f1xx_hal.h"
#include <string.h>
#include <stdio.h>

#define ADMIN_MAX_LEN			15
#define ADMIN_MAX_COUNT		3

// Increased timeouts for real-world modules
#define CSQ_MIN_LEVEL      8      // minimum RSSI level (0..31), 99 = unknown
#define RESPONSE_TIMEOUT   8000   // generic response timeout (ms)
#define PROMPT_TIMEOUT     8000   // wait for '>' prompt (ms)
#define SMS_SEND_TIMEOUT   30000  // wait for OK or CMS ERROR after Ctrl+Z (ms)

#define RINGBUF_SIZE   1024
#define INIT_CMD_NUM		13

#define SMS_RETRY_COUNT 3


int A7670C_Initialize(void);
int is_admin_number(const char *caller);
int sms_main_process(void);
void rb_init(void);

int gnss_get_fix(double *out_lat, double *out_lon, uint32_t timeout_ms);
