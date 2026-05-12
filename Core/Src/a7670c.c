/* ---------- buzzer.c ---------- */
#include "a7670c.h"
#include "main.h"
#include "buzzer.h"
#include "battery.h"
#include <stdlib.h>

double lat = 0;
double lon = 0;

static uint32_t unix_time = 0;
static uint32_t last_sync_tick = 0;

extern TIM_HandleTypeDef htim2; 
extern UART_HandleTypeDef huart1;

extern volatile uint8_t ringbuf[RINGBUF_SIZE];
extern volatile uint16_t rb_head;
extern volatile uint16_t rb_tail;
char tmp_buf[RINGBUF_SIZE];

extern char admin_num_list[ADMIN_MAX_COUNT][ADMIN_MAX_LEN];
extern uint8_t admin_count;

extern uint8_t buzzer_started;
extern uint8_t wire_cut_flag;

static int rb_get_char(void);
static uint16_t rb_available(void);
static uint16_t rb_peek_all(char *out, uint16_t maxlen); // peek (no consume)
static uint16_t rb_read_line(char *out, uint16_t maxlen); // consumes up to newline
extern void set_module_sleep(uint8_t sleep);


static int sms_check_new_index_from_urc(void); // parse +CMTI from ringbuf (peek), returns index or -1
static int sms_read_by_index(int index, char *out_msg, int out_maxlen, char *out_sender, int sender_maxlen);
static int sms_delete_index(int index);
int sms_send_retry(const char *number, const char *msg);
int sms_send_to(const char *number, const char *msg);
int sms_main_process(void);

static void flush_ringbuf(void);
static int send_raw_at(const char *cmd);
int send_at_wait(const char *cmd, const char *expect, uint32_t timeout);
int wait_for_pattern(const char *pattern, uint32_t timeout);

static int gnss_query_once(double *lat, double *lon);

extern void enter_deep_sleep(void);//enter module deep sleep;
extern void Save_Admin_Number_To_Flash(void);

int A7670C_Initialize(void)
{
	int result_res = 0;
	while(!wait_for_pattern("PB DONE", 1000)){
		HAL_Delay(100);
	};
	
	HAL_Delay(1000);
	
	// 1. Initialize GSM module
	result_res += send_at_wait("AT\r\r\n", "OK", 2000);
		
	result_res += send_at_wait("ATE0\r\r\n", "OK", 2000);      // Echo off
	
	result_res += send_at_wait("AT+CGEREP=0,0\r\r\n", "OK", 2000);
	
	result_res += send_at_wait("AT+CATR=0\r\r\n", "OK", 5000);
	
	result_res += send_at_wait("AT+CFGRI=1,20,600\r\r\n", "OK", 5000);
	
	result_res += send_at_wait("AT+CPIN?\r\r\n", "READY", 2000);  // 
	
	result_res += send_at_wait("AT+CREG=2\r\r\n", "OK", 2000);  // 
	
	result_res += send_at_wait("AT+CREG?\r\r\n", "+CREG", 2000);  // 	
	// 2. Enable SMS text mode
	result_res += send_at_wait("AT+CMGF=1\r\r\n", "OK", 2000);
	
	result_res += send_at_wait("AT+CNMI=2,1,0,0,0\r\r\n", "OK", 5000);  // 
	result_res += send_at_wait("AT+CMGD=1,2\r\r\n", "OK", 5000);
	
	result_res += send_at_wait("AT+CSCLK=1\r\r\n", "OK", 5000);
	result_res += send_at_wait("AT+CTZU=1\r\r\n", "OK", 5000);
	result_res += send_at_wait("AT&W\r\r\n", "OK", 5000);
	
	return result_res;
}

int A7670C_Reconfig(void)
{
	int result_res = 0;
	
	HAL_Delay(1000);
	
	// 1. Initialize GSM module
	result_res += send_at_wait("AT\r\r\n", "OK", 2000);
		
	result_res += send_at_wait("ATE0\r\r\n", "OK", 2000);      // Echo off
	
	result_res += send_at_wait("AT+CGEREP=0,0\r\r\n", "OK", 2000);
	
	result_res += send_at_wait("AT+CATR=0\r\r\n", "OK", 5000);
	
	result_res += send_at_wait("AT+CFGRI=1,20,600\r\r\n", "OK", 5000);
	
	result_res += send_at_wait("AT+CREG=2\r\r\n", "OK", 2000);  // Check SIM ready
	// 2. Enable SMS text mode
	result_res += send_at_wait("AT+CMGF=1\r\r\n", "OK", 2000);

	result_res += send_at_wait("AT+CSCA=\"+8613800755500\"\r\r\n", "OK", 5000);
	
	result_res += send_at_wait("AT+CSCLK=1\r\r\n", "OK", 5000);
	return result_res;
}

void rb_init(void)
{
    rb_head = rb_tail = 0;
    memset((void*)ringbuf, 0, sizeof(ringbuf));
		memset((void*)tmp_buf, 0, sizeof(tmp_buf));
}

int Is_Admin(const char *num)
{
    for (int i = 0; i < admin_count; i++)
        if (strcmp(admin_num_list[i], num) == 0)
            return 1;

    return 0;
}

void Add_Admin(const char *num)
{
    if (Is_Admin(num)) return;

    if (admin_count >= ADMIN_MAX_COUNT) return;

    strncpy(admin_num_list[admin_count], num, ADMIN_MAX_LEN - 1);
    admin_num_list[admin_count][ADMIN_MAX_LEN - 1] = '\0';

    admin_count++;

    Save_Admin_Number_To_Flash();
}

void Remove_Admin(const char *num)
{
    for (int i = 0; i < admin_count; i++)
    {
        if (strcmp(admin_num_list[i], num) == 0)
        {
            // Move last admin here
            memcpy(admin_num_list[i], admin_num_list[admin_count - 1], ADMIN_MAX_LEN);

            admin_count--;
            Save_Admin_Number_To_Flash();
            return;
        }
    }
}

int gsm_get_time(char *out, int out_len)
{
    char buf[64];
    char temp_str[64];

    flush_ringbuf();
    send_raw_at("AT+CCLK?\r\n");

    if (!wait_for_pattern("+CCLK:", 3000))
        return 0;

    rb_peek_all(buf, sizeof(buf));

		if (sscanf(buf,
				"%*[^+] +CCLK: \"%[^\"\r\n]\"",
				temp_str) != 1)
				return 0;

    snprintf(out, out_len,
        "20%s",
        temp_str);

    return 1;
}

int sms_main_process(void)
{
		
    /* ---- 1. Wake module cleanly ---- */
    set_module_sleep(0);
    HAL_Delay(3000);   // 300ms is enough for A7670C DTR wake

    /* ---- 2. Wait up to 2 seconds for the CMTI URC ---- */
    uint32_t start = HAL_GetTick();
    int sms_index = -1;
		
		int is_call = 0;
    char caller[64] = {0};
		char reply[128];
		char time_str[32];
		char msg[160];
		
		
    while (HAL_GetTick() - start < 4000)
    {			
				if (wire_cut_flag)
				{					
						if (!gsm_get_time(time_str, sizeof(time_str)))
								strcpy(time_str, "TIME UNAVAILABLE");
						sms_send_retry(admin_num_list[0], "Alert: Wire Cut Detected!");
						if (gnss_get_fix(&lat, &lon, 60000))   // 60 sec timeout
						{
								sprintf(msg,
									"Last fix: %s\nLat: %.6f\nLon: %.6f\nMap: https://maps.google.com/?q=%.6f,%.6f",
												 time_str, lat, lon, lat, lon);

								sms_send_retry(admin_num_list[0], msg);
						}						
						wire_cut_flag = 0;
						flush_ringbuf();
						enter_deep_sleep();
						return 1;
				}
				
        rb_peek_all(tmp_buf, sizeof(tmp_buf));
				char *pb_done = strstr(tmp_buf, "PB DONE");
				if (pb_done)
        {
            A7670C_Reconfig();
						flush_ringbuf();
						enter_deep_sleep();
						return 1;
        }
				char *sms_full = strstr(tmp_buf, "SMS FULL");
				if (sms_full)
        {
            send_at_wait("AT+CMGD=1,2\r\r\n", "OK", 5000);
        }
				
				
        char *p = strstr(tmp_buf, "+CMTI:");
				char *p_ring = strstr(tmp_buf, "RING");
        if (p)
        {
            if (sscanf(p, "+CMTI: \"SM\",%d", &sms_index) == 1)
                break;
        }
				
				if (p_ring)
        {
            // No CLIP yet — try asking module for active call CLCC
            // send AT+CLCC and parse response
            send_raw_at("AT+CLCC\r\r\n");
            HAL_Delay(200);
            rb_peek_all(tmp_buf, sizeof(tmp_buf));
            char *p_clcc = strstr(tmp_buf, "+CLCC:");
            if (p_clcc)
            {
                // crude parse: find the quoted number in +CLCC response
                char *q = strchr(p_clcc, '\"');
                if (q)
                {
                    char *q2 = strchr(q+1, '\"');
                    if (q2 && (q2 - q - 1) < (int)sizeof(caller))
                    {
                        int len = (int)(q2 - q - 1);
                        memcpy(caller, q+1, len);
                        caller[len] = 0;
                        is_call = 1;
                        break;
                    }
                }
            }
        }

        HAL_Delay(20);
    }
		
		if (is_call)
    {
        //  -- handle incoming call: hang up and send SMS reply --
        if (strlen(caller) > 0 && (is_admin_number(caller))) 
        {
            // hang up the call
						
						send_at_wait("AT+CHUP\r\r\n", "END", 3000);
						//send_at_wait("AT+CVHU=0\r\r\n", "OK", 3000);
            //send_raw_at("ATH\r\r\n");
            //HAL_Delay(200);
						int bat_per = battery_percent();
						if (gnss_get_fix(&lat, &lon, 60000))   // 60 sec timeout
						{
								sprintf(msg,
							"Call Hang up: BAT: %d%%\nLast Lat: %.6f\nLon: %.6f\nMap: https://maps.google.com/?q=%.6f,%.6f",
												 bat_per, lat, lon, lat, lon);

								sms_send_retry(caller, msg);
						}
						else
						{
								sms_send_retry(caller, "Call Hang up: No valid fix found.");
						}
        }
        // go back to sleep
        flush_ringbuf();
				enter_deep_sleep();
        return 1;
    }

    if (sms_index < 0)
    {
        /* No valid CMTI — go back to sleep */
				enter_deep_sleep();
        return 0;
    }

    /* ---- 4. Clear buffer so CMGR result is clean ---- */
    flush_ringbuf();
    HAL_Delay(20);

    /* ---- 5. Read SMS ---- */
    char sms_text[256];
    char sender[64];
    sms_text[0] = 0;
    sender[0] = 0;

    if (!sms_read_by_index(sms_index, sms_text, sizeof(sms_text), sender, sizeof(sender)))
    {
				enter_deep_sleep();
        return 0;
    }

    /* ---- 6. Process the SMS ---- */
    if (strlen(sender) > 0)
    {
			if (Is_Admin(sender)){
				if (strstr(sms_text, "STATUS") || strstr(sms_text, "Status") || strstr(sms_text, "status"))
				{
					int bat_per = battery_percent();
					if (!gsm_get_time(time_str, sizeof(time_str)))
						strcpy(time_str, "TIME UNAVAILABLE");
					if (gnss_get_fix(&lat, &lon, 60000))   // 60 sec timeout
					{
							sprintf(msg,
									"BAT: %d%%\nLast Fix: %s\nLat: %.6f\nLon: %.6f\nMap: https://maps.google.com/?q=%.6f,%.6f",
											 bat_per, time_str, lat, lon, lat, lon);

							sms_send_retry(sender, msg);
					}
					else
					{
							sms_send_retry(sender, "GPS FAILED: No valid fix found.");
					}
				}
				else if (strstr(sms_text, "WHERE") || strstr(sms_text, "Where") || strstr(sms_text, "where"))
				{
						/* Replace with real GPS read if available */
						//sms_send_retry(sender, "GPS: 48.858N, 2.294E");
						//sms_send_retry(sender, "Getting GPS fix... please wait 20-40 seconds.");
						if (!gsm_get_time(time_str, sizeof(time_str)))
							strcpy(time_str, "TIME UNAVAILABLE");
						if (gnss_get_fix(&lat, &lon, 60000))   // 60 sec timeout
						{
								sprintf(msg,
												 "Last Fix: %s\nLat: %.6f\nLon: %.6f\nMap: https://maps.google.com/?q=%.6f,%.6f",
												 time_str, lat, lon, lat, lon);

								sms_send_retry(sender, msg);
						}
						else
						{
								sms_send_retry(sender, "GPS FAILED: No valid fix found.");
						}
				}
				else if (strstr(sms_text, "BUZZ") || strstr(sms_text, "Buzz") || strstr(sms_text, "buzz"))
				{
						//Add Buzz process
						//sms_send_retry(sender, "BUZZING");
						buzzer_started = 1;
						buzzer_pattern_start();
						HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
						set_module_sleep(1);
				}
				
				else if (strstr(sms_text, "UNREG") || strstr(sms_text, "Unreg") || strstr(sms_text, "unreg"))
				{
						//Add Buzz process						
						Remove_Admin(sender);
						sms_send_retry(sender, "Removed from Admin");
				}
			}			
			else if (strstr(sms_text, "REG3636") || strstr(sms_text, "Reg3636") || strstr(sms_text, "reg3636"))
			{
					//Add Buzz process						
					Add_Admin(sender);
					sms_send_retry(sender, "Registered as Admin");
			}
    }

    /* ---- 7. Delete SMS ---- */
    sms_delete_index(sms_index);

    /* ---- 8. Stabilize & sleep ---- */
    HAL_Delay(300);
    //flush_ringbuf();      // ensure no leftover OK/URC before sleep
		
		if(!buzzer_started) enter_deep_sleep();

    return 1;
}

static int gnss_query_once(double *lat, double *lon)
{
    char line[256];
		memset((void*)line, 0, sizeof(line));

		char *pb_done = strstr(tmp_buf, "PB DONE");
		if (pb_done)
		{
				A7670C_Reconfig();
				return 0;
		}
				
    flush_ringbuf();
    send_raw_at("AT+CGNSSINFO\r\r\n");

		/* Wait for +CMGR: header */
    if (!wait_for_pattern("+CGNSSINFO:", 5000)) return 0;
		
		HAL_Delay(10);
    /* Now consume lines from buffer: first line is header, second line is text, then OK */
    /* Read header line (consumes) */
    rb_read_line(line, sizeof(line));
		
		if (!strstr(line, "+CGNSSINFO:"))
    {
        int tries = 5;
        while (tries-- && !strstr(line, "+CGNSSINFO:"))
            rb_read_line(line, sizeof(line));
    }
		
		{
				// Find colon
				char *p = strchr(line, ':');
				if (!p) return 0;

				p++; // move after ':'

				// Skip whitespace
				while (*p == ' ' || *p == '\t') p++;

				// If first char after ':' is ',', no data at all
				if (*p == ',') return 0;

				// Now tokenize
				// Format:
				// mode, gps_svs, glonass_svs, beidou_svs,
				// lat, N/S, lon, E/W, date, utc, ...

				char *tok = strtok(p, ",");
				int field = 0;

				char lat_str[32] = {0};
				char ns_str[4]   = {0};
				char lon_str[32] = {0};
				char ew_str[4]   = {0};

				while (tok)
				{
						// lat = field 4
						if (field == 2) strncpy(lat_str, tok, sizeof(lat_str) - 1);

						// N/S = field 5
						if (field == 3) strncpy(ns_str, tok, sizeof(ns_str) - 1);

						// lon = field 6
						if (field == 4) strncpy(lon_str, tok, sizeof(lon_str) - 1);

						// E/W = field 7
						if (field == 5) strncpy(ew_str, tok, sizeof(ew_str) - 1);

						tok = strtok(NULL, ",");
						field++;
				}

				// If lat or lon empty ? NO FIX
				if (lat_str[0] == 0 || lon_str[0] == 0)
						return 0;

				// Convert to numeric
				double lat_val = atof(lat_str);
				double lon_val = atof(lon_str);

				// Apply hemisphere
				if (ns_str[0] == 'S')
						lat_val = -lat_val;

				if (ew_str[0] == 'W')
						lon_val = -lon_val;

				*lat = lat_val;
				*lon = lon_val;
				return 1;   // FIX ACQUIRED
		}   

    return 0;  // No valid line received
}


int gnss_get_fix(double *out_lat, double *out_lon, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    /* ---- Turn GNSS ON ---- */
    flush_ringbuf();
		
		int result_res = 0;
		result_res += send_at_wait("AT+CGNSSPWR=1,1\r\r\n", "OK", 5000);
		result_res += send_at_wait("AT+CGNSSMODE=3\r\r\n", "OK", 5000);
		
		result_res += send_at_wait("AT+CAGPS\r\r\n", "success", 8000);//AT+CGNSSINFO
	
		/* --------------------------------------------------
       Loop until fix or timeout
       -------------------------------------------------- */
    while (HAL_GetTick() - start < timeout_ms)
    {
        double lat = 0, lon = 0;

        if (gnss_query_once(&lat, &lon))
        {
            // Valid fix detected
            *out_lat = lat;
            *out_lon = lon;
						result_res += send_at_wait("AT+CGNSSPWR=0,1\r\r\n", "OK", 5000);
            return 1;
        }

        HAL_Delay(4000);  // wait before next query
    }
		
		result_res += send_at_wait("AT+CGNSSPWR=0,1\r\r\n", "OK", 5000);
    return 0;
}

static uint16_t rb_available(void)
{
    return (rb_head >= rb_tail) ?
            (rb_head - rb_tail) :
            (RINGBUF_SIZE - rb_tail + rb_head);
}

static int rb_get_char(void)
{
    if (rb_head == rb_tail)
        return -1;

    uint8_t c = ringbuf[rb_tail];
		rb_tail++;
    if (rb_tail >= RINGBUF_SIZE) rb_tail = 0;
    return c;
}

/* Flush ringbuffer (consume everything) */
static void flush_ringbuf(void)
{
    while (rb_get_char() >= 0) { /* consume */ }
}

static int send_raw_at(const char *cmd)
{
    if (!cmd) return 0;
    HAL_UART_Transmit(&huart1, (uint8_t*)cmd, strlen(cmd), HAL_MAX_DELAY);
    return 1;
}

/* Copy current buffer contents into out WITHOUT consuming.
   Returns number of bytes copied. */
static uint16_t rb_peek_all(char *out, uint16_t maxlen)
{
    uint16_t cnt = 0;
    uint16_t i = rb_tail;
		
		 __disable_irq();      // <---- VERY IMPORTANT

    while (i != rb_head && cnt < (maxlen - 1))
    {
        out[cnt++] = (char)ringbuf[i];
        i++;
        if (i >= RINGBUF_SIZE) i = 0;
    }
		
		__enable_irq();
    out[cnt] = '\0';
    return cnt;
}

/* Read one line (up to '\\n') from ring buffer into out (consumes).
   Returns number of bytes placed (excluding null). */
static uint16_t rb_read_line(char *out, uint16_t maxlen)
{
    uint16_t cnt = 0;
    int c;
    int seen_any = 0;

    while ((c = rb_get_char()) >= 0 && cnt < (maxlen - 1))
    {
        seen_any = 1;
        out[cnt++] = (char)c;
        if (c == '\n') break;
    }

    if (!seen_any) { out[0] = 0; return 0; }
    out[cnt] = 0;
    return cnt;
}

int wait_for_pattern(const char *pattern, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    size_t patlen = strlen(pattern);
    if (patlen == 0) return 0;

    while (HAL_GetTick() - start < timeout_ms)
    {
        /* peek all contents to tmp_buf */
        rb_peek_all(tmp_buf, sizeof(tmp_buf));
        if (strstr(tmp_buf, pattern) != NULL) return 1;
        HAL_Delay(10);
    }
    return 0;
}


int send_at_wait(const char *cmd, const char *expect, uint32_t timeout)
{
    // flush old receive data
    flush_ringbuf();

    send_raw_at(cmd);

    return wait_for_pattern(expect, timeout);
}

/* Attempt to parse "+CMTI: \"SM\",<index>" from the unread ringbuf (peek only).
   If found, returns index (>=0). If not found, returns -1.
   Note: doesn't consume data. */
static int sms_check_new_index_from_urc(void)
{
    uint16_t len = rb_peek_all(tmp_buf, sizeof(tmp_buf));
    if (len == 0) return -1;

    char *p = strstr(tmp_buf, "+CMTI:");
    if (!p) return -1;

    /* Try to sscanf starting at p */
    int idx = -1;
    if (sscanf(p, "+CMTI: \"SM\",%d", &idx) == 1)
        return idx;
    return -1;
}

/* Read SMS by index into out_msg and optionally set out_sender (both null-terminated).
   Returns 1 on success, 0 on failure. This consumes response from ringbuf as it reads. */
static int sms_read_by_index(int index, char *out_msg, int out_maxlen, char *out_sender, int sender_maxlen)
{
    if (index < 0) return 0;

    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CMGR=%d\r\r\n", index);
    flush_ringbuf();
    send_raw_at(cmd);

    /* Wait for +CMGR: header */
    if (!wait_for_pattern("+CMGR:", 9000)) return 0;
		HAL_Delay(10);
    /* Now consume lines from buffer: first line is header, second line is text, then OK */
    /* Read header line (consumes) */
    char header_line[256];
		memset((void*)header_line, 0, sizeof(header_line));
    rb_read_line(header_line, sizeof(header_line));

    /* If header_line doesn't contain +CMGR (possible preceding blank line), keep reading until header found */
    if (!strstr(header_line, "+CMGR:"))
    {
        int tries = 5;
        while (tries-- && !strstr(header_line, "+CMGR:"))
            rb_read_line(header_line, sizeof(header_line));
    }

    /* Parse sender from header line:
       Example: +CMGR: "REC UNREAD","+861234567890","","20/11/29,12:34:56+08"
    */
    if (out_sender && sender_maxlen > 0)
    {
        out_sender[0] = 0;
        char *q1 = strchr(header_line, '\"');
        if (q1)
        {
            char *q2 = strchr(q1 + 1, '\"');
            if (q2)
            {
                /* skip to next quote which starts the type string, we need the phone number which is the next quoted field */
                char *q3 = strchr(q2 + 1, '\"');
                if (q3)
                {
                    char *q4 = strchr(q3 + 1, '\"');
                    if (q4 && (q4 - q3 - 1) < sender_maxlen)
                    {
                        int len = (int)(q4 - q3 - 1);
                        memcpy(out_sender, q3 + 1, len);
                        out_sender[len] = 0;
                    }
                }
            }
        }
    }

    /* Now read message body lines into out_msg until we see "\r\nOK" or "+CMGR" again */
    int total = 0;
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < 5000 && total < (out_maxlen - 1))
    {
        /* Peek to see if OK or ERROR has arrived */
        rb_peek_all(tmp_buf, sizeof(tmp_buf));
        if (strstr(tmp_buf, "\r\nOK\r\n") || strstr(tmp_buf, "\r\nERROR\r\n"))
        {
            /* consume up to that OK marker */
            /* read lines until empty line or the OK line occurs */
            int c;
            while ((c = rb_get_char()) >= 0 && total < (out_maxlen - 1))
            {
                out_msg[total++] = (char)c;
                /* if we just saw OK sequence, break */
                if (total >= 4)
                {
                    if (total >= 4 &&
                        out_msg[total-4] == '\r' &&
                        out_msg[total-3] == '\n' &&
                        out_msg[total-2] == 'O' &&
                        out_msg[total-1] == 'K')
                    {
                        break;
                    }
                }
            }
            break;
        }

        /* Otherwise try to read any available chunk char-by-char */
        int ch = rb_get_char();
        if (ch >= 0)
        {
            out_msg[total++] = (char)ch;
        }
        else
        {
            HAL_Delay(5);
        }
    }

    /* null terminate and trim trailing OK if present */
    if (total <= 0) { out_msg[0] = 0; return 0; }

    out_msg[total] = 0;

    /* The out_msg includes the body and possibly the OK. Let's try extract actual message body:
       Find first CRLF after header_line (we already consumed header_line earlier). We attempted to consume starting from message content,
       but to be robust, find first non-empty line in out_msg and strip trailing OK. */
    char *body_start = out_msg;
    /* remove trailing "\r\nOK" if present */
    char *ok_pos = strstr(out_msg, "\r\nOK");
    if (ok_pos) *ok_pos = '\0';

    /* Trim leading CRLF */
    if (body_start[0] == '\r' && body_start[1] == '\n') body_start += 2;

    /* Move body_start to front of out_msg */
    int body_len = (int)strlen(body_start);
    memmove(out_msg, body_start, body_len + 1);

    return 1;
}

/* ==========================================================
* RELIABLE SMS SENDER
* ========================================================== */
int sms_send_retry(const char *num, const char *msg)
{
		for (int i = 0; i < SMS_RETRY_COUNT; i++)
		{
			if (sms_send_to(num, msg)) return 1;
			A7670C_Reconfig();
			flush_ringbuf();
			HAL_Delay(2000);
		}
		return 0;
}

int sms_send_to(const char *number, const char *msg)
{
    char cmd[64];

    sprintf(cmd, "AT+CMGS=\"%s\"\r\r\n", number);
    if (!send_at_wait(cmd, ">", 5000))
        return 0;   // never got prompt

    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
		HAL_Delay(500);
    uint8_t ctrlZ = 0x1A;
    HAL_UART_Transmit(&huart1, &ctrlZ, 1, HAL_MAX_DELAY);

    // wait for OK after sending
    return wait_for_pattern("OK", 3000);
}

/* Delete SMS from memory by index */
static int sms_delete_index(int index)
{
    if (index < 0) return 0;
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CMGD=%d\r\r\n", index);
    return send_at_wait(cmd, "OK", 3000);
}

void extract_digits(const char *in, char *out, int max)
{
    int j = 0;
    for (int i = 0; in[i] && j < max - 1; i++)
    {
        if (in[i] >= '0' && in[i] <= '9')
            out[j++] = in[i];
    }
    out[j] = 0;
}

int is_admin_number(const char *caller)
{
    char cleanCaller[32];
    extract_digits(caller, cleanCaller, sizeof(cleanCaller));
    int lenC = strlen(cleanCaller);
    if (lenC < 5) return 0;

    // loop through all admins
    for (int n = 0; n < admin_count; n++)
    {
        const char *admin = admin_num_list[n];

        char cleanAdmin[32];
        extract_digits(admin, cleanAdmin, sizeof(cleanAdmin));

        int lenA = strlen(cleanAdmin);
        if (lenA < 5) continue; // skip invalid admin entry

        /* ----------- Determine country code length ----------- */
        int cc_len = 1;

        if (cleanAdmin[0] == '1')
        {
            cc_len = 1;  // USA/Canada
        }
        else if (cleanAdmin[0] >= '2' && cleanAdmin[0] <= '9')
        {
            // ITU recommendation: long CC first
            if (lenA >= 3) cc_len = 3;
            else           cc_len = 2;
        }

        if (cc_len >= lenA)
            continue; // malformed admin number

        const char *admin_local = cleanAdmin + cc_len;
        int lenLocal = strlen(admin_local);

        if (lenC < lenLocal)
            continue;

        const char *caller_local = cleanCaller + (lenC - lenLocal);

        if (strcmp(admin_local, caller_local) == 0)
            return 1; // MATCH found
    }

    return 0; // no admin matched
}