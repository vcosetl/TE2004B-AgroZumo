// ============================================================
// io_tasks.c - core 0 tasks: BusTask, HmiTask, LoggerTask, UsbCmdTask (+ buzzer, operations, logging)
// ============================================================
#include "app.h"

// ============================================================
// Logging (never blocks the caller)
// ============================================================
void log_text(const char *fmt, ...)
{
    log_msg_t m;
    m.type = LOG_TEXT;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(m.text, sizeof(m.text), fmt, ap);
    va_end(ap);
    if (xQueueSend(qLog, &m, 0) != pdPASS) {
        g_log_dropped++;
    }
}

void log_traj(uint32_t ms, int seg, int state,
                     double x, double y, double th,
                     int32_t left, int32_t right)
{
    log_msg_t m;
    m.type       = LOG_TRAJ;
    m.traj.ms    = ms;
    m.traj.seg   = seg;
    m.traj.state = state;
    m.traj.x     = (float)x;
    m.traj.y     = (float)y;
    m.traj.th    = (float)th;
    m.traj.left  = left;
    m.traj.right = right;
    if (xQueueSend(qLog, &m, 0) != pdPASS) {
        g_log_dropped++;
    }
}

// ============================================================
// Timing statistics
// ============================================================
void stats_reset(void)
{
    xSemaphoreTake(statsMutex, portMAX_DELAY);
    memset(&g_stats, 0, sizeof(g_stats));
    xSemaphoreGive(statsMutex);
}

static void log_stat(const char *name, const stat_t *s)
{
    if (s->n == 0) {
        log_text("  %-10s n=0", name);
        return;
    }
    log_text("  %-10s n=%lu avg=%.1f us max=%lu us",
             name, (unsigned long)s->n,
             (double)s->sum_us / (double)s->n,
             (unsigned long)s->max_us);
}

void stats_print(const char *title)
{
    timing_t copy;
    xSemaphoreTake(statsMutex, portMAX_DELAY);
    copy = g_stats;
    xSemaphoreGive(statsMutex);

    log_text("== Timing %s (%s) ==", title,
             SINGLE_CORE_MODE ? "1 core" : "2 cores");
    log_stat("can_rx", &copy.can_rx);
    log_stat("rf_update", &copy.rf_update);
    log_stat("latency", &copy.latency);
    log_text("  log dropped: %lu", (unsigned long)g_log_dropped);

#if (configGENERATE_RUN_TIME_STATS == 1) && (configUSE_STATS_FORMATTING_FUNCTIONS == 1)
    // CPU time per task since boot. IDLE0 / IDLE1 = free time of core 0 / 1.
    static char buf[512];
    vTaskGetRunTimeStats(buf);
    log_text("== CPU usage (task, abs time us, %%) ==");
    char *line = strtok(buf, "\r\n");
    while (line != NULL) {
        log_text("  %s", line);
        line = strtok(NULL, "\r\n");
    }
#endif
}

// ============================================================
// Buzzer (PWM on GP7; the Pololu C library has no buzzer driver)
// ============================================================
static uint     bz_slice, bz_chan;
static uint32_t bz_freq = 0;

void buzzer_init(void)
{
    gpio_set_function(BUZZER_PIN, GPIO_FUNC_PWM);
    bz_slice = pwm_gpio_to_slice_num(BUZZER_PIN);
    bz_chan  = pwm_gpio_to_channel(BUZZER_PIN);
    pwm_set_clkdiv_int_frac(bz_slice, 64, 0);
    pwm_set_chan_level(bz_slice, bz_chan, 0);
    pwm_set_enabled(bz_slice, true);
}

static void buzzer_tone(uint32_t hz)
{
    if (hz == bz_freq) {
        return;
    }
    bz_freq = hz;
    if (hz == 0) {
        pwm_set_chan_level(bz_slice, bz_chan, 0);
        return;
    }
    uint32_t wrap = clock_get_hz(clk_sys) / 64U / hz;
    if (wrap > 65535U) wrap = 65535U;
    if (wrap < 2U)     wrap = 2U;
    pwm_set_wrap(bz_slice, (uint16_t)(wrap - 1U));
    pwm_set_chan_level(bz_slice, bz_chan, (uint16_t)(wrap * BZ_VOLUME_PCT / 100U));
}

// ============================================================
// Core 0: BusTask - CAN RX/TX + RGB LEDs (only owner of SPI0)
// ============================================================
static void handle_mission_cmd(uint8_t cmd)
{
    switch (cmd) {
    case 0x01:
        xEventGroupSetBits(evCmd, EV_MISSION1);
        log_text("CAN 0x201: tone 1 -> MISSION 1");
        break;
    case 0x02:
        xEventGroupSetBits(evCmd, EV_MISSION2);
        log_text("CAN 0x201: tone 2 -> MISSION 2");
        break;
    case 0x00:
        log_text("CAN 0x201: idle (reserved, ignored)");
        break;
    default:
        log_text("CAN 0x201: unknown (0x%02X)", cmd);
        break;
    }
}

void BusTask(void *pvParameters)
{
    (void)pvParameters;
    uint8_t    last_seq = 0;
    bool       have_seq = false;
    TickType_t last_wake = xTaskGetTickCount();

    bool       prev_a = false, prev_c = false;
    uint32_t   cycle = 0;

    printf("[core %u] BusTask started\n", get_core_num());

    for (;;) {
        // ---- RX: drain pending frames (bounded), keep the latest pose ----
        // The bound guarantees this task always yields: if the MCP2515
        // returns garbage it cannot starve HmiTask / LoggerTask on core 0.
        uint64_t   t0 = time_us_64();
        int        frames = 0;
        bool       got_pose = false;
        pose_msg_t latest;

        while (frames < MAX_FRAMES_PER_CYCLE && mcp2515_message_available()) {
            can_frame_t rx;
            if (!mcp2515_read_message(&rx)) {
                break;
            }
            frames++;
            g_cnt_frames++;

            if (rx.id == CAN_ID_MISSION && rx.dlc == CAN_DLC_MISSION) {
                g_cnt_cmd++;
                handle_mission_cmd(rx.data[0]);
            } else if (rx.id == CAN_ID_POSITION && rx.dlc == CAN_DLC_POSITION) {
                g_cnt_pose++;
                int16_t x  = (int16_t)(((uint16_t)rx.data[1] << 8) | rx.data[2]);
                int16_t y  = (int16_t)(((uint16_t)rx.data[3] << 8) | rx.data[4]);
                int16_t th = (int16_t)(((uint16_t)rx.data[5] << 8) | rx.data[6]);

                latest.detected  = ((rx.data[0] & 0x03) == 0x03);
                latest.x_mm      = (double)x;
                latest.y_mm      = (double)y;
                latest.theta_deg = (double)th / 100.0;
                latest.seq       = rx.data[7];
                got_pose = true;
            } else {
                g_cnt_other++;
                g_last_other_id = rx.id;
            }
        }

        if (got_pose) {
            bool fresh = !have_seq || (latest.seq != last_seq);
            last_seq = latest.seq;
            have_seq = true;
            if (fresh) {
                latest.t_rx_us = time_us_64();
                pose_publish(&latest);
                xQueueOverwrite(qPose, &latest);
            }
        }

        if (frames > 0) {
            uint32_t dt = (uint32_t)(time_us_64() - t0);
            xSemaphoreTake(statsMutex, portMAX_DELAY);
            stat_add(&g_stats.can_rx, dt);
            xSemaphoreGive(statsMutex);
        }

        // ---- TX: status frames requested by the mission ----
        can_frame_t tx;
        while (xQueueReceive(qCanTx, &tx, 0) == pdPASS) {
            if (!mcp2515_send_message(&tx)) {
                log_text("CAN TX 0x%03lX failed", (unsigned long)tx.id);
            }
        }

        // ---- Buttons + yellow LED (every 20 ms) ----
        // The Pololu button functions switch GP0 (button C = MISO of the MCP2515) and GP25 (button A =
        // yellow LED) away from their normal function while they read. If another task did this it could
        // be preempted by this task in the middle and corrupt a CAN transfer, so only BusTask touches
        // these pins, always BETWEEN SPI transactions.
        if ((++cycle % (HMI_PERIOD_MS / BUS_PERIOD_MS)) == 0) {
            bool c = button_c_is_pressed();
            bool a = (g_state == ST_ERROR) ? button_a_is_pressed() : false;   // A is only used in ERROR
            if (c && !prev_c) {
                log_text("Button C -> EMERGENCY STOP");
                xEventGroupSetBits(evCmd, EV_ABORT);
            }
            if (a && !prev_a && g_state == ST_ERROR) {
                log_text("Button A -> RECOVER");
                xEventGroupSetBits(evCmd, EV_RECOVER);
            }
            prev_a = a;
            prev_c = c;
            gpio_put(M2_STATUS_LED_PIN, g_led_yellow ? 1 : 0);
        }

        // ---- RGB LEDs (share SPI0 with the MCP2515 if it is on SPI0) ----
        led_frame_t lf;
        if (xQueueReceive(qLed, &lf, 0) == pdPASS) {
#if USE_RGB_LEDS
            rgb_leds_write(lf.c, NUM_RGB, lf.brightness);
            spi0_hw->cpsr = g_can_spi_cpsr;     // restore MCP2515 SPI settings
            spi0_hw->cr0  = g_can_spi_cr0;
#endif
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BUS_PERIOD_MS));
    }
}

void can_send_status(uint8_t status)
{
    can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id      = CAN_ID_STATUS;
    f.dlc     = 1;
    f.data[0] = status;
    if (xQueueSend(qCanTx, &f, pdMS_TO_TICKS(20)) != pdPASS) {
        log_text("CAN TX queue full (status 0x%02X lost)", status);
        return;
    }
    log_text("CAN 0x202 -> %s", status == STATUS_RUNNING ? "RUNNING" : "FINISHED");
}

// ============================================================
// Core 0: HmiTask - buttons, LED animations, buzzer, operations
// ============================================================
static uint32_t op_duration_ms(agro_op_t op)
{
    switch (op) {
    case OP_PLANT:    return 1200;
    case OP_INSPECT:  return 1500;
    case OP_SPRAY:    return 1200;
    case OP_HARVEST:  return 1200;
    case OP_TONE_ACK: return 500;
    case OP_ARRIVED:  return 900;
    case OP_ERROR:    return 1000;
    default:          return 0;
    }
}

const char *op_name(agro_op_t op)
{
    switch (op) {
    case OP_PLANT:    return "PLANT";
    case OP_INSPECT:  return "INSPECT";
    case OP_SPRAY:    return "SPRAY";
    case OP_HARVEST:  return "HARVEST";
    case OP_TONE_ACK: return "TONE_ACK";
    case OP_ARRIVED:  return "ARRIVED";
    case OP_ERROR:    return "ERROR";
    default:          return "NONE";
    }
}

static void set_all(led_frame_t *f, uint8_t r, uint8_t g, uint8_t b)
{
    for (int i = 0; i < NUM_RGB; i++) {
        f->c[i].red = r; f->c[i].green = g; f->c[i].blue = b;
    }
}

// LED pattern + buzzer frequency of an operation at time t (ms since start)
static uint32_t op_render(agro_op_t op, uint32_t t, led_frame_t *f)
{
    set_all(f, 0, 0, 0);
    switch (op) {
    case OP_PLANT: {                    // seeds: green LEDs filling up
        uint32_t n = t / 200 + 1;
        if (n > NUM_RGB) n = NUM_RGB;
        for (uint32_t i = 0; i < n; i++) f->c[i].green = 160;
        return ((t % 200) < 80) ? BZ_LOW : 0;
    }
    case OP_INSPECT: {                  // scanner: white LED bouncing
        uint32_t k = (t / 125) % 10;
        uint32_t i = (k < NUM_RGB) ? k : (10 - k);
        f->c[i].red = 140; f->c[i].green = 140; f->c[i].blue = 140;
        return ((t % 250) < 50) ? BZ_MID : 0;
    }
    case OP_SPRAY:                      // cyan flicker + trill
        if (((t / 80) % 2) == 0) set_all(f, 0, 120, 160);
        return (((t / 40) % 2) == 0) ? BZ_HIGH : 0;
    case OP_HARVEST: {                  // orange / yellow + arpeggio
        uint32_t s = t / 150;
        for (int i = 0; i < NUM_RGB; i++) {
            bool alt = ((i + s) % 2) == 0;
            f->c[i].red = alt ? 200 : 180;
            f->c[i].green = alt ? 90 : 160;
        }
        static const uint32_t arp[8] = { BZ_LOW, BZ_MID, BZ_HIGH, 0,
                                         BZ_LOW, BZ_MID, BZ_HIGH, 0 };
        return arp[s % 8];
    }
    case OP_TONE_ACK:                   // blue flash + 2 beeps
        if (((t / 100) % 2) == 0) set_all(f, 0, 0, 200);
        return (t < 100 || (t >= 200 && t < 300)) ? BZ_MID : 0;
    case OP_ARRIVED:                    // green + short melody
        set_all(f, 0, 180, 0);
        if (t < 150) return BZ_MID;
        if (t < 300) return BZ_HIGH;
        if (t < 450) return BZ_MID;
        if (t < 800) return BZ_HIGH;
        return 0;
    case OP_ERROR:                      // red + long low beep
        set_all(f, 200, 0, 0);
        return (t < 700) ? BZ_LOW : 0;
    default:
        return 0;
    }
}

// Background LEDs when no operation is playing
static void state_render(sys_state_t st, uint32_t t, led_frame_t *f)
{
    if (g_homing) {                     // mission 2 return home: amber chase
        set_all(f, 0, 0, 0);
        uint32_t k = (t / 110) % NUM_RGB;
        f->c[k].red = 230;               f->c[k].green = 110;
        f->c[(k + 3) % NUM_RGB].red = 230; f->c[(k + 3) % NUM_RGB].green = 110;
        return;
    }
    switch (st) {
    case ST_BOOT:
        set_all(f, 60, 0, 60);
        break;
    case ST_LISTENING: {                // blue "breathing": waiting for a tone
        uint32_t p = t % 2000;
        uint32_t lvl = (p < 1000) ? p : (2000 - p);
        set_all(f, 0, 0, (uint8_t)(10 + lvl * 140 / 1000));
        break;
    }
    case ST_ALIGNING:
        set_all(f, 0, 80, 80);
        break;
    case ST_RUNNING:
        set_all(f, 0, 70, 0);
        break;
    case ST_ERROR:
        set_all(f, ((t / 500) % 2) ? 0 : 200, 0, 0);
        break;
    }
}

#if M2_XMAS
// "Jingle Bells" - note frequency (Hz, 0 = rest) and length in units of M2_XMAS_UNIT_MS (eighths)
typedef struct { uint16_t hz; uint8_t u; } xnote_t;
#define XC 523
#define XD 587
#define XE 659
#define XF 698
#define XG 784
static const xnote_t XMAS[] = {
    // A: jingle bells, jingle bells, jingle all the way
    {XE,2},{XE,2},{XE,4},  {XE,2},{XE,2},{XE,4},  {XE,2},{XG,2},{XC,3},{XD,1},  {XE,8},
    // B: oh what fun it is to ride in a one-horse open sleigh
    {XF,2},{XF,2},{XF,3},{XF,1},  {XF,2},{XE,2},{XE,2},{XE,1},{XE,1},  {XE,2},{XD,2},{XD,2},{XE,2},  {XD,4},{XG,4},
    // A again
    {XE,2},{XE,2},{XE,4},  {XE,2},{XE,2},{XE,4},  {XE,2},{XG,2},{XC,3},{XD,1},  {XE,8},
    // final phrase
    {XF,2},{XF,2},{XF,2},{XF,2},  {XF,2},{XE,2},{XE,2},{XE,1},{XE,1},  {XG,2},{XG,2},{XF,2},{XD,2},  {XC,8},
};
#define XMAS_N (sizeof(XMAS) / sizeof(XMAS[0]))

uint32_t xmas_total_ms(void)
{
    uint32_t s = 0;
    for (unsigned i = 0; i < XMAS_N; i++) s += XMAS[i].u;
    return s * (uint32_t)M2_XMAS_UNIT_MS;
}

// Buzzer frequency at time t (ms since the start); *led = yellow LED on during the first 60 % of each note
static uint32_t xmas_render(uint32_t t, bool *led)
{
    uint32_t acc = 0;
    for (unsigned i = 0; i < XMAS_N; i++) {
        uint32_t len = (uint32_t)XMAS[i].u * (uint32_t)M2_XMAS_UNIT_MS;
        if (t < acc + len) {
            uint32_t pos = t - acc;
            *led = (pos * 10U < len * 6U);
            return (pos * 10U > len * 8U) ? 0 : XMAS[i].hz;      // last 20 % of each note: silence
        }
        acc += len;
    }
    *led = false;
    return 0;
}
#endif

void HmiTask(void *pvParameters)
{
    (void)pvParameters;
    bool        op_active = false;
    agro_req_t  cur = { OP_NONE, false };
    uint32_t    op_t0 = 0;
    led_frame_t last;
    memset(&last, 0xFF, sizeof(last));     // force the first write
    uint32_t    hb_last = now_ms();
    bool        xled = false;          // yellow LED during the Christmas melody

    printf("[core %u] HmiTask started\n", get_core_num());

    for (;;) {
        uint32_t now = now_ms();

        // Yellow LED (GP25) blinks while mission 2 returns to the white corner. HmiTask only REQUESTS
        // the state; BusTask drives the pin (GP25 is shared with button A).
        g_led_yellow = g_xmas ? (xled ? 1 : 0) : (g_homing ? (((now / 125) % 2) ? 1 : 0) : 0);

#if DEBUG_HEARTBEAT
        if ((now - hb_last) >= 2000) {
            hb_last = now;
            static const char *st_names[] = {
    "BOOT", "LISTEN", "ALIGN", "RUN", "ERROR"};

            log_text("HB state=%s barn=%d can: frames=%lu pose=%lu cmd=%lu other=%lu (last id 0x%03lX)",
                     st_names[g_state], g_barn,
                     (unsigned long)g_cnt_frames, (unsigned long)g_cnt_pose,
                     (unsigned long)g_cnt_cmd, (unsigned long)g_cnt_other,
                     (unsigned long)g_last_other_id);
        }
#endif

        // ---- Next operation ----
        if (!op_active && xQueueReceive(qAgro, &cur, 0) == pdPASS) {
            op_active = true;
            op_t0 = now;
            log_text("OP %s", op_name(cur.op));
        }

        // ---- Render ----
        led_frame_t f;
        f.brightness = LED_BRIGHTNESS;
        uint32_t freq = 0;

        if (op_active) {
            uint32_t t = now - op_t0;
            if (t >= op_duration_ms(cur.op)) {
                op_active = false;
                if (cur.notify) {
                    xSemaphoreGive(semOpDone);
                }
            } else {
                freq = op_render(cur.op, t, &f);
            }
        }
        if (!op_active) {
            state_render(g_state, now, &f);
        }
#if M2_XMAS
        if (g_xmas) {                       // Christmas melody overrides the buzzer + yellow LED only
            freq = xmas_render(now - g_xmas_t0, &xled);
        } else {
            xled = false;
        }
#endif

        buzzer_tone(freq);
        if (memcmp(&f, &last, sizeof(f)) != 0) {
            xQueueOverwrite(qLed, &f);
            last = f;
        }

        vTaskDelay(pdMS_TO_TICKS(HMI_PERIOD_MS));
    }
}

// Request an operation; if wait is true, block until it finishes
// (same idea as semFin in Activity 4).
void agro_do(agro_op_t op, bool wait)
{
    agro_req_t r = { op, wait };
    if (wait) {
        xSemaphoreTake(semOpDone, 0);      // clear a stale "done"
    }
    if (xQueueSend(qAgro, &r, pdMS_TO_TICKS(50)) != pdPASS) {
        log_text("Agro queue full (%s lost)", op_name(op));
        return;
    }
    if (wait) {
        // queue of up to 8 ops ahead + this one
        xSemaphoreTake(semOpDone, pdMS_TO_TICKS(op_duration_ms(op) + 12000));
    }
}

// ============================================================
// Core 0: LoggerTask
// ============================================================
void LoggerTask(void *pvParameters)
{
    (void)pvParameters;
    log_msg_t m;

    printf("[core %u] LoggerTask started\n", get_core_num());

    for (;;) {
        if (xQueueReceive(qLog, &m, portMAX_DELAY) == pdPASS) {
            if (m.type == LOG_TEXT) {
                printf("%s\n", m.text);
            } else {
                printf("T,%lu,%d,%d,%.1f,%.1f,%.2f,%ld,%ld\n",
                       (unsigned long)m.traj.ms, m.traj.seg, m.traj.state,
                       (double)m.traj.x, (double)m.traj.y, (double)m.traj.th,
                       (long)m.traj.left, (long)m.traj.right);
            }
        }
    }
}

// ============================================================
// Core 0: UsbCmdTask - commands from the PC (Mission Control) over USB
//   PING                  -> "PONG state=<n> barn=<n>"
//   GOTO x,y;x,y;...      -> free route (mm) from the current camera pose
//   MISSION 1 | MISSION 2 -> same as tones 1 / 2
//   STOP                  -> abort the trip (like button C)
//   RECOVER               -> leave the ERROR state (like button A)
//   GYRO 1 | GYRO 0       -> stream "G,<ms>,<gz dps>,<yaw deg>" at 10 Hz (check the sign:
//                            turning counter-clockwise must give a POSITIVE rate)
//   IR 1 | IR 0 | IR      -> stream (10 Hz, idle only) / stop / one reading of the floor IR
//                            sensors: "IR,<ms>,s0,s1,s2,s3,s4" raw 0..1024 (higher = darker)
// Replies are "ACK ..." / "NAK ..." lines through the LoggerTask.
// While idle it also prints the camera pose (5 Hz) as a T line with
// state 6, so the PC knows where the robot is: T,<ms>,-1,6,<x>,<y>,<th>,0,0
// ============================================================
static void usb_handle_line(char *s)
{
    while (*s == ' ') s++;
    if (strncmp(s, "PING", 4) == 0) {
        log_text("PONG state=%d barn=%d", (int)g_state, g_barn);
    } else if (strncmp(s, "STOP", 4) == 0) {
        if (g_state == ST_RUNNING || g_state == ST_ALIGNING) {
            xEventGroupSetBits(evCmd, EV_ABORT);
            stop_motors();
            log_text("ACK STOP");
        } else {
            log_text("ACK STOP (idle)");     // nothing to abort: do not leave a stale bit
        }
    } else if (strncmp(s, "IR", 2) == 0) {
        int a = atoi(s + 2);
        if (a == 1 && s[2] != 0)      { g_ir_stream = true;  log_text("ACK IR 1"); }
        else if (s[2] != 0 && a == 0) { g_ir_stream = false; log_text("ACK IR 0"); }
        else if (g_state != ST_RUNNING && g_state != ST_ALIGNING) {
            line_sensors_read();
            log_text("IR,%lu,%u,%u,%u,%u,%u", (unsigned long)now_ms(), line_sensors[0], line_sensors[1], line_sensors[2], line_sensors[3], line_sensors[4]);
        }
    } else if (strncmp(s, "GYRO", 4) == 0) {
        int a = atoi(s + 4);
        g_gyro_stream = (a == 1);
        log_text("ACK GYRO %d (imu %s, sign %+d%s)", a, g_imu_ok ? "ok" : "NOT FOUND",
                 gyro_sign(), g_gyro_sign_auto ? " learned" : " config");
    } else if (strncmp(s, "RECOVER", 7) == 0) {
        if (g_state == ST_ERROR) {
            xEventGroupSetBits(evCmd, EV_RECOVER);
            log_text("ACK RECOVER");
        } else {
            log_text("ACK RECOVER (not in error)");
        }
    } else if (strncmp(s, "MISSION", 7) == 0) {
        if (g_state != ST_LISTENING) { log_text("NAK MISSION busy (state=%d)", (int)g_state); return; }
        int k = atoi(s + 7);
        if (k == 1)      { xEventGroupSetBits(evCmd, EV_MISSION1); log_text("ACK MISSION 1"); }
        else if (k == 2) { xEventGroupSetBits(evCmd, EV_MISSION2); log_text("ACK MISSION 2"); }
        else             { log_text("NAK MISSION bad number"); }
    } else if (strncmp(s, "GOTO", 4) == 0) {
        if (g_state != ST_LISTENING) { log_text("NAK GOTO busy (state=%d)", (int)g_state); return; }
        char *q = s + 4;
        int n = 0;
        for (;;) {
            char *e;
            long x = strtol(q, &e, 10);
            if (e == q) break;
            q = e; if (*q == ',') q++;
            long y = strtol(q, &e, 10);
            if (e == q) { n = -1; break; }
            q = e;
            if (n >= USB_MAX_PTS) { n = -1; break; }
            usb_x[n] = (int16_t)x; usb_y[n] = (int16_t)y; n++;
            while (*q == ';' || *q == ' ') q++;
        }
        if (n < 1) { log_text("NAK GOTO bad format"); return; }
        usb_n = n;
        xEventGroupSetBits(evCmd, EV_GOTO);
        log_text("ACK GOTO %d", n);
    } else if (*s) {
        log_text("NAK unknown command");
    }
}

void UsbCmdTask(void *pvParameters)
{
    (void)pvParameters;
    char     buf[520];
    int      len = 0;
    uint32_t last_pose_ms = 0, last_ir_ms = 0;

    for (;;) {
        int c, guard = 0;
        while (guard++ < 256 && (c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (c == '\r') continue;
            if (c == '\n') { buf[len] = 0; usb_handle_line(buf); len = 0; }
            else if (len < (int)sizeof(buf) - 1) { buf[len++] = (char)c; }
            else { len = 0; log_text("NAK line too long"); }
        }

        uint32_t now = now_ms();
        if (g_state != ST_RUNNING && g_state != ST_ALIGNING && (now - last_pose_ms) >= 200) {
            pose_snap_t ps;
            pose_last(&ps);
            if (ps.ms != 0 && (now - ps.ms) < 1000 && ps.det) {
                last_pose_ms = now;
                log_traj(now, -1, 6, ps.x, ps.y, ps.th, 0, 0);
            }
        }
        if (g_ir_stream && g_state != ST_RUNNING && g_state != ST_ALIGNING && (now - last_ir_ms) >= 100) {
            last_ir_ms = now;
            line_sensors_read();
            log_text("IR,%lu,%u,%u,%u,%u,%u", (unsigned long)now, line_sensors[0], line_sensors[1], line_sensors[2], line_sensors[3], line_sensors[4]);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
