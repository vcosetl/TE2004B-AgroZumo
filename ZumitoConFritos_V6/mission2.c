// ============================================================
// mission2.c - MISSION 2: gray-area loop until the camera is lost, then gyro + floor-IR return to the
// white corner and a celebration. Logic unchanged from V5.1 (verified on the robot); V6 only changes how
// it gets its inputs (pose snapshots, explicit start origin) and where its private state lives.
// ============================================================
#include "app.h"

// ============================================================
// MISSION 2: gray-area loop + return to the white corner (gyro + floor IR)
// ============================================================
#if M2_CONFIGURED
// Lowest motor speed that really turns the robot (learned by the calibration spin; 0 = use M2_TURN_MIN).
// Mission-private: reset at the start of every mission 2 (see m2_context_reset()).
static volatile double g_turn_min = 0.0;

void m2_context_reset(void)
{
    g_turn_min    = 0.0;
    g_gyro_scale  = 1.0;
}

// Appends one lap of the gray route (+ the closing leg last -> first)
static void m2_add_lap(void)
{
    for (int i = 0; i < M2_ROUTE_N; i++) {
        route_add((double)M2_ROUTE[i].x_mm, (double)M2_ROUTE[i].y_mm,
                  (double)M2_ROUTE[i].theta_cdeg / 100.0, OP_NONE);
    }
    route_add_leg((double)M2_ROUTE[M2_ROUTE_N - 1].x_mm, (double)M2_ROUTE[M2_ROUTE_N - 1].y_mm,
                  (double)M2_ROUTE[0].x_mm,              (double)M2_ROUTE[0].y_mm);
}

// Turns in place by delta_deg (camera-theta sense, + = counter-clockwise)
// measured ONLY with the gyroscope. Returns true when reached.
// Stall breaker: if the robot makes no progress for 150 ms the speed is raised (the tracks
// stick at low speed). On timeout it is still accepted if the remaining error is small.
static bool m2_gyro_turn(double delta_deg, double bias)
{
    uint32_t t0 = now_ms(), settle_t = 0, chk_t = now_ms();
    const double sgn = (double)gyro_sign();
    const double vmin = (g_turn_min > 0.0) ? g_turn_min : (double)M2_TURN_MIN;
    bool   settling = false;
    double rem = delta_deg, boost = 0.0, chk_done = 0.0;

    for (;;) {
        if (abort_requested()) { stop_motors(); return false; }
        uint32_t now = now_ms();
        double done = sgn * gyro_integrate(t0, now, bias);
        rem = delta_deg - done;
        if ((now - t0) > M2_TURN_TIMEOUT_MS) {
            stop_motors();
            if (fabs(rem) <= M2_TURN_ACCEPT_DEG) {
                log_text("M2: gyro turn timeout, accepted (rem %.1f deg)", rem);
                return true;
            }
            log_text("M2: gyro turn timeout (rem %.1f deg)", rem);
            return false;
        }

        if (settling) {
            if ((now - settle_t) >= 200) {                 // stopped: check again
                if (fabs(rem) <= M2_TURN_TOL_DEG) return true;
                settling = false;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        if (fabs(rem) <= M2_TURN_TOL_DEG) {
            stop_motors();
            settling = true; settle_t = now;
            continue;
        }
        // moving the wrong way -> flip the motor direction (same idea as align_to)
        if ((now - t0) > 400 && fabs(rem) > fabs(delta_deg) + 8.0) {
            g_turn_sign = -g_turn_sign;
            t0 = now;                                       // restart the measurement
            stop_motors();
            vTaskDelay(pdMS_TO_TICKS(150));
            log_text("M2: turn direction flipped (%d)", g_turn_sign);
            delta_deg = rem;
            boost = 0.0; chk_done = 0.0; chk_t = now_ms();
            continue;
        }
        // stall breaker
        if ((now - chk_t) >= 150) {
            if (fabs(done - chk_done) < 1.0) {
                boost += M2_TURN_BOOST_STEP;
                if (boost > M2_TURN_BOOST_MAX) boost = M2_TURN_BOOST_MAX;
            } else {
                boost *= 0.8;
            }
            chk_done = done; chk_t = now;
        }
        double sp = M2_TURN_KP * fabs(rem);
        if (sp < vmin) sp = vmin;
        if (sp > M2_TURN_MAX) sp = M2_TURN_MAX;
        sp += boost;
        int dir = ((rem > 0.0) ? 1 : -1) * g_turn_sign;
        motors_set_speeds((int16_t)(-dir * (int)sp), (int16_t)(dir * (int)sp));
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

#if M2_CAL_SPIN
// Full turn at the route start (the camera still sees the robot). Measures the gyro scale
// (camera deg / gyro deg) and the lowest motor speed that really turns the robot.
static void m2_calibrate_spin(void)
{
    if (!g_imu_ok) { log_text("M2: calibration skipped (no gyro)"); return; }
    stop_motors();
    vTaskDelay(pdMS_TO_TICKS(400));
    double bias = 0.0;
    uint32_t n = now_ms();
    if (gyro_mean(n - 300, n, &bias) < 20) bias = 0.0;

    const double sgn = (double)gyro_sign();
    g_gyro_scale = 1.0;                                    // raw gyro during the calibration
    uint32_t t0 = now_ms();
    pose_snap_t ps;
    pose_last(&ps);
    uint32_t last_pm = ps.ms;
    double   th_prev = ps.th, cam = 0.0, sp = (double)M2_TURN_MIN, vmov = 0.0, gy = 0.0;
    int      cam_n = 0;
    bool     moving = false;
    log_text("M2: CALIBRATION SPIN (bias %.3f dps)", bias);

    for (;;) {
        if (abort_requested()) { stop_motors(); return; }
        uint32_t now = now_ms();
        if ((now - t0) > M2_CAL_TIMEOUT_MS) break;
        gy = sgn * gyro_integrate(t0, now, bias);
        pose_last(&ps);
        if (ps.det && ps.ms != last_pm) {
            cam += wrap180(ps.th - th_prev);
            th_prev = ps.th; last_pm = ps.ms; cam_n++;
        }
        if (fabs(gy) >= 340.0) break;                      // coasts the last ~20 deg
        double rate = fabs(sgn * ((double)g_gyro_now - bias));
        if (!moving) {
            if (rate > M2_CAL_RATE_DPS) { moving = true; vmov = sp; }
            else if (sp < 3000.0) sp += 15.0;              // slow ramp until it really turns
        }
        int dir = g_turn_sign;
        motors_set_speeds((int16_t)(-dir * (int)sp), (int16_t)(dir * (int)sp));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    stop_motors();
    uint32_t te = now_ms();
    while ((now_ms() - te) < 600) {                        // let the camera catch up (latency)
        uint32_t now = now_ms();
        gy = sgn * gyro_integrate(t0, now, bias);
        pose_last(&ps);
        if (ps.det && ps.ms != last_pm) {
            cam += wrap180(ps.th - th_prev);
            th_prev = ps.th; last_pm = ps.ms; cam_n++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    double ratio = (fabs(gy) > 1.0) ? fabs(cam) / fabs(gy) : 0.0;
    if (moving) {
        double vm = vmov * 1.25;
        if (vm < (double)M2_TURN_MIN) vm = (double)M2_TURN_MIN;
        if (vm > 2500.0) vm = 2500.0;
        g_turn_min = vm;
    }
    if (cam_n >= 8 && fabs(gy) > 250.0 && ratio > 0.8 && ratio < 1.25) g_gyro_scale = ratio;
    log_text("M2: calibration: gyro %.0f deg, camera %.0f deg (%d poses), scale %.3f%s, min speed %.0f",
             gy, cam, cam_n, g_gyro_scale, (g_gyro_scale == 1.0 && ratio != 1.0) ? " (rejected)" : "",
             g_turn_min > 0.0 ? g_turn_min : (double)M2_TURN_MIN);
}
#endif

// Floor IR: fills v[5] (raw, higher = darker), returns the mean
static double m2_ir_read(double v[5])
{
    line_sensors_read();
    double s = 0.0;
    for (int i = 0; i < 5; i++) { v[i] = line_sensors[i]; s += v[i]; }
    return s / 5.0;
}

// Straight extra distance (gyro heading hold), time-based with the calibrated speed
static void m2_forward_mm(double mm, double sp, double bias, uint32_t t0)
{
    if (mm <= 0.0) return;
    const double sgn = (double)gyro_sign();
    uint32_t te = now_ms(), dur = (uint32_t)(mm / sp * 1000.0);
    log_text("M2: extra %.0f mm forward (%lu ms)", mm, (unsigned long)dur);
    while ((now_ms() - te) < dur && !abort_requested()) {
        double yw = sgn * gyro_integrate(t0, now_ms(), bias);
        double cr = -M2_APPROACH_KH * yw;
        if (cr > 700.0) cr = 700.0;
        if (cr < -700.0) cr = -700.0;
        cr *= g_turn_sign;
        motors_set_speeds((int16_t)(M2_APPROACH_SPEED - cr), (int16_t)(M2_APPROACH_SPEED + cr));
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

// Forward with gyro heading hold until the floor IR sees a CLEAR white (whiter than the
// local gray): the smoothed 5-sensor mean must drop to M2_IR_RATIO of the gray AND at least
// M2_IR_MIN_SENSORS sensors must individually be under M2_IR_SENSOR_RATIO of their own gray,
// for M2_IR_CONFIRM consecutive reads, inside a window around the expected arrival.
// Otherwise it stops by estimated distance.
// Returns 1 = white seen, 2 = arrived by estimated distance, -1 = aborted.
static int m2_drive_to_white(double dist_mm, double bias)
{
    // Local gray reference per sensor: robot is stationary on the gray floor
    double gray_i[5] = {0, 0, 0, 0, 0}, v[5];
    for (int k = 0; k < 25; k++) {
        m2_ir_read(v);
        for (int i = 0; i < 5; i++) gray_i[i] += v[i];
        vTaskDelay(pdMS_TO_TICKS(8));
    }
    double gray = 0.0;
    for (int i = 0; i < 5; i++) { gray_i[i] /= 25.0; gray += gray_i[i]; }
    gray /= 5.0;

    const double sp = M2_APPROACH_MM_S;
#if M2_IR_ABS
    static const double white_thr[5] = M2_IR_WHITE_THR;
    int best_white = 0;
#endif
    double window = M2_IR_WINDOW_MM;
    if (M2_IR_WINDOW_FRAC * dist_mm > window) window = M2_IR_WINDOW_FRAC * dist_mm;
    uint32_t gate_ms  = (dist_mm > window) ? (uint32_t)((dist_mm - window) / sp * 1000.0) : 0;
    uint32_t limit_ms = (uint32_t)((dist_mm + M2_OVERSHOOT_MM) / sp * 1000.0);
    log_text("M2: approach dist %.0f mm, gray ref %.1f (%.0f %.0f %.0f %.0f %.0f), IR window opens %lu ms, limit %lu ms",
             dist_mm, gray, gray_i[0], gray_i[1], gray_i[2], gray_i[3], gray_i[4],
             (unsigned long)gate_ms, (unsigned long)limit_ms);

    uint32_t t0 = now_ms();
    const double sgn = (double)gyro_sign();
    double ema = gray, min_ratio = 9.0;
    int confirm = 0;

    for (;;) {
        if (abort_requested()) { stop_motors(); return -1; }
        uint32_t now = now_ms();
        uint32_t el = now - t0;

        double mean = m2_ir_read(v);
        ema = M2_IR_EMA * mean + (1.0 - M2_IR_EMA) * ema;
        double ratio = ema / gray;
        if (el >= gate_ms && ratio < min_ratio) min_ratio = ratio;

        int white = 0;
#if M2_IR_ABS
        for (int i = 0; i < 5; i++) if (v[i] <= white_thr[i]) white++;
        if (el >= gate_ms && white > best_white) best_white = white;
        bool is_white = (white >= M2_IR_MIN_SENSORS);
#else
        for (int i = 0; i < 5; i++) if (v[i] <= M2_IR_SENSOR_RATIO * gray_i[i]) white++;
        bool is_white = (ratio <= M2_IR_RATIO && white >= M2_IR_MIN_SENSORS);
#endif
        if (el >= gate_ms && is_white) confirm++; else confirm = 0;

        if (confirm >= M2_IR_CONFIRM) {
            m2_forward_mm(M2_FINAL_EXTRA_MM, sp, bias, t0);
            stop_motors();
            log_text("M2: white detected (ratio %.2f, %d/5 sensors) after %lu ms", ratio, white, (unsigned long)el);
            return 1;
        }
        if (el >= limit_ms) {
            m2_forward_mm(M2_FINAL_EXTRA_MM, sp, bias, t0);
            stop_motors();
#if M2_IR_ABS
            log_text("M2: white (<=thr) NOT confirmed (best %d/5 sensors, needed %d): arrived by estimated distance",
                     best_white, M2_IR_MIN_SENSORS);
#else
            log_text("M2: clear white NOT seen (best ratio %.2f, needed <= %.2f): arrived by estimated distance",
                     min_ratio, M2_IR_RATIO);
#endif
            return 2;
        }

        double yaw = sgn * gyro_integrate(t0, now, bias);   // + = drifted counter-clockwise
        double corr = -M2_APPROACH_KH * yaw;
        if (corr > 700.0) corr = 700.0;
        if (corr < -700.0) corr = -700.0;
        corr *= g_turn_sign;
        motors_set_speeds((int16_t)(M2_APPROACH_SPEED - corr), (int16_t)(M2_APPROACH_SPEED + corr));
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

// Celebration on its own axis: one turn each way with the gyro + arrival sound/LEDs
void m2_celebrate(void)
{
    log_text("M2: CELEBRATION");
#if M2_XMAS
    g_xmas_t0 = now_ms();
    g_xmas = true;                                    // HmiTask: melody + yellow LED
#else
    agro_do(OP_ARRIVED, false);                       // sound + green LEDs while spinning
#endif
    double bias = 0.0;
    uint32_t n = now_ms();
    if (gyro_mean(n > 400 ? n - 400 : 0, n, &bias) < 20) bias = 0.0;
    vTaskDelay(pdMS_TO_TICKS(200));
    n = now_ms();
    if (gyro_mean(n - 200, n, &bias) < 20) bias = 0.0;
    m2_gyro_turn(+M2_CELEBRATE_TURNS_DEG, bias);
    stop_motors(); vTaskDelay(pdMS_TO_TICKS(200));
    m2_gyro_turn(-M2_CELEBRATE_TURNS_DEG, bias);
    stop_motors();
#if M2_XMAS
    // let the melody finish before releasing the Pico (FINISHED is sent right after this)
    uint32_t total = xmas_total_ms();
    while ((now_ms() - g_xmas_t0) < total && !abort_requested()) vTaskDelay(pdMS_TO_TICKS(20));
    g_xmas = false;
#endif
}

// Camera lost: turn with the gyro towards the white corner, drive until IR white.
// Returns true on arrival.
static bool m2_return_home(void)
{
    pose_snap_t gp;
    pose_last_good(&gp);                          // consistent snapshot of the last valid camera pose
    const uint32_t t_good = gp.ms;
    const double   lx = gp.x, ly = gp.y, lth = gp.th;

    g_state  = ST_RUNNING;
    g_homing = true;                              // LEDs: amber chase
    stop_motors();
    log_text("M2: RETURN TO THE WHITE CORNER from (%.0f, %.0f, %.1f deg)", lx, ly, lth);
    agro_do(OP_TONE_ACK, false);

    if (!g_imu_ok) { log_text("M2: ERROR the gyroscope is not available"); return false; }

    // Gyro bias: the robot has been stationary since ~t_good + 900 ms
    double bias = 0.0;
    uint32_t now = now_ms();
    if (gyro_mean(t_good + 900, now, &bias) < 50) {
        bias = 0.0;
        log_text("M2: not enough stationary gyro samples, bias = 0");
    }
    // Heading now = last camera heading + what the gyro integrated since that pose
    double dyaw  = (double)gyro_sign() * gyro_integrate(t_good - M2_CAM_LAG_MS, now, bias);
    double th_now = wrap180(lth + dyaw);
    double want   = heading_of((double)M2_WHITE_X_MM - lx, (double)M2_WHITE_Y_MM - ly);
    double delta  = wrap180(want - th_now);
    double dist   = hypot((double)M2_WHITE_X_MM - lx, (double)M2_WHITE_Y_MM - ly);
    log_text("M2: gyro bias %.3f dps, sign %+d%s, heading est %.1f deg, target %.1f deg, turn %.1f deg, dist %.0f mm",
             bias, gyro_sign(), g_gyro_sign_auto ? " (learned)" : " (config)", th_now, want, delta, dist);

    if (dist < M2_MIN_DRIVE_MM) {
        log_text("M2: already at the white corner (%.0f mm)", dist);
        return true;
    }
    if (!m2_gyro_turn(delta, bias)) {
        log_text("M2: ERROR the gyro turn did not finish");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(250));

    // The robot is now stationary: refresh the bias for the straight drive
    double b2 = bias;
    uint32_t n2 = now_ms();
    if (gyro_mean(n2 - 200, n2, &b2) < 20) b2 = bias;
    int r = m2_drive_to_white(dist, b2);
    stop_motors();
    if (r == 1) { log_text("M2: WHITE CORNER REACHED (IR)"); return true; }
    if (r == 2) { log_text("M2: WHITE CORNER REACHED (by distance)"); return true; }
    return false;
}

// Whole mission 2. Returns 1 = ok (stopped at the white corner), 0 = error, -1 = aborted.
// o = where the robot starts: the barn it is parked in (any barn) or the pose it was last seen at.
int mission2_run(const origin_t *o)
{
    double tx, ty;
    barn_xy(MISSION2_BARN, &tx, &ty);

    // Phase A: TRANSIT [origin -> barn 2] -> white corner -> first route pose.
    // "Camera lost" is NOT armed here: a gap in the camera just pauses the robot
    // (normal pose timeout) and it resumes when the camera sees it again.
    g_trip_lost_ms = 0;
    route_n = 0;
    const double wx = (double)M2_WHITE_X_MM, wy = (double)M2_WHITE_Y_MM;
    if (o->in_barn) {
        if (o->barn != MISSION2_BARN) route_add_leg(o->x, o->y, tx, ty);
        route_add_leg(tx, ty, wx, wy);
    } else if (hypot(o->x - wx, o->y - wy) > 250.0) {
        route_add_leg(o->x, o->y, wx, wy);            // somewhere else: straight to the white corner
    }
    // (robot already at/near the white corner: start the gray route from there)
    route_add_leg(wx, wy, (double)M2_ROUTE[0].x_mm, (double)M2_ROUTE[0].y_mm);
    log_text("M2: transit from (%.0f, %.0f)%s -> white corner -> route start (%d poses)",
             o->x, o->y, o->in_barn ? " [barn]" : "", route_n);

    trip_result_t res = run_trip(rf_params_m2());
    if (res == TRIP_ABORT) { g_homing = false; return -1; }
    if (res == TRIP_ERROR) { g_homing = false; return 0; }

#if M2_CAL_SPIN
    // Calibration spin once per mission, while the camera still sees the robot
    m2_calibrate_spin();
#endif

    // Phase B: LAPS of the gray route. Camera lost for M2_LOST_MS arms the return home.
    g_trip_lost_ms = M2_LOST_MS;
    int lap = 1;
    do {
        route_n = 0;
        m2_add_lap();
        log_text("M2: lap %d (%d poses)", lap, route_n);
        res = run_trip(rf_params_m2());
        if (res == TRIP_DONE) { log_text("M2: lap %d complete", lap); lap++; }
    } while (res == TRIP_DONE);
    g_trip_lost_ms = 0;
    stop_motors();

    if (res == TRIP_ABORT) { g_homing = false; return -1; }
    if (res == TRIP_ERROR) { g_homing = false; return 0; }

    // Phase C: camera lost
    bool ok = m2_return_home();
    stop_motors();
    g_homing = false;
    return ok ? 1 : 0;
}
#endif
