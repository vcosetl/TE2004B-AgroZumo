// ============================================================
// trip.c - heading model, route builder, initial alignment and the route follower loop (run_trip)
// ============================================================
#include "app.h"
#include "rf_profiles.h"

// ---------------- Routes ----------------
rf_wp_t   mission1[NUM_WAYPOINTS];
uint8_t   mission1_ops[NUM_WAYPOINTS];     // agro_op_t per mission pose
rf_wp_t   route[MAX_ROUTE];                // full trip being executed
uint8_t   route_ops[MAX_ROUTE];
int       route_n = 0;
rf_t      rf;

// Heading model fitted from waypoints.h: camera theta = s * bearing + off
static int    g_head_s   = 1;
static double g_head_off = 0.0;

// Pivot direction that makes theta increase (learned during alignment; reset at every mission start)
int g_turn_sign = 1;

// Route-follower tuning of each mission (see rf_profiles.h and RF_PROFILE_M1 / RF_PROFILE_M2)
const rf_params_t *rf_params_m1(void) { return &RF_PROFILES_M1[RF_PROFILE_M1]; }
const rf_params_t *rf_params_m2(void) { return &RF_PROFILES_M2[RF_PROFILE_M2]; }

// ============================================================

// The camera theta of the waypoints is the robot heading measured by the
// camera. On straight segments it must match the direction of the segment.
// Fit: theta = s * atan2(dy, dx) + off  (s = +1 or -1), using mission 1.
// This lets the Zumo compute the headings of the barn legs automatically.
void fit_heading_model(void)
{
    double best_res = 1e9;

    for (int s = 1; s >= -1; s -= 2) {
        double sx = 0.0, sy = 0.0;
        int    n  = 0;

        for (int pass = 0; pass < 2; pass++) {
            double off = rad2deg(atan2(sy, sx));
            double res = 0.0;
            int    cnt = 0;

            for (int i = 0; i + 1 < NUM_WAYPOINTS; i++) {
                double dx = mission1[i + 1].x_mm - mission1[i].x_mm;
                double dy = mission1[i + 1].y_mm - mission1[i].y_mm;
                if (hypot(dx, dy) < 80.0) continue;     // pivot pair, skip
                double b = rad2deg(atan2(dy, dx));
                double th[2] = { mission1[i].theta_deg, mission1[i + 1].theta_deg };
                for (int k = 0; k < 2; k++) {
                    double d = wrap180(th[k] - s * b);
                    if (pass == 0) {
                        sx += cos(deg2rad(d));
                        sy += sin(deg2rad(d));
                        n++;
                    } else {
                        res += fabs(wrap180(d - off));
                        cnt++;
                    }
                }
            }
            if (pass == 1 && cnt > 0) {
                res /= cnt;
                if (res < best_res) {
                    best_res   = res;
                    g_head_s   = s;
                    g_head_off = off;
                }
            }
        }
        (void)n;
    }

    printf("Heading model: theta = %+d * bearing %+.1f deg (avg error %.1f deg)\n",
           g_head_s, g_head_off, best_res);
    if (best_res > 15.0) {
        printf("WARNING: heading model error is high, check the barn legs\n");
    }
}

double heading_of(double dx, double dy)
{
    return wrap180(g_head_s * rad2deg(atan2(dy, dx)) + g_head_off);
}

void route_add(double x, double y, double th, agro_op_t op)
{
    if (route_n >= MAX_ROUTE) return;
    route[route_n].x_mm      = x;
    route[route_n].y_mm      = y;
    route[route_n].theta_deg = th;
    route_ops[route_n]       = (uint8_t)op;
    route_n++;
}

// Straight leg in the same A/B format: B pose at start, A pose at end,
// both with the heading of the segment.
void route_add_leg(double x0, double y0, double x1, double y1)
{
    if (hypot(x1 - x0, y1 - y0) < 30.0) return;     // already there
    double h = heading_of(x1 - x0, y1 - y0);
    route_add(x0, y0, h, OP_NONE);
    route_add(x1, y1, h, OP_NONE);
}


// ============================================================
// Core 1: MissionTask
// ============================================================
bool abort_requested(void)
{
    if (xEventGroupGetBits(evCmd) & EV_ABORT) {
        xEventGroupClearBits(evCmd, EV_ABORT);
        return true;
    }
    return false;
}

// Waits for a NEW valid pose (discards the one already in the queue)
bool get_fresh_pose(pose_msg_t *out, uint32_t timeout_ms)
{
    uint32_t t0 = now_ms();
    xQueueReset(qPose);
    while ((now_ms() - t0) < timeout_ms) {
        if (xQueueReceive(qPose, out, pdMS_TO_TICKS(50)) == pdPASS && out->detected) {
            return true;
        }
    }
    return false;
}

// Pivot in place (short pulses) until theta is within ALIGN_TOL_DEG.
// Uses only the camera theta, so it does not depend on route_follow.h.
// If the error grows twice in a row the turn direction is flipped
// (learns which motor sign makes theta increase).
// Returns 1 ok, 0 timeout, -1 aborted.
int align_to(double target_deg)
{
    uint32_t t0 = now_ms();
    uint32_t last_ok = t0;
    bool     have_prev = false;
    double   prev_abs = 0.0;
    int      worse = 0;

    for (;;) {
        if (abort_requested()) { stop_motors(); return -1; }
        if ((now_ms() - t0) > ALIGN_TIMEOUT_MS) { stop_motors(); return 0; }

        pose_msg_t m;
        if (!get_fresh_pose(&m, 500)) {
            stop_motors();
            if (g_trip_lost_ms && (now_ms() - last_ok) > g_trip_lost_ms) return -2;
            continue;
        }
        last_ok = now_ms();

        double err = wrap180(target_deg - m.theta_deg);
        double ae  = fabs(err);
        log_traj(now_ms(), -1, 5, m.x_mm, m.y_mm, m.theta_deg, 0, 0);

        if (ae <= ALIGN_TOL_DEG) {
            stop_motors();
            return 1;
        }

        if (have_prev) {
            if (ae > prev_abs + 2.0) {
                if (++worse >= 2) {
                    g_turn_sign = -g_turn_sign;
                    worse = 0;
                    log_text("Align: turn direction flipped (%d)", g_turn_sign);
                }
            } else if (ae < prev_abs) {
                worse = 0;
            }
        }
        prev_abs  = ae;
        have_prev = true;

        int dir = ((err > 0.0) ? 1 : -1) * g_turn_sign;
        // Big errors (e.g. a robot parked facing away from the first leg): faster and longer pulses so the
        // turn does not take longer than the timeout; the loop still re-measures after every pulse.
        uint32_t pulse = (uint32_t)(ae * 3.0);
        int32_t  spd   = ALIGN_SPEED;
        uint32_t pmax  = ALIGN_PULSE_MAX;
        if (ae > ALIGN_BIG_ERR_DEG) {
            double k = (ae - ALIGN_BIG_ERR_DEG) / 90.0;          // 0..1 for 45..135 deg of error
            if (k > 1.0) k = 1.0;
            spd  = (int32_t)(ALIGN_SPEED + k * (ALIGN_SPEED_MAX - ALIGN_SPEED));
            pmax = (uint32_t)(ALIGN_PULSE_MAX + k * (ALIGN_PULSE_MAX_BIG - ALIGN_PULSE_MAX));
        }
        if (pulse < ALIGN_PULSE_MIN) pulse = ALIGN_PULSE_MIN;
        if (pulse > pmax) pulse = pmax;

        motors_set_speeds(-dir * spd, dir * spd);
        vTaskDelay(pdMS_TO_TICKS(pulse));
        stop_motors();
        vTaskDelay(pdMS_TO_TICKS(ALIGN_SETTLE_MS));
    }
}

// Runs the trip in route[] with the route follower tuned by prm (profile of the mission)
trip_result_t run_trip(const rf_params_t *prm)
{
    if (route_n == 0) {
        return TRIP_DONE;
    }

    // Initial alignment: point along the first segment
    // (before, you placed the robot by hand pointing at the first segment)
    g_state = ST_ALIGNING;
    int a = align_to(route[0].theta_deg);
    if (a == -2) return TRIP_LOST;
    if (a < 0) return TRIP_ABORT;
    if (a == 0) {
        log_text("ERROR: initial alignment timeout");
        return TRIP_ERROR;
    }

    g_state = ST_RUNNING;
    rf_init(&rf, route, route_n, prm);
    xQueueReset(qPose);

    uint32_t last_fresh_ms    = now_ms();
    bool     pulse_active     = false;
    uint32_t pulse_end_ms     = 0;
    bool     timeout_reported = false;
    int      last_idx         = -1;

    log_text("GO");

    for (;;) {
        if (abort_requested()) {
            stop_motors();
            log_text("TRIP ABORTED (button C)");
            return TRIP_ABORT;
        }

        uint32_t   now  = now_ms();
        TickType_t wait = pdMS_TO_TICKS(MISSION_WAIT_MS);
        if (pulse_active) {
            int32_t rem = (int32_t)(pulse_end_ms - now);
            if (rem < MISSION_WAIT_MS) {
                wait = (rem > 0) ? pdMS_TO_TICKS(rem) : 0;
            }
        }

        pose_msg_t m;
        if (xQueueReceive(qPose, &m, wait) == pdPASS) {
            now = now_ms();

            if (m.detected) {
                last_fresh_ms    = now;
                timeout_reported = false;

                rf_pose_t p = { m.x_mm, m.y_mm, m.theta_deg };
                rf_cmd_t  cmd;

                uint64_t t0 = time_us_64();
                bool running = rf_update(&rf, &p, now, &cmd);
                uint64_t t1 = time_us_64();

                // Agricultural operation when a designated waypoint is reached
                bool paused = false;
                if (rf.idx != last_idx) {
                    last_idx = rf.idx;
                    if (rf.idx >= 0 && rf.idx < route_n && route_ops[rf.idx] != OP_NONE) {
                        agro_op_t op = (agro_op_t)route_ops[rf.idx];
                        log_text("Waypoint %d: %s", rf.idx, op_name(op));
                        if (AGRO_STOP_AT_OPS) {
                            stop_motors();
                            agro_do(op, true);
                            xQueueReset(qPose);
                            last_fresh_ms = now_ms();
                            pulse_active  = false;
                            paused        = true;
                        } else {
                            agro_do(op, false);   // runs on core 0 in parallel
                        }
                    }
                }

                if (!paused) {
                    motors_set_speeds(cmd.left, cmd.right);
                    uint64_t t2 = time_us_64();

                    pulse_active = (cmd.pulse_ms > 0);
                    pulse_end_ms = now + cmd.pulse_ms;

                    xSemaphoreTake(statsMutex, portMAX_DELAY);
                    stat_add(&g_stats.rf_update, (uint32_t)(t1 - t0));
                    stat_add(&g_stats.latency,   (uint32_t)(t2 - m.t_rx_us));
                    xSemaphoreGive(statsMutex);
                }

                log_traj(now, rf.idx, (int)rf.state,
                         p.x_mm, p.y_mm, p.theta_deg,
                         (int32_t)cmd.left, (int32_t)cmd.right);

                if (!running) {
                    stop_motors();
                    if (rf.state == RF_DONE) {
                        log_text("TRIP COMPLETE. Time: %.2f s",
                                 (double)(rf.end_ms - rf.start_ms) / 1000.0);
                        return TRIP_DONE;
                    }
                    log_text("ERROR: pivot timeout at segment %d", rf.idx);
                    return TRIP_ERROR;
                }
            } else {
                stop_motors();                  // marker lost: wait
                pulse_active = false;
            }
        }

        now = now_ms();

        if (pulse_active && (int32_t)(now - pulse_end_ms) >= 0) {
            stop_motors();
            pulse_active = false;
        }

        if (g_trip_lost_ms && (now - last_fresh_ms) > g_trip_lost_ms) {
            stop_motors();
            log_text("M2: camera lost for %lu ms", (unsigned long)(now - last_fresh_ms));
            return TRIP_LOST;
        }

        if ((now - last_fresh_ms) > POSE_TIMEOUT_MS) {
            stop_motors();
            pulse_active = false;

            if (!timeout_reported) {
                log_text("Pose timeout: motors stopped, waiting for the camera");

                timeout_reported = true;
            }
        }
    }
}

// Free route requested over USB: current camera pose -> usb_x/usb_y points.
// Same A/B pose format as the missions (B at the start, A at the end of each
// straight leg, same position between legs = pivot pair), so route_follow.h
// runs it unchanged. Collinear legs are merged.
bool build_goto_trip(void)
{
    pose_msg_t m;
    if (!get_fresh_pose(&m, 1500)) {
        return false;
    }
    double cx = m.x_mm, cy = m.y_mm;
    route_n = 0;
    for (int i = 0; i < usb_n; i++) {
        double x = usb_x[i], y = usb_y[i];
        if (hypot(x - cx, y - cy) < 30.0) continue;
        double h = heading_of(x - cx, y - cy);
        if (route_n >= 2 && fabs(wrap180(h - route[route_n - 1].theta_deg)) < 4.0) {
            route[route_n - 1].x_mm = x;            // extend the previous leg
            route[route_n - 1].y_mm = y;
        } else {
            route_add(cx, cy, h, OP_NONE);
            route_add(x, y, h, OP_NONE);
        }
        cx = x; cy = y;
    }
    log_text("GOTO trip: %d points, %d poses", usb_n, route_n);
    return route_n >= 2;
}

// Updates g_barn from the camera. Returns the distance to that barn
// (or -1 if there is no pose).
double locate_barn(uint32_t timeout_ms)
{
    pose_msg_t m;
    if (!get_fresh_pose(&m, timeout_ms)) {
        return -1.0;
    }
    double d;
    g_barn = nearest_barn(m.x_mm, m.y_mm, &d);
    return d;
}
