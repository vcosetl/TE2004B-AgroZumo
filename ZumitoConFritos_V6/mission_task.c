// ============================================================
// mission_task.c - MissionTask (core 1): the only task that moves the robot.
//
// One loop, five clearly separated stages, each one a function:
//   1. boot_locate()      find where the robot is parked (camera) and release the Pico
//   2. wait_request()     LISTENING: block until a tone command (mission 1 / 2) or a USB GOTO arrives
//   3. prepare_request()  fresh context + real origin (barn or camera pose) + route for the request
//   4. execute_request()  run it (mission 1 / GOTO = run_trip, mission 2 = mission2_run)
//   5. finish_ok() / recover()   arrival report, or ERROR + manual recovery (button A)
//
// V6 rule: NOTHING of a previous mission survives into the next one. The state a mission leaves behind
// (turn direction learned by align_to, calibration of mission 2, camera-lost timer, LED/melody flags,
// the route buffer) is cleared in mission_context_reset(), and the start point of every mission is read
// from the camera each time (never from the g_barn global, which is only a log/convenience value).
// ============================================================
#include "app.h"

typedef enum { REQ_M1 = 1, REQ_M2 = 2, REQ_GOTO = 3 } req_t;

// ---------------- context ----------------
void mission_context_reset(void)
{
    stop_motors();
    g_turn_sign    = 1;          // align_to() re-learns the turn direction in each mission
    g_trip_lost_ms = 0;          // "camera lost" is only armed by mission 2, phase B
    g_homing       = false;
    g_xmas         = false;
    route_n        = 0;
#if M2_CONFIGURED
    m2_context_reset();          // calibration spin result + gyro scale of mission 2
#endif
}

// ---------------- 1. boot ----------------
static void boot_locate(void)
{
    g_state = ST_BOOT;
    double d = locate_barn(BOOT_POSE_WAIT_MS);
    if (d < 0.0) {
        g_barn = START_BARN;
        log_text("No camera pose at boot: assuming barn %d", g_barn);
    } else if (d > BARN_TOL_MM) {
        log_text("WARNING: %.0f mm from barn %d (tolerance %.0f)", d, g_barn, BARN_TOL_MM);
    } else {
        log_text("In barn %d (%.0f mm)", g_barn, d);
    }
#if SEND_STATUS_AT_BOOT
    can_send_status(STATUS_FINISHED);
#endif
}

// ---------------- 2. wait ----------------
// Commands received while busy are discarded (no interrupts): the bits are cleared before listening.
static req_t wait_request(void)
{
    xEventGroupClearBits(evCmd, EV_MISSION1 | EV_MISSION2 | EV_GOTO | EV_ABORT | EV_RECOVER);
    g_state = ST_LISTENING;
    EventBits_t bits = xEventGroupWaitBits(evCmd, EV_MISSION1 | EV_MISSION2 | EV_GOTO,
                                           pdTRUE, pdFALSE, portMAX_DELAY);
    if ((bits & EV_GOTO) && !(bits & (EV_MISSION1 | EV_MISSION2))) return REQ_GOTO;
    return (bits & EV_MISSION1) ? REQ_M1 : REQ_M2;
}

// ---------------- 3. prepare ----------------
// Reads where the robot really is. No pose -> assume it is parked in g_barn (last known barn).
static origin_t read_origin(void)
{
    origin_t o;
    pose_msg_t m;
    if (get_fresh_pose(&m, 1500)) {
        double d;
        o.x = m.x_mm;  o.y = m.y_mm;
        o.barn    = nearest_barn(o.x, o.y, &d);
        o.in_barn = (d <= BARN_TOL_MM);
        if (o.in_barn) g_barn = o.barn;
    } else {
        o.barn = g_barn;  o.in_barn = true;
        barn_xy(o.barn, &o.x, &o.y);
        log_text("No camera pose: assuming barn %d", o.barn);
    }
    return o;
}

// Returns false (and tells the user why) if the request cannot be run.
static bool prepare_request(req_t req, origin_t *o)
{
    if (req == REQ_M2 && !MISSION2_CONFIG_READY) {
        log_text("MISSION 2 REJECTED: real measurements are missing");
        return false;
    }
    mission_context_reset();
    *o = read_origin();

    if (req == REQ_GOTO) {
        if (!build_goto_trip()) { log_text("NAK GOTO: no camera pose or route too short"); return false; }
        return true;
    }
    if (req == REQ_M1) {
        if (!mission1_build(o)) { log_text("Mission 1 could not be built"); return false; }
        return true;
    }
    return true;     // M2 builds its own phases inside mission2_run()
}

// ---------------- 4. execute ----------------
// Returns TRIP_DONE / TRIP_ERROR / TRIP_ABORT.
static trip_result_t execute_request(req_t req, const origin_t *o)
{
    trip_result_t res;
#if M2_CONFIGURED
    if (req == REQ_M2) {
        int r2 = mission2_run(o);
        res = (r2 == 1) ? TRIP_DONE : (r2 == 0 ? TRIP_ERROR : TRIP_ABORT);
    } else
#endif
    {
        (void)o;
        res = run_trip(rf_params_m1());      // mission 1 and USB GOTO share the mission-1 tuning
    }
    stop_motors();
    return res;
}

// ---------------- 5a. finish ----------------
static void finish_ok(req_t req)
{
    g_state = ST_LISTENING;

#if M2_CONFIGURED
    if (req == REQ_M2) {
        m2_celebrate();                      // spin on its own axis + arrival sound
        stats_print("MISSION 2");
        log_text("M2: done at the white corner. Put the Zumo in a barn before the next mission.");
        can_send_status(STATUS_FINISHED);
        return;
    }
#endif

    // Mission 1 / GOTO: confirm where the robot ended up
    int target = (req == REQ_M1) ? MISSION1_BARN : g_barn;
    pose_msg_t pm;
    if (get_fresh_pose(&pm, 1000)) {
        double dn;
        int nb = nearest_barn(pm.x_mm, pm.y_mm, &dn);
        if (req == REQ_M1) { g_barn = MISSION1_BARN; }
        else if (dn < BARN_TOL_MM) { g_barn = nb; target = nb; }
        double bx, by;
        barn_xy(target, &bx, &by);
        double dist = hypot(pm.x_mm - bx, pm.y_mm - by);
        log_text("Back in barn %d (%.0f mm%s)", target, dist, dist > BARN_TOL_MM ? ", outside tolerance" : "");
    } else if (req == REQ_M1) {
        g_barn = MISSION1_BARN;
    }
    agro_do(OP_ARRIVED, true);              // sounds BEFORE re-arming the Pico microphone
    stats_print(req == REQ_M1 ? "MISSION 1" : "GOTO");
    can_send_status(STATUS_FINISHED);
}

// ---------------- 5b. error / abort ----------------
static void recover(void)
{
    g_state = ST_ERROR;
    stop_motors();
    agro_do(OP_ERROR, false);
    stats_print("ABORTED");
    log_text("ERROR: place the Zumo in a barn and press button A");

    xEventGroupClearBits(evCmd, EV_RECOVER);
    xEventGroupWaitBits(evCmd, EV_RECOVER, pdTRUE, pdFALSE, portMAX_DELAY);

    mission_context_reset();
    double d = locate_barn(2000);
    if (d < 0.0) log_text("No pose: keeping barn %d", g_barn);
    else         log_text("Recovered in barn %d (%.0f mm)", g_barn, d);
    can_send_status(STATUS_FINISHED);        // release the Pico after the manual recovery
}

// ---------------- task ----------------
void MissionTask(void *pv)
{
    (void)pv;
    printf("[core %u] MissionTask started\n", get_core_num());

    boot_locate();

    for (;;) {
        req_t    req = wait_request();
        origin_t o;

        if (!prepare_request(req, &o)) {
            if (req != REQ_GOTO) {           // GOTO NAK never told the Pico it was busy
                stop_motors();
                agro_do(OP_ERROR, true);
                can_send_status(STATUS_FINISHED);
            }
            continue;
        }

        can_send_status(STATUS_RUNNING);
        agro_do(OP_TONE_ACK, true);
        stats_reset();

        trip_result_t res = execute_request(req, &o);
        if (res == TRIP_DONE) finish_ok(req);
        else                  recover();
    }
}
