#ifndef ROUTE_FOLLOW_H
#define ROUTE_FOLLOW_H

/*
 * Route follower for the Zumo 2040 (V6): straight segments + turns in place.
 * Pure C, no Pico SDK: it is also used by the PC simulator and by the genetic algorithm.
 *
 * Route = list of poses in order (x, y in mm; theta in degrees, CCW positive, 0 = +x).
 * Between consecutive poses i -> i+1:
 *   - closer than RF_PIVOT_DIST_MM  -> PIVOT (turn in place to the heading of the NEXT straight)
 *   - otherwise                     -> STRAIGHT (heading + cross-track feedback; arrival decided
 *                                      by the progress along the segment)
 * The route ends (DONE) when the last pose is reached.
 *
 * V6 change: the tunable constants are no longer compile-time macros but a runtime struct
 * rf_params_t, so mission 1 and mission 2 can use different tunings (and the genetic algorithm
 * can evaluate thousands of parameter sets without recompiling). The algorithm is unchanged:
 * with RF_PROFILE_BASE the behaviour is identical to V5.1.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    double v_cruise, v_approach, accel_mm, brake_mm;
    double arrive_tol_mm, final_tol_mm, arrive_frac;
    double kth, kc, kc_max, diff_max;
    double head_slow_deg, ct_slow_mm, latency_ms;
    double pivot_kp, pivot_max, pivot_min, pivot_pulse_deg, pivot_pulse_ms, pivot_tol_deg;
    int    pivot_confirm;
    double motor_limit;
} rf_params_t;

/* Profile 0 = V5.1 values (genetic algorithm "balanced", verified on the robot). */
#define RF_PARAMS_BASE { \
    2784.4, 1611.7, 10.0, 303.6,  31.5, 21.2, 0.446,  12.86, 8.96, 151.7, 803.6, \
    90.0, 102.2, 174.6,  16.29, 2300.1, 985.9, 9.9, 58.0, 5.9,  1, 6000.0 }

/* camera latency compensation, velocity filter, limits (not tuned by the GA) */
#ifndef RF_VEL_ALPHA
#define RF_VEL_ALPHA         0.6
#endif
#ifndef RF_PRED_MAX_MM
#define RF_PRED_MAX_MM       50.0
#endif
#ifndef RF_PRED_MAX_DEG
#define RF_PRED_MAX_DEG      30.0
#endif
#ifndef RF_PIVOT_DIST_MM
#define RF_PIVOT_DIST_MM     50.0
#endif
#ifndef RF_REALIGN_DEG
#define RF_REALIGN_DEG       35.0
#endif
#ifndef RF_STRAIGHT_STALL_MM
#define RF_STRAIGHT_STALL_MM   3.0
#endif
#ifndef RF_STRAIGHT_BOOST_STEP
#define RF_STRAIGHT_BOOST_STEP 150.0
#endif
#ifndef RF_STRAIGHT_BOOST_MAX
#define RF_STRAIGHT_BOOST_MAX  800.0
#endif
#ifndef RF_PIVOT_STALL_DEG
#define RF_PIVOT_STALL_DEG   2.0
#endif
#ifndef RF_PIVOT_BOOST_STEP
#define RF_PIVOT_BOOST_STEP  200.0
#endif
#ifndef RF_PIVOT_TIMEOUT_MS
#define RF_PIVOT_TIMEOUT_MS  8000
#endif

#define RF_PI 3.14159265358979323846

typedef struct {
    double x_mm;
    double y_mm;
    double theta_deg;
} rf_wp_t;                      /* a route pose */

typedef rf_wp_t rf_pose_t;      /* a camera measurement */

typedef enum {
    RF_STRAIGHT = 0,
    RF_PIVOT,                   /* turn in place at a waypoint (A -> B)       */
    RF_ALIGN,                   /* corrective turn in place before a straight */
    RF_DONE,
    RF_ERROR
} rf_state_t;

typedef struct {
    int32_t  left;
    int32_t  right;
    uint32_t pulse_ms;          /* 0 = keep the command; >0 = stop after this many ms */
} rf_cmd_t;

typedef struct {
    const rf_wp_t *wp;
    const rf_params_t *prm;       /* tuning of this trip */
    int        n;
    int        idx;             /* current segment: wp[idx] -> wp[idx+1]      */
    rf_state_t state;
    int        ok_count;
    double     pivot_boost;        /* extra speed found by the stall breaker      */
    double     pivot_prev_theta;
    double     pivot_prev_err;
    double     straight_boost;     /* extra forward speed found by the stall breaker */
    double     straight_learned;   /* boost that was needed to start moving          */
    double     straight_prev_s;
    bool       straight_has_prev;
    int        straight_stall_count;
    bool       pivot_has_prev;
    int        pivot_stall_count;
    bool       started;
    uint32_t   state_start_ms;
    uint32_t   start_ms;
    uint32_t   end_ms;
    /* values of the last step, for logging */
    double     last_remaining_mm;
    double     last_cross_mm;
    double     last_err_deg;
    /* camera latency compensation */
    bool       pred_has_prev;
    double     pred_px, pred_py, pred_pth;
    uint32_t   pred_pms;
    double     pred_vx, pred_vy, pred_om;   /* mm/ms, mm/ms, deg/ms (filtered) */
} rf_t;

static inline double rf_wrap180(double a)
{
    a = fmod(a + 180.0, 360.0);
    if (a < 0.0) {
        a += 360.0;
    }
    return a - 180.0;
}

static inline double rf_clamp(double v, double lo, double hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static inline double rf_min(double a, double b)
{
    return (a < b) ? a : b;
}

/* Direction (deg) of the segment wp[i] -> wp[i+1]. */
static inline double rf_seg_heading(const rf_t *r, int i)
{
    return atan2(r->wp[i + 1].y_mm - r->wp[i].y_mm,
                 r->wp[i + 1].x_mm - r->wp[i].x_mm) * 180.0 / RF_PI;
}

static inline rf_state_t rf_classify(const rf_t *r)
{
    double d = hypot(r->wp[r->idx + 1].x_mm - r->wp[r->idx].x_mm,
                     r->wp[r->idx + 1].y_mm - r->wp[r->idx].y_mm);
    return (d < RF_PIVOT_DIST_MM) ? RF_PIVOT : RF_STRAIGHT;
}

static inline void rf_init(rf_t *r, const rf_wp_t *wp, int n, const rf_params_t *prm)
{
    r->wp = wp;
    r->prm = prm;
    r->n = n;
    r->idx = 0;
    r->ok_count = 0;
    r->pivot_boost = 0.0;
    r->straight_boost = r->straight_learned = 0.0;
    r->straight_has_prev = false;
    r->straight_stall_count = 0;
    r->pivot_has_prev = false;
    r->pivot_stall_count = 0;
    r->started = false;
    r->state_start_ms = r->start_ms = r->end_ms = 0;
    r->last_remaining_mm = r->last_cross_mm = r->last_err_deg = 0.0;
    r->pred_has_prev = false;
    r->pred_vx = r->pred_vy = r->pred_om = 0.0;
    r->state = (n >= 2) ? rf_classify(r) : RF_DONE;
}

/* Move on to the next segment (called when the current one is finished). */
static inline void rf_advance(rf_t *r, uint32_t now_ms)
{
    r->idx++;
    r->ok_count = 0;
    r->pivot_has_prev = false;
    r->pivot_stall_count = 0;
    r->straight_has_prev = false;
    r->straight_stall_count = 0;
    r->straight_boost = r->straight_learned;
    r->state_start_ms = now_ms;
    r->pred_vx = r->pred_vy = r->pred_om = 0.0;   /* we stop at a waypoint */
    if (r->idx >= r->n - 1) {
        r->state = RF_DONE;
        r->end_ms = now_ms;
    } else {
        r->state = rf_classify(r);
    }
}

/* One step of a turn in place towards target_deg. Returns true when finished. */
static inline bool rf_pivot_step(rf_t *r, double target_deg, double theta_deg,
                                 rf_cmd_t *cmd)
{
    double e = rf_wrap180(target_deg - theta_deg);
    r->last_err_deg = e;

    if (fabs(e) < r->prm->pivot_tol_deg) {
        r->ok_count++;
        return r->ok_count >= r->prm->pivot_confirm;      /* motors stay at 0 */
    }
    r->ok_count = 0;

    /* Stall breaker: if the robot did not rotate since the last sample while
       it still has to turn, the commanded speed is too low to overcome the
       friction of the tracks -> push harder. Once it moves again, relax. */
    if (r->pivot_has_prev) {
        if (fabs(rf_wrap180(theta_deg - r->pivot_prev_theta)) < RF_PIVOT_STALL_DEG) {
            if (++r->pivot_stall_count >= 2) {
                r->pivot_boost += RF_PIVOT_BOOST_STEP;
                r->pivot_stall_count = 0;
            }
        } else {
            r->pivot_stall_count = 0;
            r->pivot_boost *= 0.8;
        }
    }
    if (r->pivot_has_prev && e * r->pivot_prev_err < 0.0) {
        r->pivot_boost *= 0.5;          /* crossed the target: too much push */
    }
    r->pivot_prev_err = e;
    r->pivot_prev_theta = theta_deg;
    r->pivot_has_prev = true;

    double base = rf_clamp(r->prm->pivot_kp * fabs(e), r->prm->pivot_min, r->prm->pivot_max);
    int32_t w = (int32_t)rf_clamp(base + r->pivot_boost,
                                  r->prm->pivot_min, r->prm->pivot_max);
    if (e > 0.0) {            /* need counter-clockwise: left back, right forward */
        cmd->left = -w;
        cmd->right = w;
    } else {
        cmd->left = w;
        cmd->right = -w;
    }
    /* With a boost the robot moves in jerks (stick-slip), so use pulses over a
       wider range of errors to avoid overshooting the target. */
    double pulse_zone = (r->pivot_boost > 0.0) ? 2.0 * r->prm->pivot_pulse_deg
                                               : r->prm->pivot_pulse_deg;
    if (fabs(e) < pulse_zone) {
        /* pulse length shrinks with the remaining error (min 15 ms) */
        double ms = r->prm->pivot_pulse_ms * fabs(e) / 10.0;
        cmd->pulse_ms = (uint32_t)rf_clamp(ms, 15.0, (double)r->prm->pivot_pulse_ms);
    }
    return false;
}

/* Latency compensation: estimate the pose r->prm->latency_ms after the measurement. */
static inline rf_pose_t rf_predict(rf_t *r, const rf_pose_t *p, uint32_t now_ms)
{
    rf_pose_t out = *p;
    if (r->prm->latency_ms <= 0.0) {
        return out;
    }
    if (r->pred_has_prev) {
        double dt = (double)(now_ms - r->pred_pms);
        if (dt >= 15.0 && dt <= 400.0) {
            double vx = (p->x_mm - r->pred_px) / dt;
            double vy = (p->y_mm - r->pred_py) / dt;
            double om = rf_wrap180(p->theta_deg - r->pred_pth) / dt;
            r->pred_vx += RF_VEL_ALPHA * (vx - r->pred_vx);
            r->pred_vy += RF_VEL_ALPHA * (vy - r->pred_vy);
            r->pred_om += RF_VEL_ALPHA * (om - r->pred_om);
        } else if (dt > 400.0) {
            r->pred_vx = r->pred_vy = r->pred_om = 0.0;
        }
    }
    r->pred_has_prev = true;
    r->pred_px = p->x_mm;
    r->pred_py = p->y_mm;
    r->pred_pth = p->theta_deg;
    r->pred_pms = now_ms;

    double dx = r->pred_vx * r->prm->latency_ms;
    double dy = r->pred_vy * r->prm->latency_ms;
    double d = hypot(dx, dy);
    if (d > RF_PRED_MAX_MM) {
        dx *= RF_PRED_MAX_MM / d;
        dy *= RF_PRED_MAX_MM / d;
    }
    out.x_mm += dx;
    out.y_mm += dy;
    out.theta_deg = rf_wrap180(p->theta_deg +
                               rf_clamp(r->pred_om * r->prm->latency_ms,
                                        -RF_PRED_MAX_DEG, RF_PRED_MAX_DEG));
    return out;
}

/*
 * Process one fresh camera measurement. Returns true while the route is
 * running; false when it is DONE or in ERROR (motors must then stay stopped).
 */
static inline bool rf_update(rf_t *r, const rf_pose_t *p_raw, uint32_t now_ms,
                             rf_cmd_t *cmd)
{
    cmd->left = 0;
    cmd->right = 0;
    cmd->pulse_ms = 0;

    if (r->state == RF_DONE || r->state == RF_ERROR) {
        return false;
    }
    rf_pose_t pp = rf_predict(r, p_raw, now_ms);   /* latency-compensated pose */
    const rf_pose_t *p = &pp;

    if (!r->started) {
        r->started = true;
        r->start_ms = now_ms;
        r->state_start_ms = now_ms;
    }

    switch (r->state) {
    case RF_PIVOT:
    case RF_ALIGN: {
        double target;
        if (r->state == RF_PIVOT) {
            /* face the direction of the next straight segment */
            target = (r->idx + 2 < r->n) ? rf_seg_heading(r, r->idx + 1)
                                         : r->wp[r->idx + 1].theta_deg;
        } else {
            target = rf_seg_heading(r, r->idx);
        }

        if (rf_pivot_step(r, target, p->theta_deg, cmd)) {
            cmd->left = cmd->right = 0;
            cmd->pulse_ms = 0;
            if (r->state == RF_PIVOT) {
                rf_advance(r, now_ms);
            } else {
                r->state = RF_STRAIGHT;
                r->ok_count = 0;
                r->straight_has_prev = false;
                r->straight_stall_count = 0;
                r->straight_boost = r->straight_learned;
            }
        } else if ((now_ms - r->state_start_ms) > RF_PIVOT_TIMEOUT_MS) {
            cmd->left = cmd->right = 0;
            cmd->pulse_ms = 0;
            r->state = RF_ERROR;
        }
        break;
    }

    case RF_STRAIGHT: {
        const rf_wp_t *a = &r->wp[r->idx];
        const rf_wp_t *b = &r->wp[r->idx + 1];
        double dx = b->x_mm - a->x_mm;
        double dy = b->y_mm - a->y_mm;
        double L = hypot(dx, dy);
        double ux = dx / L;
        double uy = dy / L;
        double rx = p->x_mm - a->x_mm;
        double ry = p->y_mm - a->y_mm;

        double s = rx * ux + ry * uy;            /* progress along the segment   */
        double ect = ux * ry - uy * rx;          /* cross-track, + = robot LEFT  */
        double psi = atan2(dy, dx) * 180.0 / RF_PI;
        double eth = rf_wrap180(psi - p->theta_deg);   /* + = turn CCW           */
        double remaining = L - s;

        r->last_remaining_mm = remaining;
        r->last_cross_mm = ect;
        r->last_err_deg = eth;

        /* last straight of the route (only pivots follow it) = return to the barn */
        bool last_straight = true;
        for (int k = r->idx + 1; k < r->n - 1; k++) {
            if (hypot(r->wp[k + 1].x_mm - r->wp[k].x_mm,
                      r->wp[k + 1].y_mm - r->wp[k].y_mm) >= RF_PIVOT_DIST_MM) {
                last_straight = false;
                break;
            }
        }
        double tol_mm = last_straight ? r->prm->final_tol_mm : r->prm->arrive_tol_mm;
        double zone = rf_min(tol_mm, r->prm->arrive_frac * L);
        if (remaining <= zone) {                 /* waypoint reached (or passed) */
            rf_advance(r, now_ms);
            break;                               /* motors stop */
        }
        if (fabs(eth) > RF_REALIGN_DEG) {        /* far off heading: align first */
            r->state = RF_ALIGN;
            r->state_start_ms = now_ms;
            r->ok_count = 0;
            r->pivot_has_prev = false;
            r->pivot_stall_count = 0;
            break;
        }

        /* Stall breaker: if the robot did not advance since the last sample,
           the commanded speed is too low for this (heavy) robot -> push
           harder. Once it moves, relax and remember the level that worked. */
        if (r->straight_has_prev) {
            if ((s - r->straight_prev_s) < RF_STRAIGHT_STALL_MM) {
                if (++r->straight_stall_count >= 2) {
                    r->straight_boost = rf_min(r->straight_boost + RF_STRAIGHT_BOOST_STEP,
                                               RF_STRAIGHT_BOOST_MAX);
                    r->straight_stall_count = 0;
                }
            } else {
                r->straight_stall_count = 0;
                if (r->straight_boost > r->straight_learned) {
                    r->straight_learned = r->straight_boost;
                }
                r->straight_learned *= 0.99;
                r->straight_boost *= 0.9;
            }
        }
        r->straight_prev_s = s;
        r->straight_has_prev = true;

        double v_up = r->prm->v_approach + (r->prm->v_cruise - r->prm->v_approach) *
                      rf_clamp(s / r->prm->accel_mm, 0.0, 1.0);
        double v_dn = r->prm->v_approach + (r->prm->v_cruise - r->prm->v_approach) *
                      rf_clamp(remaining / r->prm->brake_mm, 0.0, 1.0);
        double v = rf_min(v_up, v_dn);
        v *= rf_clamp(1.0 - fabs(eth) / r->prm->head_slow_deg, 0.4, 1.0);
        v *= rf_clamp(1.0 - 0.5 * fabs(ect) / r->prm->ct_slow_mm, 0.5, 1.0);
        v += r->straight_boost;

        /* + diff = turn CCW (right wheel faster). Robot left of the line
           (ect > 0) must turn right, hence the minus sign. */
        double diff = r->prm->kth * eth - rf_clamp(r->prm->kc * ect, -r->prm->kc_max, r->prm->kc_max);
        diff = rf_clamp(diff, -r->prm->diff_max, r->prm->diff_max);

        cmd->left  = (int32_t)rf_clamp(v - diff, -r->prm->motor_limit, r->prm->motor_limit);
        cmd->right = (int32_t)rf_clamp(v + diff, -r->prm->motor_limit, r->prm->motor_limit);
        break;
    }

    default:
        break;
    }

    return (r->state != RF_DONE) && (r->state != RF_ERROR);
}

#endif /* ROUTE_FOLLOW_H */
