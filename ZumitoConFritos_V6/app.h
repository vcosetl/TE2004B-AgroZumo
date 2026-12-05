// ============================================================
// app.h - Zumo 2040 barn missions (V6): shared declarations of all modules.
//
// Modules (one task owner per hardware resource):
//   ZumitoConFritos.c  main(), RTOS objects, shared state, pose store
//   io_tasks.c         BusTask (CAN + buttons + GP25, owner of SPI0/GP0/GP25), HmiTask, LoggerTask,
//                      UsbCmdTask, buzzer, agricultural operations
//   imu.c              ImuTask (owner of I2C0) + gyro helpers
//   trip.c             heading model, route builder, align_to(), run_trip() (route follower loop)
//   mission1.c         mission 1 (route + operations)
//   mission2.c         mission 2 (gray loop, gyro + IR return to the white corner)
//   mission_task.c     MissionTask: boot, listening, mission dispatch, error recovery
// ============================================================
#pragma once

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

#include "mcp2515.h"
#include "pololu_zumo_2040_robot.h"

#include "route_follow.h"
#include "mission_config.h"     // barns, missions, operations, route-follower profiles
#include "mission2_config.h"    // mission 2: gray loop + gyro/IR return

// ---------------- CAN ----------------
#define CAN_ID_POSITION    0x200
#define CAN_DLC_POSITION   8
#define CAN_ID_MISSION     0x201
#define CAN_DLC_MISSION    1
#define CAN_ID_STATUS      0x202

#define STATUS_FINISHED    0x00
#define STATUS_RUNNING     0x01

// 1 = send 0x202 FINISHED once at boot, so the Pico is not left "busy"
// if the Zumo was reset in the middle of a mission.
#define SEND_STATUS_AT_BOOT 1

// ---------------- Timing ----------------
#define POSE_TIMEOUT_MS    300     // stop if no fresh valid pose for this long
#define BUS_PERIOD_MS      2
#define HMI_PERIOD_MS      20
#define MISSION_WAIT_MS    10
#define BOOT_POSE_WAIT_MS  5000

// 1 = pin every task to core 0 (baseline to compare execution times)
#define SINGLE_CORE_MODE   0

#if SINGLE_CORE_MODE
  #define CORE_IO          (1U << 0)
  #define CORE_CTRL        (1U << 0)
#else
  #define CORE_IO          (1U << 0)
  #define CORE_CTRL        (1U << 1)
#endif

// Task priorities (higher = more urgent). Core 0 = I/O, core 1 = control.
//   Bus    4  CAN latency is critical (pose -> controller), only owner of SPI0 / GP0 / GP25
//   Mission 3 (core 1) the only task on core 1: the controller is never preempted by I/O
//   Imu    3  gyro sampling must not be starved by logging / HMI
//   Hmi    2  LEDs, buzzer, operations
//   Logger 1, Usb 1  best effort (printf over USB can block: never above the real-time tasks)
#define PRIO_BUS           (tskIDLE_PRIORITY + 4)
#define PRIO_MISSION       (tskIDLE_PRIORITY + 3)
#define PRIO_IMU           (tskIDLE_PRIORITY + 3)
#define PRIO_HMI           (tskIDLE_PRIORITY + 2)
#define PRIO_LOGGER        (tskIDLE_PRIORITY + 1)
#define PRIO_USB           (tskIDLE_PRIORITY + 1)

// Stack sizes (words)
#define STACK_BUS          1024
#define STACK_HMI          1024
#define STACK_LOGGER       2048
#define STACK_IMU          1024
#define STACK_USB          1024
#define STACK_MISSION      3072

// Event group bits
#define EV_MISSION1        (1U << 0)
#define EV_MISSION2        (1U << 1)
#define EV_ABORT           (1U << 2)
#define EV_RECOVER         (1U << 3)
#define EV_GOTO            (1U << 4)   // USB command: free route (GOTO)

// Hardware
#define BUZZER_PIN         7       // GP7 = PWM3 B
#define NUM_RGB            6
#define LED_BRIGHTNESS     4       // 0..31

// RGB LEDs use SPI0 on GP3 (data) / GP6 (clock). Each LED write leaves GP3
// disconnected and GP6 as a plain output. If the MCP2515 uses GP3 or GP6
// the CAN dies after the first LED write -> keep 0 until that is checked.
#define USE_RGB_LEDS       0

// Max CAN frames read per BusTask cycle (2 ms)
#define MAX_FRAMES_PER_CYCLE 16

// 1 = print a diagnostic line every 2 s (CAN counters, state, barn)
#define DEBUG_HEARTBEAT    1

#define MAX_ROUTE          96      // mission trips and USB GOTO trips

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


// ---------------- Types ----------------
typedef struct {
    bool     detected;
    double   x_mm;
    double   y_mm;
    double   theta_deg;
    uint8_t  seq;
    uint64_t t_rx_us;      // when the frame was read (latency measurement)
} pose_msg_t;

typedef enum { LOG_TEXT, LOG_TRAJ } log_type_t;

typedef struct {
    log_type_t type;
    union {
        char text[128];
        struct {
            uint32_t ms;
            int      seg;
            int      state;
            float    x, y, th;
            int32_t  left, right;
        } traj;
    };
} log_msg_t;

typedef struct {
    agro_op_t op;
    bool      notify;      // give semOpDone when it finishes
} agro_req_t;

typedef struct {
    rgb_color c[NUM_RGB];
    uint8_t   brightness;
} led_frame_t;

typedef struct {
    uint32_t n;
    uint64_t sum_us;
    uint32_t max_us;
} stat_t;

typedef struct {
    stat_t can_rx;      // BusTask: read + parse of a burst of frames
    stat_t rf_update;   // MissionTask: route controller computation
    stat_t latency;     // CAN frame read -> motor command applied
} timing_t;

typedef enum {
    ST_BOOT = 0,
    ST_LISTENING,
    ST_ALIGNING,
    ST_RUNNING,
    ST_ERROR
} sys_state_t;

typedef enum { TRIP_DONE, TRIP_ERROR, TRIP_ABORT, TRIP_LOST } trip_result_t;

// ---------------- Small helpers ----------------
static inline uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }
static inline void stop_motors(void) { motors_set_speeds(0, 0); }
static inline double rad2deg(double r) { return r * 180.0 / M_PI; }
static inline double deg2rad(double d) { return d * M_PI / 180.0; }
static inline double wrap180(double a)
{
    while (a >= 180.0) a -= 360.0;
    while (a < -180.0) a += 360.0;
    return a;
}
static inline void barn_xy(int barn, double *x, double *y)
{
    if (barn == 2) { *x = BARN2_X_MM; *y = BARN2_Y_MM; }
    else           { *x = BARN1_X_MM; *y = BARN1_Y_MM; }
}
static inline int nearest_barn(double x, double y, double *dist)
{
    double d1 = hypot(x - BARN1_X_MM, y - BARN1_Y_MM);
    double d2 = hypot(x - BARN2_X_MM, y - BARN2_Y_MM);
    if (d1 <= d2) { *dist = d1; return 1; }
    *dist = d2;
    return 2;
}
static inline void stat_add(stat_t *s, uint32_t us)
{
    s->n++;
    s->sum_us += us;
    if (us > s->max_us) s->max_us = us;
}

// ============================================================
// Shared state (defined in ZumitoConFritos.c unless noted)
// ============================================================
extern QueueHandle_t      qPose, qLog, qCanTx, qAgro, qLed;
extern EventGroupHandle_t evCmd;
extern SemaphoreHandle_t  semOpDone, statsMutex, poseMutex;

extern timing_t              g_stats;
extern volatile sys_state_t  g_state;
extern volatile int          g_barn;
extern volatile uint32_t     g_log_dropped;
extern volatile uint32_t     g_cnt_frames, g_cnt_pose, g_cnt_cmd, g_cnt_other, g_last_other_id;
extern uint32_t              g_can_spi_cpsr, g_can_spi_cr0;

extern volatile uint32_t g_trip_lost_ms;   // >0: run_trip returns TRIP_LOST after this long without a pose
extern volatile bool     g_homing;         // mission 2 return-home phase (LEDs)
extern volatile bool     g_xmas;           // Christmas melody (written by MissionTask, read by HmiTask)
extern volatile uint32_t g_xmas_t0;
extern volatile int      g_led_yellow;     // requested state of the yellow LED (GP25); applied by BusTask

#define USB_MAX_PTS 48
extern int16_t       usb_x[USB_MAX_PTS], usb_y[USB_MAX_PTS];
extern volatile int  usb_n;
extern volatile bool g_ir_stream;

// ---- Camera pose store (BusTask writes, other tasks/cores read a consistent snapshot) ----
// A double is two 32-bit accesses on the RP2040: reading x/y/theta without a lock can tear.
typedef struct { bool det; double x, y, th; uint32_t ms; } pose_snap_t;
void pose_publish(const pose_msg_t *p);      // BusTask, fresh frames only
void pose_last(pose_snap_t *o);              // last frame received (detected or not)
void pose_last_good(pose_snap_t *o);         // last frame with the marker detected

// ---- io_tasks.c ----
void log_text(const char *fmt, ...);
void log_traj(uint32_t ms, int seg, int state, double x, double y, double th, int32_t left, int32_t right);
void stats_reset(void);
void stats_print(const char *title);
void buzzer_init(void);
void can_send_status(uint8_t status);
void agro_do(agro_op_t op, bool wait);
const char *op_name(agro_op_t op);
uint32_t xmas_total_ms(void);
void BusTask(void *pv);
void HmiTask(void *pv);
void LoggerTask(void *pv);
void UsbCmdTask(void *pv);

// ---- imu.c ----
extern volatile bool   g_imu_ok;
extern volatile float  g_gyro_now;
extern volatile bool   g_gyro_stream;
extern volatile int    g_gyro_sign_auto;
extern volatile double g_gyro_scale;
double gyro_integrate(uint32_t from_ms, uint32_t to_ms, double bias);
int    gyro_mean(uint32_t from_ms, uint32_t to_ms, double *mean);
int    gyro_sign(void);
void   ImuTask(void *pv);

// ---- trip.c ----
extern rf_wp_t   mission1[NUM_WAYPOINTS];
extern uint8_t   mission1_ops[NUM_WAYPOINTS];
extern rf_wp_t   route[MAX_ROUTE];
extern uint8_t   route_ops[MAX_ROUTE];
extern int       route_n;
extern rf_t      rf;
extern int       g_turn_sign;
void   fit_heading_model(void);
double heading_of(double dx, double dy);
void   route_add(double x, double y, double th, agro_op_t op);
void   route_add_leg(double x0, double y0, double x1, double y1);
bool   abort_requested(void);
bool   get_fresh_pose(pose_msg_t *out, uint32_t timeout_ms);
int    align_to(double target_deg);
trip_result_t run_trip(const rf_params_t *prm);
bool   build_goto_trip(void);
double locate_barn(uint32_t timeout_ms);
void   mission_context_reset(void);           // clears everything a previous mission may have left behind
const rf_params_t *rf_params_m1(void);
const rf_params_t *rf_params_m2(void);

// ---- mission_task.c ----
void MissionTask(void *pv);

// ---- mission1.c / mission2.c ----
// Where the robot starts a mission: the barn it is parked in, or (if it is not in any barn)
// the camera pose it was last seen at.
typedef struct { double x, y; int barn; bool in_barn; } origin_t;
bool mission1_build(const origin_t *o);       // fills route[] with the whole trip
#if M2_CONFIGURED
int  mission2_run(const origin_t *o);         // 1 = ok (white corner), 0 = error, -1 = aborted
void m2_celebrate(void);
void m2_context_reset(void);
#endif
