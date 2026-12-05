// ============================================================
// Zumo 2040 - FreeRTOS SMP (2 cores) - Barn missions - V6
//
// Operation:
//   The Zumo waits in a barn (listening point). The Pico 2 W listens with the microphone and, when it
//   confirms a tone, sends CAN 0x201:
//     tone 1 -> MISSION 1 (barn 1 route with operations, returns to barn 1)
//     tone 2 -> MISSION 2 (gray area loop until the camera is covered, returns to the white corner)
//   While a mission is running every new command is ignored (no interrupts).
//   When the Zumo is done it sends 0x202 = FINISHED and the Pico re-arms the microphone.
//
// CAN (same protocol as the Pico 2 W main):
//   0x200 DLC 8  Pico -> Zumo  camera pose
//       [0] flags (bit0 detected, bit1 theta valid; both needed)
//       [1..2] x int16 mm  [3..4] y int16 mm  [5..6] theta int16 0.01 deg  [7] seq
//   0x201 DLC 1  Pico -> Zumo  mission command: 0x01 mission 1, 0x02 mission 2
//   0x202 DLC 1  Zumo -> Pico  status: 0x01 running, 0x00 finished
//
// TASK MAP (SINGLE_CORE_MODE = 0). One task owns each hardware resource:
//   Core 0 (I/O)      BusTask     prio 4  CAN (SPI0), buttons A/C (GP25/GP0), yellow LED (GP25), RGB LEDs
//                     ImuTask     prio 3  gyroscope (I2C0), 208 Hz
//                     HmiTask     prio 2  LED patterns, buzzer, agricultural operations, heartbeat
//                     LoggerTask  prio 1  the ONLY task that calls printf
//                     UsbCmdTask  prio 1  PC commands (PING, MISSION n, GOTO, STOP, ...)
//   Core 1 (control)  MissionTask prio 3  state machine + route follower + motors + floor IR
//
// Synchronization:
//   qPose      Queue len 1 (overwrite)  Bus -> Mission   latest fresh camera pose
//   poseMutex  Mutex                    Bus -> all        consistent pose snapshot (x,y,theta,time)
//   evCmd      Event Group              Bus/Hmi/Usb -> Mission  tone 1/2, goto, abort, recover
//   qCanTx     Queue                    Mission -> Bus    0x202 status frames
//   qAgro      Queue                    Mission -> Hmi    operation requests
//   semOpDone  Binary semaphore         Hmi -> Mission    "operation finished"
//   qLed       Queue len 1 (overwrite)  Hmi -> Bus        LED frame
//   qLog       Queue                    any -> Logger
//   statsMutex Mutex                    timing statistics
//
// Buttons: C = emergency stop (-> ERROR state). A = recovery from ERROR (put the robot in a barn).
//
// USB log per fresh pose (trajectory plot):
//   T,<ms>,<segment>,<state>,<x_mm>,<y_mm>,<theta_deg>,<left>,<right>
//   state: 0 straight, 1 pivot, 2 align, 3 done, 4 error, 5 initial alignment, 6 idle pose
// ============================================================

#include "app.h"

// ---------------- RTOS objects ----------------
QueueHandle_t      qPose, qLog, qCanTx, qAgro, qLed;
EventGroupHandle_t evCmd;
SemaphoreHandle_t  semOpDone, statsMutex, poseMutex;

// ---------------- Shared state ----------------
timing_t              g_stats;
volatile sys_state_t  g_state = ST_BOOT;
volatile int          g_barn  = START_BARN;
volatile uint32_t     g_log_dropped = 0;

// CAN diagnostic counters (written by BusTask, read by the heartbeat)
volatile uint32_t g_cnt_frames = 0, g_cnt_pose = 0, g_cnt_cmd = 0;
volatile uint32_t g_cnt_other = 0, g_last_other_id = 0;

// SPI0 registers of the MCP2515 configuration (restored after LED writes)
uint32_t g_can_spi_cpsr, g_can_spi_cr0;

volatile uint32_t g_trip_lost_ms = 0;
volatile bool     g_homing = false;
volatile bool     g_xmas = false;
volatile uint32_t g_xmas_t0 = 0;
volatile int      g_led_yellow = 0;

// Route requested over USB (GOTO x,y;x,y;...) -> built in MissionTask
int16_t       usb_x[USB_MAX_PTS], usb_y[USB_MAX_PTS];
volatile int  usb_n = 0;
volatile bool g_ir_stream = false;

// ---------------- Pose store ----------------
static pose_snap_t s_last, s_good;

void pose_publish(const pose_msg_t *p)
{
    uint32_t ms = now_ms();
    xSemaphoreTake(poseMutex, portMAX_DELAY);
    s_last.det = p->detected; s_last.x = p->x_mm; s_last.y = p->y_mm; s_last.th = p->theta_deg; s_last.ms = ms;
    if (p->detected) s_good = s_last;
    xSemaphoreGive(poseMutex);
}

void pose_last(pose_snap_t *o)
{
    xSemaphoreTake(poseMutex, portMAX_DELAY);
    *o = s_last;
    xSemaphoreGive(poseMutex);
}

void pose_last_good(pose_snap_t *o)
{
    xSemaphoreTake(poseMutex, portMAX_DELAY);
    *o = s_good;
    xSemaphoreGive(poseMutex);
}

// ============================================================
// FreeRTOS hooks
// ============================================================
uint32_t ulGetRunTimeCounterValue(void)
{
    return (uint32_t)time_us_64();
}

#if (configCHECK_FOR_STACK_OVERFLOW > 0)
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    motors_set_speeds(0, 0);
    printf("STACK OVERFLOW in task %s\n", pcTaskName);
    for (;;) { }
}
#endif

#if (configUSE_MALLOC_FAILED_HOOK == 1)
void vApplicationMallocFailedHook(void)
{
    motors_set_speeds(0, 0);
    printf("MALLOC FAILED (increase configTOTAL_HEAP_SIZE)\n");
    for (;;) { }
}
#endif

// ============================================================
// main
// ============================================================
static void prepare_routes(void)
{
    for (int i = 0; i < NUM_WAYPOINTS; i++) {
        mission1[i].x_mm      = (double)WAYPOINTS[i].x_mm;
        mission1[i].y_mm      = (double)WAYPOINTS[i].y_mm;
        mission1[i].theta_deg = (double)WAYPOINTS[i].theta_cdeg / 100.0;
        mission1_ops[i]       = OP_NONE;
    }

    for (unsigned k = 0; k < MISSION1_NUM_OPS; k++) {
        bool found = false;
        for (int i = 0; i < NUM_WAYPOINTS; i++) {
            if (strcmp(WAYPOINTS[i].name, MISSION1_OPS[k].wp_name) == 0) {
                mission1_ops[i] = (uint8_t)MISSION1_OPS[k].op;
                found = true;
                break;
            }
        }
        printf("Op %-8s at %-5s %s\n", op_name(MISSION1_OPS[k].op),
               MISSION1_OPS[k].wp_name, found ? "ok" : "NOT FOUND (ignored)");
    }

    fit_heading_model();
}


// One entry per task: name, function, stack (words), priority, core affinity.
typedef struct {
    const char    *name;
    TaskFunction_t fn;
    uint32_t       stack;
    UBaseType_t    prio;
    UBaseType_t    core;
} task_def_t;

static const task_def_t TASKS[] = {
    { "Bus",     BusTask,     STACK_BUS,     PRIO_BUS,     CORE_IO   },
    { "Imu",     ImuTask,     STACK_IMU,     PRIO_IMU,     CORE_IO   },
    { "Hmi",     HmiTask,     STACK_HMI,     PRIO_HMI,     CORE_IO   },
    { "Logger",  LoggerTask,  STACK_LOGGER,  PRIO_LOGGER,  CORE_IO   },
    { "Usb",     UsbCmdTask,  STACK_USB,     PRIO_USB,     CORE_IO   },
    { "Mission", MissionTask,  STACK_MISSION, PRIO_MISSION, CORE_CTRL },
};

int main(void)
{
    stdio_init_all();
    gpio_init(M2_STATUS_LED_PIN);
    gpio_set_dir(M2_STATUS_LED_PIN, GPIO_OUT);
    gpio_put(M2_STATUS_LED_PIN, 0);
    sleep_ms(3000);
    printf("\nZumo 2040 - barn missions V6 - FreeRTOS SMP (%s)\n",
           SINGLE_CORE_MODE ? "single-core baseline" : "2 cores");

    prepare_routes();

    motors_init();
    stop_motors();
    buzzer_init();
#if USE_RGB_LEDS
    rgb_leds_init();            // before the MCP2515 (both may use SPI0)
#endif

    printf("Initializing MCP2515...\n");
    mcp2515_init();
    mcp2515_set_bitrate_500kbps_8mhz();
    mcp2515_set_mode(MCP2515_MODE_NORMAL);
    g_can_spi_cpsr = spi0_hw->cpsr;     // MCP2515 SPI settings (if on SPI0)
    g_can_spi_cr0  = spi0_hw->cr0;

    qPose      = xQueueCreate(1, sizeof(pose_msg_t));
    qLog       = xQueueCreate(32, sizeof(log_msg_t));
    qCanTx     = xQueueCreate(4, sizeof(can_frame_t));
    qAgro      = xQueueCreate(8, sizeof(agro_req_t));
    qLed       = xQueueCreate(1, sizeof(led_frame_t));
    evCmd      = xEventGroupCreate();
    semOpDone  = xSemaphoreCreateBinary();
    statsMutex = xSemaphoreCreateMutex();
    poseMutex  = xSemaphoreCreateMutex();

    if (!qPose || !qLog || !qCanTx || !qAgro || !qLed ||
        !evCmd || !semOpDone || !statsMutex || !poseMutex) {
        printf("RTOS object creation failed\n");
        while (true) { tight_loop_contents(); }
    }

    for (unsigned i = 0; i < sizeof(TASKS) / sizeof(TASKS[0]); i++) {
        xTaskCreateAffinitySet(TASKS[i].fn, TASKS[i].name, TASKS[i].stack, NULL,
                               TASKS[i].prio, TASKS[i].core, NULL);
    }

    printf("Starting scheduler...\n");
    vTaskStartScheduler();

    while (true) { }
    return 0;
}
