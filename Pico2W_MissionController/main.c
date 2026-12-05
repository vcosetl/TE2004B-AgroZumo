
// ============================================================
// Pico 2 W: camera pose (UDP/Wi-Fi) -> USB serial
//           camera pose -> CAN 0x200
//           mission command -> CAN 0x201
//           mission status <- CAN 0x202
//           microphone -> mission selection
//
// CAN 0x200, DLC 8:
//   [0] flags: bit0 = detected, bit1 = theta valid
//   [1..2] x   int16, mm, big-endian
//   [3..4] y   int16, mm, big-endian
//   [5..6] theta int16, 0.01 deg, big-endian
//   [7] seq
//
// CAN 0x201, DLC 1:
//   [0] 0x01 = Mission 1
//       0x02 = Mission 2
//
// CAN 0x202, DLC 1:
//   [0] 0x01 = Mission running
//       0x00 = Mission finished
// ============================================================

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/err.h"

#include "camera_json.h"
#include "tone_detector.h"
#include "mission_control.h"
#include "mcp2515.h"

// ============================================================
// 1. Configuration
// ============================================================

static const char *WIFI_SSID = "embedded";
static const char *WIFI_PASSWORD = "12345678";

#define TELEMETRY_PORT       5000

#define CAN_ID_POSITION      0x200
#define CAN_DLC_POSITION     8

#define CAN_SEND_INTERVAL_MS 100

#ifndef ENABLE_CAN
#define ENABLE_CAN 1
#endif

#ifndef CAM_DEBUG_RAW
#define CAM_DEBUG_RAW 0
#endif

// ============================================================
// 2. Latest camera state
// ============================================================

typedef struct {
    bool detected;
    camera_pose_t pose;
    uint8_t seq;
} cam_state_t;

static cam_state_t g_cam = {
    .detected = false,
    .seq = 0
};

// ============================================================
// 3. UDP callback
// ============================================================

static void on_udp_packet(void *arg,
                          struct udp_pcb *pcb,
                          struct pbuf *p,
                          const ip_addr_t *addr,
                          u16_t port)
{
    (void)arg;
    (void)pcb;
    (void)addr;
    (void)port;

    if (p == NULL) {
        return;
    }

    char buffer[1024];

    u16_t total_len = p->tot_len;
    u16_t copy_len = total_len;

    if (copy_len >= sizeof(buffer)) {
        copy_len = sizeof(buffer) - 1;
    }

    u16_t copied = pbuf_copy_partial(p, buffer, copy_len, 0);
    buffer[copied] = '\0';

#if CAM_DEBUG_RAW
    printf("R,%s\n", buffer);
#endif

    if (copied == total_len) {
        camera_pose_t pose;
        camera_parse_result_t r = camera_parse_pose(buffer, &pose);

        g_cam.detected = (r == CAM_OK);

        if (g_cam.detected) {
            g_cam.pose = pose;
        }

        g_cam.seq++;
    }

    pbuf_free(p);
}

// ============================================================
// 4. CAN helpers
// ============================================================

static int16_t to_i16(double v)
{
    v += (v >= 0.0) ? 0.5 : -0.5;

    if (v > 32767.0)  v = 32767.0;
    if (v < -32768.0) v = -32768.0;

    return (int16_t)v;
}

static double wrap_deg_180(double a)
{
    while (a >= 180.0) a -= 360.0;
    while (a < -180.0) a += 360.0;

    return a;
}

// ------------------------------------------------------------
// MCP2515 loopback self-test
// ------------------------------------------------------------

static bool run_loopback_self_test(void)
{
    printf("Running MCP2515 loopback self-test...\n");

    mcp2515_set_mode(MCP2515_MODE_LOOPBACK);

    can_frame_t tx_frame = {
        .id = 0x123,
        .dlc = 4,
        .data = {0xDE, 0xAD, 0xBE, 0xEF}
    };

    if (!mcp2515_send_message(&tx_frame)) {
        printf("Loopback TX failed\n");
        return false;
    }

    sleep_ms(50);

    can_frame_t rx_frame;

    if (!mcp2515_read_message(&rx_frame)) {
        printf("Loopback RX failed: no message received\n");
        return false;
    }

    bool ok = (rx_frame.id == tx_frame.id) &&
              (rx_frame.dlc == tx_frame.dlc);

    for (int i = 0; i < tx_frame.dlc && ok; i++) {
        if (rx_frame.data[i] != tx_frame.data[i]) {
            ok = false;
        }
    }

    printf("Loopback result: %s\n", ok ? "PASS" : "FAIL");

    return ok;
}

// ------------------------------------------------------------
// Send camera position: CAN 0x200
// ------------------------------------------------------------

static void send_pose_over_can(void)
{
    uint16_t x = (uint16_t)to_i16(
        g_cam.pose.x_m * 1000.0
    );

    uint16_t y = (uint16_t)to_i16(
        g_cam.pose.y_m * 1000.0
    );

    uint16_t th = (uint16_t)to_i16(
        wrap_deg_180(g_cam.pose.angle_deg) * 100.0
    );

    uint8_t flags =
        (g_cam.detected ? 0x01 : 0x00) |
        ((g_cam.detected && g_cam.pose.has_angle) ? 0x02 : 0x00);

    can_frame_t frame = {
        .id = CAN_ID_POSITION,
        .dlc = CAN_DLC_POSITION,
        .data = {
            flags,
            (uint8_t)(x >> 8),
            (uint8_t)x,
            (uint8_t)(y >> 8),
            (uint8_t)y,
            (uint8_t)(th >> 8),
            (uint8_t)th,
            g_cam.seq
        }
    };

    if (!mcp2515_send_message(&frame)) {
        printf("CAN position TX failed\n");
    }
}

// ------------------------------------------------------------
// Receive mission status: CAN 0x202
// ------------------------------------------------------------

static void process_can_messages(void)
{
    can_frame_t rx_frame;

    while (mcp2515_message_available()) {

        if (!mcp2515_read_message(&rx_frame)) {
            break;
        }

        if (rx_frame.id == CAN_ID_MISSION_STATUS &&
            rx_frame.dlc == 1) {

            uint8_t status = rx_frame.data[0];

            mission_control_handle_can_status(status);

            if (status == MISSION_STATUS_RUNNING) {
                printf("Zumo: mission running\n");
            }
            else if (status == MISSION_STATUS_FINISHED) {
                tone_detector_rearm();
                printf("Zumo: mission finished. Microphone enabled.\n");
            }
            else {
                printf("Unknown mission status: 0x%02X\n", status);
            }
        }
    }
}


// ============================================================
// 5. Main
// ============================================================

int main(void)
{
    stdio_init_all();
    sleep_ms(3000);

    printf("\n--- Pico 2 W: Mission Controller ---\n");

    // --------------------------------------------------------
    // Wi-Fi initialization
    // --------------------------------------------------------

    if (cyw43_arch_init()) {
        printf("Wi-Fi init failed\n");
        return -1;
    }

    cyw43_arch_enable_sta_mode();

    printf("Connecting to Wi-Fi: %s...\n", WIFI_SSID);

    while (cyw43_arch_wifi_connect_timeout_ms(
               WIFI_SSID,
               WIFI_PASSWORD,
               CYW43_AUTH_WPA2_AES_PSK,
               30000) != 0) {

        printf("Wi-Fi connection failed; retrying...\n");
    }

    printf("Wi-Fi connected!\n");

    cyw43_wifi_pm(
        &cyw43_state,
        CYW43_NO_POWERSAVE_MODE
    );

    // --------------------------------------------------------
    // UDP initialization
    // --------------------------------------------------------

    struct udp_pcb *pcb = udp_new();

    if (pcb == NULL) {
        printf("Failed to create UDP PCB\n");
        cyw43_arch_deinit();
        return -1;
    }

    err_t udp_err = udp_bind(
        pcb,
        IP_ADDR_ANY,
        TELEMETRY_PORT
    );

    if (udp_err != ERR_OK) {
        printf("UDP bind failed: %d\n", (int)udp_err);

        udp_remove(pcb);
        cyw43_arch_deinit();

        return -1;
    }

    udp_recv(pcb, on_udp_packet, NULL);

    printf("UDP listener ready on port %u\n",
           (unsigned)TELEMETRY_PORT);

    // --------------------------------------------------------
    // MCP2515 initialization
    // --------------------------------------------------------

#if ENABLE_CAN

    printf("Initializing MCP2515...\n");

    mcp2515_init();
    mcp2515_set_bitrate_500kbps_8mhz();

    if (!run_loopback_self_test()) {
        printf("WARNING: CAN loopback test failed\n");
    }

    mcp2515_set_mode(MCP2515_MODE_NORMAL);

    printf("MCP2515 in NORMAL mode\n");

    // --------------------------------------------------------
    // Mission controller initialization
    // --------------------------------------------------------

    mission_control_init();

    // --------------------------------------------------------
    // Microphone / tone detector initialization
    // --------------------------------------------------------

    tone_detector_init();

    printf("Tone detector initialized\n");
    printf("Waiting for microphone calibration...\n");

    absolute_time_t next_send =
        make_timeout_time_ms(CAN_SEND_INTERVAL_MS);

    bool detector_ready_reported = false;

#endif

    uint8_t last_printed_seq = g_cam.seq;

    // ========================================================
    // Main loop
    // ========================================================

    while (true) {

        // Process Wi-Fi and UDP packets.
        cyw43_arch_poll();

#if ENABLE_CAN

        // ----------------------------------------------------
        // 1. Update microphone detector
        // ----------------------------------------------------

        tone_detector_update();

        // Consume the event every iteration.
        // Events detected during a mission are discarded.
        int tone_event = tone_detector_get_event();

        // Snapshot the mission state before processing CAN.
        // This prevents a tone detected during a mission from
        // being accepted in the same iteration that receives
        // the FINISHED message.
        bool was_busy = mission_control_is_busy();

        // ----------------------------------------------------
        // 2. Receive mission status from Zumo
        // ----------------------------------------------------

        process_can_messages();

        // ----------------------------------------------------
        // 3. Accept a tone only if the mission was idle
        // ----------------------------------------------------

        if (tone_event != 0) {
            printf("[MAIN] Tone detected: %d (%d Hz)\n",
           tone_event,
           tone_event == 1 ? 1000 : 1500);
           
           if (!was_busy && !mission_control_is_busy()) {
            
            if (mission_control_handle_tone(tone_event)) {
            printf("[MAIN] Mission command sent: %d\n", tone_event);
        }
    } else {
        printf("[MAIN] Tone ignored: mission busy\n");
    }
}

        // ----------------------------------------------------
        // 4. Report detector calibration completion once
        // ----------------------------------------------------

        if (!detector_ready_reported &&
            tone_detector_is_ready()) {

            detector_ready_reported = true;

            printf("Tone detector READY. Waiting for tones.\n");
        }

#endif

        // ----------------------------------------------------
        // 5. Process new camera packets
        // ----------------------------------------------------

        if (g_cam.seq != last_printed_seq) {

            last_printed_seq = g_cam.seq;

#if ENABLE_CAN

            // Forward every new camera packet immediately.
            send_pose_over_can();

            next_send =
                make_timeout_time_ms(CAN_SEND_INTERVAL_MS);

#endif

            if (g_cam.detected) {

                if (g_cam.pose.has_angle) {

                    printf("S,%u,%.5f,%.5f,%.3f\n",
                           (unsigned)g_cam.seq,
                           g_cam.pose.x_m,
                           g_cam.pose.y_m,
                           g_cam.pose.angle_deg);

                } else {

                    printf("S,%u,%.5f,%.5f,nan\n",
                           (unsigned)g_cam.seq,
                           g_cam.pose.x_m,
                           g_cam.pose.y_m);
                }

            } else {

                printf("L,%u\n", (unsigned)g_cam.seq);
            }
        }

#if ENABLE_CAN

        // ----------------------------------------------------
        // 6. CAN keep-alive
        // ----------------------------------------------------

        if (absolute_time_diff_us(
                get_absolute_time(),
                next_send) <= 0) {

            send_pose_over_can();

            next_send =
                make_timeout_time_ms(CAN_SEND_INTERVAL_MS);
        }

#endif

        sleep_ms(1);
    }

    return 0;
}
