// ============================================================
// imu.c - Gyroscope (LSM6DSO, I2C0: SDA GP4 / SCL GP5). ImuTask is the only owner of I2C0.
// ============================================================
#include "app.h"

// ============================================================
// Gyroscope (LSM6DSO, I2C0: SDA GP4 / SCL GP5) - the Pololu C library has no
// IMU driver, so this is a minimal one: only the Z (yaw) rate at ~200 Hz.
// ImuTask keeps a 6 s ring of (time, rate); gyro_integrate() / gyro_mean()
// read it from the MissionTask.
// ============================================================
#define IMU_ADDR        0x6B
#define IMU_SDA_PIN     4
#define IMU_SCL_PIN     5
#define IMU_DPS_PER_LSB (17.5f / 1000.0f)     // +-500 dps full scale
#define GYRO_RING       1200

// The ring is written by ImuTask (core 0) and read by MissionTask (core 1): volatile so the compiler
// cannot reorder the sample stores after the head update.
static volatile float    gyro_dps[GYRO_RING];
static volatile uint32_t gyro_t[GYRO_RING];
static volatile uint32_t gyro_head = 0;
volatile bool            g_imu_ok = false;
volatile float           g_gyro_now = 0.0f;
volatile bool            g_gyro_stream = false;
volatile int             g_gyro_sign_auto = 0;     // 0 = not learned yet
volatile double          g_gyro_scale = 1.0;       // camera deg per gyro deg (set by the mission 2 calibration spin)

static bool imu_write(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c_write_timeout_us(i2c0, IMU_ADDR, b, 2, false, 5000) == 2;
}

static bool imu_read(uint8_t reg, uint8_t *dst, size_t n)
{
    if (i2c_write_timeout_us(i2c0, IMU_ADDR, &reg, 1, true, 5000) != 1) return false;
    return i2c_read_timeout_us(i2c0, IMU_ADDR, dst, n, false, 5000) == (int)n;
}

// Integral of (rate - bias) between from_ms and to_ms, in degrees (raw sense of the chip)
double gyro_integrate(uint32_t from_ms, uint32_t to_ms, double bias)
{
    uint32_t head = gyro_head;
    uint32_t n = (head < GYRO_RING) ? head : GYRO_RING;
    double sum = 0.0;
    for (uint32_t k = 1; k + 1 < n; k++) {
        uint32_t i  = (head - k) % GYRO_RING;
        uint32_t ip = (head - k - 1) % GYRO_RING;
        uint32_t t  = gyro_t[i];
        if (t > to_ms) continue;
        if (t <= from_ms) break;
        uint32_t dt = t - gyro_t[ip];
        if (dt == 0 || dt > 40) dt = 5;
        sum += ((double)gyro_dps[i] - bias) * (double)dt / 1000.0;
    }
    return sum * g_gyro_scale;
}

// Mean rate (dps) of the samples between from_ms and to_ms; returns the count
int gyro_mean(uint32_t from_ms, uint32_t to_ms, double *mean)
{
    uint32_t head = gyro_head;
    uint32_t n = (head < GYRO_RING) ? head : GYRO_RING;
    double sum = 0.0; int cnt = 0;
    for (uint32_t k = 1; k <= n; k++) {
        uint32_t i = (head - k) % GYRO_RING;
        uint32_t t = gyro_t[i];
        if (t > to_ms) continue;
        if (t < from_ms) break;
        sum += gyro_dps[i]; cnt++;
    }
    *mean = cnt ? sum / cnt : 0.0;
    return cnt;
}

int gyro_sign(void)
{
    return g_gyro_sign_auto ? g_gyro_sign_auto : (M2_GYRO_SIGN);
}

void ImuTask(void *pvParameters)
{
    (void)pvParameters;
    i2c_init(i2c0, 400000);
    gpio_set_function(IMU_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(IMU_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(IMU_SDA_PIN);
    gpio_pull_up(IMU_SCL_PIN);
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t who = 0;
    if (!imu_read(0x0F, &who, 1) || who != 0x6C) {
        log_text("IMU: LSM6DSO not found (WHO_AM_I=0x%02X)", who);
        vTaskDelete(NULL);
        return;
    }
    // CTRL3_C: BDU + auto-increment; CTRL2_G: 208 Hz, +-500 dps
    bool ok = imu_write(0x12, 0x44) && imu_write(0x11, 0x54);
    if (!ok) { log_text("IMU: configuration failed"); vTaskDelete(NULL); return; }
    g_imu_ok = true;
    log_text("IMU: LSM6DSO ok (gyro 208 Hz, +-500 dps)");

    TickType_t last_wake = xTaskGetTickCount();
    uint32_t   last_print = 0, prev_t = now_ms();
    double     yaw_cum = 0.0;
    // sign learning: camera theta vs integrated gyro
    uint32_t   pose_prev_ms = 0;
    double     th_prev = 0.0, sxy = 0.0, sxx = 0.0, syy = 0.0;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
        uint8_t b[2];
        if (!imu_read(0x26, b, 2)) continue;                 // OUTZ_L_G, OUTZ_H_G
        float dps = (float)((int16_t)(((uint16_t)b[1] << 8) | b[0])) * IMU_DPS_PER_LSB;
        uint32_t now = now_ms();
        uint32_t i = gyro_head % GYRO_RING;
        gyro_dps[i] = dps; gyro_t[i] = now;
        gyro_head = gyro_head + 1;
        g_gyro_now = dps;
        yaw_cum += (double)dps * (double)(now - prev_t) / 1000.0;
        prev_t = now;

        if (g_gyro_stream && (now - last_print) >= 100) {
            last_print = now;
            log_text("G,%lu,%.2f,%.1f", (unsigned long)now, (double)dps, yaw_cum);
        }

        // Learn the sign (relation gyro rate <-> camera theta) while the route runs
        pose_snap_t ps;
        pose_last(&ps);
        if (ps.det && ps.ms != pose_prev_ms) {
            uint32_t pm = ps.ms; double th = ps.th;
            if (pose_prev_ms != 0 && (pm - pose_prev_ms) < 300) {
                double dth = wrap180(th - th_prev);
                double dy  = gyro_integrate(pose_prev_ms - M2_CAM_LAG_MS, pm - M2_CAM_LAG_MS, 0.0);
                if (fabs(dth) > 2.0 || fabs(dy) > 2.0) {
                    sxy += dth * dy; sxx += dy * dy; syy += dth * dth;
                    if (sxx > 600.0 && syy > 600.0) {
                        double corr = sxy / sqrt(sxx * syy);
                        if (fabs(corr) > 0.6) {
                            int sg = (corr > 0.0) ? 1 : -1;
                            if (sg != g_gyro_sign_auto) {
                                g_gyro_sign_auto = sg;
                                log_text("IMU: gyro sign learned = %+d (corr %.2f)", sg, corr);
                            }
                        }
                    }
                }
            }
            pose_prev_ms = pm; th_prev = th;
        }
    }
}
