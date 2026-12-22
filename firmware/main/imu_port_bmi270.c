/* imu_port_bmi270.c — Bosch BMI270 6-axis IMU (I2C 0x69, alt 0x68) for M5Stack TriviaPOD.
 * Uploads Bosch's 8 KB config file on init/wake, runs accel+gyro at 50 Hz (+-2g / +-500 dps),
 * fuses them with a complementary filter for smooth continuous rotation, and keeps the 250 ms
 * slow cadence for motion/handling/carried detection and discrete quarter turns. */
#include "imu_port.h"
#include "bmi270_config.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>

#define BMI270_ADDR        0x69
#define BMI270_ADDR_ALT    0x68
#define REG_CHIP_ID        0x00   /* reads 0x24 */
#define REG_ACC_X_L        0x0C   /* 6 bytes accel + 6 bytes gyro: AX/AY/AZ/GX/GY/GZ LE */
#define REG_GYR_X_L        0x12   /* 6 bytes: GX/GY/GZ little-endian */
#define REG_INT_STATUS     0x21   /* bits [3:0] == 0x01 when config init ok */
#define REG_ACC_CONF       0x40   /* 0xA7 = 50 Hz, normal avg4, perf */
#define REG_ACC_RANGE      0x41   /* 0x00 = +-2g (16384 LSB/g) */
#define REG_GYR_CONF       0x42   /* 0xA7 = 50 Hz, normal, perf */
#define REG_GYR_RANGE      0x43   /* 0x02 = +-500 dps */
#define REG_INIT_CTRL      0x59
#define REG_INIT_ADDR_0    0x5B
#define REG_INIT_DATA      0x5E
#define REG_PWR_CONF       0x7C
#define REG_PWR_CTRL       0x7D
#define REG_CMD            0x7E
#define CMD_SOFT_RESET     0xB6
#define CHIP_ID_VAL        0x24
#define INIT_CHUNK         256

#define GYR_RAD_PER_LSB    ((500.0f / 32768.0f) * (3.14159265f / 180.0f))
#define FAST_POLL_US       20000
#define SLOW_POLL_US       250000
#define FLAT_ENTER         3600.0f
#define FLAT_EXIT          4400.0f
#define MOTION_THRESH      220    /* ~0.013 g at +-2g (matches QMI8658) */
#define IMU_MOTION_HOLD_US 1000000
#define CARRY_THRESH       (2 * MOTION_THRESH)
#define CARRY_POLLS        2
#define FLIP_THRESH        3500
#define FLIP_HOLD_POLLS    3
#define SIDE_MARGIN_X10    13

static const char *TAG = "imu";
static i2c_master_dev_handle_t s_dev;
static bool s_auto_rotate = true;  /* Calibrated on hardware 2026-12-22: upright g=[-14388, 167, 6788], flat g=[1462, -3018, 16153] */
static int s_up_axis = 0;          /* X axis */
static int s_up_sign = -1;         /* -X is up */
static int s_q;
static bool s_sides;
static int s_side_sign = 1;
static int s_streak, s_want;
static int64_t s_next_fast_us, s_prev_fast_us, s_next_slow_us;
static float s_angle;
static bool s_angle_init;
static float s_gz_bias;
static int16_t s_prev[3]; static bool s_have_prev;
static int64_t s_moved_us; static int s_motion; static int16_t s_last[3];
static int64_t s_handled_us; static bool s_prev_moved;
static int64_t s_carried_us; static int s_carry_run;

static float wrap_pi(float a) {
    const float pi = 3.14159265f, two_pi = 6.28318531f;
    while (a > pi) a -= two_pi;
    while (a <= -pi) a += two_pi;
    return a;
}

static bool wr8(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, 2, 100) == ESP_OK;
}
static bool wr_buf(uint8_t reg, const uint8_t *data, size_t n) {
    uint8_t buf[1 + INIT_CHUNK];
    if (n > INIT_CHUNK) return false;
    buf[0] = reg;
    memcpy(buf + 1, data, n);
    return i2c_master_transmit(s_dev, buf, 1 + n, 250) == ESP_OK;
}
static bool rdn(uint8_t reg, uint8_t *val, size_t n) {
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, n, 100) == ESP_OK;
}

static bool bmi270_upload_config(void) {
    if (!wr8(REG_INIT_CTRL, 0x00)) return false;
    const size_t total = sizeof(bmi270_config_file);
    for (size_t off = 0; off < total; off += INIT_CHUNK) {
        size_t len = total - off;
        if (len > INIT_CHUNK) len = INIT_CHUNK;
        uint8_t addr[2] = { (uint8_t)((off >> 1) & 0x0F), (uint8_t)(off >> 5) };
        if (!wr_buf(REG_INIT_ADDR_0, addr, sizeof addr)) return false;
        if (!wr_buf(REG_INIT_DATA, bmi270_config_file + off, len)) return false;
    }
    if (!wr8(REG_INIT_CTRL, 0x01)) return false;
    for (int i = 0; i < 30; i++) {
        vTaskDelay(pdMS_TO_TICKS(5));
        uint8_t st = 0;
        if (rdn(REG_INT_STATUS, &st, 1) && (st & 0x0F) == 0x01) return true;
    }
    return false;
}

static bool bmi270_configure_once(void) {
    if (!wr8(REG_CMD, CMD_SOFT_RESET)) return false;
    vTaskDelay(pdMS_TO_TICKS(5));
    /* Wait briefly for the chip to accept writes after soft reset. */
    for (int i = 0; i < 10; i++) {
        uint8_t pc = 0;
        if (rdn(REG_PWR_CONF, &pc, 1)) break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (!wr8(REG_PWR_CONF, 0x00)) return false; /* disable adv_power_save during init */
    vTaskDelay(pdMS_TO_TICKS(1));
    if (!bmi270_upload_config()) {
        ESP_LOGW(TAG, "BMI270 config upload failed");
        return false;
    }
    if (!wr8(REG_ACC_CONF, 0xA7) || !wr8(REG_ACC_RANGE, 0x00) ||
        !wr8(REG_GYR_CONF, 0xA7) || !wr8(REG_GYR_RANGE, 0x02) ||
        !wr8(REG_PWR_CTRL, 0x06)) {
        ESP_LOGW(TAG, "BMI270 accel/gyro config failed");
        return false;
    }
    return true;
}

static bool bmi270_configure(void) {
    if (bmi270_configure_once()) return true;
    vTaskDelay(pdMS_TO_TICKS(50));
    return bmi270_configure_once();
}

bool imu_port_init(i2c_master_bus_handle_t bus) {
    if (!bus) return false;
    uint8_t addr = BMI270_ADDR;
    if (i2c_master_probe(bus, addr, 50) != ESP_OK) {
        addr = BMI270_ADDR_ALT;
        if (i2c_master_probe(bus, addr, 50) != ESP_OK) {
            ESP_LOGW(TAG, "no BMI270 at 0x69/0x68");
            return false;
        }
    }
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000
    };
    if (i2c_master_bus_add_device(bus, &cfg, &s_dev) != ESP_OK) { s_dev = NULL; return false; }
    uint8_t id = 0;
    if (!rdn(REG_CHIP_ID, &id, 1) || id != CHIP_ID_VAL) {
        ESP_LOGW(TAG, "BMI270 chip id 0x%02x (want 0x24)", id);
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
        return false;
    }
    if (!bmi270_configure()) {
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
        return false;
    }
    s_have_prev = false;
    s_prev_moved = false;
    s_carry_run = 0;
    s_next_fast_us = 0;
    s_prev_fast_us = 0;
    s_next_slow_us = 0;
    s_angle_init = false;
    ESP_LOGI(TAG, "BMI270 up at 0x%02x (accel+gyro 50 Hz +-2g/+-500dps, auto-rotate %s)", addr, s_auto_rotate ? "on" : "off");
    return true;
}

void imu_port_poll(int64_t now_us) {
    if (!s_dev || now_us < s_next_fast_us) return;
    s_next_fast_us = now_us + FAST_POLL_US;
    uint8_t raw[12];
    if (!rdn(REG_ACC_X_L, raw, 12)) return;
    int16_t a[3] = {
        (int16_t)(raw[0] | (raw[1] << 8)),
        (int16_t)(raw[2] | (raw[3] << 8)),
        (int16_t)(raw[4] | (raw[5] << 8))
    };
    int16_t g[3] = {
        (int16_t)(raw[6] | (raw[7] << 8)),
        (int16_t)(raw[8] | (raw[9] << 8)),
        (int16_t)(raw[10] | (raw[11] << 8))
    };
    for (int i = 0; i < 3; i++) s_last[i] = a[i];

    float dt_s = (s_prev_fast_us > 0) ? (float)(now_us - s_prev_fast_us) * 1e-6f : 0.0f;
    if (dt_s < 0.0f) dt_s = 0.0f;
    if (dt_s > 0.25f) dt_s = 0.25f;
    s_prev_fast_us = now_us;

    if (s_auto_rotate) {
        const float gv = (float)(a[s_up_axis] * s_up_sign);
        const float go = (float)(a[s_up_axis == 0 ? 1 : 0] * s_side_sign);
        const float inplane = sqrtf(gv * gv + go * go);
        const int gz_sign = (s_up_axis == 0 ? -s_up_sign : s_up_sign) * s_side_sign;
        const float gz_rad = (float)g[2] * GYR_RAD_PER_LSB * (float)gz_sign;
        if (s_have_prev && s_motion < MOTION_THRESH && fabsf(gz_rad - s_gz_bias) < 0.08f) {
            s_gz_bias += 0.02f * (gz_rad - s_gz_bias);
        }
        float gz_corr = gz_rad - s_gz_bias;
        if (fabsf(gz_corr) < 0.02f) gz_corr = 0.0f;
        if (!s_angle_init) {
            if (inplane >= FLAT_EXIT) {
                s_angle = atan2f(go, gv);
                s_angle_init = true;
            }
        } else if (inplane >= FLAT_ENTER) {
            s_angle = wrap_pi(s_angle + gz_corr * dt_s);
            const float acc_rad = atan2f(go, gv);
            const float err = wrap_pi(acc_rad - s_angle);
            const float tau = inplane > 8000.0f ? 0.14f : 0.30f;
            const float alpha = dt_s > 0.0f ? (1.0f - expf(-dt_s / tau)) : 0.2f;
            s_angle = wrap_pi(s_angle + err * alpha);
        }
    }

    if (now_us < s_next_slow_us) return;
    s_next_slow_us = now_us + SLOW_POLL_US;

    static int logged;
    if (logged < 3) { logged++; ESP_LOGI(TAG, "BMI270 g=[%d %d %d] gyr=[%d %d %d] quarter=%d ang=%.1f", a[0], a[1], a[2], g[0], g[1], g[2], s_q, s_angle * (180.0f / 3.14159265f)); }
    if (s_have_prev) {
        int m = 0;
        for (int i = 0; i < 3; i++) {
            int d = a[i] - s_prev[i];
            m += d < 0 ? -d : d;
        }
        s_motion = m;
        bool moved = m > MOTION_THRESH;
        if (moved) s_moved_us = now_us;
        if (moved && s_prev_moved) s_handled_us = now_us;
        s_prev_moved = moved;
        s_carry_run = m > CARRY_THRESH ? s_carry_run + 1 : 0;
        if (s_carry_run >= CARRY_POLLS) s_carried_us = now_us;
    }
    for (int i = 0; i < 3; i++) s_prev[i] = a[i];
    s_have_prev = true;
    if (!s_auto_rotate) return;
    int v = a[s_up_axis] * s_up_sign;
    int other = a[s_up_axis == 0 ? 1 : 0];
    int av = v > 0 ? v : -v, ao = other > 0 ? other : -other;
    int want = -1;
    if (av > ao) {
        if (av > FLIP_THRESH && (!s_sides || av * 10 > ao * SIDE_MARGIN_X10)) want = v > 0 ? 0 : 2;
    } else if (s_sides && ao > FLIP_THRESH && ao * 10 > av * SIDE_MARGIN_X10) {
        want = other * s_side_sign > 0 ? 1 : 3;
    }
    if (want < 0 || want == s_q) { s_streak = 0; return; }
    s_streak = want == s_want ? s_streak + 1 : 1;
    s_want = want;
    if (s_streak >= FLIP_HOLD_POLLS) {
        s_q = want;
        s_streak = 0;
        static const char *const QN[4] = { "upright", "on its side (left edge down)", "inverted", "on its side (right edge down)" };
        ESP_LOGI(TAG, "orientation: %s", QN[s_q]);
    }
}

bool imu_port_inverted(void) { return s_q == 2; }
int  imu_port_quarter(void) { return s_q; }
float imu_port_angle_rad(void) { return s_angle; }
void imu_port_sides(bool on) {
    s_sides = on;
    s_side_sign = (s_up_axis == 1 ? 1 : -1) * s_up_sign;
    if (!on && (s_q & 1)) s_q = 0;
}
void imu_port_side_sign_flip(void) { s_side_sign = -s_side_sign; ESP_LOGI(TAG, "side sign now %+d", s_side_sign); }
void imu_port_seed_inverted(bool inv) {
    s_q = s_auto_rotate && inv ? 2 : 0;
    s_streak = 0;
    s_angle = wrap_pi((float)s_q * 1.5707963268f);
    s_angle_init = false;
}
void imu_port_seed_quarter(int q) {
    s_q = s_auto_rotate ? (s_sides ? (q & 3) : (q & 2)) : 0;
    s_streak = 0;
    s_angle = wrap_pi((float)s_q * 1.5707963268f);
    s_angle_init = false;
}
void imu_port_last(int16_t out[3], int *motion) { for (int i = 0; i < 3; i++) out[i] = s_last[i]; if (motion) *motion = s_motion; }
bool imu_port_handled(void) { return s_handled_us && esp_timer_get_time() - s_handled_us < IMU_MOTION_HOLD_US; }
bool imu_port_carried(void) { return s_carried_us && esp_timer_get_time() - s_carried_us < IMU_MOTION_HOLD_US; }
bool imu_port_moving(void) { return s_moved_us && esp_timer_get_time() - s_moved_us < IMU_MOTION_HOLD_US; }
int  imu_port_motion(void) { return s_motion; }

void imu_port_sleep(void) {
    if (!s_dev) return;
    (void)wr8(REG_PWR_CTRL, 0x00);
    (void)wr8(REG_PWR_CONF, 0x03);
}
void imu_port_power_down(void) {
    if (!s_dev) return;
    (void)wr8(REG_PWR_CTRL, 0x00);
    (void)wr8(REG_PWR_CONF, 0x01);
}
void imu_port_wake(void) {
    if (!s_dev) return;
    s_have_prev = false;
    s_prev_moved = false;
    s_carry_run = 0;
    s_prev_fast_us = 0;
    s_next_fast_us = 0;
    s_next_slow_us = 0;
    s_angle_init = false;
    if (!bmi270_configure()) ESP_LOGW(TAG, "BMI270 wake reconfig failed");
}
