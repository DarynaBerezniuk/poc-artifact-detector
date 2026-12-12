#include "motion.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "config.h"
#include "i2c_bus.h"
#include "mpu6050.h"
#include "hmc5883l.h"
#include "madgwick.h"
#include "mag_kf.h"
#include "gyro_bias.h"
#include "pdr.h"

#define TAG "MOTION"
#define NVS_NS          "bear"
#define NVS_KEY_MAGCAL  "magcal3"
#define NVS_KEY_GBIAS   "gyrobias"
#define MAG_MIN_HALF_G  0.10f
#define MAG_FRESH_MS    100

typedef struct {
    float off[3];
    float scl[3];
    float ref;
    uint32_t axes;      /* axis config the calibration was made with, see axes_sig() */
} mag_cal_t;

static const int imu_idx[3] = IMU_AXIS_IDX;
static const int imu_sgn[3] = IMU_AXIS_SIGN;
static const int mag_idx[3] = MAG_AXIS_IDX;
static const int mag_sgn[3] = MAG_AXIS_SIGN;

static madgwick_t filt;
static mag_kf_t mkf;
static stepdet_t sdet;
static pdr_t pdr;
static mag_cal_t mcal = {{0, 0, 0}, {1, 1, 1}, 0.0f, 0};
static bool mcal_valid = false;
static float gyro_bias[3];
static gyro_bias_t gb;
static float acc_scale = 1.0f;
static float mag_last[3];
static float dbg_acc[3], dbg_gyr[3], dbg_mag_raw[3];
static float dbg_acc_sensor[3];   /* accelerometer before IMU_AXIS_* remapping */
static uint32_t mag_last_ms = 0;
static uint32_t mag_rejects = 0;
static float dip_avg = 0.0f;
static float dip_ref = MAG_DIP_NOMINAL_DEG;
static int dip_n = 0;
static bool dip_warned = false;
static portMUX_TYPE pose_lock = portMUX_INITIALIZER_UNLOCKED;
static pose_t pose;

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* A calibration made with different IMU_AXIS_* / MAG_AXIS_* settings is useless. */
static uint32_t axes_sig(void) {
    uint32_t sig = 0xA5u;
    for (int i = 0; i < 3; i++) sig = sig * 13u + (uint32_t)(imu_idx[i] * 2 + (imu_sgn[i] > 0));
    for (int i = 0; i < 3; i++) sig = sig * 13u + (uint32_t)(mag_idx[i] * 2 + (mag_sgn[i] > 0));
    return sig;
}

static void remap(const float in[3], const int idx[3], const int sgn[3], float out[3]) {
    for (int i = 0; i < 3; i++) out[i] = in[idx[i]] * sgn[i];
}

static bool read_imu(float acc[3], float gyr[3]) {
    float a[3], g[3];
    if (mpu6050_read(a, g) != ESP_OK) return false;
    for (int i = 0; i < 3; i++) dbg_acc_sensor[i] = a[i];
    remap(a, imu_idx, imu_sgn, acc);
    for (int i = 0; i < 3; i++) acc[i] *= acc_scale;
    remap(g, imu_idx, imu_sgn, gyr);
    return true;
}

static bool read_mag_raw(float m[3]) {
    float r[3];
    bool fresh = false;
    if (hmc5883l_read(r, &fresh) != ESP_OK || !fresh) return false;
    remap(r, mag_idx, mag_sgn, m);
    return true;
}

static bool cal_load(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    size_t len = sizeof(mcal);
    mag_cal_t tmp;
    esp_err_t e = nvs_get_blob(h, NVS_KEY_MAGCAL, &tmp, &len);
    nvs_close(h);
    if (e != ESP_OK || len != sizeof(tmp) || tmp.ref < MAG_MIN_HALF_G) return false;
    if (tmp.axes != axes_sig()) {
        ESP_LOGW(TAG, "saved mag calibration was made with other axis settings, calibrating again");
        return false;
    }
    mcal = tmp;
    return true;
}

static void cal_save(void) {
    mcal.axes = axes_sig();
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, NVS_KEY_MAGCAL, &mcal, sizeof(mcal));
    nvs_commit(h);
    nvs_close(h);
}

static bool gbias_load(float b[3]) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    float tmp[3];
    size_t len = sizeof(tmp);
    esp_err_t e = nvs_get_blob(h, NVS_KEY_GBIAS, tmp, &len);
    nvs_close(h);
    if (e != ESP_OK || len != sizeof(tmp)) return false;
    for (int i = 0; i < 3; i++) {
        if (!(fabsf(tmp[i]) < GB_MAX_BIAS_RADS)) return false;
        b[i] = tmp[i];
    }
    return true;
}

static void gbias_save(const float b[3]) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, NVS_KEY_GBIAS, b, 3 * sizeof(float));
    nvs_commit(h);
    nvs_close(h);
}

static bool mag_calibrate(progress_cb_t cb) {
    float mn[3] = {1e9f, 1e9f, 1e9f}, mx[3] = {-1e9f, -1e9f, -1e9f};
    float zsum = 0.0f;
    uint32_t zn = 0;
    uint32_t t0 = now_ms();
    while (now_ms() - t0 < MAG_CAL_MS) {
        float m[3];
        if (read_mag_raw(m)) {
            zsum += m[2];
            zn++;
            for (int i = 0; i < 3; i++) {
                if (m[i] < mn[i]) mn[i] = m[i];
                if (m[i] > mx[i]) mx[i] = m[i];
            }
        }
        if (cb) cb("ROTATE", "ALL WAYS", (float)(now_ms() - t0) / MAG_CAL_MS);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    float half[3], avg = 0.0f;
    for (int i = 0; i < 3; i++) half[i] = 0.5f * (mx[i] - mn[i]);
    if (half[0] < MAG_MIN_HALF_G || half[1] < MAG_MIN_HALF_G || zn == 0) return false;

    float avg_xy = 0.5f * (half[0] + half[1]);
    if (half[2] < 0.8f * avg_xy) {
        float zmean = zsum / (float)zn;
        for (int i = 0; i < 2; i++) {
            mcal.off[i] = 0.5f * (mx[i] + mn[i]);
            mcal.scl[i] = avg_xy / half[i];
        }
        mcal.off[2] = 0.0f;
        mcal.scl[2] = 1.0f;
        mcal.ref = sqrtf(avg_xy * avg_xy + zmean * zmean);
        ESP_LOGW(TAG, "flat-only rotation: Z not calibrated (tumble the unit for a full calibration)");
        return true;
    }
    if (half[2] < MAG_MIN_HALF_G) return false;
    for (int i = 0; i < 3; i++) avg += half[i];
    avg /= 3.0f;
    for (int i = 0; i < 3; i++) {
        mcal.off[i] = 0.5f * (mx[i] + mn[i]);
        mcal.scl[i] = avg / half[i];
    }
    mcal.ref = avg;
    return true;
}

static void mag_apply(const float raw[3], float out[3]) {
    for (int i = 0; i < 3; i++) out[i] = (raw[i] - mcal.off[i]) * mcal.scl[i];
}

static void publish(void) {
    pose_t p;
    p.x = pdr.x;
    p.y = pdr.y;
    p.path = pdr.path;
    p.steps = pdr.steps;
    float h = madgwick_heading_rad(&filt) + (SCREEN_UP_OFFSET_DEG + SCREEN_ROT_OFFSET_DEG) * (float)M_PI / 180.0f;
    h = fmodf(h, 2.0f * (float)M_PI);
    if (h < 0.0f) h += 2.0f * (float)M_PI;
    p.psi = h;
    madgwick_tilt_rad(&filt, &p.roll, &p.pitch);
    p.t_ms = now_ms();
    p.mag_ok = false;
    portENTER_CRITICAL(&pose_lock);
    p.mag_ok = pose.mag_ok;
    pose = p;
    portEXIT_CRITICAL(&pose_lock);
}

static void imu_step(float dt, bool count_steps) {
    float acc[3], gyr[3];
    if (!read_imu(acc, gyr)) return;
    float an = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    gyro_bias_update(&gb, gyr, an, dt);
    for (int i = 0; i < 3; i++) gyr[i] -= gb.b[i];
    for (int i = 0; i < 3; i++) {
        dbg_acc[i] = acc[i];
        dbg_gyr[i] = gyr[i];
    }

    mag_kf_predict(&mkf, gyr, dt);
    float raw[3];
    if (read_mag_raw(raw)) {
        for (int i = 0; i < 3; i++) dbg_mag_raw[i] = raw[i];
        float cal[3];
        mag_apply(raw, cal);
        if (mag_kf_update(&mkf, cal)) mag_last_ms = now_ms();
        else mag_rejects++;
    }
    if (mkf.inited) {
        for (int i = 0; i < 3; i++) mag_last[i] = mkf.m[i];
    }

    bool acc_ok = an > ACC_VALID_MIN_G && an < ACC_VALID_MAX_G;

    bool mag_ok = false;
    if (mcal_valid && (now_ms() - mag_last_ms) < MAG_FRESH_MS) {
        float mn = sqrtf(mag_last[0] * mag_last[0] + mag_last[1] * mag_last[1] + mag_last[2] * mag_last[2]);
        mag_ok = fabsf(mn - mcal.ref) < MAG_DISTURB_FRAC * mcal.ref;
        if (mag_ok && MAG_DIP_GATE_DEG > 0.0f && acc_ok && mn > 1e-6f) {
            float c = -(mag_last[0] * acc[0] + mag_last[1] * acc[1] + mag_last[2] * acc[2]) / (mn * an);
            if (c > 1.0f) c = 1.0f;
            if (c < -1.0f) c = -1.0f;
            float dip = asinf(c) * 180.0f / (float)M_PI;
            mag_ok = fabsf(dip - dip_ref) < MAG_DIP_GATE_DEG;
            if (mag_ok) dip_ref += (dt / MAG_DIP_TAU_S) * (dip - dip_ref);
        }
    }

    float zero[3] = {0, 0, 0};
    madgwick_update(&filt, gyr, acc_ok ? acc : zero, mag_last, mag_ok && acc_ok, dt);

    portENTER_CRITICAL(&pose_lock);
    pose.mag_ok = mag_ok;
    portEXIT_CRITICAL(&pose_lock);

    if (count_steps && stepdet_update(&sdet, an, now_ms())) {
        pdr_step(&pdr, madgwick_heading_rad(&filt) + (SCREEN_UP_OFFSET_DEG + SCREEN_ROT_OFFSET_DEG) * (float)M_PI / 180.0f);
    }
}

esp_err_t motion_init(void) {
    esp_err_t e = mpu6050_init();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "MPU-6050 not responding at 0x68");
        i2c_bus_scan();
        return e;
    }
    e = hmc5883l_init();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "HMC5883L not responding at 0x1E");
        i2c_bus_scan();
        return e;
    }
    mag_kf_init(&mkf, MAG_KF_Q, MAG_KF_R, MAG_KF_GATE, MAG_KF_MAX_REJECTS);
    stepdet_init(&sdet, IMU_RATE_HZ, STEP_THRESHOLD_G, STEP_MIN_GAP_MS);
    pdr_init(&pdr, STEP_LENGTH_M);
    memset(&pose, 0, sizeof(pose));
    return ESP_OK;
}

void motion_calibrate(progress_cb_t cb) {
    memset(gyro_bias, 0, sizeof(gyro_bias));
    float sum[3], sumsq[3];
    int n = 0;
    float acc_z = 0.0f;
    float acc_norm = 0.0f;
    float best_sd = 1e9f, best_bias[3] = {0, 0, 0}, best_acc_z = 0.0f, best_acc_norm = 0.0f;
    acc_scale = 1.0f;
    for (int attempt = 0; attempt < GYRO_CAL_TRIES; attempt++) {
        memset(sum, 0, sizeof(sum));
        memset(sumsq, 0, sizeof(sumsq));
        n = 0;
        acc_z = 0.0f;
        acc_norm = 0.0f;
        uint32_t t0 = now_ms();
        while (now_ms() - t0 < GYRO_CAL_MS) {
            float a[3], g[3];
            if (read_imu(a, g)) {
                for (int i = 0; i < 3; i++) {
                    sum[i] += g[i];
                    sumsq[i] += g[i] * g[i];
                }
                acc_z += a[2];
                acc_norm += sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
                n++;
            }
            if (cb) cb("HOLD STILL", "GYRO", (float)(now_ms() - t0) / GYRO_CAL_MS);
            vTaskDelay(pdMS_TO_TICKS(1000 / IMU_RATE_HZ));
        }
        float worst = 0.0f;
        for (int i = 0; n > 0 && i < 3; i++) {
            float m = sum[i] / n;
            float var = sumsq[i] / n - m * m;
            float sd = var > 0.0f ? sqrtf(var) : 0.0f;
            if (sd > worst) worst = sd;
        }
        if (n > 0 && worst < best_sd) {
            best_sd = worst;
            for (int i = 0; i < 3; i++) best_bias[i] = sum[i] / n;
            best_acc_z = acc_z / n;
            best_acc_norm = acc_norm / n;
        }
        if (worst < GYRO_STILL_STD_RADS) break;
        ESP_LOGW(TAG, "unit moved during gyro calibration (std %.3f rad/s), retrying", worst);
    }
    for (int i = 0; i < 3; i++) gyro_bias[i] = best_bias[i];
    if (best_sd < GYRO_STILL_STD_RADS) {
        gbias_save(gyro_bias);
    } else if (gbias_load(gyro_bias)) {
        ESP_LOGW(TAG, "unit was never still, using the gyro bias saved from an earlier boot");
    } else {
        ESP_LOGW(TAG, "unit was never still and no saved gyro bias, using the stillest window");
    }
    gyro_bias_init(&gb, gyro_bias);
    acc_z = best_acc_z;
    acc_norm = best_acc_norm;
    if (acc_norm > 0.8f && acc_norm < 1.5f) acc_scale = 1.0f / acc_norm;
    ESP_LOGI(TAG, "accel norm %.3f g, scale %.3f", acc_norm, acc_scale);
    ESP_LOGI(TAG, "gyro bias %.4f %.4f %.4f rad/s", gyro_bias[0], gyro_bias[1], gyro_bias[2]);

    bool force = acc_z < UPSIDE_DOWN_RECAL_G;
    mcal_valid = !force && cal_load();
    if (mcal_valid) {
        bool flat = mcal.off[2] == 0.0f && mcal.scl[2] == 1.0f;
        ESP_LOGI(TAG, "mag cal loaded off %.3f %.3f %.3f scl %.3f %.3f %.3f ref %.3f G%s",
                 mcal.off[0], mcal.off[1], mcal.off[2], mcal.scl[0], mcal.scl[1], mcal.scl[2], mcal.ref,
                 flat ? " (flat-only, Z not calibrated)" : "");
    }
    if (!mcal_valid) {
        if (force) ESP_LOGI(TAG, "upside-down boot, forcing magnetometer calibration");
        if (mag_calibrate(cb)) {
            mcal_valid = true;
            cal_save();
            ESP_LOGI(TAG, "mag cal off %.3f %.3f %.3f scl %.3f %.3f %.3f ref %.3f G",
                     mcal.off[0], mcal.off[1], mcal.off[2], mcal.scl[0], mcal.scl[1], mcal.scl[2], mcal.ref);
        } else {
            ESP_LOGW(TAG, "magnetometer calibration failed, heading from gyro only");
            if (cb) cb("MAG CAL", "FAILED", 1.0f);
            vTaskDelay(pdMS_TO_TICKS(1500));
        }
    }

    if (mcal_valid) {
        float k = mcal.ref / MAG_KF_REF_G;
        mag_kf_init(&mkf, MAG_KF_Q * k * k, MAG_KF_R * k * k, MAG_KF_GATE, MAG_KF_MAX_REJECTS);
    }
    madgwick_init(&filt, IMU_BETA_ALIGN);
    uint32_t ta = now_ms();
    float dt = 1.0f / IMU_RATE_HZ;
    while (now_ms() - ta < IMU_ALIGN_MS) {
        imu_step(dt, false);
        if (cb) cb("HOLD STILL", "ALIGN", (float)(now_ms() - ta) / IMU_ALIGN_MS);
        vTaskDelay(pdMS_TO_TICKS(1000 / IMU_RATE_HZ));
    }
    filt.beta = IMU_BETA_RUN;
    pdr_reset(&pdr);
    publish();
}

static void motion_task(void *arg) {
    const TickType_t period = pdMS_TO_TICKS(1000 / IMU_RATE_HZ);
    TickType_t last = xTaskGetTickCount();
    float dt = 1.0f / IMU_RATE_HZ;
    uint32_t log_ms = 0;
    while (1) {
        vTaskDelayUntil(&last, period);
        imu_step(dt, true);
        publish();
        uint32_t t = now_ms();
        if (t - log_ms >= 1000) {
            log_ms = t;
            pose_t p;
            motion_get_pose(&p);
            ESP_LOGI(TAG, "psi %.0f roll %.0f pitch %.0f steps %lu pos %.1f,%.1f mag %d",
                     p.psi * 180.0f / (float)M_PI, p.roll * 180.0f / (float)M_PI, p.pitch * 180.0f / (float)M_PI,
                     (unsigned long)p.steps, p.x, p.y, p.mag_ok);
#if LOG_AXES
            float kn = sqrtf(mkf.m[0] * mkf.m[0] + mkf.m[1] * mkf.m[1] + mkf.m[2] * mkf.m[2]);
            float an = sqrtf(dbg_acc[0] * dbg_acc[0] + dbg_acc[1] * dbg_acc[1] + dbg_acc[2] * dbg_acc[2]);
            float dip = 0.0f;
            if (kn > 1e-6f && an > 1e-6f) {
                float c = -(mkf.m[0] * dbg_acc[0] + mkf.m[1] * dbg_acc[1] + mkf.m[2] * dbg_acc[2]) / (kn * an);
                if (c > 1.0f) c = 1.0f;
                if (c < -1.0f) c = -1.0f;
                dip = asinf(c) * 180.0f / (float)M_PI;
                dip_avg += (dip - dip_avg) / (float)(dip_n < 10 ? ++dip_n : 10);
                if (dip_n >= 10 && dip_avg < -20.0f && !dip_warned) {
                    dip_warned = true;
                    ESP_LOGE(TAG, "magnetic field points up (dip %.0f deg): the magnetometer is mounted flipped, fix MAG_AXIS_SIGN", dip_avg);
                }
            }
            ESP_LOGI(TAG, "AXES acc %.2f %.2f %.2f g | gyr %.2f %.2f %.2f rad/s | mag %.3f %.3f %.3f G | kf %.3f %.3f %.3f |%.3f| G dip %.0f rej %lu | bias %.3f %.3f %.3f",
                     dbg_acc[0], dbg_acc[1], dbg_acc[2], dbg_gyr[0], dbg_gyr[1], dbg_gyr[2],
                     dbg_mag_raw[0], dbg_mag_raw[1], dbg_mag_raw[2], mkf.m[0], mkf.m[1], mkf.m[2], kn, dip,
                     (unsigned long)mag_rejects, gb.b[0], gb.b[1], gb.b[2]);
            mag_rejects = 0;
#endif
#if AXIS_TEST
            /* Body frame: x = right edge, y = top edge, z = out of the screen.
             * Flat, screen up: gravity reads +Z. Lift the top edge: +Y grows.
             * Lift the right edge: +X grows. Turn clockwise: psi grows. */
            {
                static const char ax[3] = {'X', 'Y', 'Z'};
                int up = 0, sup = 0;
                for (int i = 1; i < 3; i++) if (fabsf(dbg_acc[i]) > fabsf(dbg_acc[up])) up = i;
                for (int i = 1; i < 3; i++) if (fabsf(dbg_acc_sensor[i]) > fabsf(dbg_acc_sensor[sup])) sup = i;
                ESP_LOGI(TAG, "AXISTEST up=%c%c (flat screen-up must be +Z; sensor axis %c%c) | dip %.0f (want +55..+75) | psi %.0f (clockwise turn: grows) | |kf|/ref %.2f (want 0.8..1.2) | magok %d",
                         dbg_acc[up] >= 0.0f ? '+' : '-', ax[up],
                         dbg_acc_sensor[sup] >= 0.0f ? '+' : '-', ax[sup],
                         dip_avg, p.psi * 180.0f / (float)M_PI,
                         mcal.ref > 0.0f ? sqrtf(mkf.m[0] * mkf.m[0] + mkf.m[1] * mkf.m[1] + mkf.m[2] * mkf.m[2]) / mcal.ref : 0.0f,
                         p.mag_ok);
            }
#endif
        }
    }
}

void motion_start(void) {
    xTaskCreatePinnedToCore(motion_task, "motion", 4096, NULL, 6, NULL, 1);
}

void motion_get_pose(pose_t *out) {
    portENTER_CRITICAL(&pose_lock);
    *out = pose;
    portEXIT_CRITICAL(&pose_lock);
}
