#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "deca_spi_esp32.h"
#define TAG "DETECTOR_WROOM"
#define PIN_BUZZER          GPIO_NUM_14  // Pin 11 (D14/T6) -> R5 (220R) -> BUZZER U2
// Buzzer U2 is passive: it only clicks on DC and needs a tone. 0 = plain on/off (active buzzer).
#define BUZZER_TONE_HZ      2700         // typical resonance of small buzzers; try 2000..4000 for the loudest
#define BEEP_MS             80           // loudness grows with beep length up to ~100 ms
// Optional push-pull drive: move the buzzer's other leg from GND to this pin and the ESP32
// drives it in antiphase, doubling the voltage swing (about 4x the power, +6 dB).
// -1 = buzzer to GND as on the schematic.
#define PIN_BUZZER_B        (-1)         // plain number, e.g. 27 (D27 is free on Echo)
#define BUZZER_DUTY_FULL    1024         // 10-bit duty: 1024 = 100 %
#define PIN_LED             GPIO_NUM_12  // Pin 12 (D12/T5) -> LED D2 -> R4 (1k)
#define UWB_PIN_CS          GPIO_NUM_5   // Pin 23 (D5)     -> R2 (10k) -> BU01 Pin 17 (CSn)
#define UWB_PIN_MOSI        GPIO_NUM_23  // Pin 30 (D23)    -> BU01 Pin 18 (MOSI)
#define UWB_PIN_MISO        GPIO_NUM_19  // Pin 25 (D19)    -> BU01 Pin 19 (MISO)
#define UWB_PIN_CLK         GPIO_NUM_18  // Pin 24 (D18)    -> BU01 Pin 20 (CLK)
#define UWB_PIN_IRQ         GPIO_NUM_4   // Pin 20 (D4/T0)  -> BU01 Pin 22 (IRQ)
#define UWB_PIN_RST         GPIO_NUM_2   // Pin 19 (D2/T2)  -> R3 (10k) -> BU01 Pin 3 (RSTn)
#define SPEED_OF_LIGHT          299792458.0f
#define DIST_MAX_M              12.0f
#define DIST_MIN_M              0.4f
#define DW1000_DEVICE_ID        0xDECA0130UL
#define ANT_DELAY_DEFAULT       16436
#define NO_SIGNAL_TIMEOUT_MS    2500         // no valid reply -> artifact lost
#define NO_ARTIFACT_LOG_MS      2000         // repeat "Artifact not found" at this interval
#define POLL_PERIOD_MS          40
#define TX_DONE_TIMEOUT_US      5000         // max wait for poll TX to complete
#define RESP_WAIT_TIMEOUT_US    25000        // max wait for response from the other BU01
#define STATUS_POLL_STEP_US     200          // status register polling step
#define CLOCK_CORRECT           1            // remove the crystal offset between the two boards (as Bear/Veles)
#define RANGE_BIAS_M            0.0f         // constant correction, measure with a tape if needed
#define DIST_LOG_MS             1000         // print distance + clock offset this often

#define MSG_FUNC_POLL           0xE0
#define MSG_FUNC_RESP           0xE1
#define MSG_MIN_RESP_LEN        18           // 10 hdr + 4 poll_rx_ts + 4 resp_tx_ts (CRC excluded)


static volatile float current_filtered_distance = -1.0f;
static float last_clock_ppm = 0.0f;
static dwt_config_t config_structure = {
    .chan = 2,
    .prf = DWT_PRF_64M,
    .txPreambLength = DWT_PLEN_128,
    .rxPAC = DWT_PAC8,
    .txCode = 9,
    .rxCode = 9,
    .nsSFD = 0,
    .dataRate = DWT_BR_6M8,
    .phrMode = DWT_PHRMODE_STD,
    .sfdTO = (128 + 1 + 8 - 8)
};

// [0..1] frame ctrl, [2] seq, [3..4] PAN, [5..6] dest, [7..8] src, [9] function, [10..11] CRC (auto)

static uint8_t tx_poll_msg[] = {0x41, 0x88, 0, 0xCA, 0xDE, 'D', 'E', 'T', 'C', MSG_FUNC_POLL, 0, 0};
static uint8_t rx_buffer[128];

static inline TickType_t ms_to_ticks(uint32_t ms) {
    TickType_t t = pdMS_TO_TICKS(ms);
    return t ? t : 1;
}

static uint64_t get_tx_timestamp_u64(void) {
    uint8_t ts_tab[5];
    uint64_t ts = 0;

    dwt_readtxtimestamp(ts_tab);

    for (int i = 4; i >= 0; i--) ts = (ts << 8) | ts_tab[i];

    return ts;
}

static uint64_t get_rx_timestamp_u64(void) {
    uint8_t ts_tab[5];
    uint64_t ts = 0;

    dwt_readrxtimestamp(ts_tab);

    for (int i = 4; i >= 0; i--) ts = (ts << 8) | ts_tab[i];

    return ts;
}

static void buzzer_init(void) {
#if BUZZER_TONE_HZ > 0
    ledc_timer_config_t tmr = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = BUZZER_TONE_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tmr);
    ledc_channel_config_t ch = {
        .gpio_num = PIN_BUZZER,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&ch);
#if PIN_BUZZER_B >= 0
    ledc_channel_config_t chb = ch;
    chb.gpio_num = PIN_BUZZER_B;
    chb.channel = LEDC_CHANNEL_1;
    chb.duty = BUZZER_DUTY_FULL;           // inverted: 100 % = held low while silent
    chb.flags.output_invert = 1;           // antiphase to the first pin
    ledc_channel_config(&chb);
    gpio_set_drive_capability(PIN_BUZZER_B, GPIO_DRIVE_CAP_3);
#endif
#else
    gpio_reset_pin(PIN_BUZZER);
    gpio_set_direction(PIN_BUZZER, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_BUZZER, 0);
#endif
    gpio_set_drive_capability(PIN_BUZZER, GPIO_DRIVE_CAP_3);   // strongest output
}

static void buzzer_set(bool on) {
#if BUZZER_TONE_HZ > 0
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, on ? BUZZER_DUTY_FULL / 2 : 0);   // 50% square wave
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
#if PIN_BUZZER_B >= 0
    // same 50 % but inverted -> opposite phase; when silent both pins sit low (no DC through the buzzer)
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, on ? BUZZER_DUTY_FULL / 2 : BUZZER_DUTY_FULL);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
#endif
#else
    gpio_set_level(PIN_BUZZER, on ? 1 : 0);
#endif
}

void geiger_feedback_task(void *pvParameters) {
    buzzer_init();
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_LED),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&io_conf);
    gpio_set_level(PIN_LED, 1);   // LED stays on; only the buzzer follows the distance

    while (1) {
        float dist = current_filtered_distance;   // take one snapshot

        if (dist < 0.0f || dist > DIST_MAX_M) {
            vTaskDelay(ms_to_ticks(200));
            continue;
        }

        if (dist < DIST_MIN_M) dist = DIST_MIN_M;

        float ratio = (DIST_MAX_M - dist) / (DIST_MAX_M - DIST_MIN_M);
        uint32_t delay_ms = (uint32_t)(1200.0f - (ratio * 1160.0f));

        buzzer_set(true);

        vTaskDelay(ms_to_ticks(BEEP_MS));

        buzzer_set(false);

        vTaskDelay(ms_to_ticks(delay_ms));
    }
}

// failure path returns false

static bool uwb_do_ranging(uint8_t seq, float *dist_out) {
    const uint32_t clear_mask = SYS_STATUS_TXFRS | SYS_STATUS_ALL_RX_GOOD |
                                SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR;
    
    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID, clear_mask);
    
    tx_poll_msg[2] = seq;
    
    dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
    
    if (dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED) != DWT_SUCCESS) {
        ESP_LOGW(TAG, "starttx failed");
        return false;
    }

    int64_t t0 = esp_timer_get_time();
    bool tx_done = false;

    while ((esp_timer_get_time() - t0) < TX_DONE_TIMEOUT_US) {
        if (dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS) {
            tx_done = true;
            break;
        }
        
        esp_rom_delay_us(STATUS_POLL_STEP_US);
    }

    if (!tx_done) {
        ESP_LOGW(TAG, "TX timeout, status=0x%08lx",
                 (unsigned long)dwt_read32bitreg(SYS_STATUS_ID));
        
        dwt_forcetrxoff();
        dwt_rxreset();
        
        return false;
    }

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);

    // wait for response

    int64_t t1 = esp_timer_get_time();
    bool received = false;

    while ((esp_timer_get_time() - t1) < RESP_WAIT_TIMEOUT_US) {
        uint32_t status_reg = dwt_read32bitreg(SYS_STATUS_ID);
        
        if (status_reg & SYS_STATUS_RXFCG) {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_GOOD);
            received = true;
            break;
        }

        if (status_reg & (SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)) {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
            break;
        }

        esp_rom_delay_us(STATUS_POLL_STEP_US);
    }

    if (!received) {
        dwt_forcetrxoff();
        dwt_rxreset();

        return false;
    }

    // The artifact's reply delay (~2.9 ms) is timed by its own crystal. A few ppm of
    // frequency difference between the boards make it look longer or shorter and shift
    // the distance by metres (8 ppm ~ 3.5 m). The receiver measures the offset in its
    // carrier integrator, so it is removed below.
    double clock_ratio = 0.0;
#if CLOCK_CORRECT
    clock_ratio = (double)dwt_readcarrierintegrator() * (FREQ_OFFSET_MULTIPLIER * HERTZ_TO_PPM_MULTIPLIER_CHAN_2 / 1.0e6);
#endif
    last_clock_ppm = (float)(clock_ratio * 1.0e6);

    uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFLEN_MASK;

    if (frame_len < (MSG_MIN_RESP_LEN + 2) || frame_len > sizeof(rx_buffer)) {
        return false;
    }

    dwt_readrxdata(rx_buffer, frame_len, 0);

    if (rx_buffer[9] != MSG_FUNC_RESP) {
        return false;
    }

    uint32_t poll_tx_ts = (uint32_t)get_tx_timestamp_u64();
    uint32_t resp_rx_ts = (uint32_t)get_rx_timestamp_u64();
    uint32_t poll_rx_ts = 0, resp_tx_ts = 0;

    for (int i = 0; i < 4; i++) {
        poll_rx_ts |= ((uint32_t)rx_buffer[10 + i]) << (i * 8);
        resp_tx_ts |= ((uint32_t)rx_buffer[14 + i]) << (i * 8);

    }
    int64_t rtd_init = (int32_t)(resp_rx_ts - poll_tx_ts);
    int64_t rtd_resp = (int32_t)(resp_tx_ts - poll_rx_ts);

    double tof = ((rtd_init - rtd_resp * (1.0 - clock_ratio)) / 2.0) * DWT_TIME_UNITS;
    float dist_m = (float)(tof * SPEED_OF_LIGHT) + RANGE_BIAS_M;

    if (dist_m < -0.5f || dist_m >= 30.0f) {
        return false;
    }

    if (dist_m < 0.0f) dist_m = 0.0f;
    *dist_out = dist_m;

    return true;
}


void uwb_initiator_task(void *pvParameters) {
    gpio_set_direction(UWB_PIN_IRQ, GPIO_MODE_INPUT);
    dw1000_hard_reset(UWB_PIN_RST);

    dw1000_spi_init(UWB_PIN_MOSI, UWB_PIN_MISO, UWB_PIN_CLK, UWB_PIN_CS, 500000);

    vTaskDelay(ms_to_ticks(10));

    uint32_t dev_id = 0;
    for (int k = 0; k < 4 && dev_id != DW1000_DEVICE_ID; k++) {
        dw1000_spi_set_mode((2 + k) & 3, 500000);
        for (int i = 0; i < 3 && dev_id != DW1000_DEVICE_ID; i++) {
            dev_id = dwt_readdevid();
            if (dev_id != DW1000_DEVICE_ID) vTaskDelay(ms_to_ticks(10));
        }
    }

    ESP_LOGI(TAG, "DW1000 device ID: 0x%08lX", (unsigned long)dev_id);

    if (dev_id != DW1000_DEVICE_ID) {
        ESP_LOGE(TAG, "Wrong/no device ID! Check SPI pins 5,18,19,23 and RST pin 2.");
        vTaskDelete(NULL);
        return;
    }

    if (dwt_initialise(DWT_LOADUCODE) != DWT_SUCCESS) {
        ESP_LOGE(TAG, "DW1000 init FAILED! Check SPI pins 5,18,19,23 and RST pin 2.");
        vTaskDelete(NULL);
        return;

    }
    dw1000_spi_set_speed(4000000);

    dwt_configure(&config_structure);

    static dwt_txconfig_t txconfig = { .PGdly = 0xC2, .power = 0x07274767 };
    dwt_configuretxrf(&txconfig);

    dwt_setleds(DWT_LEDS_DISABLE);          // make sure GPIO2 is not in LED (blink) mode
    dwt_setgpiodirection(GxM2, 0);          // GPIO2 = output (0 = output, 1 = input)
    dwt_setgpiovalue(GxM2, GxP2);
    dwt_setrxantennadelay(ANT_DELAY_DEFAULT);
    dwt_settxantennadelay(ANT_DELAY_DEFAULT);
    dwt_setrxaftertxdelay(0);
    dwt_setrxtimeout(15000);

    ESP_LOGI(TAG, "Detector UWB Initiator started!");

    uint8_t seq = 0;
    bool artifact_present = false;
    
    TickType_t last_valid_tick = 0;
    TickType_t last_nodet_log = xTaskGetTickCount() - pdMS_TO_TICKS(NO_ARTIFACT_LOG_MS);
    TickType_t last_dist_log = 0;
    float last_raw_m = 0.0f;
    
    while (1) {
        float dist_m = 0.0f;
        bool got_valid = uwb_do_ranging(seq++, &dist_m);
    
        if (got_valid) {
            if (current_filtered_distance < 0.0f) {
                current_filtered_distance = dist_m;
            } else {
                current_filtered_distance =
                    0.35f * dist_m + 0.65f * current_filtered_distance;
            }
        }
    
        TickType_t now = xTaskGetTickCount();
    
        if (got_valid) {
            last_raw_m = dist_m;
            last_valid_tick = now;
            if (!artifact_present) {
                artifact_present = true;
                ESP_LOGI(TAG, "Artifact detected! Distance: %.2f m", current_filtered_distance);
            }
        } else {
            // No valid reply from the other BU01
            if (artifact_present && (now - last_valid_tick) > pdMS_TO_TICKS(NO_SIGNAL_TIMEOUT_MS)) {
                artifact_present = false;
                current_filtered_distance = -1.0f;   // silences buzzer/LED
                ESP_LOGW(TAG, "Artifact not found (signal lost)");
                last_nodet_log = now;
            }

            if (!artifact_present && (now - last_nodet_log) >= pdMS_TO_TICKS(NO_ARTIFACT_LOG_MS)) {
                ESP_LOGW(TAG, "Artifact not found");
                last_nodet_log = now;
            }
        }

        if (artifact_present && (now - last_dist_log) >= pdMS_TO_TICKS(DIST_LOG_MS)) {
            last_dist_log = now;
            ESP_LOGI(TAG, "DIST raw %.2f m, filtered %.2f m | clock offset %.2f ppm (%s)",
                     last_raw_m, current_filtered_distance, last_clock_ppm,
                     CLOCK_CORRECT ? "corrected" : "NOT corrected");
        }

        vTaskDelay(ms_to_ticks(POLL_PERIOD_MS));
    }
}


void app_main(void) {
    xTaskCreate(geiger_feedback_task, "geiger_task", 2048, NULL, 6, NULL);
    xTaskCreate(uwb_initiator_task, "uwb_initiator", 6144, NULL, 5, NULL);
}