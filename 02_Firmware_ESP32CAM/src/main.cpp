#include <Arduino.h>
#include <FS.h>
#include <SD_MMC.h>
#include <Preferences.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include <driver/sdmmc_host.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <rom/ets_sys.h>
#include <rom/rtc.h>
#include "log_parser.h"

static constexpr int      PIN_UART0_RX   = 3;
static constexpr int      PIN_LED_STATUS = 33;
static constexpr int      PIN_LED_FLASH  = 4;
static constexpr int      UART_BAUD      = 115200;
static constexpr int      UART_RX_BUF_SZ = 16384;

static constexpr uint32_t SD_RING_SIZE   = 81920U;
static constexpr size_t   SD_CHUNK_SIZE  = 4096U;
static constexpr uint32_t SD_FLUSH_MS    = 3000U;
static constexpr uint32_t STAT_PERIOD_MS = 5000U;
static constexpr uint32_t SD_RETRY_MS    = 2000U;
static constexpr int      SD_FREQ_KHZ    = 10000;
static constexpr int      SD_BOOT_TRIES  = 3;
static constexpr uint32_t WDT_TIMEOUT_S  = 8U;
static constexpr uint32_t MAX_FILE_SCAN  = 64U;
static constexpr uint8_t  ROTATE_MARKER  = 0x01U;
static constexpr uint32_t FC_STATE_ARMED_VAL  = 4U;
static constexpr uint32_t FC_STATE_FS_VAL     = 5U;
static constexpr uint32_t ARM_IDLE_TIMEOUT_MS = 1500U;
static constexpr uint32_t FLASH_BLINK_DUR_MS  = 2000U;
static constexpr uint32_t FLASH_BLINK_HALF_MS = 200U;

RTC_DATA_ATTR static uint32_t s_boot_count = 0U;

static uint8_t           s_ring[SD_RING_SIZE];
static volatile uint32_t s_ring_head     = 0U;
static volatile uint32_t s_ring_tail     = 0U;
static volatile uint32_t s_ring_cnt      = 0U;
static portMUX_TYPE      s_ring_mux      = portMUX_INITIALIZER_UNLOCKED;

static volatile bool     s_uart_ready    = false;
static volatile bool     s_init_err      = false;
static volatile bool     s_sd_ok         = false;
static volatile uint32_t s_sd_err        = 0U;
static volatile uint32_t s_sd_drop       = 0U;
static volatile uint32_t s_max_wr_ms     = 0U;
static volatile uint32_t s_uart_rx_bytes = 0U;
static volatile bool     s_flash_req     = false;

static log_parser_t      s_parser;
static File              s_log_file;

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON_RESET";
        case ESP_RST_EXT:       return "EXT_RESET";
        case ESP_RST_SW:        return "SW_RESET";
        case ESP_RST_PANIC:     return "PANIC_RESET";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT_OTHER";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT_RESET";
        case ESP_RST_SDIO:      return "SDIO_RESET";
        default:                return "UNKNOWN";
    }
}

static const char *card_type_str(sdcard_type_t t)
{
    switch (t) {
        case CARD_NONE: return "NONE";
        case CARD_MMC:  return "MMC";
        case CARD_SD:   return "SD";
        case CARD_SDHC: return "SDHC";
        default:        return "UNK";
    }
}

static void wdt_reset_if_subscribed()
{
    if (esp_task_wdt_status(nullptr) == ESP_OK) {
        (void)esp_task_wdt_reset();
    }
}

static void led_blink_blocking(int count, uint32_t on_ms, uint32_t off_ms)
{
    for (int i = 0; i < count; i++) {
        digitalWrite(PIN_LED_STATUS, LOW);
        delay(on_ms);
        digitalWrite(PIN_LED_STATUS, HIGH);
        delay(off_ms);
    }
}

static bool mount_sd_1bit()
{
    (void)gpio_set_pull_mode(GPIO_NUM_14, GPIO_PULLUP_ONLY);
    (void)gpio_set_pull_mode(GPIO_NUM_15, GPIO_PULLUP_ONLY);
    (void)gpio_set_pull_mode(GPIO_NUM_2,  GPIO_PULLUP_ONLY);
    (void)gpio_set_pull_mode(GPIO_NUM_13, GPIO_PULLUP_ONLY);
    bool ok = SD_MMC.begin("/sdcard", true, false, SD_FREQ_KHZ);
    digitalWrite(PIN_LED_FLASH, LOW);
    return ok;
}

static bool parse_fc_state(const char *line, uint32_t *out_state)
{
    if ((line == nullptr) || (strncmp(line, "$FC,", 4) != 0)) {
        return false;
    }
    const char *p = line + 4;
    for (int skip = 0; skip < 2; skip++) {
        while ((*p >= '0') && (*p <= '9')) { p++; }
        if (*p != ',') { return false; }
        p++;
    }
    if ((*p < '0') || (*p > '9')) { return false; }
    uint32_t st = 0U;
    while ((*p >= '0') && (*p <= '9')) {
        st = st * 10U + (uint32_t)(*p - '0');
        p++;
    }
    *out_state = st;
    return (*p == ',');
}

static bool ring_push(const uint8_t *data, size_t len)
{
    if ((data == nullptr) || (len == 0U)) {
        return false;
    }
    portENTER_CRITICAL(&s_ring_mux);
    if ((SD_RING_SIZE - s_ring_cnt) < len) {
        portEXIT_CRITICAL(&s_ring_mux);
        s_sd_drop++;
        return false;
    }
    uint32_t tail = s_ring_tail;
    for (size_t i = 0U; i < len; i++) {
        s_ring[tail] = data[i];
        tail++;
        if (tail >= SD_RING_SIZE) {
            tail = 0U;
        }
    }
    s_ring_tail = tail;
    s_ring_cnt += (uint32_t)len;
    portEXIT_CRITICAL(&s_ring_mux);
    return true;
}

static size_t ring_pop_until_rotate(uint8_t *dst, size_t max_len, bool *hit_rotate)
{
    *hit_rotate = false;
    size_t got = 0U;

    portENTER_CRITICAL(&s_ring_mux);
    uint32_t head = s_ring_head;
    uint32_t cnt  = s_ring_cnt;
    while ((got < max_len) && (cnt > 0U)) {
        uint8_t b = s_ring[head];
        head++;
        if (head >= SD_RING_SIZE) {
            head = 0U;
        }
        cnt--;
        if (b == ROTATE_MARKER) {
            *hit_rotate = true;
            break;
        }
        dst[got++] = b;
    }
    s_ring_head = head;
    s_ring_cnt  = cnt;
    portEXIT_CRITICAL(&s_ring_mux);
    return got;
}

static File open_next_log_file(char *out_path, size_t out_sz)
{
    Preferences prefs;
    prefs.begin("fclog", false);
    uint32_t idx = prefs.getUInt("idx", 1U);
    if ((idx == 0U) || (idx > 9999U)) {
        idx = 1U;
    }

    char path[24];
    for (uint32_t tries = 0U; tries < MAX_FILE_SCAN; tries++) {
        wdt_reset_if_subscribed();
        snprintf(path, sizeof(path), "/FC_%04lu.LOG", (unsigned long)idx);
        if (!SD_MMC.exists(path)) {
            break;
        }
        idx = (idx >= 9999U) ? 1U : (idx + 1U);
    }

    File f = SD_MMC.open(path, FILE_WRITE);
    if (f) {
        uint32_t next_idx = (idx >= 9999U) ? 1U : (idx + 1U);
        prefs.putUInt("idx", next_idx);
        if ((out_path != nullptr) && (out_sz > 0U)) {
            snprintf(out_path, out_sz, "%s", path);
        }
    }
    prefs.end();
    return f;
}

static void rx_task(void *arg)
{
    (void)arg;
    (void)esp_task_wdt_add(nullptr);

    uint8_t  rx_buf[512];
    uint32_t last_stat_ms  = millis();
    bool     armed_session = false;
    uint32_t last_armed_ms = 0U;

    for (;;) {
        if (!s_uart_ready) {
            vTaskDelay(pdMS_TO_TICKS(100));
            (void)esp_task_wdt_reset();
            continue;
        }

        int n = uart_read_bytes(UART_NUM_0, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(10));
        if (n < 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            (void)esp_task_wdt_reset();
            continue;
        }
        if (n > 0) {
            s_uart_rx_bytes += (uint32_t)n;
            for (int i = 0; i < n; i++) {
                const char *line   = nullptr;
                uint16_t    len    = 0U;
                bool        rotate = false;
                log_parse_res_t res = log_parser_feed(&s_parser, rx_buf[i], &line, &len, &rotate);
                if ((res == LOG_PARSE_VALID) && (line != nullptr) && (len > 0U)) {
                    if (rotate) {
                        const uint8_t m = ROTATE_MARKER;
                        (void)ring_push(&m, 1U);
                    }
                    (void)ring_push(reinterpret_cast<const uint8_t *>(line), len);

                    uint32_t fc_st = 0U;
                    if (parse_fc_state(line, &fc_st)) {
                        if (fc_st == FC_STATE_ARMED_VAL) {
                            if (s_sd_ok) {
                                if (!armed_session) {
                                    s_flash_req = true;
                                }
                                armed_session = true;
                                last_armed_ms = millis();
                            }
                        } else if (fc_st == FC_STATE_FS_VAL) {
                            if (armed_session) {
                                last_armed_ms = millis();
                            }
                        } else {
                            armed_session = false;
                        }
                    }
                }
            }
        }

        uint32_t now = millis();
        if (!s_sd_ok || (armed_session && ((now - last_armed_ms) >= ARM_IDLE_TIMEOUT_MS))) {
            armed_session = false;
        }
        if ((now - last_stat_ms) >= STAT_PERIOD_MS) {
            last_stat_ms = now;
            char stat_line[160];
            int slen = snprintf(stat_line, sizeof(stat_line),
                                "#STAT,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                                (unsigned long)now,
                                (unsigned long)s_parser.good,
                                (unsigned long)s_parser.bad,
                                (unsigned long)s_parser.seq_gap,
                                (unsigned long)s_sd_err,
                                (unsigned long)ESP.getFreeHeap(),
                                (unsigned long)s_max_wr_ms,
                                (unsigned long)s_uart_rx_bytes,
                                (unsigned long)s_sd_drop);
            if ((slen > 0) && (slen < (int)sizeof(stat_line))) {
                (void)ring_push(reinterpret_cast<const uint8_t *>(stat_line), (size_t)slen);
            }
        }

        (void)esp_task_wdt_reset();
    }
}

static void sd_task(void *arg)
{
    (void)arg;
    (void)esp_task_wdt_add(nullptr);

    static uint8_t stage[SD_CHUNK_SIZE];
    size_t   stage_len     = 0U;
    uint32_t last_flush_ms = millis();
    uint32_t last_retry_ms = millis();

    for (;;) {
        if (!s_sd_ok) {
            uint32_t now = millis();
            if ((now - last_retry_ms) >= SD_RETRY_MS) {
                last_retry_ms = now;
                SD_MMC.end();
                if (mount_sd_1bit()) {
                    s_log_file = open_next_log_file(nullptr, 0U);
                    if (s_log_file) {
                        s_sd_ok       = true;
                        stage_len     = 0U;
                        last_flush_ms = millis();
                    } else {
                        s_sd_err++;
                        SD_MMC.end();
                    }
                } else {
                    s_sd_err++;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            (void)esp_task_wdt_reset();
            continue;
        }

        bool   hit_rotate = false;
        size_t space      = SD_CHUNK_SIZE - stage_len;
        if (space > 0U) {
            size_t got = ring_pop_until_rotate(stage + stage_len, space, &hit_rotate);
            stage_len += got;
        }

        uint32_t now       = millis();
        bool     flush_due = (now - last_flush_ms) >= SD_FLUSH_MS;

        if ((stage_len >= SD_CHUNK_SIZE) || hit_rotate || (flush_due && (stage_len > 0U))) {
            uint32_t t0      = millis();
            size_t   written = s_log_file.write(stage, stage_len);
            bool     ok      = (written == stage_len);
            if (ok && (flush_due || hit_rotate)) {
                s_log_file.flush();
                last_flush_ms = millis();
            }
            uint32_t dt_ms = millis() - t0;
            if (dt_ms > s_max_wr_ms) {
                s_max_wr_ms = dt_ms;
            }
            stage_len = 0U;

            if (!ok) {
                s_log_file.close();
                SD_MMC.end();
                s_sd_ok       = false;
                s_sd_err++;
                last_retry_ms = millis();
                (void)esp_task_wdt_reset();
                continue;
            }
        } else if (flush_due) {
            last_flush_ms = now;
        }

        if (hit_rotate && s_sd_ok) {
            s_log_file.close();
            s_log_file = open_next_log_file(nullptr, 0U);
            if (!s_log_file) {
                SD_MMC.end();
                s_sd_ok       = false;
                s_sd_err++;
                last_retry_ms = millis();
            } else {
                last_flush_ms = millis();
            }
        }

        if (s_ring_cnt == 0U) {
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            vTaskDelay(1);
        }
        (void)esp_task_wdt_reset();
    }
}

void setup()
{
    pinMode(PIN_LED_FLASH, OUTPUT);
    digitalWrite(PIN_LED_FLASH, LOW);
    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, HIGH);

    led_blink_blocking(3, 80, 80);

    s_boot_count++;
    ets_printf("#BOOT,%s,rtc=%d,%lu,logger_115200,%lu\n",
               reset_reason_str(esp_reset_reason()),
               (int)rtc_get_reset_reason(0),
               (unsigned long)s_boot_count,
               (unsigned long)ESP.getFreeHeap());

    log_parser_init(&s_parser);

    if (esp_task_wdt_init(WDT_TIMEOUT_S, true) != ESP_OK) {
        s_init_err = true;
    }

    pinMode(14, INPUT);
    pinMode(15, INPUT);
    pinMode(2,  INPUT);
    pinMode(12, INPUT);
    pinMode(13, INPUT);
    delay(2);
    ets_printf("#SDPINS,clk=%d,cmd=%d,d0=%d,d2=%d,d3=%d\n",
               digitalRead(14), digitalRead(15), digitalRead(2),
               digitalRead(12), digitalRead(13));

    for (int attempt = 1; attempt <= SD_BOOT_TRIES; attempt++) {
        if (mount_sd_1bit()) {
            char fname[24] = "none";
            s_log_file = open_next_log_file(fname, sizeof(fname));
            if (s_log_file) {
                s_sd_ok = true;
                uint64_t size_mb = SD_MMC.cardSize() / (1024ULL * 1024ULL);
                ets_printf("#SD,OK,try=%d,type=%s,size_mb=%llu,file=%s\n",
                           attempt, card_type_str(SD_MMC.cardType()),
                           (unsigned long long)size_mb, fname);
                break;
            }
            SD_MMC.end();
        }
        if (attempt < SD_BOOT_TRIES) {
            SD_MMC.end();
            delay(120);
        }
    }

    if (s_sd_ok) {
        led_blink_blocking(1, 600, 300);
    } else {
        s_sd_err++;
        ets_printf("#SD,FAIL,tries=%d,err=%lu\n", SD_BOOT_TRIES, (unsigned long)s_sd_err);
        led_blink_blocking(5, 80, 80);
    }
    digitalWrite(PIN_LED_FLASH, LOW);

    delay(20);

    uart_config_t ucfg = {};
    ucfg.baud_rate  = UART_BAUD;
    ucfg.data_bits  = UART_DATA_8_BITS;
    ucfg.parity     = UART_PARITY_DISABLE;
    ucfg.stop_bits  = UART_STOP_BITS_1;
    ucfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    ucfg.source_clk = UART_SCLK_APB;

    esp_err_t e_param = uart_param_config(UART_NUM_0, &ucfg);
    esp_err_t e_pin   = uart_set_pin(UART_NUM_0, UART_PIN_NO_CHANGE, PIN_UART0_RX,
                                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    esp_err_t e_inst  = uart_driver_install(UART_NUM_0, UART_RX_BUF_SZ, 0, 0, nullptr, 0);
    if ((e_param == ESP_OK) && (e_pin == ESP_OK) && (e_inst == ESP_OK)) {
        s_uart_ready = true;
    } else {
        s_init_err = true;
    }

    BaseType_t rx_ok = xTaskCreatePinnedToCore(rx_task, "rx_task", 4096, nullptr, 5, nullptr, 1);
    BaseType_t sd_ok = xTaskCreatePinnedToCore(sd_task, "sd_task", 6144, nullptr, 1, nullptr, 0);
    if ((rx_ok != pdPASS) || (sd_ok != pdPASS)) {
        s_init_err = true;
    }
}

void loop()
{
    static uint32_t led_step_ms = 0U;
    static uint8_t  err_step    = 0U;
    static bool     led_on      = false;

    uint32_t now = millis();
    if (s_sd_ok && !s_init_err) {
        if ((now - led_step_ms) >= 500U) {
            led_step_ms = now;
            led_on      = !led_on;
            digitalWrite(PIN_LED_STATUS, led_on ? LOW : HIGH);
        }
        err_step = 0U;
    } else {
        uint32_t dwell = (err_step == 10U) ? 600U : 80U;
        if ((now - led_step_ms) >= dwell) {
            led_step_ms = now;
            if (err_step < 10U) {
                bool on = ((err_step & 1U) == 0U);
                digitalWrite(PIN_LED_STATUS, on ? LOW : HIGH);
                err_step++;
            } else {
                digitalWrite(PIN_LED_STATUS, HIGH);
                err_step = 0U;
            }
        }
    }

    static bool     flash_active = false;
    static uint32_t flash_t0_ms  = 0U;
    if (!s_sd_ok) {
        s_flash_req  = false;
        flash_active = false;
        digitalWrite(PIN_LED_FLASH, LOW);
    } else {
        if (s_flash_req) {
            s_flash_req  = false;
            flash_active = true;
            flash_t0_ms  = now;
        }
        if (flash_active) {
            uint32_t elapsed = now - flash_t0_ms;
            if (elapsed >= FLASH_BLINK_DUR_MS) {
                flash_active = false;
                digitalWrite(PIN_LED_FLASH, LOW);
            } else {
                bool fon = ((elapsed % (2U * FLASH_BLINK_HALF_MS)) < FLASH_BLINK_HALF_MS);
                digitalWrite(PIN_LED_FLASH, fon ? HIGH : LOW);
            }
        }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
}
