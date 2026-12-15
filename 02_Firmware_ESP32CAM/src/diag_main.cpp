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
#include <stdarg.h>
#include "log_parser.h"

static constexpr int      PIN_UART0_RX   = 3;
static constexpr int      PIN_LED_STATUS = 33;
static constexpr int      PIN_LED_FLASH  = 4;
static constexpr int      UART_BAUD      = 115200;
static constexpr int      UART_RX_BUF_SZ = 16384;

static constexpr uint32_t SD_RING_SIZE   = 49152U;
static constexpr size_t   SD_CHUNK_SIZE  = 4096U;
static constexpr uint32_t SD_FLUSH_MS    = 1000U;
static constexpr uint32_t STAT_PERIOD_MS = 5000U;
static constexpr uint32_t ALIVE_MS       = 2000U;
static constexpr uint32_t SD_RETRY_MS    = 5000U;
static constexpr uint32_t WDT_TIMEOUT_S  = 8U;
static constexpr uint32_t MAX_FILE_SCAN  = 64U;
static constexpr uint8_t  ROTATE_MARKER  = 0x01U;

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

static log_parser_t      s_parser;
static File              s_log_file;

static void diag_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    size_t len = (n < (int)sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1U);
    if (s_uart_ready) {
        (void)uart_write_bytes(UART_NUM_0, buf, len);
    } else {
        ets_printf("%s", buf);
    }
}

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

static void enable_sd_internal_pullups()
{
    (void)gpio_set_pull_mode(GPIO_NUM_14, GPIO_PULLUP_ONLY);
    (void)gpio_set_pull_mode(GPIO_NUM_15, GPIO_PULLUP_ONLY);
    (void)gpio_set_pull_mode(GPIO_NUM_2,  GPIO_PULLUP_ONLY);
    (void)gpio_set_pull_mode(GPIO_NUM_13, GPIO_PULLUP_ONLY);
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

static void try_mount_sd_diag()
{
    pinMode(14, INPUT);
    pinMode(15, INPUT);
    pinMode(2,  INPUT);
    pinMode(12, INPUT);
    pinMode(13, INPUT);
    delay(2);
    diag_printf("#SDPINS_RAW,clk=%d,cmd=%d,d0=%d,d2=%d,d3=%d\n",
                digitalRead(14), digitalRead(15), digitalRead(2),
                digitalRead(12), digitalRead(13));

    const char *mode = "none";
    bool mounted     = false;

    if (SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT)) {
        mounted = true;
        mode    = "std_20m";
    }
    digitalWrite(PIN_LED_FLASH, LOW);

    if (!mounted) {
        SD_MMC.end();
        enable_sd_internal_pullups();
        delay(20);
        diag_printf("#SDPINS_PU,clk=%d,cmd=%d,d0=%d,d3=%d\n",
                    digitalRead(14), digitalRead(15), digitalRead(2), digitalRead(13));
        if (SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT)) {
            mounted = true;
            mode    = "pu_20m";
        }
        digitalWrite(PIN_LED_FLASH, LOW);
    }

    if (!mounted) {
        SD_MMC.end();
        enable_sd_internal_pullups();
        delay(20);
        if (SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_PROBING)) {
            mounted = true;
            mode    = "pu_400k";
        }
        digitalWrite(PIN_LED_FLASH, LOW);
    }

    if (!mounted) {
        s_sd_err++;
        diag_printf("#SD,FAIL,mode=none,err=%lu\n", (unsigned long)s_sd_err);
        led_blink_blocking(5, 80, 80);
        return;
    }

    char fname[24] = "none";
    s_log_file = open_next_log_file(fname, sizeof(fname));
    if (!s_log_file) {
        s_sd_err++;
        SD_MMC.end();
        diag_printf("#SD,FAIL,mode=%s_open_err,err=%lu\n", mode, (unsigned long)s_sd_err);
        led_blink_blocking(5, 80, 80);
        return;
    }

    s_sd_ok = true;
    uint64_t size_mb  = SD_MMC.cardSize() / (1024ULL * 1024ULL);
    uint64_t total_mb = SD_MMC.totalBytes() / (1024ULL * 1024ULL);
    uint64_t used_mb  = SD_MMC.usedBytes() / (1024ULL * 1024ULL);
    diag_printf("#SD,OK,mode=%s,type=%s,size_mb=%llu,total_mb=%llu,used_mb=%llu,file=%s\n",
                mode, card_type_str(SD_MMC.cardType()),
                (unsigned long long)size_mb,
                (unsigned long long)total_mb,
                (unsigned long long)used_mb,
                fname);
    led_blink_blocking(1, 600, 300);
}

static void rx_task(void *arg)
{
    (void)arg;
    (void)esp_task_wdt_add(nullptr);

    uint8_t  rx_buf[512];
    uint32_t last_stat_ms = millis();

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
                }
            }
        }

        uint32_t now = millis();
        if ((now - last_stat_ms) >= STAT_PERIOD_MS) {
            last_stat_ms = now;
            char stat_line[128];
            int slen = snprintf(stat_line, sizeof(stat_line),
                                "#STAT,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                                (unsigned long)now,
                                (unsigned long)s_parser.good,
                                (unsigned long)s_parser.bad,
                                (unsigned long)s_parser.seq_gap,
                                (unsigned long)s_sd_err,
                                (unsigned long)ESP.getFreeHeap(),
                                (unsigned long)s_max_wr_ms);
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
                enable_sd_internal_pullups();
                if (SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT)) {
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
                digitalWrite(PIN_LED_FLASH, LOW);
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
    esp_reset_reason_t rr   = esp_reset_reason();
    int                rtc0 = (int)rtc_get_reset_reason(0);
    diag_printf("#BOOT,%s,rtc=%d,%lu,diag_115200,%lu\n",
                reset_reason_str(rr), rtc0,
                (unsigned long)s_boot_count,
                (unsigned long)ESP.getFreeHeap());
    delay(15);

    log_parser_init(&s_parser);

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
    diag_printf("#UART,param=0x%x,pin=0x%x,inst=0x%x\n",
                (unsigned)e_param, (unsigned)e_pin, (unsigned)e_inst);

    esp_err_t e_wdt = esp_task_wdt_init(WDT_TIMEOUT_S, true);
    if (e_wdt != ESP_OK) {
        s_init_err = true;
    }
    diag_printf("#WDT,init=0x%x\n", (unsigned)e_wdt);

    try_mount_sd_diag();

    BaseType_t rx_ok = xTaskCreatePinnedToCore(rx_task, "rx_task", 4096, nullptr, 5, nullptr, 1);
    BaseType_t sd_ok = xTaskCreatePinnedToCore(sd_task, "sd_task", 6144, nullptr, 1, nullptr, 0);
    if ((rx_ok != pdPASS) || (sd_ok != pdPASS)) {
        s_init_err = true;
    }
    diag_printf("#TASKS,rx=%d,sd=%d\n", (int)(rx_ok == pdPASS), (int)(sd_ok == pdPASS));
}

void loop()
{
    static uint32_t last_alive_ms = 0U;
    static uint32_t led_step_ms   = 0U;
    static uint8_t  err_step      = 0U;
    static bool     led_on        = false;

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

    if ((now - last_alive_ms) >= ALIVE_MS) {
        last_alive_ms = now;
        diag_printf("#ALIVE,%lu,%lu,%lu,%lu,%lu,%u,%lu\n",
                    (unsigned long)now,
                    (unsigned long)s_uart_rx_bytes,
                    (unsigned long)s_parser.good,
                    (unsigned long)s_parser.bad,
                    (unsigned long)s_parser.seq_gap,
                    (unsigned)(s_sd_ok ? 1U : 0U),
                    (unsigned long)s_sd_err);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
}
