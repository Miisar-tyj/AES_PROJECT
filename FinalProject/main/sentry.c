/*
 * Sentry robot - OFFLINE version (no RainMaker yet)
 *
 * Hardware : ESP32-S3, HC-SR04 on SG90 servo, DHT11, OLED (I2C), buzzer,
 *            3 LEDs (blue / yellow / red), 2 buttons
 * RTOS     : queue, event group, task notification, mutex, software timer, ISRs
 *
 * Stages (object distance from the ultrasonic sensor):
 *   SCANNING  nothing within 30 cm : servo sweeps 30..150 deg, all LEDs off
 *   WARNING   within 30 cm         : servo stops, BLUE on, buzzer 2 s on / 2 s off
 *   ALERT     within 15 cm         : YELLOW on, buzzer continuous
 *   CRITICAL  within 15 cm for 5 s : RED on, buzzer continuous, "notification sent" (simulated)
 *   Back to SCANNING only after the object has been gone for 10 s.
 *
 * Button 1 : show the DHT11 temperature / humidity on the OLED for 5 s
 * Button 2 : inject a fake high temperature (45 C for 8 s) -> RED + buzzer + simulated notification
 *
 * Cloud hooks: sentry_notify() and the sentry_* setters/getters (see sentry.h) are used by
 * app_main.c (RainMaker). Without the cloud, notifications are printed as [NOTIFY-SIM].
 */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "freertos/event_groups.h"
#include "sentry.h"


#define SENTRY_VERSION "1.1"    
/* ---------------------------------------------------------------- pins */
#define OLED_SDA        8
#define OLED_SCL        9
#define OLED_ADDR       0x3C
#define SERVO_GPIO      7
#define BUZZER_GPIO     40
#define TRIG_GPIO       15
#define ECHO_GPIO       16      /* HC-SR04 echo is 5 V: use a voltage divider! */
#define DHT_GPIO        10
#define BTN1_GPIO       42      /* show temperature */
#define BTN2_GPIO       41      /* fake high temperature */
#define LED_BLUE_GPIO   6       
#define LED_YELLOW_GPIO 5
#define LED_RED_GPIO    4       
#define LED_ON_LEVEL    1       /* 1 = active high */
#define BUZZER_ON_LEVEL 1       /* active buzzer, 1 = on */

/* ---------------------------------------------------------- parameters */
#define DEFAULT_WARN_CM  30
#define DEFAULT_ALERT_CM 15
#define HYST_CM         3       /* leave a zone only when 3 cm past its edge */
#define CRIT_MS         5000    /* time inside ALERT before CRITICAL */
#define CLEAR_MS        10000   /* object gone this long -> back to SCANNING */
#define NO_ECHO_CM      999

#define SERVO_MIN_DEG   30
#define SERVO_MAX_DEG   150
#define SERVO_STEP_DEG  4
#define SERVO_SETTLE_MS 120
#define PING_GAP_MS     60

#define TEMP_HIGH_C     35.0f
#define FAKE_TEMP_C     45.0f
#define FAKE_MS         8000
#define SHOW_MS         5000
#define DEBOUNCE_MS     50

#if CONFIG_FREERTOS_UNICORE
#define CORE_B 0
#else
#define CORE_B 1                /* DHT critical section runs on core 1, away from the echo ISR */
#endif

/* -------------------------------------------------------- shared state */
typedef enum { LV_SCAN = 0, LV_WARN, LV_ALERT, LV_CRIT } level_t;

typedef struct { int angle; int dist_cm; } sample_t;

#define EVT_REFRESH (1 << 0)    /* something changed: redraw / update outputs */
#define EVT_BTN1    (1 << 1)    /* set by button ISRs */
#define EVT_BTN2    (1 << 2)

static QueueHandle_t       sample_q;     /* scan task -> state task */
static EventGroupHandle_t  eg;           /* ISR/state/temp -> output/button tasks */
static SemaphoreHandle_t   data_mutex;   /* protects the temperature data below */
static TimerHandle_t       buzz_timer;   /* 2 s toggle for the WARNING pattern */
static TaskHandle_t        scan_handle, temp_handle;

static volatile level_t g_level = LV_SCAN;
static volatile bool    g_hold = false;        /* true = servo must stay still */
static volatile bool    g_temp_alarm = false;
static volatile int     g_dist = NO_ECHO_CM, g_angle = 90;
static volatile int     g_gone_s = -1;         /* seconds until reset, -1 = not counting */
static volatile int     g_crit_s = -1;         /* seconds until CRITICAL, -1 = not counting */
static volatile bool    g_armed = true;        /* from the app / voice */
static volatile bool    g_mute = false;        /* buzzer mute from the app */
static volatile int     g_warn_cm = DEFAULT_WARN_CM;
static volatile int     g_alert_cm = DEFAULT_ALERT_CM;

static struct {
    float   temp, hum, shown;
    bool    valid;
    int64_t fake_until, show_until;
} D;

#define LOCK()   xSemaphoreTake(data_mutex, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(data_mutex)

/* ---------------------------------------------------------------- font */
static const uint8_t font_digits[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E},
};
static const uint8_t font_lower[26][5] = {
    {0x20,0x54,0x54,0x54,0x78}, {0x7F,0x48,0x44,0x44,0x38},
    {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F},
    {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02},
    {0x0C,0x52,0x52,0x52,0x3E}, {0x7F,0x08,0x04,0x04,0x78},
    {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00},
    {0x7F,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7F,0x40,0x00},
    {0x7C,0x04,0x18,0x04,0x78}, {0x7C,0x08,0x04,0x04,0x78},
    {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08},
    {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08},
    {0x48,0x54,0x54,0x54,0x20}, {0x04,0x3F,0x44,0x40,0x20},
    {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C},
    {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44},
    {0x0C,0x50,0x50,0x50,0x3C}, {0x44,0x64,0x54,0x4C,0x44},
};
static const uint8_t font_upper[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x41,0x3E},
    {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x41,0x51,0x32}, {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43},
};
static const uint8_t g_colon[5]   = {0x00,0x36,0x36,0x00,0x00};
static const uint8_t g_hyphen[5]  = {0x08,0x08,0x08,0x08,0x08};
static const uint8_t g_dot[5]     = {0x00,0x60,0x60,0x00,0x00};
static const uint8_t g_percent[5] = {0x23,0x13,0x08,0x64,0x62};
static const uint8_t g_excl[5]    = {0x00,0x00,0x5F,0x00,0x00};
static const uint8_t g_comma[5]   = {0x00,0x50,0x30,0x00,0x00};
static const uint8_t g_slash[5]   = {0x20,0x10,0x08,0x04,0x02};

/* ---------------------------------------------------------------- OLED */
/* Only output_task touches the OLED, so the I2C bus needs no mutex. */
static i2c_master_dev_handle_t oled_dev;
static uint8_t fb[128 * 4];
static char    line_cache[4][24];

static void oled_cmd(uint8_t c)
{
    uint8_t b[2] = {0x00, c};
    i2c_master_transmit(oled_dev, b, 2, 100);
}

static void oled_flush_page(int page)
{
    oled_cmd(0xB0 + page);
    oled_cmd(0x00);
    oled_cmd(0x10);
    uint8_t b[129];
    b[0] = 0x40;
    memcpy(&b[1], &fb[page * 128], 128);
    i2c_master_transmit(oled_dev, b, 129, 100);
}

static void draw_char(int page, int x, char ch)
{
    const uint8_t *g = NULL;
    if (ch >= 'a' && ch <= 'z')      g = font_lower[ch - 'a'];
    else if (ch >= 'A' && ch <= 'Z') g = font_upper[ch - 'A'];
    else if (ch >= '0' && ch <= '9') g = font_digits[ch - '0'];
    else if (ch == ':') g = g_colon;
    else if (ch == '-') g = g_hyphen;
    else if (ch == '.') g = g_dot;
    else if (ch == '%') g = g_percent;
    else if (ch == '!') g = g_excl;
    else if (ch == ',') g = g_comma;
    else if (ch == '/') g = g_slash;
    for (int i = 0; i < 5; i++)
        if (x + i < 128) fb[page * 128 + x + i] = g ? g[i] : 0x00;
}

/* redraws a line only if its text changed (keeps I2C traffic low) */
static void oled_text(int page, const char *s)
{
    if (strncmp(line_cache[page], s, sizeof(line_cache[page]) - 1) == 0) return;
    strncpy(line_cache[page], s, sizeof(line_cache[page]) - 1);
    line_cache[page][sizeof(line_cache[page]) - 1] = 0;

    memset(&fb[page * 128], 0, 128);
    int x = 0;
    while (*s && x <= 122) { draw_char(page, x, *s++); x += 6; }
    oled_flush_page(page);
}

static void oled_init(void)
{
    i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0, .sda_io_num = OLED_SDA, .scl_io_num = OLED_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
    i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = OLED_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dc, &oled_dev));
    const uint8_t init[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x02,
        0xA1, 0xC8, 0xDA, 0x02, 0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    for (size_t i = 0; i < sizeof(init); i++) oled_cmd(init[i]);
    memset(fb, 0, sizeof(fb));
    for (int p = 0; p < 4; p++) oled_flush_page(p);
    memset(line_cache, 0, sizeof(line_cache));
}

/* --------------------------------------------------------------- servo */
static void servo_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = {
        .gpio_num = SERVO_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}

static void servo_set(int deg)
{
    uint32_t us = 500 + (uint32_t)deg * 1900 / 180;       /* SG90: ~0.5..2.4 ms */
    uint32_t duty = us * 16384 / 20000;                   /* 14-bit, 20 ms period */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

/* ---------------------------------------------------------- HC-SR04 */
static volatile int64_t  echo_rise;
static volatile uint32_t echo_us;

/* echo ISR: timestamps both edges, wakes the scan task on the falling edge */
static void IRAM_ATTR echo_isr(void *arg)
{
    int64_t now = esp_timer_get_time();
    if (gpio_get_level(ECHO_GPIO)) {
        echo_rise = now;
    } else {
        echo_us = (uint32_t)(now - echo_rise);
        BaseType_t hp = pdFALSE;
        vTaskNotifyGiveFromISR(scan_handle, &hp);
        portYIELD_FROM_ISR(hp);
    }
}

static int ping_cm(void)
{
    ulTaskNotifyTake(pdTRUE, 0);                           /* drop stale notification */
    gpio_set_level(TRIG_GPIO, 1);
    esp_rom_delay_us(10);                                  /* 10 us trigger pulse */
    gpio_set_level(TRIG_GPIO, 0);

    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(30)) == 0)  /* no echo: nothing in range */
        return NO_ECHO_CM;
    uint32_t us = echo_us;
    if (us > 25000) return NO_ECHO_CM;

    float temp = 25.0f;                                    /* speed of sound vs temperature */
    LOCK(); if (D.valid) temp = D.temp; UNLOCK();
    float speed = 331.3f + 0.606f * temp;                  /* m/s */
    return (int)(us * speed / 20000.0f + 0.5f);            /* round trip -> /2 */
}

static int measure_cm(void)                                /* median of 3 pings */
{
    int v[3];
    for (int i = 0; i < 3; i++) {
        v[i] = ping_cm();
        if (i < 2) vTaskDelay(pdMS_TO_TICKS(PING_GAP_MS));
    }
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2 - i; j++)
            if (v[j] > v[j + 1]) { int t = v[j]; v[j] = v[j + 1]; v[j + 1] = t; }
    return v[1];
}

/* ----------------------------------------------------------------- DHT11 */
static int wait_level(int level, int timeout_us)
{
    int64_t s = esp_timer_get_time();
    while (gpio_get_level(DHT_GPIO) != level)
        if (esp_timer_get_time() - s > timeout_us) return -1;
    return (int)(esp_timer_get_time() - s);
}

/* 0 = ok, 1..3 = no/bad response, 4 = checksum */
static int dht11_read(float *t, float *h)
{
    uint8_t d[5] = {0};
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

    gpio_set_direction(DHT_GPIO, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(DHT_GPIO, GPIO_PULLUP_ONLY);
    gpio_set_level(DHT_GPIO, 1);
    esp_rom_delay_us(1000);
    gpio_set_level(DHT_GPIO, 0);
    esp_rom_delay_us(20000);                               /* DHT11: >= 18 ms low */
    gpio_set_level(DHT_GPIO, 1);

    int err = 0;
    portENTER_CRITICAL(&mux);
    if (wait_level(0, 200) < 0)      err = 1;
    else if (wait_level(1, 150) < 0) err = 2;
    else if (wait_level(0, 150) < 0) err = 2;
    else {
        for (int i = 0; i < 40; i++) {
            if (wait_level(1, 100) < 0) { err = 3; break; }
            int hi = wait_level(0, 150);
            if (hi < 0) { err = 3; break; }
            d[i / 8] <<= 1;
            if (hi > 40) d[i / 8] |= 1;
        }
    }
    portEXIT_CRITICAL(&mux);

    if (err) return err;
    if (((d[0] + d[1] + d[2] + d[3]) & 0xFF) != d[4]) return 4;
    *h = d[0] + (d[1] & 0x0F) / 10.0f;
    *t = d[2] + (d[3] & 0x0F) / 10.0f;
    return 0;
}

/* ------------------------------------------------------------ outputs */
static volatile bool buzz_phase = true;
static volatile int  buzz_mode = -1;                       /* 0 off, 1 pulsing, 2 continuous */

static void buzz_timer_cb(TimerHandle_t t)                 /* toggles every 2 s */
{
    buzz_phase = !buzz_phase;
    if (buzz_mode == 1) gpio_set_level(BUZZER_GPIO, buzz_phase ? BUZZER_ON_LEVEL : !BUZZER_ON_LEVEL);
}

static void buzzer_mode(int m)
{
    if (g_mute) m = 0;
    if (m == buzz_mode) return;
    buzz_mode = m;
    if (m == 1) {
        buzz_phase = true;
        gpio_set_level(BUZZER_GPIO, BUZZER_ON_LEVEL);
        xTimerReset(buzz_timer, 0);                        /* 2 s on, 2 s off */
    } else {
        xTimerStop(buzz_timer, 0);
        gpio_set_level(BUZZER_GPIO, m == 2 ? BUZZER_ON_LEVEL : !BUZZER_ON_LEVEL);
    }
}

static void leds(bool blue, bool yellow, bool red)
{
    gpio_set_level(LED_BLUE_GPIO,   blue   ? LED_ON_LEVEL : !LED_ON_LEVEL);
    gpio_set_level(LED_YELLOW_GPIO, yellow ? LED_ON_LEVEL : !LED_ON_LEVEL);
    gpio_set_level(LED_RED_GPIO,    red    ? LED_ON_LEVEL : !LED_ON_LEVEL);
}

/* ------------------------------------------------------------ ISRs */
static void IRAM_ATTR btn_isr(void *arg)
{
    static int64_t last[2] = {-1000000, -1000000};
    int i = (int)(intptr_t)arg;
    int64_t now = esp_timer_get_time();
    if (now - last[i] < DEBOUNCE_MS * 1000) return;        /* debounce */
    last[i] = now;
    BaseType_t hp = pdFALSE;
    xEventGroupSetBitsFromISR(eg, i == 0 ? EVT_BTN1 : EVT_BTN2, &hp);
    portYIELD_FROM_ISR(hp);
}

/* ------------------------------------------------------------ tasks */

/* Task 1: servo sweep + ultrasonic. Holds the servo while an object is near. */
static void scan_task(void *arg)
{
    int angle = 90, dir = 1;
    servo_set(angle);
    vTaskDelay(pdMS_TO_TICKS(600));
    bool parked = false;

    for (;;) {
        if (!g_armed) {                                    /* disarmed: park the servo, report nothing */
            if (!parked) { angle = 90; servo_set(angle); parked = true; }
            vTaskDelay(pdMS_TO_TICKS(200));
            sample_t off = { 90, NO_ECHO_CM };
            xQueueSend(sample_q, &off, 0);
            continue;
        }
        parked = false;
        if (!g_hold) {
            angle += dir * SERVO_STEP_DEG;
            if (angle >= SERVO_MAX_DEG) { angle = SERVO_MAX_DEG; dir = -1; }
            if (angle <= SERVO_MIN_DEG) { angle = SERVO_MIN_DEG; dir = 1; }
            servo_set(angle);
            vTaskDelay(pdMS_TO_TICKS(SERVO_SETTLE_MS));
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        sample_t s = { angle, measure_cm() };
        xQueueSend(sample_q, &s, 0);                       /* never wait for the state task */
    }
}

/* Task 2: state machine (SCANNING -> WARNING -> ALERT -> CRITICAL) */
static void state_task(void *arg)
{
    level_t level = LV_SCAN;
    int64_t alert_since = 0, gone_since = 0;
    sample_t s;

    for (;;) {
        xQueueReceive(sample_q, &s, portMAX_DELAY);
        if (!g_armed) {                                    /* disarmed: back to idle */
            level = LV_SCAN; gone_since = 0; alert_since = 0;
            g_hold = false; g_level = LV_SCAN; g_gone_s = -1; g_crit_s = -1;
            g_dist = NO_ECHO_CM; g_angle = s.angle;
            xEventGroupSetBits(eg, EVT_REFRESH);
            continue;
        }
        int64_t now = esp_timer_get_time();
        int d = s.dist_cm;

        /* hysteresis: once in a zone, stay until 3 cm past its edge */
        int warn = g_warn_cm, alert = g_alert_cm;
        if (alert >= warn) alert = warn - 1;               /* alert zone must be inside the warning zone */
        bool near30 = (level >= LV_WARN)  ? d < warn + HYST_CM  : d < warn;
        bool near15 = (level >= LV_ALERT) ? d < alert + HYST_CM : d < alert;
        level_t old = level;

        if (near30) {
            gone_since = 0;
            if (level != LV_CRIT) {                        /* CRITICAL is latched */
                if (near15) {
                    if (level < LV_ALERT) { level = LV_ALERT; alert_since = now; }
                    else if (now - alert_since >= (int64_t)CRIT_MS * 1000) level = LV_CRIT;
                } else {
                    level = LV_WARN;
                    alert_since = 0;
                }
            }
        } else if (level != LV_SCAN) {                     /* object gone: 10 s countdown */
            if (!gone_since) gone_since = now;
            else if (now - gone_since >= (int64_t)CLEAR_MS * 1000) {
                level = LV_SCAN; gone_since = 0; alert_since = 0;
            }
        }

        g_gone_s = gone_since ? (int)((CLEAR_MS - (now - gone_since) / 1000 + 999) / 1000) : -1;
        g_crit_s = (level == LV_ALERT && alert_since)
                 ? (int)((CRIT_MS - (now - alert_since) / 1000 + 999) / 1000) : -1;
        g_dist = d;
        g_angle = s.angle;
        g_hold = (level != LV_SCAN);
        g_level = level;

        if (level != old) {
            printf("[STATE] level %d -> %d  (dist %d cm, angle %d)\n", old, level, d, s.angle);
            if (level == LV_CRIT) {
                char m[96];
                snprintf(m, sizeof(m), "Warning! Intruder at %d cm, angle %d deg, for %d s",
                         d, s.angle, CRIT_MS / 1000);
                sentry_notify(m);
            }
        }
        xEventGroupSetBits(eg, EVT_REFRESH);
    }
}

/* Task 3: temperature. Reads the DHT11 every 2 s, or acts at once when notified (button 2). */
static void temp_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));                       /* DHT11 power-up settle */
    for (;;) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000)) == 0) {   /* timeout = periodic read */
            float t, h;
            int rc = dht11_read(&t, &h);
            if (rc == 0) {
                LOCK(); D.temp = t; D.hum = h; D.valid = true; UNLOCK();
            } else {
                printf("[DHT] read error %d\n", rc);
            }
        }
        int64_t now = esp_timer_get_time();
        LOCK();
        bool fake = now < D.fake_until;
        float shown = fake ? FAKE_TEMP_C : D.temp;
        bool high = (fake || D.valid) && shown > TEMP_HIGH_C;
        D.shown = shown;
        UNLOCK();

        if (high != g_temp_alarm) {
            g_temp_alarm = high;
            if (high) {
                char m[96];
                snprintf(m, sizeof(m), "Warning! High Temperature Detected: %.0fC", shown);
                sentry_notify(m);
            }
            else      printf("[TEMP] back to normal\n");
        }
        xEventGroupSetBits(eg, EVT_REFRESH);
    }
}

/* Task 4: buttons (woken by the button ISRs through the event group) */
static void button_task(void *arg)
{
    for (;;) {
        EventBits_t b = xEventGroupWaitBits(eg, EVT_BTN1 | EVT_BTN2, pdTRUE, pdFALSE, portMAX_DELAY);
        int64_t now = esp_timer_get_time();
        if (b & EVT_BTN1) {
            LOCK();
            D.show_until = now + (int64_t)SHOW_MS * 1000;
            if (D.valid) printf("[BTN1] Temperature %.1f C, Humidity %.0f %%\n", D.temp, D.hum);
            else         printf("[BTN1] no reading yet\n");
            UNLOCK();
        }
        if (b & EVT_BTN2) {
            LOCK(); D.fake_until = now + (int64_t)FAKE_MS * 1000; UNLOCK();
            printf("[BTN2] fake high temperature for %d s\n", FAKE_MS / 1000);
            xTaskNotifyGive(temp_handle);                  /* evaluate immediately */
        }
        xEventGroupSetBits(eg, EVT_REFRESH);
    }
}

/* Task 5: outputs (LEDs, buzzer, OLED). The only task that draws on the OLED. */
static void output_task(void *arg)
{
    char l[24];
    for (;;) {
        xEventGroupWaitBits(eg, EVT_REFRESH, pdTRUE, pdFALSE, pdMS_TO_TICKS(200));

        level_t lv = g_level;
        bool ta = g_temp_alarm;

        /* LEDs and buzzer: a temperature alarm overrides the object stage */
        if (ta) {
            leds(false, false, true);  buzzer_mode(2);
        } else {
            switch (lv) {
            case LV_WARN:  leds(true, false, false);  buzzer_mode(1); break;
            case LV_ALERT: leds(false, true, false);  buzzer_mode(2); break;
            case LV_CRIT:  leds(false, false, true);  buzzer_mode(2); break;
            default:       leds(false, false, false); buzzer_mode(0); break;
            }
        }

        /* OLED */
        int64_t now = esp_timer_get_time();
        LOCK();
        float t = D.temp, h = D.hum, shown = D.shown;
        bool valid = D.valid, show = now < D.show_until;
        UNLOCK();

        const char *title = ta ? "HIGH TEMP ALERT!" : !g_armed ? "SENTRY DISARMED" :
                            lv == LV_SCAN ? "SCANNING" : lv == LV_WARN ? "WARNING" :
                            lv == LV_ALERT ? "ALERT" : "CRITICAL!";
        oled_text(0, title);

        if (g_dist >= NO_ECHO_CM) snprintf(l, sizeof(l), "Dist: --- Ang:%d", g_angle);
        else                      snprintf(l, sizeof(l), "Dist:%dcm Ang:%d", g_dist, g_angle);
        oled_text(1, l);

        if (!g_armed)
            snprintf(l, sizeof(l), "Servo parked");
        else if (lv != LV_SCAN && g_gone_s >= 0)
            snprintf(l, sizeof(l), "Gone, reset in %ds", g_gone_s);
        else if (lv == LV_SCAN)  snprintf(l, sizeof(l), "No object close");
        else if (lv == LV_WARN)  snprintf(l, sizeof(l), "Within %dcm", g_warn_cm);
        else if (lv == LV_ALERT) snprintf(l, sizeof(l), "Within %dcm %ds", g_alert_cm, g_crit_s < 0 ? 0 : g_crit_s);
        else                     snprintf(l, sizeof(l), "Notification sent");
        oled_text(2, l);

        if (ta)                  snprintf(l, sizeof(l), "Temp:%.0fC HIGH!", shown);
        else if (show && valid)  snprintf(l, sizeof(l), "T:%.1fC H:%.0f%%", t, h);
        else if (show)           snprintf(l, sizeof(l), "No temp reading");
        else                     snprintf(l, sizeof(l), "FW v" SENTRY_VERSION);
        oled_text(3, l);
    }
}

/* ------------------------------------------------------------ main */
void sentry_start(void)
{
    /* outputs */
    const int outs[] = { BUZZER_GPIO, LED_BLUE_GPIO, LED_YELLOW_GPIO, LED_RED_GPIO, TRIG_GPIO };
    for (size_t i = 0; i < sizeof(outs) / sizeof(outs[0]); i++) {
        gpio_reset_pin(outs[i]);
        gpio_set_direction(outs[i], GPIO_MODE_OUTPUT);
        gpio_set_level(outs[i], 0);
    }
    leds(false, false, false);
    gpio_set_level(BUZZER_GPIO, !BUZZER_ON_LEVEL);

    oled_init();
    servo_init();

    sample_q   = xQueueCreate(5, sizeof(sample_t));
    eg         = xEventGroupCreate();
    data_mutex = xSemaphoreCreateMutex();
    buzz_timer = xTimerCreate("buzz", pdMS_TO_TICKS(2000), pdTRUE, NULL, buzz_timer_cb);
    configASSERT(sample_q && eg && data_mutex && buzz_timer);

    oled_text(0, "Sentry starting");

    xTaskCreate(output_task, "output", 4096, NULL, 3, NULL);
    xTaskCreate(button_task, "button", 3072, NULL, 7, NULL);
    xTaskCreate(state_task,  "state",  4096, NULL, 5, NULL);
    xTaskCreate(scan_task,   "scan",   4096, NULL, 4, &scan_handle);
    xTaskCreatePinnedToCore(temp_task, "temp", 4096, NULL, 3, &temp_handle, CORE_B);

    /* interrupts last, so the task handles above already exist */
    esp_err_t isr_err = gpio_install_isr_service(0);     /* the RainMaker button driver may have installed it */
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(isr_err);

    gpio_config_t echo = { .pin_bit_mask = 1ULL << ECHO_GPIO, .mode = GPIO_MODE_INPUT,
                           .intr_type = GPIO_INTR_ANYEDGE };
    gpio_config(&echo);
    gpio_config_t btn = { .pin_bit_mask = (1ULL << BTN1_GPIO) | (1ULL << BTN2_GPIO),
                          .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE,
                          .intr_type = GPIO_INTR_NEGEDGE };
    gpio_config(&btn);

    ESP_ERROR_CHECK(gpio_isr_handler_add(ECHO_GPIO, echo_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BTN1_GPIO, btn_isr, (void *)0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BTN2_GPIO, btn_isr, (void *)1));

    printf("Sentry started\n");
}

/* ------------------------------------------------------------ cloud interface (see sentry.h) */
__attribute__((weak)) void sentry_notify(const char *msg)
{
    printf("[NOTIFY-SIM] %s\n", msg);
}

void sentry_get_status(sentry_status_t *st)
{
    st->level = (int)g_level;
    st->dist = g_dist;
    st->angle = g_angle;
    st->armed = g_armed;
    st->temp_alarm = g_temp_alarm;
    LOCK();
    st->temp = D.shown;
    st->temp_valid = D.valid || (esp_timer_get_time() < D.fake_until);
    UNLOCK();
}

void sentry_set_armed(bool armed)
{
    if (g_armed == armed) return;
    g_armed = armed;
    printf("[CLOUD] sentry %s\n", armed ? "ARMED" : "DISARMED");
    if (eg) xEventGroupSetBits(eg, EVT_REFRESH);
}

void sentry_set_mute(bool mute)  { g_mute = mute;   printf("[CLOUD] mute %d\n", mute); }
void sentry_set_warn_cm(int cm)  { g_warn_cm = cm;  printf("[CLOUD] warning distance %d cm\n", cm); }
void sentry_set_alert_cm(int cm) { g_alert_cm = cm; printf("[CLOUD] alert distance %d cm\n", cm); }
