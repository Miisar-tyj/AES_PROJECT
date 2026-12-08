/* Sentry robot - RainMaker node
 *
 * Based on the RainMaker "switch" example. The sentry logic lives in sentry.c and runs
 * even when Wi-Fi or the cloud is down: sentry_start() is called BEFORE app_network_start(),
 * which blocks until Wi-Fi is connected.
 *
 * RainMaker devices:
 *   "Sentry"        Switch device. Power = Armed. This is what Alexa/Google turn on and off.
 *   "Sentry Status" Alert Level, Distance, Angle, Warning/Alert distance sliders, Buzzer Mute
 *   "Temperature"   Temperature sensor (DHT11), answers "what's the temperature"
 */

#include <string.h>
#include <math.h>
#include <inttypes.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <esp_log.h>
#include <esp_event.h>
#include <esp_timer.h>
#include <nvs_flash.h>

#include <esp_rmaker_core.h>
#include <esp_rmaker_standard_types.h>
#include <esp_rmaker_standard_params.h>
#include <esp_rmaker_standard_devices.h>
#include <esp_rmaker_schedule.h>
#include <esp_rmaker_scenes.h>
#include <esp_rmaker_console.h>
#include <esp_rmaker_ota.h>
#include <esp_rmaker_common_events.h>

#include <app_network.h>
#include <app_insights.h>

#include "app_priv.h"
#include "sentry.h"

static const char *TAG = "app_main";

#define NOTIFY_MSG_LEN      96
#define NOTIFY_COOLDOWN_US  (30LL * 1000000)   /* at most one push per 30 s */
/* RainMaker MQTT budget: every publish costs 1 unit, +1 unit is added every 5 s (starts at 100).
 * So all reporting together must average well below 1 message per 5 s. */
#define REPORT_PERIOD_US    (15LL * 1000000)   /* periodic status message */
#define MIN_GAP_US          (5LL * 1000000)    /* never report more often than this */
#define TEMP_PERIOD_US      (60LL * 1000000)   /* temperature costs 2 messages (time series) */

esp_rmaker_device_t *switch_device;            /* name kept: app_driver.c may refer to it */
static esp_rmaker_param_t *power_param;        /* Armed */
static esp_rmaker_param_t *p_level, *p_dist, *p_angle, *p_warn, *p_alert, *p_mute, *p_temp;

static QueueHandle_t notify_q;                 /* sentry tasks -> cloud task */

/* ---- overrides the weak function in sentry.c: queue the message, never block the sentry ---- */
void sentry_notify(const char *msg)
{
    char buf[NOTIFY_MSG_LEN];
    strlcpy(buf, msg, sizeof(buf));
    printf("[NOTIFY] queued: %s\n", buf);
    if (notify_q) xQueueSend(notify_q, buf, 0);
}

/* ---- commands from the phone app, Alexa or Google Home ---- */
static esp_err_t write_cb(const esp_rmaker_device_t *device, const esp_rmaker_param_t *param,
                          const esp_rmaker_param_val_t val, void *priv_data, esp_rmaker_write_ctx_t *ctx)
{
    if (ctx) {
        ESP_LOGI(TAG, "Write request via: %s", esp_rmaker_device_cb_src_to_str(ctx->src));
    }
    const char *name = esp_rmaker_param_get_name(param);

    if (strcmp(name, ESP_RMAKER_DEF_POWER_NAME) == 0) {
        app_driver_set_state(val.val.b);
        sentry_set_armed(val.val.b);
    } else if (strcmp(name, "Warning Distance") == 0) {
        sentry_set_warn_cm(val.val.i);
    } else if (strcmp(name, "Alert Distance") == 0) {
        sentry_set_alert_cm(val.val.i);
    } else if (strcmp(name, "Buzzer Mute") == 0) {
        sentry_set_mute(val.val.b);
    } else {
        return ESP_OK;                         /* e.g. the name parameter: handled by RainMaker */
    }
    esp_rmaker_param_update(param, val);
    return ESP_OK;
}

/* ---- cloud task: notifications, reporting, arm sync. Waits on a queue, never busy-waits. ---- */
static void cloud_task(void *arg)
{
    static const char *level_names[] = { "Clear", "Warning", "Alert", "Critical" };
    char msg[NOTIFY_MSG_LEN];
    int64_t last_notify = -NOTIFY_COOLDOWN_US;     /* first push is always allowed */
    int64_t last_report = 0, last_any = 0, last_temp_t = -TEMP_PERIOD_US;
    float last_temp = -1000.0f;
    int last_level = -1;
    bool last_ta = false;

    for (;;) {
        /* wakes when a notification is queued, or after 1 s to do the periodic work */
        if (xQueueReceive(notify_q, msg, pdMS_TO_TICKS(1000)) == pdTRUE) {
            int64_t now = esp_timer_get_time();
            if (now - last_notify >= NOTIFY_COOLDOWN_US) {
                esp_err_t e = esp_rmaker_raise_alert(msg);
                ESP_LOGI(TAG, "Push notification (%s): %s", esp_err_to_name(e), msg);
                last_notify = now;
            } else {
                ESP_LOGI(TAG, "Push suppressed (cooldown): %s", msg);
            }
        }

        /* the Armed switch can also be toggled by the BOOT button inside app_driver.c */
        esp_rmaker_param_val_t *pv = esp_rmaker_param_get_val(power_param);
        if (pv) sentry_set_armed(pv->val.b);

        sentry_status_t st;
        sentry_get_status(&st);

        /* Everything goes out in ONE message: params are only updated here, then reported together. */
        int64_t now = esp_timer_get_time();
        bool level_changed = (st.level != last_level || st.temp_alarm != last_ta);
        bool periodic = (now - last_report) >= REPORT_PERIOD_US;

        if ((level_changed || periodic) && (now - last_any) >= MIN_GAP_US) {
            if (level_changed) {
                const char *txt = st.temp_alarm ? "High Temperature" : level_names[st.level];
                esp_rmaker_param_update(p_level, esp_rmaker_str(txt));
                last_level = st.level;
                last_ta = st.temp_alarm;
            }
            esp_rmaker_param_update(p_dist, esp_rmaker_int(st.dist));
            esp_rmaker_param_update(p_angle, esp_rmaker_int(st.angle));
            if (st.temp_valid && (fabsf(st.temp - last_temp) >= 1.0f || (now - last_temp_t) >= TEMP_PERIOD_US)) {
                esp_rmaker_param_update(p_temp, esp_rmaker_float(st.temp));
                last_temp = st.temp;
                last_temp_t = now;
            }
            esp_rmaker_report_updated_params();      /* one publish for everything updated above */
            last_any = now;
            if (periodic) last_report = now;
        }
    }
}

/* ---- RainMaker / network / OTA events (connection recovery is handled by the stack; we log it) ---- */
static void event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == RMAKER_EVENT) {
        switch (event_id) {
            case RMAKER_EVENT_INIT_DONE:        ESP_LOGI(TAG, "RainMaker Initialised."); break;
            case RMAKER_EVENT_CLAIM_STARTED:    ESP_LOGI(TAG, "RainMaker Claim Started."); break;
            case RMAKER_EVENT_CLAIM_SUCCESSFUL: ESP_LOGI(TAG, "RainMaker Claim Successful."); break;
            case RMAKER_EVENT_CLAIM_FAILED:     ESP_LOGI(TAG, "RainMaker Claim Failed."); break;
            default: break;
        }
    } else if (event_base == RMAKER_COMMON_EVENT) {
        switch (event_id) {
            case RMAKER_EVENT_REBOOT:           ESP_LOGI(TAG, "Rebooting in %d seconds.", *((uint8_t *)event_data)); break;
            case RMAKER_EVENT_WIFI_RESET:       ESP_LOGI(TAG, "Wi-Fi credentials reset."); break;
            case RMAKER_EVENT_FACTORY_RESET:    ESP_LOGI(TAG, "Node reset to factory defaults."); break;
            case RMAKER_MQTT_EVENT_CONNECTED:   ESP_LOGI(TAG, "MQTT Connected."); break;
            case RMAKER_MQTT_EVENT_DISCONNECTED: ESP_LOGI(TAG, "MQTT Disconnected."); break;
            default: break;
        }
    } else if (event_base == APP_NETWORK_EVENT) {
        switch (event_id) {
            case APP_NETWORK_EVENT_QR_DISPLAY:  ESP_LOGI(TAG, "Provisioning QR : %s", (char *)event_data); break;
            case APP_NETWORK_EVENT_PROV_TIMEOUT: ESP_LOGI(TAG, "Provisioning Timed Out."); break;
            case APP_NETWORK_EVENT_PROV_RESTART: ESP_LOGI(TAG, "Provisioning has restarted due to failures."); break;
            default: break;
        }
    } else if (event_base == RMAKER_OTA_EVENT) {
        switch (event_id) {
            case RMAKER_OTA_EVENT_STARTING:     ESP_LOGI(TAG, "Starting OTA."); break;
            case RMAKER_OTA_EVENT_SUCCESSFUL:   ESP_LOGI(TAG, "OTA successful."); break;
            case RMAKER_OTA_EVENT_FAILED:       ESP_LOGI(TAG, "OTA Failed."); break;
            case RMAKER_OTA_EVENT_REQ_FOR_REBOOT: ESP_LOGI(TAG, "OTA image downloaded. Reboot to apply."); break;
            default: break;
        }
    }
}

/* helper: add a custom parameter to a device */
static esp_rmaker_param_t *add_param(esp_rmaker_device_t *dev, const char *name, const char *type,
                                     esp_rmaker_param_val_t val, uint8_t props, const char *ui)
{
    esp_rmaker_param_t *p = esp_rmaker_param_create(name, type, val, props);
    if (ui) esp_rmaker_param_add_ui_type(p, ui);
    esp_rmaker_device_add_param(dev, p);
    return p;
}

void app_main()
{
    esp_rmaker_console_init();
    app_driver_init();                          /* BOOT button: 3 s = Wi-Fi reset, 10 s = factory reset */
    app_driver_set_state(DEFAULT_POWER);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* start the sentry first: it must keep working with no Wi-Fi */
    notify_q = xQueueCreate(4, NOTIFY_MSG_LEN);
    configASSERT(notify_q);
    sentry_start();

    app_network_init();

    ESP_ERROR_CHECK(esp_event_handler_register(RMAKER_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(RMAKER_COMMON_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(APP_NETWORK_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(RMAKER_OTA_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));

    esp_rmaker_config_t rainmaker_cfg = {
        .enable_time_sync = false,
        .local_only = !app_network_provides_network(),
    };
    esp_rmaker_node_t *node = esp_rmaker_node_init(&rainmaker_cfg, "Sentry Robot", "Sentry");
    if (!node) {
        ESP_LOGE(TAG, "Could not initialise node. Aborting!!!");
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        abort();
    }

    /* Device 1: "Sentry" switch. Power = Armed. */
    switch_device = esp_rmaker_device_create("Sentry", ESP_RMAKER_DEVICE_SWITCH, NULL);
    esp_rmaker_device_add_cb(switch_device, write_cb, NULL);
    esp_rmaker_device_add_param(switch_device, esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, "Sentry"));
    power_param = esp_rmaker_power_param_create(ESP_RMAKER_DEF_POWER_NAME, DEFAULT_POWER);
    esp_rmaker_device_add_param(switch_device, power_param);
    esp_rmaker_device_assign_primary_param(switch_device, power_param);
    esp_rmaker_node_add_device(node, switch_device);

    /* Device 2: "Sentry Status" */
    esp_rmaker_device_t *status_device = esp_rmaker_device_create("Sentry Status", ESP_RMAKER_DEVICE_OTHER, NULL);
    esp_rmaker_device_add_cb(status_device, write_cb, NULL);
    esp_rmaker_device_add_param(status_device, esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, "Sentry Status"));

    p_level = add_param(status_device, "Alert Level", "custom.param.alert_level",
                        esp_rmaker_str("Clear"), PROP_FLAG_READ, ESP_RMAKER_UI_TEXT);
    p_dist  = add_param(status_device, "Distance", "custom.param.distance",
                        esp_rmaker_int(999), PROP_FLAG_READ, ESP_RMAKER_UI_TEXT);
    p_angle = add_param(status_device, "Angle", "custom.param.angle",
                        esp_rmaker_int(90), PROP_FLAG_READ, ESP_RMAKER_UI_TEXT);

    p_warn = add_param(status_device, "Warning Distance", "custom.param.warn_distance",
                       esp_rmaker_int(30), PROP_FLAG_READ | PROP_FLAG_WRITE, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(p_warn, esp_rmaker_int(10), esp_rmaker_int(200), esp_rmaker_int(5));

    p_alert = add_param(status_device, "Alert Distance", "custom.param.alert_distance",
                        esp_rmaker_int(15), PROP_FLAG_READ | PROP_FLAG_WRITE, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(p_alert, esp_rmaker_int(5), esp_rmaker_int(100), esp_rmaker_int(5));

    p_mute = add_param(status_device, "Buzzer Mute", "custom.param.mute",
                       esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_WRITE, ESP_RMAKER_UI_TOGGLE);

    esp_rmaker_device_assign_primary_param(status_device, p_level);
    esp_rmaker_node_add_device(node, status_device);

    /* Device 3: temperature sensor (DHT11) */
    esp_rmaker_device_t *temp_device = esp_rmaker_temp_sensor_device_create("Temperature", NULL, 25.0);
    p_temp = esp_rmaker_device_get_param_by_type(temp_device, ESP_RMAKER_PARAM_TEMPERATURE);
    esp_rmaker_node_add_device(node, temp_device);

    esp_rmaker_ota_enable_default();
    esp_rmaker_timezone_service_enable();
    esp_rmaker_schedule_enable();
    esp_rmaker_scenes_enable();
    app_insights_enable();                      /* needs CONFIG_ESP_INSIGHTS_ENABLED=y (later step) */

    esp_rmaker_start();

    xTaskCreate(cloud_task, "cloud", 4096, NULL, 3, NULL);

    err = app_network_set_custom_mfg_data(MFG_DATA_DEVICE_TYPE_SWITCH, MFG_DATA_DEVICE_SUBTYPE_SWITCH);
    err = app_network_start(POP_TYPE_RANDOM);   /* blocks until Wi-Fi connects; sentry already runs */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not start Wifi. Aborting!!!");
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        abort();
    }
}