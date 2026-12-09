// Runtime power-save switch. See app_power.h.
#include "app_power.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#if CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "app_ble_spp.h"

static const char *TAG = "power";
static bool s_enabled = true;

#if CONFIG_PM_ENABLE
// Held while power save is OFF: pins the clock at max_freq_mhz, which together
// with light_sleep_enable = false in apply() gives the stock always-on behaviour.
static esp_pm_lock_handle_t s_cpu_lock = NULL;
static bool s_cpu_lock_held = false;

static void hold_cpu_lock(bool hold) {
    if (hold == s_cpu_lock_held) {
        return;
    }
    if (hold) {
        esp_pm_lock_acquire(s_cpu_lock);
    } else {
        esp_pm_lock_release(s_cpu_lock);
    }
    s_cpu_lock_held = hold;
}
#endif

static bool s_full_speed_hold = false;
static bool s_link_busy_hold = false;
static bool s_host_hold = false;
// The holds and s_enabled change from the UART, BLE and esp_timer tasks.
static SemaphoreHandle_t s_hold_mutex = NULL;

static bool any_hold(void) {
    return s_full_speed_hold || s_link_busy_hold || s_host_hold;
}

// DFS + light sleep on (save) or the always-on clock (!save)
static esp_err_t apply_pm(bool save) {
#if CONFIG_PM_ENABLE
    // CONFIG_PM_DFS_INIT_AUTO configured DFS (max = default CPU clock, min = the
    // crystal) with light sleep off; this is the only place that reconfigures it.
    esp_pm_config_t cfg = {
        .max_freq_mhz = save ? APP_POWER_SAVE_CPU_MHZ : CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = CONFIG_XTAL_FREQ,
#if CONFIG_FREERTOS_USE_TICKLESS_IDLE
        .light_sleep_enable = save,
#endif
    };
    esp_err_t err = esp_pm_configure(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_pm_configure failed: %s", esp_err_to_name(err));
        return err;
    }
    hold_cpu_lock(!save);
#else
    (void)save;
#endif
    return ESP_OK;
}

esp_err_t app_power_init(bool enabled) {
    s_hold_mutex = xSemaphoreCreateMutex();
    if (s_hold_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }
#if CONFIG_PM_ENABLE
    esp_err_t err = esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "pwrsave_off", &s_cpu_lock);
    if (err != ESP_OK) {
        return err;
    }
#endif
    return app_power_set_enabled(enabled) == ESP_OK ? ESP_OK : ESP_FAIL;
}

esp_err_t app_power_set_enabled(bool enabled) {
    if (s_hold_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_hold_mutex, portMAX_DELAY);
    esp_err_t err = apply_pm(enabled && !any_hold());
    if (err == ESP_OK) {
        s_enabled = enabled;
    }
    xSemaphoreGive(s_hold_mutex);
    if (err != ESP_OK) {
        return err;
    }
    app_ble_set_adv_low_duty(enabled);
    ESP_LOGI(TAG, "power save %s", enabled ? "on" : "off");
    return ESP_OK;
}

bool app_power_get_enabled(void) {
    return s_enabled;
}

// Sets one hold flag and applies the result of all of them.
static esp_err_t set_hold(bool *flag, bool hold) {
    if (s_hold_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_hold_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    if (hold != *flag) {
        *flag = hold;
        err = apply_pm(s_enabled && !any_hold());
    }
    xSemaphoreGive(s_hold_mutex);
    return err;
}

esp_err_t app_power_hold_full_speed(bool hold) {
    return set_hold(&s_full_speed_hold, hold);
}

esp_err_t app_power_hold_link_busy(bool hold) {
    return set_hold(&s_link_busy_hold, hold);
}

esp_err_t app_power_hold_host(bool hold) {
    return set_hold(&s_host_hold, hold);
}
