#ifndef APP_POWER_H
#define APP_POWER_H

#include <stdbool.h>
#include "esp_err.h"

// Runtime power-save switch (APP_CMD_SET_SYS_POWER_SAVE), one knob for everything
// that trades responsiveness for idle current:
//
//   on  (default): DFS between the crystal and APP_POWER_SAVE_CPU_MHZ, automatic
//                  light sleep whenever no lock is held, BLE advertising at the
//                  low-duty interval (app_ble_spp.c).
//   off:           CPU pinned at CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, no light sleep,
//                  NimBLE's fast advertising: the stock firmware's behaviour.
//
// BLE controller modem sleep (CONFIG_BT_LE_SLEEP_ENABLE) is compile-time and stays
// on either way. The caller persists the setting (main_settings.c).

// CPU clock while power save is on. DFS only raises the clock while some lock is
// held (BLE events, UART transfers, WiFi), so this bounds the active phases
// rather than idle. 80 MHz keeps the 921600 baud link fed; a busy BLE link
// takes the full clock (app_power_hold_link_busy).
#define APP_POWER_SAVE_CPU_MHZ      80

// Create the locks and apply the initial state. Call before app_ble_start().
esp_err_t app_power_init(bool enabled);

// Switch at runtime. Restarts advertising if it is running, so the new interval
// applies at once. Does not persist the setting; on failure nothing changes.
esp_err_t app_power_set_enabled(bool enabled);

bool app_power_get_enabled(void);

// Full clock, no light sleep, while held, whatever the switch says; the switch
// itself and advertising are untouched. For OTA: under DFS + WiFi the UART drops
// chunks.
esp_err_t app_power_hold_full_speed(bool hold);

// Same, while BLE data moves: at 80 MHz pipelined BLE writes get lost.
esp_err_t app_power_hold_link_busy(bool hold);

// Same, on the host's request (APP_CMD_SET_SYS_FULL_SPEED_HOLD), e.g. while the
// PM5 flashes itself through this module.
esp_err_t app_power_hold_host(bool hold);

#endif // APP_POWER_H
