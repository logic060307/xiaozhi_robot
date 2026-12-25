#include <esp_log.h>
#include <esp_err.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <driver/gpio.h>
#include <esp_event.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "application.h"

#ifdef CONFIG_BOARD_TYPE_BREAD_COMPACT_WIFI_HEADLESS
#include "boards/bread-compact-wifi-headless/config.h"
#if BQ34Z100_SERVICE_MODE
#include "boards/bread-compact-wifi-headless/bq34z100_r2.h"
#endif
#endif

#define TAG "main"

extern "C" void app_main(void)
{
#if defined(CONFIG_BOARD_TYPE_BREAD_COMPACT_WIFI_HEADLESS) && BQ34Z100_SERVICE_MODE
    // Bench firmware only. Do not start the motors, RK power key, network or OTA.
    static Bq34z100R2 gauge;
    const auto result = gauge.RunService();
    ESP_LOGW(TAG, "BQ34Z100 service stopped (%s). No automatic retry.", esp_err_to_name(result));
    return;
#endif
    // Initialize NVS flash for WiFi configuration
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Erasing NVS flash to fix corruption");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize and run the application
    auto& app = Application::GetInstance();
    app.Initialize();
    app.Run();  // This function runs the main event loop and never returns
}
