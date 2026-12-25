#include "rk3568_power_key.h"

#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>

#include "config.h"

namespace {
constexpr char kTag[] = "RK_PWR";
constexpr uint64_t kDelayUs = 500 * 1000;
constexpr uint64_t kHoldUs = 1000 * 1000;
esp_timer_handle_t timer = nullptr;

void OnTimer(void*) {
    static bool release_pending = false;
    if (!release_pending) {
        // 先安排松键。定时器无法启动时，保持低电平，不按键。
        const esp_err_t err = esp_timer_start_once(timer, kHoldUs);
        if (err == ESP_OK) {
            release_pending = true;
            if (gpio_set_level(RK3568_PWR_GPIO, 1) == ESP_OK) {
                ESP_LOGI(kTag, "PWR pressed");
            } else {
                gpio_set_level(RK3568_PWR_GPIO, 0);
                ESP_LOGE(kTag, "Failed to press PWR");
            }
            return;
        }
        ESP_LOGE(kTag, "Skipping press, release timer failed (%s)", esp_err_to_name(err));
    } else {
        if (gpio_set_level(RK3568_PWR_GPIO, 0) == ESP_OK) {
            ESP_LOGI(kTag, "PWR released");
        } else {
            // 让外部下拉电阻 R18 关断 Q4。
            gpio_set_direction(RK3568_PWR_GPIO, GPIO_MODE_INPUT);
            ESP_LOGE(kTag, "Failed to drive PWR low, falling back to R18");
        }
    }

    esp_timer_delete(timer);
    timer = nullptr;
}

esp_err_t ConfigurePowerKey() {
    // 预先写低输出锁存器，再使能输出，避免初始化时误按。
    esp_err_t err = gpio_set_level(RK3568_PWR_GPIO, 0);
    if (err != ESP_OK)
        return err;

    gpio_config_t cfg{};
    cfg.pin_bit_mask = 1ULL << RK3568_PWR_GPIO;
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
    err = gpio_config(&cfg);
    if (err != ESP_OK)
        return err;

    // 软件重启、看门狗复位和深睡唤醒时只释放按键。
    const auto reason = esp_reset_reason();
    if (reason != ESP_RST_POWERON) {
        ESP_LOGI(kTag, "PWR pulse skipped (reset reason %d)", static_cast<int>(reason));
        return ESP_OK;
    }

    esp_timer_create_args_t args{};
    args.callback = OnTimer;
    args.name = "rk_pwr";
    err = esp_timer_create(&args, &timer);
    if (err != ESP_OK)
        return err;

    err = esp_timer_start_once(timer, kDelayUs);
    if (err != ESP_OK) {
        esp_timer_delete(timer);
        timer = nullptr;
    }
    return err;
}
}  // namespace

esp_err_t InitRk3568PowerKey() {
    // 同一次启动中重复调用时，避免重置正在输出的脉冲或再次按键。
    static const esp_err_t result = ConfigurePowerKey();
    return result;
}
