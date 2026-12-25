#include "four_wheel_drive.h"

#include <driver/ledc.h>
#include <esp_log.h>

#include "config.h"

namespace {
constexpr char kTag[] = "N20";
constexpr auto kMode = LEDC_LOW_SPEED_MODE;
constexpr auto kTimer = LEDC_TIMER_0;
constexpr auto kResolution = LEDC_TIMER_10_BIT;
constexpr int kPeriod = 1 << kResolution;
constexpr int64_t kReverseDelayUs = 100000;

struct Wheel {
    gpio_num_t in1, in2;
    bool left, invert;
};
constexpr Wheel kWheels[] = {
    {MOTOR_A_IN1_GPIO, MOTOR_A_IN2_GPIO, true,  MOTOR_A_INVERT},
    {MOTOR_B_IN1_GPIO, MOTOR_B_IN2_GPIO, false, MOTOR_B_INVERT},
    {MOTOR_C_IN1_GPIO, MOTOR_C_IN2_GPIO, true,  MOTOR_C_INVERT},
    {MOTOR_D_IN1_GPIO, MOTOR_D_IN2_GPIO, false, MOTOR_D_INVERT},
};
constexpr int kChannels = 2 * (sizeof(kWheels) / sizeof(Wheel));
static_assert(kChannels <= LEDC_CHANNEL_MAX);

esp_err_t InitPwm() {
    ledc_timer_config_t timer{};
    timer.speed_mode = kMode;
    timer.timer_num = kTimer;
    timer.duty_resolution = kResolution;
    timer.freq_hz = 20000;
    timer.clk_cfg = LEDC_AUTO_CLK;
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;

    for (int i = 0; i < kChannels; ++i) {
        const auto& wheel = kWheels[i / 2];
        ledc_channel_config_t channel{};
        channel.gpio_num = (i % 2 == 0) ? wheel.in1 : wheel.in2;
        channel.channel = static_cast<ledc_channel_t>(i);
        channel.speed_mode = kMode;
        channel.timer_sel = kTimer;
        channel.duty = 0;
        err = ledc_channel_config(&channel);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

// PWMA/B and STBY are strapped high. Hold one IN high, PWM the other:
// low = drive, high = short brake. A stopped wheel has both inputs low.
struct Inputs {
    ledc_channel_t high;
    ledc_channel_t pwm;
};

Inputs WheelInputs(int index, bool reverse) {
    const bool swap = reverse != kWheels[index].invert;
    return {static_cast<ledc_channel_t>(2 * index + (swap ? 1 : 0)),
            static_cast<ledc_channel_t>(2 * index + (swap ? 0 : 1))};
}

esp_err_t RunWheel(int index, int permille) {
    const auto [high, pwm] = WheelInputs(index, permille < 0);
    const int speed = permille < 0 ? -permille : permille;
    const int brake_ticks = ((1000 - speed) * kPeriod + 500) / 1000;
    esp_err_t err = ledc_stop(kMode, high, 1);  // Constant high, including 100% drive.
    if (err == ESP_OK) err = ledc_set_duty(kMode, pwm, brake_ticks);
    if (err == ESP_OK) err = ledc_update_duty(kMode, pwm);
    return err;
}
}  // namespace

esp_err_t FourWheelDrive::Init() {
    const auto err = InitPwm();
    if (err != ESP_OK) return err;
    esp_timer_create_args_t args{};
    args.callback = [](void* arg) { static_cast<FourWheelDrive*>(arg)->OnTimer(); };
    args.arg = this;
    args.name = "n20_drive";
    return esp_timer_create(&args, &timer_);
}

esp_err_t FourWheelDrive::Move(std::string_view direction, int speed_percent, int duration_ms) {
    if (speed_percent < 1 || speed_percent > 100 ||
        duration_ms < kMinDurationMs || duration_ms > kMaxDurationMs) {
        return ESP_ERR_INVALID_ARG;
    }
    // Resolve half of an odd percentage before rounding to PWM ticks.
    int left = speed_percent * 10;
    int right = left;
    if (direction == "backward" || direction == "后退") {
        left = right = -speed_percent * 10;
    } else if (direction == "turn_around" || direction == "掉头" || direction == "调头") {
        right = -right;
    } else if (direction == "left" || direction == "左转") {
        left /= 2;
    } else if (direction == "right" || direction == "右转") {
        right /= 2;
    } else if (direction != "forward" && direction != "前进") {
        return ESP_ERR_INVALID_ARG;
    }

    std::lock_guard<std::mutex> guard(mutex_);
    if (!timer_ || !online_ || button_held_) return ESP_ERR_INVALID_STATE;
    StopLocked();
    left_permille_ = left;
    right_permille_ = right;
    duration_ms_ = duration_ms;
    const int64_t wait_us = last_stop_us_ + kReverseDelayUs - esp_timer_get_time();
    const bool reversing = last_left_reverse_ != (left < 0) || last_right_reverse_ != (right < 0);
    if (last_stop_us_ && reversing && wait_us > 0) {
        const auto err = esp_timer_start_once(timer_, wait_us);
        if (err == ESP_OK) phase_ = Phase::Reversing;
        return err;
    }
    return StartLocked();
}

esp_err_t FourWheelDrive::StartLocked() {
    // Arm the local stop before driving. No network or application loop needed at expiry.
    auto err = esp_timer_start_once(timer_, duration_ms_ * 1000LL);
    if (err != ESP_OK) return err;
    phase_ = Phase::Driving;
    for (int i = 0; i < kChannels / 2; ++i) {
        err = RunWheel(i, kWheels[i].left ? left_permille_ : right_permille_);
        if (err != ESP_OK) {
            StopLocked();
            return err;
        }
    }
    ESP_LOGI(kTag, "left=%d.%d%% right=%d.%d%% duration=%d ms",
             left_permille_ / 10, left_permille_ % 10,
             right_permille_ / 10, right_permille_ % 10, duration_ms_);
    return ESP_OK;
}

void FourWheelDrive::StopLocked() {
    if (phase_ == Phase::Idle) return;
    esp_timer_stop(timer_);  // May already have expired.
    if (phase_ == Phase::Driving) {
        last_left_reverse_ = left_permille_ < 0;
        last_right_reverse_ = right_permille_ < 0;
        for (int i = 0; i < kChannels / 2; ++i) {
            // Drop the modulated input first to avoid a momentary reverse pulse.
            const auto [high, pwm] = WheelInputs(i, kWheels[i].left ? last_left_reverse_ : last_right_reverse_);
            ledc_stop(kMode, pwm, 0);
            ledc_stop(kMode, high, 0);
        }
        last_stop_us_ = esp_timer_get_time();
    }
    phase_ = Phase::Idle;
    ESP_LOGI(kTag, "stop");
}

void FourWheelDrive::OnTimer() {
    std::lock_guard<std::mutex> guard(mutex_);
    // A previous expiry may have been waiting on the lock while a new move rearmed it.
    if (esp_timer_is_active(timer_)) return;
    if (phase_ == Phase::Reversing) {
        phase_ = Phase::Idle;
        const auto err = StartLocked();
        if (err != ESP_OK) ESP_LOGE(kTag, "Reverse failed: %s", esp_err_to_name(err));
    } else {
        StopLocked();
    }
}

void FourWheelDrive::Stop() {
    std::lock_guard<std::mutex> guard(mutex_);
    StopLocked();
}

void FourWheelDrive::SetOnline(bool online) {
    std::lock_guard<std::mutex> guard(mutex_);
    online_ = online;
    if (!online) StopLocked();
}

bool FourWheelDrive::SetStopButton(bool pressed) {
    std::lock_guard<std::mutex> guard(mutex_);
    button_held_ = pressed;
    const bool moving = phase_ != Phase::Idle;
    if (pressed) StopLocked();
    return moving;
}
