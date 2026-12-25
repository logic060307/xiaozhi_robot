#pragma once

#include <esp_timer.h>

#include <mutex>
#include <string_view>

// Owned for the lifetime of the headless board. All commands are time-limited.
class FourWheelDrive {
public:
    static constexpr int kMinDurationMs = 100;
    static constexpr int kMaxDurationMs = 10000;

    esp_err_t Init();
    esp_err_t Move(std::string_view direction, int speed_percent, int duration_ms);
    void Stop();
    void SetOnline(bool online);
    bool SetStopButton(bool pressed);

private:
    enum class Phase { Idle, Reversing, Driving };
    std::mutex mutex_;
    esp_timer_handle_t timer_ = nullptr;
    bool online_ = false;
    bool button_held_ = false;
    Phase phase_ = Phase::Idle;
    int left_permille_ = 0;
    int right_permille_ = 0;
    int duration_ms_ = 0;
    bool last_left_reverse_ = false;
    bool last_right_reverse_ = false;
    int64_t last_stop_us_ = 0;

    esp_err_t StartLocked();
    void StopLocked();
    void OnTimer();
};
