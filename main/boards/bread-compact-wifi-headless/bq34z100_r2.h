#pragma once

#include <driver/i2c_master.h>

#include <array>
#include <cstdint>
#include <mutex>

#include "config.h"

class Bq34z100R2 {
public:
    esp_err_t Start(gpio_num_t scl, gpio_num_t sda);
    bool GetBatteryLevel(int& level, bool& charging, bool& discharging) const;
    // 估算值仅供语音提示，不能用于自动回充。
    bool GetVoltageEstimate(int& percent, int& pack_mv) const;

#if BQ34Z100_SERVICE_MODE
    esp_err_t RunService();
#endif

private:
    using Block = std::array<uint8_t, 32>;
    enum class Source { Unavailable, Gauge, Estimate };
    struct Reading {
        Source source = Source::Unavailable;
        int level = 0;
        int pack_mv = 0;
        int16_t current = 0;
        int64_t timestamp_us = 0;
    };
    struct Profile {
        uint16_t firmware = 0;
        uint16_t chemistry = 0;
        uint16_t pack_config = 0;
        uint16_t divider = 0;
        uint16_t flash_min_mv = 0;
        uint16_t design_mah = 0;
        uint8_t cells = 0;
        bool sealed = false;
        bool qen = false;
    };

    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t device_ = nullptr;
    mutable std::mutex lock_;
    Reading latest_{};

    esp_err_t Open(gpio_num_t scl, gpio_num_t sda);
    esp_err_t Send(const uint8_t* data, size_t size);
    esp_err_t ReadBytes(uint8_t reg, uint8_t* data, size_t size);
    esp_err_t ReadControl(uint16_t command, uint16_t& value);
    esp_err_t ReadBlock(uint8_t subclass, Block& block);
    esp_err_t ReadProfile(Profile& profile);

    esp_err_t Read(const Profile& profile, Reading& sample, bool log);
    Reading Latest() const;
    void Poll();

#if BQ34Z100_SERVICE_MODE
    esp_err_t Collect();
    esp_err_t EnableTracking(const Profile& p);
    esp_err_t ReadVoltage(const Profile& profile, int& mv);
    esp_err_t Measure(const Profile& profile, int& mv);
    esp_err_t Commit(uint8_t subclass, const Block& before, const Block& after, const Profile& profile,
                     int expected_mv);
    esp_err_t Init3S(const Profile& profile, const Block& data, const Block& state);
    esp_err_t Calibrate(const Profile& profile, int reference_mv);
    esp_err_t Service(const Profile& profile, int mode, int reference_mv);
#endif
};
