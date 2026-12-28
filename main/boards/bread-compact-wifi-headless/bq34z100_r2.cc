#include "bq34z100_r2.h"

#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <cstring>

#include <esp_check.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
constexpr char kTag[] = "BQ34Z100";
constexpr uint8_t kAddress = 0x55;
constexpr uint8_t kSocRegister = 0x02;
constexpr uint8_t kData = 48, kRegisters = 64, kPower = 68, kState = 82, kCalibration = 104;
constexpr int kCapacity = BQ34Z100_DESIGN_CAPACITY_MAH;
constexpr int kFactoryDivider = 5000;
constexpr int kTimeoutMs = 100;
constexpr uint16_t kVoltSel = 1u << 11;
constexpr uint16_t kSealed = 1u << 13;
static_assert(BQ34Z100_REFERENCE_RAW_MV > 0, "Raw voltage reference must be positive");
constexpr int kPollMs = 2000;
constexpr int64_t kMaxAgeUs = 3LL * kPollMs * 1000;

uint16_t Le16(const uint8_t* p) { return p[0] | (p[1] << 8); }
uint16_t Be16(const uint8_t* p) { return (p[0] << 8) | p[1]; }

// 3S 电压粗估，超出曲线范围时不上报。
int EstimatePercent(int pack_mv) {
    constexpr int curve[] = {3500, 3640, 3760, 3880, 4000, 4200};
    for (int i = 0; i < 5; ++i) {
        int low = 3 * curve[i];
        int high = 3 * curve[i + 1];
        if (pack_mv >= low && pack_mv <= high) {
            return 20 * i + (20 * (pack_mv - low) + (high - low) / 2) / (high - low);
        }
    }
    return -1;
}

}  // namespace

esp_err_t Bq34z100R2::Open(gpio_num_t scl, gpio_num_t sda) {
    if (bus_) {
        return ESP_ERR_INVALID_STATE;
    }

    i2c_master_bus_config_t bus{};
    bus.i2c_port = I2C_NUM_0;
    bus.scl_io_num = scl;
    bus.sda_io_num = sda;
    bus.clk_source = I2C_CLK_SRC_DEFAULT;
    bus.glitch_ignore_cnt = 7;  // 已有外部上拉。
    esp_err_t err = i2c_new_master_bus(&bus, &bus_);
    if (err != ESP_OK) {
        return err;
    }

    i2c_device_config_t config{};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = kAddress;
    config.scl_speed_hz = 100000;
    config.scl_wait_us = 25000;
    err = i2c_master_bus_add_device(bus_, &config, &device_);
    if (err != ESP_OK) {
        i2c_del_master_bus(bus_);
        bus_ = nullptr;
    }
    return err;
}

esp_err_t Bq34z100R2::Start(gpio_num_t scl, gpio_num_t sda) {
    const auto err = Open(scl, sda);
    if (err != ESP_OK) return err;
    auto worker = [](void* arg) { static_cast<Bq34z100R2*>(arg)->Poll(); };
    if (xTaskCreate(worker, "bq34z100", 4096, this, 1, nullptr) == pdPASS) return ESP_OK;
    i2c_master_bus_rm_device(device_);
    device_ = nullptr;
    i2c_del_master_bus(bus_);
    bus_ = nullptr;
    return ESP_ERR_NO_MEM;
}

// 每次 STOP 后至少留 66 us。标准命令是小端，Data Flash 是大端。
esp_err_t Bq34z100R2::Send(const uint8_t* data, size_t size) {
    esp_rom_delay_us(100);
    return i2c_master_transmit(device_, data, size, kTimeoutMs);
}

esp_err_t Bq34z100R2::ReadBytes(uint8_t reg, uint8_t* data, size_t size) {
    esp_rom_delay_us(100);
    return i2c_master_transmit_receive(device_, &reg, 1, data, size, kTimeoutMs);
}

esp_err_t Bq34z100R2::ReadControl(uint16_t command, uint16_t& value) {
    if (command != 0 && command != 1 && command != 2 && command != 8) return ESP_ERR_INVALID_ARG;
    const uint8_t query[] = {0, static_cast<uint8_t>(command), 0};
    esp_err_t err = Send(query, sizeof(query));
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(3) + 1);
    uint8_t reply[2]{};
    err = ReadBytes(0, reply, sizeof(reply));
    if (err == ESP_OK) value = Le16(reply);
    return err;
}

esp_err_t Bq34z100R2::ReadBlock(uint8_t subclass, Block& block) {
    // 本板使用的字段均位于各子类的第 0 块。
    const uint8_t selectors[][2] = {{0x61, 0}, {0x3e, subclass}, {0x3f, 0}};
    for (const auto& sel : selectors) {
        const auto err = Send(sel, sizeof(sel));
        if (err != ESP_OK) return err;
        vTaskDelay(pdMS_TO_TICKS(3) + 1);
    }
    uint8_t checksum = 0;
    auto err = ReadBytes(0x40, block.data(), block.size());
    if (err != ESP_OK) return err;
    err = ReadBytes(0x60, &checksum, 1);
    if (err != ESP_OK) return err;
    for (uint8_t byte : block)
        checksum += byte;
    return checksum == 0xff ? ESP_OK : ESP_ERR_INVALID_CRC;
}

esp_err_t Bq34z100R2::ReadProfile(Profile& p) {
    p = {};
    uint16_t type = 0, status = 0, chemistry = 0;
    auto err = ReadControl(1, type);
    if (err != ESP_OK) return err;
    if (type != 0x0100) return ESP_ERR_INVALID_RESPONSE;
    if ((err = ReadControl(0, status)) != ESP_OK || (err = ReadControl(2, p.firmware)) != ESP_OK ||
        (err = ReadControl(8, chemistry)) != ESP_OK)
        return err;

    uint8_t scales[2]{}, cfg[4]{};
    if ((err = ReadBytes(0x20, scales, sizeof(scales))) != ESP_OK ||
        (err = ReadBytes(0x3a, cfg, sizeof(cfg))) != ESP_OK)
        return err;
    p.sealed = status & kSealed;
    p.chemistry = chemistry;
    p.qen = status & 1;
    p.pack_config = Le16(cfg);
    p.design_mah = Le16(cfg + 2);
    const bool external = p.pack_config & kVoltSel;
    ESP_LOGI(kTag,
             "Device=0x%04x FW=0x%04x ChemID=0x%04x sealed=%d QEN=%d VOLTSEL=%d TEMPS=%d "
             "VoltScale=%d CurrScale=%d DesignCapacity(raw)=%d",
             unsigned(type), unsigned(p.firmware), unsigned(chemistry), p.sealed, p.qen, external,
             p.pack_config & 1, scales[0], scales[1], p.design_mah);
    if (scales[0] != 1 || scales[1] != 1 || status == 0xffff || p.pack_config == 0xffff)
        return ESP_ERR_INVALID_RESPONSE;

    if (p.sealed) {
        // 密封时不能读配置块，用充电目标电压交叉检查串数。
        uint8_t cv[2]{};
        err = ReadBytes(0x30, cv, sizeof(cv));
        if (err != ESP_OK) return err;
        const int cells = external ? 3 : 1;
        const int mv = Le16(cv);
        return mv >= cells * 3800 && mv <= cells * 4250 ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
    }

    Block block{};
    err = ReadBlock(kRegisters, block);
    if (err != ESP_OK) return err;
    p.cells = block[7];
    if (!p.cells || Be16(block.data()) != p.pack_config) return ESP_ERR_INVALID_RESPONSE;
    err = ReadBlock(kCalibration, block);
    if (err != ESP_OK) return err;
    p.divider = Be16(&block[14]);
    // 门槛读不到时仍可显示电量，但禁止写入。
    if (ReadBlock(kPower, block) == ESP_OK) p.flash_min_mv = Be16(block.data());
    ESP_LOGI(kTag, "SeriesCells=%d VoltageDivider=%d FlashUpdateOK=%d mV", p.cells, p.divider,
             p.flash_min_mv);
    if (external && p.cells == 3 && p.divider == kFactoryDivider)
        ESP_LOGW(kTag, "3S voltage calibration pending");
    return ESP_OK;
}

esp_err_t Bq34z100R2::Read(const Profile& profile, Reading& sample, bool log) {
    sample = {};
    // 0x02 SOC, 0x03 MaxError, 0x04 RM, 0x06 FCC, 0x08 Voltage, 0x0a AverageCurrent.
    uint8_t bytes[10]{};
    auto err = ReadBytes(kSocRegister, bytes, sizeof(bytes));
    if (err != ESP_OK) return err;
    const unsigned soc = bytes[0], max_error = bytes[1];
    const unsigned remaining = Le16(bytes + 2), full = Le16(bytes + 4);
    const int mv = Le16(bytes + 6);
    const int16_t current = static_cast<int16_t>(Le16(bytes + 8));
    if (!mv || mv == 0xffff || soc > 100 || max_error > 100) return ESP_ERR_INVALID_RESPONSE;

    // 防止芯片单独复位后继续使用旧配置。
    uint8_t cfg[2]{};
    err = ReadBytes(0x3a, cfg, sizeof(cfg));
    if (err != ESP_OK) return err;
    if (Le16(cfg) != profile.pack_config) return ESP_ERR_INVALID_STATE;
    const bool external = (profile.pack_config & kVoltSel) != 0;
    const bool pack_range = mv >= 7500 && mv <= 12900;
    // 未校准的 3S 电压可能看起来正常，先排除出厂分压系数。
    const bool calibrated =
        profile.sealed || (profile.cells == 3 && profile.divider != 0 && profile.divider != 0xffff &&
                           profile.divider != kFactoryDivider);
    const bool native = external && pack_range && calibrated;
    if (native && profile.qen && full > 0 && full != 0xffff && remaining <= full && max_error > 0 &&
        max_error < 100 && profile.design_mah == kCapacity) {
        sample.source = Source::Gauge;
        sample.level = soc;
        sample.pack_mv = mv;
        sample.current = current;
    } else if (BQ34Z100_ENABLE_VOLTAGE_ESTIMATE) {
        int estimate_mv = 0;
        if (native) {
            estimate_mv = mv;
        } else if (!external && (profile.cells == 1 || profile.sealed) &&
                   (profile.sealed || profile.divider == kFactoryDivider)) {
            // 此板在 1S 模式下的单点换算，仅供语音估算。
            estimate_mv =
                (mv * BQ34Z100_REFERENCE_PACK_MV + BQ34Z100_REFERENCE_RAW_MV / 2) / BQ34Z100_REFERENCE_RAW_MV;
        }
        const int percent = EstimatePercent(estimate_mv);
        if (percent >= 0) {
            sample.source = Source::Estimate;
            sample.level = percent;
            sample.pack_mv = estimate_mv;
        }
    }

    const Reading previous = Latest();
    if (log || sample.source != previous.source || sample.level != previous.level) {
        ESP_LOGI(kTag, "rawSOC=%u%% Voltage=%d mV AvgCurrent=%d mA RM/FCC=%u/%u mAh MaxError=%u%%", soc, mv,
                 int(current), remaining, full, max_error);
        if (sample.source == Source::Gauge) {
            ESP_LOGI(kTag, "3S gauge SOC=%d%%", sample.level);
        } else if (sample.source == Source::Estimate) {
            ESP_LOGW(kTag, "3S voltage estimate only: ~%d mV, ~%d%% (not gauge SOC)", sample.pack_mv,
                     sample.level);
        } else {
            ESP_LOGW(kTag, "3S SOC unavailable, check series count, VOLTSEL and calibration");
        }
        if (profile.cells == 1 && mv < profile.flash_min_mv) {
            ESP_LOGW(kTag, "Read only: Voltage=%d mV < FlashUpdateOK=%u mV; no DF write attempted", mv,
                     unsigned(profile.flash_min_mv));
        }
    }
    sample.timestamp_us = esp_timer_get_time();
    return ESP_OK;
}

void Bq34z100R2::Poll() {
    vTaskDelay(pdMS_TO_TICKS(500));
    Profile profile{};
    unsigned ticks = 0;
    esp_err_t previous_error = ESP_OK;
    for (;;) {
        esp_err_t err = ESP_OK;
        if (ticks == 0) {
            err = i2c_master_probe(bus_, kAddress, kTimeoutMs);
            if (err == ESP_OK) err = ReadProfile(profile);
        }

        Reading sample{};
        if (err == ESP_OK) err = Read(profile, sample, ticks % 5 == 0);
        {
            std::lock_guard<std::mutex> guard(lock_);
            latest_ = err == ESP_OK ? sample : Reading{};
        }
        if (err != ESP_OK && err != previous_error) {
            ESP_LOGW(kTag, "Gauge 0x55 read/config check failed (%s), retrying", esp_err_to_name(err));
            // 配置读取失败时，原始值只打印到串口。
            uint8_t raw[10]{};
            if (ReadBytes(kSocRegister, raw, sizeof(raw)) == ESP_OK) {
                ESP_LOGW(kTag, "Unverified rawSOC=%u%% Voltage=%u mV AvgCurrent(raw)=%d", unsigned(raw[0]),
                         unsigned(Le16(raw + 6)), int(int16_t(Le16(raw + 8))));
            }
        }
        previous_error = err;
        // 每分钟及通信失败后刷新芯片配置。
        ticks = err == ESP_OK ? (ticks + 1) % 30 : 0;
        vTaskDelay(pdMS_TO_TICKS(kPollMs));
    }
}

Bq34z100R2::Reading Bq34z100R2::Latest() const {
    std::lock_guard<std::mutex> guard(lock_);
    if (esp_timer_get_time() - latest_.timestamp_us > kMaxAgeUs) return {};
    return latest_;
}

bool Bq34z100R2::GetBatteryLevel(int& level, bool& charging, bool& discharging) const {
    const Reading sample = Latest();
    if (sample.source != Source::Gauge) return false;
    level = sample.level;
    charging = sample.current > 0;
    discharging = sample.current < 0;
    return true;
}

bool Bq34z100R2::GetVoltageEstimate(int& percent, int& pack_mv) const {
    const Reading sample = Latest();
    if (sample.source != Source::Estimate) return false;
    percent = sample.level;
    pack_mv = sample.pack_mv;
    return true;
}

#if BQ34Z100_SERVICE_MODE
// 台架维护。正常固件不编入以下写入逻辑。
namespace {
constexpr int kVoltageToleranceMv = 35;
constexpr int kEnergyCwh = kCapacity * 111 / 100;  // 3S，每节标称 3.7 V
static_assert(kCapacity > 0 && kEnergyCwh <= 32767);

void PutBe16(uint8_t* p, uint16_t value) {
    p[0] = value >> 8;
    p[1] = value & 0xff;
}

esp_err_t ConfirmService() {
    // 上电时按住或按键卡死都不算确认，须先松开。
    gpio_config_t key{};
    key.pin_bit_mask = 1ULL << VOLUME_UP_BUTTON_GPIO;
    key.mode = GPIO_MODE_INPUT;
    key.pull_up_en = GPIO_PULLUP_ENABLE;
    auto err = gpio_config(&key);
    if (err != ESP_OK) return err;
    ESP_LOGW(kTag, "To write: release VOL+, then hold VOL+ (GPIO38) for 2 s and release within 60 s");
    bool armed = false;
    int pressed = 0;
    for (int i = 0; i < 600; ++i) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (gpio_get_level(VOLUME_UP_BUTTON_GPIO)) {
            if (pressed >= 21) return ESP_OK;
            armed = true;
            pressed = 0;
        } else if (armed) {
            ++pressed;
        }
    }
    ESP_LOGW(kTag, "Confirmation timeout. No DF write attempted");
    return ESP_ERR_TIMEOUT;
}
}  // namespace

// 开始前和每块写入前都检查真实的 Voltage()，禁止使用语音估算值。
esp_err_t Bq34z100R2::ReadVoltage(const Profile& p, int& mv) {
    uint8_t bytes[2]{};
    auto err = ReadBytes(0x08, bytes, sizeof(bytes));
    if (err != ESP_OK) return err;
    mv = Le16(bytes);
    if (p.flash_min_mv < 2800 || p.flash_min_mv > 4200 || mv < p.flash_min_mv + 150 || mv > 14000 ||
        (p.cells == 1 && (mv < 3000 || mv > 3450))) {
        ESP_LOGE(kTag, "DF blocked: Voltage()=%d mV, FlashUpdateOK=%d mV, cells=%d", mv, p.flash_min_mv,
                 p.cells);
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

esp_err_t Bq34z100R2::Measure(const Profile& p, int& mv) {
    int samples[3]{};
    for (int i = 0; i < 3; ++i) {
        if (i) vTaskDelay(pdMS_TO_TICKS(1100));
        auto err = ReadVoltage(p, samples[i]);
        if (err != ESP_OK) return err;
        ESP_LOGI(kTag, "Preflight Voltage()=%d mV, FlashUpdateOK=%d mV", samples[i], p.flash_min_mv);
    }
    auto [low, high] = std::minmax_element(samples, samples + 3);
    if (*high - *low > kVoltageToleranceMv) {
        ESP_LOGE(kTag, "Voltage unstable: %d..%d mV", *low, *high);
        return ESP_ERR_INVALID_STATE;
    }
    mv = (samples[0] + samples[1] + samples[2] + 1) / 3;
    return ESP_OK;
}

esp_err_t Bq34z100R2::Commit(uint8_t subclass, const Block& before, const Block& after, const Profile& p,
                             int expected_mv) {
    if (subclass != kData && subclass != kRegisters && subclass != kState && subclass != kCalibration)
        return ESP_ERR_INVALID_ARG;
    if (before == after) {
        ESP_LOGI(kTag, "DF %d already matches; skipped", subclass);
        return ESP_OK;
    }

    // 等待按键期间，芯片状态、供电和原始块都有可能变化。
    Block check{};
    int mv = 0;
    uint16_t status = 0;
    auto err = ReadControl(0, status);
    if (err != ESP_OK) return err;
    if (status & (kSealed | 1)) return ESP_ERR_INVALID_STATE;
    if ((err = ReadBlock(kPower, check)) != ESP_OK) return err;
    if (Be16(check.data()) != p.flash_min_mv) return ESP_ERR_INVALID_STATE;
    if ((err = ReadVoltage(p, mv)) != ESP_OK) return err;
    if (std::abs(mv - expected_mv) > kVoltageToleranceMv) return ESP_ERR_INVALID_STATE;
    if ((err = ReadBlock(subclass, check)) != ESP_OK) return err;
    if (check != before) return ESP_ERR_INVALID_STATE;

    ESP_LOGI(kTag, "DF %d block 0 before, writing at %d mV", subclass, mv);
    ESP_LOG_BUFFER_HEX(kTag, before.data(), before.size());

    // 只发送变更区间，校验和仍按整块 32 字节计算。
    size_t first = 0, last = after.size() - 1;
    while (before[first] == after[first])
        ++first;
    while (before[last] == after[last])
        --last;
    uint8_t payload[33]{};
    payload[0] = 0x40 + first;
    memcpy(payload + 1, &after[first], last - first + 1);
    uint8_t commit[] = {0x60, 0xff};
    for (auto byte : after)
        commit[1] -= byte;
    if ((err = Send(payload, last - first + 2)) != ESP_OK) return err;
    err = Send(commit, sizeof(commit));
    vTaskDelay(pdMS_TO_TICKS(400));  // ACK 早于实际写完，即使超时也不立即重试。
    if (err != ESP_OK) return err;

    // 切换窗口后再读，避免把缓存当成写入结果。
    if ((err = ReadBlock(kPower, check)) != ESP_OK) return err;
    if ((err = ReadBlock(subclass, check)) != ESP_OK) return err;
    ESP_RETURN_ON_FALSE(check == after, ESP_ERR_INVALID_RESPONSE, kTag, "DF %d verify failed", subclass);
    ESP_LOGI(kTag, "DF %d verified", subclass);
    return ESP_OK;
}

esp_err_t Bq34z100R2::Init3S(const Profile& p, const Block& data, const Block& state) {
    ESP_RETURN_ON_FALSE(p.cells == 1 && !(p.pack_config & kVoltSel) && p.divider == kFactoryDivider,
                        ESP_ERR_INVALID_STATE, kTag, "Mode 1 requires 1S, VOLTSEL=0, divider=5000");

    Block regs{};
    ESP_RETURN_ON_ERROR(ReadBlock(kRegisters, regs), kTag, "Read DF 64");
    if (Be16(regs.data()) != p.pack_config || regs[7] != p.cells) return ESP_ERR_INVALID_STATE;

    int mv = 0;
    auto err = Measure(p, mv);
    if (err != ESP_OK) return err;
    ESP_LOGW(kTag, "Set 3S, VOLTSEL=1, TEMPS=0, %d mAh, %d cWh, Qmax=%d", kCapacity, kEnergyCwh, kCapacity);
    if ((err = ConfirmService()) != ESP_OK) return err;
    if ((err = Measure(p, mv)) != ESP_OK) return err;

    // 以实读块为底稿，保留其他参数。最后才切换 BAT 输入范围。
    auto next = data;
    PutBe16(&next[11], kCapacity);
    PutBe16(&next[13], kEnergyCwh);
    ESP_RETURN_ON_ERROR(Commit(kData, data, next, p, mv), kTag, "Write DF 48");

    next = state;
    PutBe16(&next[0], kCapacity);
    ESP_RETURN_ON_ERROR(Commit(kState, state, next, p, mv), kTag, "Write DF 82");

    next = regs;
    PutBe16(&next[0], (p.pack_config | kVoltSel) & ~1u);
    next[7] = 3;
    ESP_RETURN_ON_ERROR(Commit(kRegisters, regs, next, p, mv), kTag, "Write DF 64");
    ESP_LOGW(kTag, "INIT VERIFIED. Power OFF now. Remove BAT bias before mode 2");
    return ESP_OK;
}

esp_err_t Bq34z100R2::Calibrate(const Profile& p, int reference_mv) {
    ESP_RETURN_ON_FALSE(p.cells == 3 && (p.pack_config & kVoltSel) && !(p.pack_config & 1),
                        ESP_ERR_INVALID_STATE, kTag, "Mode 2 requires external 3S, TEMPS=0");
    int mv = 0;
    auto err = Measure(p, mv);
    if (err != ESP_OK) return err;
    ESP_RETURN_ON_FALSE(reference_mv >= 10800 && reference_mv <= 12600, ESP_ERR_INVALID_ARG, kTag,
                        "Set BQ34Z100_CAL_REFERENCE_MV to measured XT30 mV (10800..12600)");

    // 直接按整包实测值修正，避免重复乘除串数。只接受本板 14:1 分压对应的范围。
    const int target = (p.divider * reference_mv + mv / 2) / mv;
    auto plausible = [](int x) { return (x >= 4400 && x <= 4930) || (x >= 13200 && x <= 14800); };
    ESP_LOGI(kTag, "XT30=%d mV Voltage()=%d mV VoltageDivider=%d -> %d", reference_mv, mv, p.divider, target);
    ESP_RETURN_ON_FALSE(plausible(target), ESP_ERR_INVALID_RESPONSE, kTag, "Check BAT divider and meter");

    if (p.divider == kFactoryDivider) {
        Block block{};
        ESP_RETURN_ON_ERROR(ReadBlock(kCalibration, block), kTag, "Read DF 104");
        if (Be16(&block[14]) != p.divider) return ESP_ERR_INVALID_STATE;
        if ((err = ConfirmService()) != ESP_OK) return err;
        int fresh = 0;
        if ((err = Measure(p, fresh)) != ESP_OK) return err;
        ESP_RETURN_ON_FALSE(std::abs(fresh - mv) <= 10, ESP_ERR_INVALID_STATE, kTag,
                            "Recheck meter: voltage drift");
        auto next = block;
        PutBe16(&next[14], target);
        ESP_RETURN_ON_ERROR(Commit(kCalibration, block, next, p, fresh), kTag, "Write DF 104");

        const uint8_t reset[] = {0, 0x41, 0};
        err = Send(reset, sizeof(reset));
        vTaskDelay(pdMS_TO_TICKS(3000));
        if (err != ESP_OK) return err;
        Profile applied{};
        ESP_RETURN_ON_ERROR(ReadProfile(applied), kTag, "Read after reset");
        ESP_RETURN_ON_FALSE(applied.divider == target && applied.pack_config == p.pack_config &&
                                applied.cells == 3 && applied.design_mah == kCapacity && !applied.qen &&
                                applied.flash_min_mv == p.flash_min_mv,
                            ESP_ERR_INVALID_RESPONSE, kTag, "Calibration lost after reset");
        if ((err = Measure(applied, mv)) != ESP_OK) return err;
    } else if (!plausible(p.divider)) {
        ESP_LOGE(kTag, "Unknown calibration; inspect in bqStudio");
        return ESP_ERR_INVALID_STATE;
    }

    // 已有校准值只复核，不重写。
    ESP_RETURN_ON_FALSE(std::abs(mv - reference_mv) <= kVoltageToleranceMv, ESP_ERR_INVALID_RESPONSE, kTag,
                        "CAL FAILED: %d vs %d mV", mv, reference_mv);
    ESP_LOGI(kTag, "CAL VERIFIED%s: %d vs %d mV", p.divider == kFactoryDivider ? "" : " after reboot", mv,
             reference_mv);
    return ESP_OK;
}

// 一次连续读出电压、平均电流和内部温度。用实际采样时刻，不补造漏掉的记录。
esp_err_t Bq34z100R2::Collect() {
    ESP_LOGW(kTag, "BQLOG: elapsed_ms,pack_mV,current_mA,die_temp_dC. Cell surface temperature required separately.");
    TickType_t wake = xTaskGetTickCount();
    const int64_t start = esp_timer_get_time();
    for (;;) {
        uint8_t buf[6]{};
        ESP_RETURN_ON_ERROR(ReadBytes(0x08, buf, sizeof(buf)), kTag, "Capture stopped: I2C");
        const int mv = Le16(buf);
        const int ma = static_cast<int16_t>(Le16(buf + 2));
        const int dk = Le16(buf + 4);
        ESP_RETURN_ON_FALSE(mv >= 7500 && mv <= 12900 && dk >= 2331 && dk <= 3582 &&
                            ma != -32768 && ma != 32767, ESP_ERR_INVALID_RESPONSE, kTag,
                            "Capture stopped: invalid sample %d mV %d mA %d dK", mv, ma, dk);
        const auto ms = (esp_timer_get_time() - start) / 1000;
        // Newlib nano only supports 32-bit integer formatting; milliseconds wrap after 49 days.
        printf("BQLOG,%u,%d,%d,%d\n", static_cast<unsigned>(ms), mv, ma, dk - 2732);
        fflush(stdout);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
    }
}

esp_err_t Bq34z100R2::EnableTracking(const Profile& p) {
    if (p.qen) {
        ESP_LOGI(kTag, "QEN already enabled; no command sent");
        return ESP_OK;
    }
    constexpr int expected = BQ34Z100_VERIFIED_CHEM_ID;
    ESP_RETURN_ON_FALSE(expected > 0 && expected < 0xffff && p.chemistry == expected,
                        ESP_ERR_INVALID_STATE, kTag, "Check matched ChemID: actual=0x%04x expected=0x%04x",
                        unsigned(p.chemistry), unsigned(expected));
    ESP_LOGW(kTag, "IT_ENABLE is permanent. Confirm only after current and chemistry verification.");
    auto err = ConfirmService();
    if (err != ESP_OK) return err;

    int mv = 0;
    ESP_RETURN_ON_ERROR(Measure(p, mv), kTag, "Check pack voltage");
    Profile now{};
    ESP_RETURN_ON_ERROR(ReadProfile(now), kTag, "Recheck gauge");
    ESP_RETURN_ON_FALSE(!now.sealed && !now.qen && now.chemistry == expected &&
                        now.firmware == p.firmware && now.pack_config == p.pack_config &&
                        now.cells == 3 && now.design_mah == kCapacity && now.divider == p.divider &&
                        now.flash_min_mv == p.flash_min_mv && mv >= 3 * (p.flash_min_mv + 150) &&
                        mv >= 10800 && mv <= 12600, ESP_ERR_INVALID_STATE, kTag, "IT preflight failed");
    const uint8_t enable[] = {0x00, 0x21, 0x00};
    ESP_RETURN_ON_ERROR(Send(enable, sizeof(enable)), kTag, "Check QEN before retry");
    for (int i = 0; i < 10; ++i) {
        vTaskDelay(pdMS_TO_TICKS(500));
        uint16_t status = 0;
        ESP_RETURN_ON_ERROR(ReadControl(0, status), kTag, "Read ControlStatus");
        if (status != 0xffff && (status & 1)) {
            ESP_LOGI(kTag, "QEN=1 verified. Learning still required.");
            return ESP_OK;
        }
    }
    ESP_LOGE(kTag, "QEN not confirmed; no automatic retry");
    return ESP_ERR_TIMEOUT;
}

esp_err_t Bq34z100R2::Service(const Profile& p, int mode, int reference_mv) {
    if (mode == 3 || mode == 4) {
        ESP_RETURN_ON_FALSE(p.firmware == 0x0201 && p.cells == 3 && (p.pack_config & kVoltSel) &&
                            !(p.pack_config & 1) && p.design_mah == kCapacity &&
                            p.divider >= 4400 && p.divider <= 4930,
                            ESP_ERR_INVALID_STATE, kTag, "Need calibrated 3S profile, internal temperature");
        if (mode == 3) return Collect();
        if (p.qen) return EnableTracking(p);
    }
    ESP_RETURN_ON_FALSE(p.firmware == 0x0201 && !p.sealed && !p.qen && p.flash_min_mv, ESP_ERR_INVALID_STATE,
                        kTag, "Need FW 0201, unsealed, QEN=0 and FlashUpdateOK");
    Block data{}, state{};
    uint8_t scale = 0;
    ESP_RETURN_ON_ERROR(ReadBytes(0x22, &scale, 1), kTag, "Read EnergyScale");
    ESP_RETURN_ON_ERROR(ReadBlock(kData, data), kTag, "Read DF 48");
    ESP_RETURN_ON_ERROR(ReadBlock(kState, state), kTag, "Read DF 82");
    const int capacity = Be16(&data[11]), energy = Be16(&data[13]);
    const int qmax = Be16(&state[0]), cycles = Be16(&state[2]);
    ESP_LOGI(kTag, "DF capacity=%d mAh energy(raw)=%d Qmax=%d cycles=%d UpdateStatus=%d", capacity, energy,
             qmax, cycles, state[4]);

    ESP_RETURN_ON_FALSE(!cycles && !state[4], ESP_ERR_INVALID_STATE, kTag, "Learning history present");
    ESP_RETURN_ON_FALSE(scale == 1 && data[30] == 1, ESP_ERR_INVALID_STATE, kTag,
                        "Energy scales: live=%d DF=%d (expected 1)", scale, data[30]);
    ESP_RETURN_ON_FALSE(capacity == p.design_mah, ESP_ERR_INVALID_STATE, kTag, "Capacity readback mismatch");

    if (mode == 1) {
        // TI 表 7-1：370 是默认值。旧能量即将由实际电池规格覆盖，只检查 I2 有效范围。
        ESP_RETURN_ON_FALSE(energy <= 32767, ESP_ERR_INVALID_RESPONSE, kTag, "Invalid design energy");
        ESP_RETURN_ON_FALSE(
            (capacity == 1000 || capacity == kCapacity) && (qmax == 1000 || qmax == kCapacity),
            ESP_ERR_INVALID_STATE, kTag, "Unknown pack capacity or Qmax");
        return Init3S(p, data, state);
    }
    if (mode != 2 && mode != 4) return ESP_ERR_INVALID_ARG;
    ESP_RETURN_ON_FALSE(capacity == kCapacity && energy == kEnergyCwh && qmax == kCapacity,
                        ESP_ERR_INVALID_STATE, kTag, "3S setup incomplete; verify DF 48 and 82");
    if (mode == 4) return EnableTracking(p);
    return Calibrate(p, reference_mv);
}

esp_err_t Bq34z100R2::RunService() {
    if (BQ34Z100_SERVICE_MODE == 1) {
        ESP_LOGW(kTag, "Bench mode 1. Disconnect charger, battery, motors and RK. Check REGIN/REG25");
    } else {
        ESP_LOGW(kTag, "Bench mode %d. Real 3S pack required; remove BAT bias. Motors/RK off.",
                 BQ34Z100_SERVICE_MODE);
    }
    ESP_RETURN_ON_ERROR(Open(BQ34Z100_SCL_GPIO, BQ34Z100_SDA_GPIO), kTag, "Open I2C");
    vTaskDelay(pdMS_TO_TICKS(3000));
    Profile profile{};
    ESP_RETURN_ON_ERROR(ReadProfile(profile), kTag, "Read gauge profile");
    return Service(profile, BQ34Z100_SERVICE_MODE, BQ34Z100_CAL_REFERENCE_MV);
}
#endif
