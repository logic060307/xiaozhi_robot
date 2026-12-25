#include "wifi_board.h"

#include <esp_log.h>
#include <esp_system.h>
#include <cJSON.h>

#include <algorithm>
#include <utility>

#include "application.h"
#include "bq34z100_r2.h"
#include "button.h"
#include "codecs/no_audio_codec.h"
#include "config.h"
#include "four_wheel_drive.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "rk3568_power_key.h"

// Board supplies NoDisplay and no backlight. Leave the LCD pins unconfigured.
class CompactWifiHeadless : public WifiBoard {
private:
    Bq34z100R2 battery_;
    FourWheelDrive drive_;
    bool stop_key_consumed_ = false;
    Button boot_button_{BOOT_BUTTON_GPIO};
    Button volume_up_button_{VOLUME_UP_BUTTON_GPIO};
    Button volume_down_button_{VOLUME_DOWN_BUTTON_GPIO};

    void InitializeTools() {
        auto& mcp = McpServer::GetInstance();
        mcp.AddTool("self.robot.stop",
            "让小智四轮小车立即停止移动。听到停车、停下、别动、停止移动时优先调用，取消待执行的换向。",
            PropertyList(), [this](const PropertyList&) -> ReturnValue {
                drive_.Stop();
                return true;
            });
        mcp.AddTool("self.robot.turn_around",
            "用户要求小车掉头、调头、原地转180度或车头车尾对调时，只调用一次。"
            "按标定时长原地向右旋转，目标约180度，结束自动停车。不要叠加前进、后退或转弯。",
            PropertyList(), [this](const PropertyList&) -> ReturnValue {
                const auto err = drive_.Move("turn_around", MOTOR_DEFAULT_SPEED_PERCENT, MOTOR_UTURN_DURATION_MS);
                if (err != ESP_OK) throw std::runtime_error("未能启动掉头，请检查网络、停车键和电机配置");
                return std::string("已接收原地掉头指令，到时自动停止。");
            });
        mcp.AddTool("self.robot.move",
            "仅在用户明确命令小智小车移动时调用一次。direction 用 forward 前进、backward 后退、"
            "left 差速左转、right 差速右转。掉头请用 self.robot.turn_around。speed_percent 是速度百分比，duration_ms 是毫秒。"
            "例如以50%的速度前进3秒，传 forward、50、3000。没说速度用70，没说时长用1000。"
            "到时自动停，新动作替换旧动作。超过10秒先询问，不要拆分或连续调用。停车用 self.robot.stop。",
            PropertyList({
                Property("direction", kPropertyTypeString),
                Property("speed_percent", kPropertyTypeInteger, MOTOR_DEFAULT_SPEED_PERCENT, 1, 100),
                Property("duration_ms", kPropertyTypeInteger, FourWheelDrive::kMinDurationMs,
                         FourWheelDrive::kMaxDurationMs)
            }),
            [this](const PropertyList& args) -> ReturnValue {
                const auto err = drive_.Move(args["direction"].value<std::string>(),
                                             args["speed_percent"].value<int>(),
                                             args["duration_ms"].value<int>());
                if (err == ESP_ERR_INVALID_ARG) throw std::invalid_argument("移动方向或参数无效");
                if (err == ESP_ERR_INVALID_STATE) throw std::runtime_error("小车离线或停车键按下");
                if (err != ESP_OK) throw std::runtime_error("电机控制失败，已取消移动");
                return std::string("已接受移动指令，将在指定时长后自动停止。");
            });
    }

    void AdjustVolume(int step) {
        Application::GetInstance().Schedule([this, step]() {
            auto* codec = GetAudioCodec();
            codec->SetOutputVolume(std::clamp(codec->output_volume() + step, 0, 100));
        });
    }

public:
    CompactWifiHeadless() {
        const auto drive_err = drive_.Init();
        if (drive_err == ESP_OK) {
            InitializeTools();
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_register_shutdown_handler([]() {
                static_cast<CompactWifiHeadless&>(Board::GetInstance()).drive_.SetOnline(false);
            }));
        } else {
            ESP_LOGE("N20", "Drive disabled (%s)", esp_err_to_name(drive_err));
        }

        const auto power_err = InitRk3568PowerKey();
        if (power_err != ESP_OK) {
            ESP_LOGW("RK_PWR", "Power key init failed (%s)", esp_err_to_name(power_err));
        }

        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                app.Schedule([this]() { EnterWifiConfigMode(); });
                return;
            }
            app.ToggleChatState();
        });
        volume_up_button_.OnClick([this]() { AdjustVolume(10); });
        volume_down_button_.OnPressDown([this]() {
            stop_key_consumed_ = drive_.SetStopButton(true);
        });
        volume_down_button_.OnPressUp([this]() { drive_.SetStopButton(false); });
        volume_down_button_.OnClick([this]() {
            if (!stop_key_consumed_) AdjustVolume(-10);
        });
        volume_up_button_.OnLongPress([this]() { AdjustVolume(100); });
        volume_down_button_.OnLongPress([this]() {
            if (!stop_key_consumed_) AdjustVolume(-100);
        });

        const auto err = battery_.Start(BQ34Z100_SCL_GPIO, BQ34Z100_SDA_GPIO);
        if (err != ESP_OK) {
            ESP_LOGW("BQ34Z100", "Battery monitor disabled (%s)", esp_err_to_name(err));
        }
    }

    void SetNetworkEventCallback(NetworkEventCallback callback) override {
        auto on_network = [this, cb = std::move(callback)](NetworkEvent event, const std::string& data) {
            if (event == NetworkEvent::Connected) {
                drive_.SetOnline(true);
            } else if (event == NetworkEvent::Disconnected || event == NetworkEvent::WifiConfigModeEnter) {
                drive_.SetOnline(false);
            }
            if (cb) cb(event, data);
        };
        WifiBoard::SetNetworkEventCallback(std::move(on_network));
    }

    bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        return battery_.GetBatteryLevel(level, charging, discharging);
    }

    // A voltage estimate is for voice queries only. Keep battery.level and
    // GetBatteryLevel reserved for the fuel gauge, including a real 0% reading.
    std::string GetDeviceStatusJson() override {
        auto status = WifiBoard::GetDeviceStatusJson();
        int percent, pack_mv;
        if (!battery_.GetVoltageEstimate(percent, pack_mv))
            return status;

        auto* root = cJSON_Parse(status.c_str());
        if (!root)
            return status;
        if (!cJSON_GetObjectItemCaseSensitive(root, "battery")) {
            if (auto* battery = cJSON_AddObjectToObject(root, "battery")) {
                cJSON_AddNumberToObject(battery, "estimated_level_percent", percent);
                cJSON_AddNumberToObject(battery, "estimated_pack_mv", pack_mv);
                cJSON_AddStringToObject(battery, "source", "voltage_estimate_only");
                cJSON_AddStringToObject(battery, "note", "电量为电压粗估值，电量计 SOC 暂不可用");
                if (auto* text = cJSON_PrintUnformatted(root)) {
                    status = text;
                    cJSON_free(text);
                }
            }
        }
        cJSON_Delete(root);
        return status;
    }

    Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
                                         AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK,
                                         AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK,
                                         AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &codec;
    }
};

DECLARE_BOARD(CompactWifiHeadless)
