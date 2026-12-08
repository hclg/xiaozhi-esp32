#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "led/single_led.h"
#include "rover_chassis.h"
#include "rover_ota_server.h"

#include <cJSON.h>
#include <esp_app_desc.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <driver/gpio.h>
#include <lwip/sockets.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include <wifi_manager.h>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif
 
#define TAG "CompactWifiBoardLCD"

class CompactWifiBoardLCD : public WifiBoard {
private:
 
    Button boot_button_;
    LcdDisplay* display_;
    esp_lcd_panel_handle_t panel_ = nullptr;
    bool power_sleeping_ = false;

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 20 * 1000 * 1000;  // 20MHz for clean signal integrity on exoskeleton jumper wires
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };        
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        
        esp_lcd_panel_reset(panel);

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef  LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        panel_ = panel;
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    bool SetPowerMode(const std::string& mode) {
        if (mode == "sleep") {
            if (power_sleeping_) return true;
            power_sleeping_ = true;
            ESP_LOGI(TAG, "Entering remote light-sleep power saving mode");
            RoverChassis::GetInstance().SetSleep(true);
            auto& app = Application::GetInstance();
            app.AbortSpeaking(kAbortReasonNone);
            app.GetAudioService().Stop();
            if (display_) {
                display_->SetEmotion("sleepy");
                display_->SetStatus("休眠省电中");
            }
            vTaskDelay(pdMS_TO_TICKS(120));
            if (panel_) {
                esp_lcd_panel_disp_on_off(panel_, false);
            }
            esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
            return true;
        }
        if (mode == "wake" || mode == "active") {
            if (!power_sleeping_) return true;
            power_sleeping_ = false;
            ESP_LOGI(TAG, "Waking up from remote light-sleep mode");
            esp_wifi_set_ps(WIFI_PS_NONE);
            if (panel_) {
                esp_lcd_panel_disp_on_off(panel_, true);
            }
            RoverChassis::GetInstance().SetSleep(false);
            Application::GetInstance().GetAudioService().Start();
            if (display_) {
                display_->SetEmotion("happy");
                display_->SetStatus("已唤醒");
                display_->ShowNotification("我醒啦~", 2000);
            }
            return true;
        }
        if (mode == "deep_sleep") {
            ESP_LOGW(TAG, "Entering deep sleep shutdown (press BOOT button to wake)");
            RoverChassis::GetInstance().SetSleep(true);
            auto& app = Application::GetInstance();
            app.AbortSpeaking(kAbortReasonNone);
            app.GetAudioService().Stop();
            if (panel_) {
                esp_lcd_panel_disp_on_off(panel_, false);
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_wifi_stop();
            esp_sleep_enable_ext0_wakeup(BOOT_BUTTON_GPIO, 0);
            esp_deep_sleep_start();
            return true;
        }
        return false;
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            if (power_sleeping_) {
                Application::GetInstance().Schedule([this]() { SetPowerMode("wake"); });
                return;
            }
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
        boot_button_.OnLongPress([]() {
            RoverChassis::GetInstance().EmergencyStop();
        });
    }

    // Optional capacitive touch pad on GPIO 7 (TTP223 active-HIGH, internal pull-down prevents floating false triggers)
    void InitializeTouchSensor() {
#if defined(TOUCH_BUTTON_GPIO)
        if (TOUCH_BUTTON_GPIO == GPIO_NUM_NC) {
            return;
        }
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = (1ULL << TOUCH_BUTTON_GPIO);
        cfg.mode = GPIO_MODE_INPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&cfg);

        xTaskCreate(
            [](void* arg) {
                auto* self = static_cast<CompactWifiBoardLCD*>(arg);
                int high_streak = 0;
                bool armed = true;
                int64_t last_trigger_us = 0;
                while (true) {
                    int lvl = gpio_get_level(TOUCH_BUTTON_GPIO);
                    if (lvl == 1) {
                        high_streak++;
                        int64_t now_us = esp_timer_get_time();
                        if (armed && high_streak >= 3 && (now_us - last_trigger_us) > 2500000LL) {
                            armed = false;
                            last_trigger_us = now_us;
                            ESP_LOGI(TAG, "Capacitive touch on GPIO %d triggered!", TOUCH_BUTTON_GPIO);
                            Application::GetInstance().Schedule([self]() {
                                if (self->power_sleeping_) {
                                    self->SetPowerMode("wake");
                                }
                                if (self->display_) {
                                    self->display_->SetEmotion("loving");
                                    self->display_->ShowNotification("摸摸头~", 2000);
                                }
                                RoverChassis::GetInstance().PerformAction("wiggle");
                                auto& app = Application::GetInstance();
                                if (app.GetDeviceState() == kDeviceStateIdle) {
                                    app.ToggleChatState();
                                }
                            });
                        }
                    } else {
                        high_streak = 0;
                        armed = true;
                    }
                    vTaskDelay(pdMS_TO_TICKS(40));
                }
            },
            "rover_touch", 3072, this, 2, nullptr);
#endif
    }

    // 初始化 Bian Rover V1.5 动力底盘与 AI 可见 MCP 控制/OTA 工具
    void InitializeTools() {
        RoverChassis::GetInstance().Initialize(
            ROVER_I2C_SDA_PIN, ROVER_I2C_SCL_PIN,
            ROVER_PCA9685_ADDR, ROVER_PCA9685_PWM_HZ);

        auto& mcp = McpServer::GetInstance();

        // 1. 基本移动原语
        mcp.AddTool(
            "self.chassis.move",
            "Control Bian Rover V1.5 wheeled chassis movement (PCA9685 -> V318 -> dual N20 motors). "
            "action: forward, backward, turn_left, turn_right, stop, brake. "
            "speed: 20..100 percent (default 55). duration_ms: 150..4000 ms (default 700).",
            PropertyList({
                Property("action", kPropertyTypeString),
                Property("speed", kPropertyTypeInteger, 55, 20, 100),
                Property("duration_ms", kPropertyTypeInteger, 700, 150, 4000),
            }),
            [](const PropertyList& props) -> ReturnValue {
                std::string action = props["action"].value<std::string>();
                int speed = props["speed"].value<int>();
                int duration = props["duration_ms"].value<int>();
                bool ok = RoverChassis::GetInstance().Move(action, speed, duration);
                return ok ? std::string(R"({"ok":true,"action":")") + action + R"("})"
                          : std::string(R"({"ok":false,"error":"pca9685_offline_or_invalid_action"})");
            });

        // 2. 情感联动编排动作
        mcp.AddTool(
            "self.chassis.perform",
            "Perform an expressive body choreography synchronized with facial emotion on Bian Rover. "
            "emote must be one of: wiggle (撒娇扭动), spin_happy (开心转圈), nod (凑近点头), "
            "patrol (桌面巡逻), shy_retreat (害羞后退).",
            PropertyList({
                Property("emote", kPropertyTypeString),
            }),
            [this](const PropertyList& props) -> ReturnValue {
                std::string emote = props["emote"].value<std::string>();
                bool ok = RoverChassis::GetInstance().PerformAction(emote);
                if (ok && display_) {
                    if (emote == "wiggle" || emote == "dance") display_->SetEmotion("loving");
                    else if (emote == "spin_happy" || emote == "spin") display_->SetEmotion("laughing");
                    else if (emote == "patrol") display_->SetEmotion("thinking");
                    else if (emote == "shy_retreat" || emote == "shy") display_->SetEmotion("embarrassed");
                    else display_->SetEmotion("happy");
                }
                return ok ? std::string(R"({"ok":true,"emote":")") + emote + R"("})"
                          : std::string(R"({"ok":false,"error":"pca9685_offline_or_unknown_emote"})");
            });

        // 3. 轮向与限速校准 (持久化至 NVS)
        mcp.AddTool(
            "self.chassis.calibrate",
            "Calibrate Bian Rover wheel inversion and safety speed cap, persisted in NVS.",
            PropertyList({
                Property("left_invert", kPropertyTypeBoolean, false),
                Property("right_invert", kPropertyTypeBoolean, false),
                Property("max_speed_pct", kPropertyTypeInteger, 75, 30, 100),
            }),
            [](const PropertyList& props) -> ReturnValue {
                auto& chassis = RoverChassis::GetInstance();
                auto cal = chassis.GetCalibration();
                cal.left_invert = props["left_invert"].value<bool>();
                cal.right_invert = props["right_invert"].value<bool>();
                cal.max_speed_pct = props["max_speed_pct"].value<int>();
                chassis.SetCalibration(cal);
                return std::string(R"({"ok":true,"saved":true})");
            });

        // 4. 底盘与 I2C 外设自检遥测
        mcp.AddTool(
            "self.chassis.get_status",
            "Rescan I2C bus (PCA9685 + Phase 2 sensors) and return Bian Rover chassis telemetry JSON.",
            PropertyList(),
            [](const PropertyList&) -> ReturnValue {
                RoverChassis::GetInstance().ProbeDevices();
                return RoverChassis::GetInstance().GetStatusJson();
            });

        // 5. 语音触发远程 OTA 升级检查
        mcp.AddTool(
            "self.system.check_ota_update",
            "Check the remote OTA server for a newer Bian Rover firmware and automatically start "
            "dual-slot OTA upgrade with rollback protection if an update is available.",
            PropertyList(),
            [](const PropertyList&) -> ReturnValue {
                return RoverOtaServer::TriggerServerOtaCheck(2500);
            });

        // 5.5 远程休眠省电 / 关机 / 唤醒控制
        RoverOtaServer::GetInstance().SetPowerCallbacks(
            [this](const std::string& mode) { return SetPowerMode(mode); },
            [this]() -> std::string { return power_sleeping_ ? "sleep" : "active"; });

        mcp.AddTool(
            "self.system.set_power_mode",
            "Control Bian Rover power state. mode: 'sleep' (light-sleep power saving, screen/audio/PCA9685 off, "
            "still wakeable via phone Web Console), 'wake' (resume active mode), or 'deep_sleep' (shutdown until BOOT pressed).",
            PropertyList({
                Property("mode", kPropertyTypeString),
            }),
            [](const PropertyList& props) -> ReturnValue {
                std::string mode = props["mode"].value<std::string>();
                uint32_t delay = (mode == "wake" || mode == "active") ? 100 : 2800;
                bool ok = RoverOtaServer::GetInstance().RequestPowerMode(mode, delay);
                return ok ? std::string(R"({"ok":true,"mode":")") + mode + R"("})"
                          : std::string(R"({"ok":false,"error":"invalid_mode"})");
            });

        // 5.6 局域网 Wake-on-LAN 远程开机 (默认华硕 Z690 I225-V: A0:36:BC:B9:23:62)
        mcp.AddTool(
            "self.system.wake_pc",
            "Send a Wake-on-LAN magic packet on the local LAN to power on the user's ASUS Z690 PC.",
            PropertyList({
                Property("mac", kPropertyTypeString, std::string("A0:36:BC:B9:23:62")),
            }),
            [](const PropertyList& props) -> ReturnValue {
                std::string mac_str = props["mac"].value<std::string>();
                uint8_t mac[6] = {};
                unsigned int m[6] = {};
                if (sscanf(mac_str.c_str(), "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6 &&
                    sscanf(mac_str.c_str(), "%x-%x-%x-%x-%x-%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) {
                    return std::string(R"({"ok":false,"error":"invalid_mac"})");
                }
                for (int i = 0; i < 6; ++i) mac[i] = static_cast<uint8_t>(m[i]);

                uint8_t pkt[102];
                memset(pkt, 0xFF, 6);
                for (int i = 0; i < 16; ++i) {
                    memcpy(pkt + 6 + i * 6, mac, 6);
                }

                int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
                if (sock < 0) return std::string(R"({"ok":false,"error":"socket_failed"})");
                int broadcast = 1;
                setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
                sockaddr_in addr = {};
                addr.sin_family = AF_INET;
                addr.sin_port = htons(9);
                addr.sin_addr.s_addr = htonl(INADDR_BROADCAST);
                int sent = sendto(sock, pkt, sizeof(pkt), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
                close(sock);
                ESP_LOGI(TAG, "Sent WoL magic packet to %s (bytes=%d)", mac_str.c_str(), sent);
                return sent == sizeof(pkt) ? std::string(R"({"ok":true,"wol_sent":")") + mac_str + R"("})"
                                           : std::string(R"({"ok":false,"error":"sendto_failed"})");
            });

        // 6. 内核版本、OTA 槽位与 Web 控制台地址查询
        mcp.AddTool(
            "self.system.get_kernel_info",
            "Get Bian Rover kernel version, active/next OTA partition slot, Wi-Fi IP, and Web Console URL.",
            PropertyList(),
            [](const PropertyList&) -> ReturnValue {
                const auto* desc = esp_app_get_description();
                const auto* run_p = esp_ota_get_running_partition();
                const auto* next_p = esp_ota_get_next_update_partition(nullptr);
                std::string ip = WifiManager::GetInstance().GetIpAddress();
                auto st = RoverChassis::GetInstance().GetStatus();
                cJSON* root = cJSON_CreateObject();
                cJSON_AddStringToObject(root, "kernel", "Bian-Rover-V1.5");
                cJSON_AddStringToObject(root, "version", desc ? desc->version : "unknown");
                cJSON_AddStringToObject(root, "running_partition", run_p ? run_p->label : "unknown");
                cJSON_AddStringToObject(root, "next_ota_partition", next_p ? next_p->label : "unknown");
                cJSON_AddStringToObject(root, "ip", ip.c_str());
                std::string console_url = ip.empty() ? "" : ("http://" + ip + "/");
                cJSON_AddStringToObject(root, "web_console", console_url.c_str());
                cJSON_AddBoolToObject(root, "pca9685_online", st.pca9685_online);
                cJSON_AddBoolToObject(root, "http_ota_running", RoverOtaServer::GetInstance().IsRunning());
                char* s = cJSON_PrintUnformatted(root);
                std::string out(s ? s : "{}");
                if (s) cJSON_free(s);
                cJSON_Delete(root);
                return out;
            });
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeTouchSensor();
        InitializeTools();
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
    }

    virtual void SetNetworkEventCallback(NetworkEventCallback callback) override {
        WifiBoard::SetNetworkEventCallback([callback](NetworkEvent event, const std::string& data) {
            if (event == NetworkEvent::Connected) {
                RoverOtaServer::GetInstance().Start(80);
            } else if (event == NetworkEvent::WifiConfigModeEnter) {
                RoverOtaServer::GetInstance().Stop();
            }
            if (callback) {
                callback(event, data);
            }
        });
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (power_sleeping_) {
            esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
            return;
        }
        // 正常运行时彻底禁用 Wi-Fi 节能休眠，全时高性能保持连接，解决光猫空闲超时踢下线问题
        // 自定义唤醒词：你好彼岸
        WifiBoard::SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

DECLARE_BOARD(CompactWifiBoardLCD);
