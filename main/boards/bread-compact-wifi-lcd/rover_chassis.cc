#include "rover_chassis.h"
#include "config.h"
#include "settings.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <cJSON.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

#define TAG "RoverChassis"

// PCA9685 Registers
static constexpr uint8_t PCA9685_MODE1 = 0x00;
static constexpr uint8_t PCA9685_MODE2 = 0x01;
static constexpr uint8_t PCA9685_LED0_ON_L = 0x06;
static constexpr uint8_t PCA9685_ALL_LED_ON_L = 0xFA;
static constexpr uint8_t PCA9685_PRESCALE = 0xFE;

static constexpr uint8_t MODE1_RESTART = 0x80;
static constexpr uint8_t MODE1_AI = 0x20;
static constexpr uint8_t MODE1_SLEEP = 0x10;
static constexpr uint8_t MODE2_OUTDRV = 0x04;

static constexpr int TICK_MS = 20;
static constexpr int RAMP_STEP_PCT = 25;  // Crisp ~80ms soft-start ramp to overcome N20 stiction & protect 5V rail

RoverChassis& RoverChassis::GetInstance() {
    static RoverChassis instance;
    return instance;
}

void RoverChassis::LoadCalibration() {
    Settings s("rover", false);
    cal_.left_invert = s.GetInt("l_inv", 0) != 0;
    cal_.right_invert = s.GetInt("r_inv", 0) != 0;
    cal_.left_trim_pct = std::clamp<int>(s.GetInt("l_trim", 100), 50, 150);
    cal_.right_trim_pct = std::clamp<int>(s.GetInt("r_trim", 100), 50, 150);
    cal_.max_speed_pct = std::clamp<int>(s.GetInt("max_spd", 100), 30, 100);
}

void RoverChassis::SaveCalibrationLocked() {
    Settings s("rover", true);
    s.SetInt("l_inv", cal_.left_invert ? 1 : 0);
    s.SetInt("r_inv", cal_.right_invert ? 1 : 0);
    s.SetInt("l_trim", cal_.left_trim_pct);
    s.SetInt("r_trim", cal_.right_trim_pct);
    s.SetInt("max_spd", cal_.max_speed_pct);
}

void RoverChassis::Initialize(gpio_num_t sda_pin, gpio_num_t scl_pin, uint8_t pca_addr, int pwm_freq_hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (i2c_ready_) {
        return;
    }

    pca_addr_ = pca_addr;
    pwm_freq_hz_ = std::clamp(pwm_freq_hz, 40, 1500);
    LoadCalibration();

    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = sda_pin;
    bus_cfg.scl_io_num = scl_pin;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &i2c_bus_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init I2C0 (SDA=%d, SCL=%d): %s", (int)sda_pin, (int)scl_pin, esp_err_to_name(err));
        return;
    }
    i2c_ready_ = true;

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = pca_addr_;
    dev_cfg.scl_speed_hz = ROVER_I2C_FREQ_HZ;
    err = i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &pca_dev_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register PCA9685 at 0x%02X: %s", pca_addr_, esp_err_to_name(err));
    }

    // Probe PCA9685 + Phase 2 sensors (VL53L0X 0x29, AHT20 0x38, MPU6050 0x68)
    pca_online_ = (i2c_master_probe(i2c_bus_, pca_addr_, 50) == ESP_OK);
    tof_online_ = (i2c_master_probe(i2c_bus_, 0x29, 30) == ESP_OK);
    aht20_online_ = (i2c_master_probe(i2c_bus_, 0x38, 30) == ESP_OK);
    mpu6050_online_ = (i2c_master_probe(i2c_bus_, 0x68, 30) == ESP_OK);

    if (pca_online_) {
        InitPca9685Locked();
    } else {
        ESP_LOGW(TAG, "PCA9685 (0x%02X) not detected on boot (battery switch off? Will auto-probe on move)", pca_addr_);
    }

    ESP_LOGI(TAG, "I2C0 ready (SDA=%d SCL=%d): PCA9685=%d ToF=%d AHT20=%d MPU6050=%d",
             (int)sda_pin, (int)scl_pin, (int)pca_online_, (int)tof_online_, (int)aht20_online_, (int)mpu6050_online_);

    if (motion_task_ == nullptr) {
        xTaskCreate(
            [](void* arg) {
                static_cast<RoverChassis*>(arg)->MotionTaskLoop();
                vTaskDelete(nullptr);
            },
            "rover_motion", 4096, this, 3, &motion_task_);
    }
}

bool RoverChassis::ProbeDevices() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!i2c_ready_ || i2c_bus_ == nullptr) {
        return false;
    }
    bool was_online = pca_online_;
    pca_online_ = (i2c_master_probe(i2c_bus_, pca_addr_, 50) == ESP_OK);
    tof_online_ = (i2c_master_probe(i2c_bus_, 0x29, 30) == ESP_OK);
    aht20_online_ = (i2c_master_probe(i2c_bus_, 0x38, 30) == ESP_OK);
    mpu6050_online_ = (i2c_master_probe(i2c_bus_, 0x68, 30) == ESP_OK);
    if (pca_online_ && !was_online) {
        InitPca9685Locked();
    }
    return pca_online_;
}

bool RoverChassis::WritePcaRegLocked(uint8_t reg, uint8_t val) {
    if (!pca_dev_) {
        return false;
    }
    uint8_t buf[2] = {reg, val};
    esp_err_t err = i2c_master_transmit(pca_dev_, buf, sizeof(buf), 50);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PCA9685 write reg 0x%02X failed: %s", reg, esp_err_to_name(err));
        pca_online_ = false;
        return false;
    }
    return true;
}

bool RoverChassis::ReadPcaRegLocked(uint8_t reg, uint8_t& val) const {
    if (!pca_dev_) {
        return false;
    }
    esp_err_t err = i2c_master_transmit_receive(pca_dev_, &reg, 1, &val, 1, 50);
    return err == ESP_OK;
}

bool RoverChassis::SetPcaChannelLocked(uint8_t ch, uint16_t on_val, uint16_t off_val) {
    if (!pca_dev_ || ch >= 16) {
        return false;
    }
    uint8_t reg = static_cast<uint8_t>(PCA9685_LED0_ON_L + 4 * ch);
    uint8_t buf[5] = {
        reg,
        static_cast<uint8_t>(on_val & 0xFF),
        static_cast<uint8_t>((on_val >> 8) & 0x1F),
        static_cast<uint8_t>(off_val & 0xFF),
        static_cast<uint8_t>((off_val >> 8) & 0x1F),
    };
    esp_err_t err = i2c_master_transmit(pca_dev_, buf, sizeof(buf), 50);
    if (err != ESP_OK) {
        pca_online_ = false;
        return false;
    }
    return true;
}

bool RoverChassis::InitPca9685Locked() {
    if (!pca_dev_) {
        return false;
    }
    // Prescale = round(25MHz / (4096 * freq)) - 1
    int prescale = static_cast<int>(std::lround(25000000.0 / (4096.0 * pwm_freq_hz_))) - 1;
    prescale = std::clamp(prescale, 3, 255);

    if (!WritePcaRegLocked(PCA9685_MODE1, MODE1_SLEEP | MODE1_AI)) return false;
    esp_rom_delay_us(500);
    if (!WritePcaRegLocked(PCA9685_PRESCALE, static_cast<uint8_t>(prescale))) return false;
    if (!WritePcaRegLocked(PCA9685_MODE2, MODE2_OUTDRV)) return false;
    if (!WritePcaRegLocked(PCA9685_MODE1, MODE1_AI)) return false;
    // PCA9685 datasheet mandates >=500us oscillator startup wait after clearing SLEEP.
    // Note: CONFIG_FREERTOS_HZ=100 means pdMS_TO_TICKS(2)==0, so use esp_rom_delay_us + 10ms!
    esp_rom_delay_us(2000);
    vTaskDelay(pdMS_TO_TICKS(10));
    if (!WritePcaRegLocked(PCA9685_MODE1, MODE1_RESTART | MODE1_AI)) return false;
    esp_rom_delay_us(1000);

    // Zero all 16 channels immediately (full OFF bit = 0x1000)
    uint8_t all_off[5] = {PCA9685_ALL_LED_ON_L, 0x00, 0x00, 0x00, 0x10};
    i2c_master_transmit(pca_dev_, all_off, sizeof(all_off), 50);

    uint8_t rb_mode1 = 0xFF, rb_pre = 0xFF;
    ReadPcaRegLocked(PCA9685_MODE1, rb_mode1);
    ReadPcaRegLocked(PCA9685_PRESCALE, rb_pre);

    pca_online_ = true;
    ESP_LOGI(TAG, "PCA9685 initialized at 0x%02X (%d Hz, prescale=%d, readback MODE1=0x%02X PRE=%u)",
             pca_addr_, pwm_freq_hz_, prescale, rb_mode1, rb_pre);
    return true;
}

void RoverChassis::ApplyMotorPwmLocked(int left_pct, int right_pct, bool active_brake) {
    if (!pca_online_) {
        return;
    }

    auto set_motor = [&](uint8_t ch_in1, uint8_t ch_in2, int pct, bool invert, int trim_pct) {
        if (pct == 0) {
            if (active_brake) {
                // V318 (TB6612/DRV8833) active short-brake: IN1=HIGH, IN2=HIGH
                SetPcaChannelLocked(ch_in1, 0x1000, 0);
                SetPcaChannelLocked(ch_in2, 0x1000, 0);
            } else {
                // Coast stop: IN1=LOW, IN2=LOW
                SetPcaChannelLocked(ch_in1, 0, 0x1000);
                SetPcaChannelLocked(ch_in2, 0, 0x1000);
            }
            return;
        }

        if (invert) {
            pct = -pct;
        }
        int mag = std::abs(pct);
        mag = (mag * trim_pct) / 100;
        mag = std::min(mag, cal_.max_speed_pct);
        mag = std::clamp(mag, 0, 100);

        uint16_t duty = static_cast<uint16_t>((mag * 4095) / 100);
        if (duty >= 4095) {
            // Full ON bit
            if (pct > 0) {
                SetPcaChannelLocked(ch_in1, 0x1000, 0);
                SetPcaChannelLocked(ch_in2, 0, 0x1000);
            } else {
                SetPcaChannelLocked(ch_in1, 0, 0x1000);
                SetPcaChannelLocked(ch_in2, 0x1000, 0);
            }
        } else if (duty == 0) {
            SetPcaChannelLocked(ch_in1, 0, 0x1000);
            SetPcaChannelLocked(ch_in2, 0, 0x1000);
        } else {
            if (pct > 0) {
                SetPcaChannelLocked(ch_in1, 0, duty);
                SetPcaChannelLocked(ch_in2, 0, 0x1000);
            } else {
                SetPcaChannelLocked(ch_in1, 0, 0x1000);
                SetPcaChannelLocked(ch_in2, 0, duty);
            }
        }
    };

    set_motor(ROVER_CH_AIN1, ROVER_CH_AIN2, left_pct, cal_.left_invert, cal_.left_trim_pct);
    set_motor(ROVER_CH_BIN1, ROVER_CH_BIN2, right_pct, cal_.right_invert, cal_.right_trim_pct);
}

void RoverChassis::MotionTaskLoop() {
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
        std::lock_guard<std::mutex> lock(mutex_);

        int64_t now = esp_timer_get_time();

        // Advance sequencer step if current step finished
        if (step_active_ && now >= step_end_us_) {
            if (!queue_.empty()) {
                current_step_ = queue_.front();
                queue_.erase(queue_.begin());
                step_end_us_ = now + static_cast<int64_t>(current_step_.duration_ms) * 1000LL;
            } else {
                step_active_ = false;
                bool brake = current_step_.active_brake;
                current_step_ = {0, 0, 0, false};
                cur_left_pct_ = 0;
                cur_right_pct_ = 0;
                active_action_ = "idle";
                ApplyMotorPwmLocked(0, 0, brake);
                if (brake) {
                    // Release active brake after 80ms to save battery heat
                    vTaskDelay(pdMS_TO_TICKS(80));
                    ApplyMotorPwmLocked(0, 0, false);
                }
                continue;
            }
        }

        if (!step_active_) {
            continue;
        }

        // Smooth acceleration ramp toward target step speed
        auto ramp = [](int cur, int target) -> int {
            if (cur < target) return std::min(target, cur + RAMP_STEP_PCT);
            if (cur > target) return std::max(target, cur - RAMP_STEP_PCT);
            return cur;
        };

        int next_l = ramp(cur_left_pct_, current_step_.left_pct);
        int next_r = ramp(cur_right_pct_, current_step_.right_pct);
        if (next_l != cur_left_pct_ || next_r != cur_right_pct_) {
            cur_left_pct_ = next_l;
            cur_right_pct_ = next_r;
            ApplyMotorPwmLocked(cur_left_pct_, cur_right_pct_, current_step_.active_brake);
        }
    }
}

bool RoverChassis::DriveRaw(int left_pct, int right_pct, int duration_ms, bool active_brake) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!i2c_ready_) {
        return false;
    }
    if (!pca_online_ || sleeping_) {
        if (i2c_master_probe(i2c_bus_, pca_addr_, 40) == ESP_OK) {
            InitPca9685Locked();
            sleeping_ = false;
        }
    }
    if (!pca_online_) {
        ESP_LOGW(TAG, "Cannot drive: PCA9685 not online on I2C0");
        return false;
    }

    left_pct = std::clamp(left_pct, -100, 100);
    right_pct = std::clamp(right_pct, -100, 100);
    duration_ms = std::clamp(duration_ms, 50, 10000);

    queue_.clear();
    current_step_ = {left_pct, right_pct, duration_ms, active_brake};
    step_active_ = true;
    step_end_us_ = esp_timer_get_time() + static_cast<int64_t>(duration_ms) * 1000LL;
    active_action_ = (left_pct == 0 && right_pct == 0) ? "stop" : "drive";

    if (left_pct == 0 && right_pct == 0) {
        cur_left_pct_ = 0;
        cur_right_pct_ = 0;
        ApplyMotorPwmLocked(0, 0, active_brake);
    }
    return true;
}

bool RoverChassis::Move(const std::string& direction, int speed_pct, int duration_ms) {
    speed_pct = std::clamp(speed_pct, 15, 100);
    duration_ms = std::clamp(duration_ms, 80, 10000);

    if (direction == "stop" || direction == "brake") {
        Stop(direction == "brake");
        return true;
    }

    bool ok = false;
    if (direction == "forward") {
        ok = DriveRaw(speed_pct, speed_pct, duration_ms, false);
    } else if (direction == "backward" || direction == "back") {
        ok = DriveRaw(-speed_pct, -speed_pct, duration_ms, false);
    } else if (direction == "left" || direction == "turn_left") {
        ok = DriveRaw(-speed_pct, speed_pct, duration_ms, false);
    } else if (direction == "right" || direction == "turn_right") {
        ok = DriveRaw(speed_pct, -speed_pct, duration_ms, false);
    } else if (direction == "left_wheel") {
        ok = DriveRaw(speed_pct, 0, duration_ms, false);
    } else if (direction == "right_wheel") {
        ok = DriveRaw(0, speed_pct, duration_ms, false);
    } else {
        return false;
    }
    if (ok) {
        std::lock_guard<std::mutex> lock(mutex_);
        active_action_ = direction;
    }
    return ok;
}

void RoverChassis::Stop(bool active_brake) {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.clear();
    step_active_ = false;
    current_step_ = {0, 0, 0, false};
    cur_left_pct_ = 0;
    cur_right_pct_ = 0;
    active_action_ = "idle";
    ApplyMotorPwmLocked(0, 0, active_brake);
    if (active_brake) {
        vTaskDelay(pdMS_TO_TICKS(60));
        ApplyMotorPwmLocked(0, 0, false);
    }
}

void RoverChassis::EmergencyStop() {
    Stop(true);
    ESP_LOGW(TAG, "EmergencyStop executed");
}

void RoverChassis::SetSleep(bool sleep) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (sleep) {
        queue_.clear();
        step_active_ = false;
        current_step_ = {0, 0, 0, false};
        cur_left_pct_ = 0;
        cur_right_pct_ = 0;
        active_action_ = "sleep";
        if (pca_online_) {
            ApplyMotorPwmLocked(0, 0, false);
            WritePcaRegLocked(PCA9685_MODE1, MODE1_SLEEP | MODE1_AI);
        }
        sleeping_ = true;
        ESP_LOGI(TAG, "PCA9685 entered low-power sleep mode");
    } else {
        sleeping_ = false;
        active_action_ = "idle";
        if (i2c_ready_ && i2c_bus_ && i2c_master_probe(i2c_bus_, pca_addr_, 50) == ESP_OK) {
            InitPca9685Locked();
        }
        ESP_LOGI(TAG, "PCA9685 woke up from sleep mode");
    }
}

bool RoverChassis::IsSleeping() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sleeping_;
}

bool RoverChassis::PerformAction(const std::string& action_name) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!i2c_ready_) {
        return false;
    }
    if (!pca_online_ || sleeping_) {
        if (i2c_master_probe(i2c_bus_, pca_addr_, 40) == ESP_OK) {
            InitPca9685Locked();
            sleeping_ = false;
        }
    }
    if (!pca_online_) {
        ESP_LOGW(TAG, "Cannot perform '%s': PCA9685 offline", action_name.c_str());
        return false;
    }

    std::vector<RoverStep> steps;
    if (action_name == "wiggle" || action_name == "dance") {
        // Cute happy/loving left-right wiggle
        steps = {
            {-50,  50, 170, false},
            { 50, -50, 200, false},
            {-50,  50, 200, false},
            { 50, -50, 200, false},
            {-45,  45, 160, false},
            {  0,   0,  60, true},
        };
    } else if (action_name == "spin_happy" || action_name == "spin") {
        // Cheerful 360 spin
        steps = {
            { 65, -65, 1050, false},
            {  0,   0,   80, true},
        };
    } else if (action_name == "nod" || action_name == "come_closer") {
        // Gentle pet-like forward peek & return
        steps = {
            { 42,  42, 220, false},
            {  0,   0, 140, false},
            {-42, -42, 220, false},
            {  0,   0,  60, true},
        };
    } else if (action_name == "patrol") {
        // Safe desktop mini-patrol
        steps = {
            { 45,  45, 450, false},
            {  0,   0, 160, false},
            {-48,  48, 280, false},
            {  0,   0, 200, false},
            { 48, -48, 520, false},
            {  0,   0, 200, false},
            {-48,  48, 260, false},
            {  0,   0, 160, false},
            {-45, -45, 450, false},
            {  0,   0,  80, true},
        };
    } else if (action_name == "shy_retreat" || action_name == "shy") {
        // Bashful little step back & tiny wiggle
        steps = {
            {-45, -45, 280, false},
            {  0,   0, 100, false},
            {-38,  38, 150, false},
            { 38, -38, 150, false},
            {  0,   0,  60, true},
        };
    } else {
        return false;
    }

    queue_ = std::move(steps);
    current_step_ = queue_.front();
    queue_.erase(queue_.begin());
    step_active_ = true;
    step_end_us_ = esp_timer_get_time() + static_cast<int64_t>(current_step_.duration_ms) * 1000LL;
    active_action_ = action_name;
    ESP_LOGI(TAG, "Performing choreographed action: %s", action_name.c_str());
    return true;
}

bool RoverChassis::SetChannelPwm(uint8_t channel, uint16_t duty_12bit) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pca_online_ && i2c_ready_ && i2c_master_probe(i2c_bus_, pca_addr_, 40) == ESP_OK) {
        InitPca9685Locked();
    }
    if (!pca_online_ || channel >= 16) {
        return false;
    }
    if (duty_12bit == 0) {
        return SetPcaChannelLocked(channel, 0, 0x1000);
    }
    if (duty_12bit >= 4095) {
        return SetPcaChannelLocked(channel, 0x1000, 0);
    }
    return SetPcaChannelLocked(channel, 0, duty_12bit);
}

bool RoverChassis::SetPwmFrequency(int freq_hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    pwm_freq_hz_ = std::clamp(freq_hz, 40, 1500);
    if (!pca_online_) {
        return false;
    }
    return InitPca9685Locked();
}

void RoverChassis::SetCalibration(const RoverCalibration& cal) {
    std::lock_guard<std::mutex> lock(mutex_);
    cal_.left_invert = cal.left_invert;
    cal_.right_invert = cal.right_invert;
    cal_.left_trim_pct = std::clamp(cal.left_trim_pct, 50, 150);
    cal_.right_trim_pct = std::clamp(cal.right_trim_pct, 50, 150);
    cal_.max_speed_pct = std::clamp(cal.max_speed_pct, 30, 100);
    SaveCalibrationLocked();
    ESP_LOGI(TAG, "Saved rover calibration: l_inv=%d r_inv=%d l_trim=%d r_trim=%d max_spd=%d",
             (int)cal_.left_invert, (int)cal_.right_invert, cal_.left_trim_pct, cal_.right_trim_pct, cal_.max_speed_pct);
}

RoverCalibration RoverChassis::GetCalibration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cal_;
}

RoverStatus RoverChassis::GetStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    RoverStatus st;
    st.i2c_ready = i2c_ready_;
    st.pca9685_online = pca_online_;
    st.tof_online = tof_online_;
    st.aht20_online = aht20_online_;
    st.mpu6050_online = mpu6050_online_;
    st.moving = step_active_;
    st.cur_left_pct = cur_left_pct_;
    st.cur_right_pct = cur_right_pct_;
    st.pwm_freq_hz = pwm_freq_hz_;
    if (pca_online_) {
        ReadPcaRegLocked(PCA9685_MODE1, st.pca_mode1);
        ReadPcaRegLocked(PCA9685_PRESCALE, st.pca_prescale);
    }
    st.active_action = active_action_;
    st.cal = cal_;
    return st;
}

std::string RoverChassis::GetStatusJson() const {
    RoverStatus st = GetStatus();
    cJSON* root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "i2c_ready", st.i2c_ready);
    cJSON_AddBoolToObject(root, "pca9685_online", st.pca9685_online);
    cJSON_AddNumberToObject(root, "pca_mode1", st.pca_mode1);
    cJSON_AddNumberToObject(root, "pca_prescale", st.pca_prescale);
    cJSON_AddBoolToObject(root, "pca_awake", st.pca9685_online && ((st.pca_mode1 & MODE1_SLEEP) == 0));
    cJSON_AddBoolToObject(root, "tof_online", st.tof_online);
    cJSON_AddBoolToObject(root, "aht20_online", st.aht20_online);
    cJSON_AddBoolToObject(root, "mpu6050_online", st.mpu6050_online);
    cJSON_AddBoolToObject(root, "moving", st.moving);
    cJSON_AddNumberToObject(root, "cur_left_pct", st.cur_left_pct);
    cJSON_AddNumberToObject(root, "cur_right_pct", st.cur_right_pct);
    cJSON_AddNumberToObject(root, "pwm_freq_hz", st.pwm_freq_hz);
    cJSON_AddStringToObject(root, "active_action", st.active_action.c_str());

    cJSON* cal = cJSON_CreateObject();
    cJSON_AddBoolToObject(cal, "left_invert", st.cal.left_invert);
    cJSON_AddBoolToObject(cal, "right_invert", st.cal.right_invert);
    cJSON_AddNumberToObject(cal, "left_trim_pct", st.cal.left_trim_pct);
    cJSON_AddNumberToObject(cal, "right_trim_pct", st.cal.right_trim_pct);
    cJSON_AddNumberToObject(cal, "max_speed_pct", st.cal.max_speed_pct);
    cJSON_AddItemToObject(root, "calibration", cal);

    char* str = cJSON_PrintUnformatted(root);
    std::string out(str ? str : "{}");
    if (str) cJSON_free(str);
    cJSON_Delete(root);
    return out;
}
