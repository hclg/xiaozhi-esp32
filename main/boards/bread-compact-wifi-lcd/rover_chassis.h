#ifndef BIAN_ROVER_CHASSIS_H
#define BIAN_ROVER_CHASSIS_H

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

struct RoverCalibration {
    bool left_invert = false;
    bool right_invert = false;
    int left_trim_pct = 100;   // 50..150
    int right_trim_pct = 100;  // 50..150
    int max_speed_pct = 100;   // 30..100 desktop cap
};

struct RoverStep {
    int left_pct;      // -100..100
    int right_pct;     // -100..100
    int duration_ms;
    bool active_brake;
};

struct RoverStatus {
    bool i2c_ready = false;
    bool pca9685_online = false;
    bool tof_online = false;
    bool aht20_online = false;
    bool mpu6050_online = false;
    bool moving = false;
    int cur_left_pct = 0;
    int cur_right_pct = 0;
    int pwm_freq_hz = 1000;
    uint8_t pca_mode1 = 0xFF;
    uint8_t pca_prescale = 0xFF;
    std::string active_action = "idle";
    RoverCalibration cal;
};

class RoverChassis {
public:
    static RoverChassis& GetInstance();

    void Initialize(gpio_num_t sda_pin, gpio_num_t scl_pin, uint8_t pca_addr = 0x40, int pwm_freq_hz = 1000);

    // Core motion primitives (speed: 10..100, duration_ms: 50..10000)
    bool Move(const std::string& direction, int speed_pct = 80, int duration_ms = 800);
    bool DriveRaw(int left_pct, int right_pct, int duration_ms = 800, bool active_brake = false);
    void Stop(bool active_brake = false);
    void EmergencyStop();

    // Expressive choreographed actions: wiggle, spin_happy, nod, patrol, shy_retreat
    bool PerformAction(const std::string& action_name);

    // Hardware sleep / wake for PCA9685 power saving
    void SetSleep(bool sleep);
    bool IsSleeping() const;

    // Phase 2 expansion: raw channel PWM (CH0..CH15, duty 0..4095) & frequency switch
    bool SetChannelPwm(uint8_t channel, uint16_t duty_12bit);
    bool SetPwmFrequency(int freq_hz);

    // Calibration persisted to NVS ("rover")
    void SetCalibration(const RoverCalibration& cal);
    RoverCalibration GetCalibration() const;
    RoverStatus GetStatus() const;
    std::string GetStatusJson() const;

    // Rescan I2C bus (useful if battery switch was turned on after USB boot)
    bool ProbeDevices();

private:
    RoverChassis() = default;
    ~RoverChassis() = default;
    RoverChassis(const RoverChassis&) = delete;
    RoverChassis& operator=(const RoverChassis&) = delete;

    void LoadCalibration();
    void SaveCalibrationLocked();
    bool InitPca9685Locked();
    bool WritePcaRegLocked(uint8_t reg, uint8_t val);
    bool ReadPcaRegLocked(uint8_t reg, uint8_t& val) const;
    bool SetPcaChannelLocked(uint8_t ch, uint16_t on_val, uint16_t off_val);
    void ApplyMotorPwmLocked(int left_pct, int right_pct, bool active_brake);
    void MotionTaskLoop();

    mutable std::mutex mutex_;
    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    i2c_master_dev_handle_t pca_dev_ = nullptr;
    uint8_t pca_addr_ = 0x40;
    int pwm_freq_hz_ = 1000;

    bool i2c_ready_ = false;
    bool pca_online_ = false;
    bool sleeping_ = false;
    bool tof_online_ = false;
    bool aht20_online_ = false;
    bool mpu6050_online_ = false;

    RoverCalibration cal_;
    TaskHandle_t motion_task_ = nullptr;

    // Motion sequencer state
    std::vector<RoverStep> queue_;
    bool step_active_ = false;
    RoverStep current_step_{0, 0, 0, false};
    int64_t step_end_us_ = 0;
    int cur_left_pct_ = 0;
    int cur_right_pct_ = 0;
    std::string active_action_ = "idle";
};

#endif  // BIAN_ROVER_CHASSIS_H
