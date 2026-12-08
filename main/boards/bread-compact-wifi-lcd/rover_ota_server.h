#ifndef BIAN_ROVER_OTA_SERVER_H
#define BIAN_ROVER_OTA_SERVER_H

#include <esp_http_server.h>
#include <functional>
#include <string>

class RoverOtaServer {
public:
    using PowerModeSetter = std::function<bool(const std::string& mode)>;
    using PowerModeGetter = std::function<std::string()>;

    static RoverOtaServer& GetInstance();

    bool Start(uint16_t port = 80);
    void Stop();
    bool IsRunning() const { return server_ != nullptr; }

    void SetPowerCallbacks(PowerModeSetter setter, PowerModeGetter getter);
    bool RequestPowerMode(const std::string& mode, uint32_t delay_ms = 250);
    std::string GetPowerMode() const;

    // Trigger immediate check against configured OTA server; returns JSON result
    static std::string TriggerServerOtaCheck(uint32_t upgrade_delay_ms = 500);

private:
    RoverOtaServer() = default;
    ~RoverOtaServer() = default;
    RoverOtaServer(const RoverOtaServer&) = delete;
    RoverOtaServer& operator=(const RoverOtaServer&) = delete;

    static esp_err_t HandleIndex(httpd_req_t* req);
    static esp_err_t HandleStatus(httpd_req_t* req);
    static esp_err_t HandleMove(httpd_req_t* req);
    static esp_err_t HandleCalibrate(httpd_req_t* req);
    static esp_err_t HandleProbeI2c(httpd_req_t* req);
    static esp_err_t HandleOtaPush(httpd_req_t* req);
    static esp_err_t HandleOtaUrl(httpd_req_t* req);
    static esp_err_t HandleOtaCheck(httpd_req_t* req);
    static esp_err_t HandleAssetsUrl(httpd_req_t* req);
    static esp_err_t HandlePower(httpd_req_t* req);
    static esp_err_t HandleReboot(httpd_req_t* req);

    httpd_handle_t server_ = nullptr;
    PowerModeSetter power_setter_;
    PowerModeGetter power_getter_;
};

#endif  // BIAN_ROVER_OTA_SERVER_H
