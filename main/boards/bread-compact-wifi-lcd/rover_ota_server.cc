#include "rover_ota_server.h"
#include "rover_chassis.h"
#include "application.h"
#include "board.h"
#include "display.h"
#include "ota.h"
#include "settings.h"
#include "system_info.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>

#include <cJSON.h>
#include <esp_app_desc.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <wifi_manager.h>

#define TAG "RoverOtaServer"

// Compact cyberpunk mobile/PC Web Console stored directly in Flash (zero RAM footprint)
static const char kRoverIndexHtml[] = R"HTML(<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>彼岸漫游体 V1.5 内核控制台</title>
<style>
*{box-sizing:border-box;margin:0;padding:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
body{background:#0f111a;color:#e6e8f2;padding:14px;max-width:560px;margin:0 auto}
h1{font-size:18px;color:#c792ea;margin-bottom:10px;display:flex;justify-content:space-between;align-items:center}
.badge{font-size:11px;background:#23283d;color:#82aaff;padding:3px 8px;border-radius:12px}
.card{background:#181b28;border:1px solid #282d42;border-radius:12px;padding:12px;margin-bottom:12px}
.card h2{font-size:14px;color:#89ddff;margin-bottom:8px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.btn{background:#252a40;color:#fff;border:1px solid #3a4160;border-radius:10px;padding:12px 6px;font-size:14px;cursor:pointer;touch-action:manipulation}
.btn:active{background:#7c4dff;border-color:#c792ea}
.btn.stop{background:#b71c1c;border-color:#ef5350}
.btn.act{background:#2e2446;border-color:#9c6ade;font-size:13px;padding:10px 4px}
.btn.ota{background:#1b4332;border-color:#40916c;width:100%;margin-top:8px}
.row{display:flex;gap:8px;align-items:center;margin-top:8px;flex-wrap:wrap}
input[type=range]{flex:1}
input[type=text],input[type=file]{width:100%;background:#10131e;color:#e6e8f2;border:1px solid #323854;border-radius:8px;padding:8px;font-size:13px;margin-top:6px}
.kv{display:grid;grid-template-columns:1fr 1fr;gap:4px 10px;font-size:12px;color:#b0b8d1}
.kv b{color:#fff}
.prog{height:8px;background:#10131e;border-radius:6px;overflow:hidden;margin-top:8px}
.bar{height:100%;width:0;background:linear-gradient(90deg,#82aaff,#c792ea);transition:width .2s}
#log{font-size:12px;color:#c3e88d;margin-top:8px;min-height:18px;word-break:break-all}
</style></head><body>
<h1>🌸 彼岸漫游体 V1.5 <span class="badge" id="ver">加载中...</span></h1>
<div class="card"><h2>⚡ 远程开关与省电休眠</h2>
<div class="row">
  <button class="btn act" style="flex:1;padding:9px 4px" onclick="pwr('sleep')">🌙 休眠省电</button>
  <button class="btn" style="flex:1;padding:9px 4px;background:#1b4332;border-color:#40916c" onclick="pwr('wake')">☀️ 远程唤醒</button>
  <button class="btn stop" style="flex:1;padding:9px 4px" onclick="if(confirm('远程关机进入深度休眠后，需按板载 BOOT 键或重拨开关唤醒，确认？'))pwr('deep_sleep')">⏻ 远程关机</button>
</div></div>
<div class="card"><h2>📊 内核与硬件遥测</h2><div class="kv" id="stat">读取中...</div>
<div class="row"><button class="btn" style="flex:1;padding:7px" onclick="refresh()">刷新状态</button>
<button class="btn" style="flex:1;padding:7px" onclick="api('/api/probe',{})">重扫 I2C</button>
<button class="btn stop" style="flex:1;padding:7px" onclick="if(confirm('确认重启彼岸?'))api('/api/reboot',{})">远程重启</button></div></div>

<div class="card"><h2>🏎️ 底盘遥控 (PCA9685 ➔ V318 ➔ N20)</h2>
<div class="grid">
  <div></div><button class="btn" onclick="mv('forward')">⬆️ 前进</button><div></div>
  <button class="btn" onclick="mv('turn_left')">⬅️ 左转</button>
  <button class="btn stop" onclick="mv('brake')">🛑 急停</button>
  <button class="btn" onclick="mv('turn_right')">➡️ 右转</button>
  <div></div><button class="btn" onclick="mv('backward')">⬇️ 后退</button><div></div>
</div>
<div class="row"><span style="font-size:12px">速度:<b id="spdv">80</b>%</span>
<input type="range" id="spd" min="30" max="100" value="80" oninput="spdv.textContent=this.value">
<span style="font-size:12px">时长:<b id="durv">800</b>ms</span>
<input type="range" id="dur" min="150" max="3000" step="50" value="800" oninput="durv.textContent=this.value"></div>
<div class="row">
  <button class="btn" style="flex:1;padding:7px;font-size:12px" onclick="mv('left_wheel')">◀️ 单测左轮</button>
  <button class="btn" style="flex:1;padding:7px;font-size:12px" onclick="mv('right_wheel')">▶️ 单测右轮</button>
</div>
<div class="row">
  <button class="btn act" style="flex:1" onclick="em('wiggle')">💕 扭动撒娇</button>
  <button class="btn act" style="flex:1" onclick="em('spin_happy')">✨ 开心转圈</button>
  <button class="btn act" style="flex:1" onclick="em('nod')">👀 凑近点头</button>
  <button class="btn act" style="flex:1" onclick="em('patrol')">🚗 桌面巡检</button>
  <button class="btn act" style="flex:1" onclick="em('shy_retreat')">😳 害羞后退</button>
</div>
<div class="row" style="font-size:12px">
  <label><input type="checkbox" id="linv"> 左轮反转</label>
  <label><input type="checkbox" id="rinv"> 右轮反转</label>
  <button class="btn" style="padding:6px 10px;font-size:12px" onclick="saveCal()">保存校准(NVS)</button>
</div></div>

<div class="card"><h2>📡 远程 OTA 更新系统 (双分区防变砖回滚)</h2>
<button class="btn ota" onclick="checkOta()">🔄 一键检查服务端新版本并自动升级</button>
<input type="file" id="binf" accept=".bin">
<button class="btn ota" onclick="pushBin()">🚀 浏览器直传内核 .bin 远程烧录</button>
<input type="text" id="aurl" placeholder="或输入 custom_assets.bin / 固件 URL (http://...)">
<div class="row">
  <button class="btn" style="flex:1;padding:8px;font-size:12px" onclick="pullFw()">URL 拉取内核 OTA</button>
  <button class="btn" style="flex:1;padding:8px;font-size:12px" onclick="pullAssets()">URL 远程更新动图资源</button>
</div>
<div class="prog"><div class="bar" id="bar"></div></div>
<div id="log">就绪</div></div>

<script>
const $=id=>document.getElementById(id);
const log=m=>{$('log').textContent=m};
async function api(u,b){
  try{
    const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});
    const t=await r.text();log(t);return t;
  }catch(e){log('请求失败: '+e)}
}
function mv(a){api('/api/move',{action:a,speed:+$('spd').value,duration_ms:+$('dur').value})}
function em(e){api('/api/move',{emote:e})}
async function pwr(m){await api('/api/power',{mode:m});setTimeout(refresh,1200)}
function saveCal(){api('/api/calibrate',{left_invert:$('linv').checked,right_invert:$('rinv').checked})}
async function checkOta(){log('正在检查服务端 OTA...');await api('/api/ota_check',{})}
async function pullFw(){const u=$('aurl').value.trim();if(!u)return log('请输入固件URL');await api('/api/ota_url',{url:u})}
async function pullAssets(){const u=$('aurl').value.trim();if(!u)return log('请输入资源包URL');await api('/api/ota_assets_url',{url:u})}
function pushBin(){
  const f=$('binf').files[0];if(!f)return log('请先选择 xiaozhi.bin 文件');
  if(!confirm('确认远程刷写 '+f.name+' ('+(f.size/1024).toFixed(0)+'KB)？刷完将自动重启。'))return;
  const x=new XMLHttpRequest();x.open('POST','/api/ota');
  x.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded*100/e.total);$('bar').style.width=p+'%';log('上传刷写中: '+p+'%')}};
  x.onload=()=>{log(x.responseText);if(x.status===200){$('bar').style.width='100%';setTimeout(refresh,7000)}};
  x.onerror=()=>log('上传中断');x.send(f);
}
async function refresh(){
  try{
    const d=await(await fetch('/api/status')).json();
    $('ver').textContent='v'+d.version+' ['+d.running_partition+']';
    $('linv').checked=!!d.chassis.calibration.left_invert;
    $('rinv').checked=!!d.chassis.calibration.right_invert;
    $('stat').innerHTML=`
      <div>IP: <b>${d.ip}</b></div><div>电源模式: <b>${d.power_mode==='sleep'?'🌙休眠省电':'☀️正常运行'}</b></div>
      <div>Wi-Fi RSSI: <b>${d.rssi} dBm</b></div><div>运行时间: <b>${d.uptime_s}s</b></div>
      <div>运行槽位: <b>${d.running_partition}</b> ➔ <b>${d.next_ota_partition}</b></div><div>动作: <b>${d.chassis.active_action}</b></div>
      <div>PCA9685: <b>${d.chassis.pca9685_online?(d.chassis.pca_awake?'✅唤醒就绪':'🌙休眠'):'❌未检出'} (M1=0x${(d.chassis.pca_mode1||0).toString(16)})</b></div><div>空闲内存: <b>${Math.round(d.free_sram/1024)}K/${Math.round(d.free_psram/1024)}K</b></div>`;
  }catch(e){log('状态读取失败: '+e)}
}
refresh();
</script></body></html>)HTML";

static std::string ReadReqBody(httpd_req_t* req, size_t max_len = 1024) {
    size_t len = req->content_len;
    if (len == 0 || len > max_len) {
        return "";
    }
    std::string body(len, '\0');
    size_t received = 0;
    while (received < len) {
        int r = httpd_req_recv(req, &body[received], len - received);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
            return "";
        }
        received += static_cast<size_t>(r);
    }
    return body;
}

static esp_err_t SendJson(httpd_req_t* req, const std::string& json, const char* status = HTTPD_200) {
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json.c_str(), json.size());
}

RoverOtaServer& RoverOtaServer::GetInstance() {
    static RoverOtaServer instance;
    return instance;
}

bool RoverOtaServer::Start(uint16_t port) {
    if (server_ != nullptr) {
        return true;
    }

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = port;
    cfg.max_uri_handlers = 12;
    cfg.max_open_sockets = 4;
    cfg.stack_size = 6144;
    cfg.lru_purge_enable = true;
    cfg.recv_wait_timeout = 15;
    cfg.send_wait_timeout = 15;

    esp_err_t err = httpd_start(&server_, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start Rover OTA HTTP server on port %u: %s", port, esp_err_to_name(err));
        return false;
    }

    const httpd_uri_t uris[] = {
        {"/", HTTP_GET, HandleIndex, nullptr},
        {"/api/status", HTTP_GET, HandleStatus, nullptr},
        {"/api/move", HTTP_POST, HandleMove, nullptr},
        {"/api/calibrate", HTTP_POST, HandleCalibrate, nullptr},
        {"/api/probe", HTTP_POST, HandleProbeI2c, nullptr},
        {"/api/ota", HTTP_POST, HandleOtaPush, nullptr},
        {"/api/ota_url", HTTP_POST, HandleOtaUrl, nullptr},
        {"/api/ota_check", HTTP_POST, HandleOtaCheck, nullptr},
        {"/api/ota_assets_url", HTTP_POST, HandleAssetsUrl, nullptr},
        {"/api/power", HTTP_POST, HandlePower, nullptr},
        {"/api/reboot", HTTP_POST, HandleReboot, nullptr},
    };
    for (const auto& u : uris) {
        httpd_register_uri_handler(server_, &u);
    }

    auto ip = WifiManager::GetInstance().GetIpAddress();
    ESP_LOGI(TAG, "Bian Rover Control & OTA Server listening on http://%s:%u/", ip.c_str(), port);
    return true;
}

void RoverOtaServer::Stop() {
    if (server_ != nullptr) {
        httpd_stop(server_);
        server_ = nullptr;
    }
}

esp_err_t RoverOtaServer::HandleIndex(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, kRoverIndexHtml, HTTPD_RESP_USE_STRLEN);
}

esp_err_t RoverOtaServer::HandleStatus(httpd_req_t* req) {
    const auto* app_desc = esp_app_get_description();
    const auto* run_part = esp_ota_get_running_partition();
    const auto* next_part = esp_ota_get_next_update_partition(nullptr);
    auto& wifi = WifiManager::GetInstance();

    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "kernel", "Bian-Rover-V1.5");
    cJSON_AddStringToObject(root, "version", app_desc ? app_desc->version : "unknown");
    cJSON_AddStringToObject(root, "power_mode", GetInstance().GetPowerMode().c_str());
    cJSON_AddStringToObject(root, "compile_time", app_desc ? app_desc->time : "");
    cJSON_AddStringToObject(root, "running_partition", run_part ? run_part->label : "unknown");
    cJSON_AddStringToObject(root, "next_ota_partition", next_part ? next_part->label : "unknown");
    cJSON_AddStringToObject(root, "ip", wifi.GetIpAddress().c_str());
    cJSON_AddStringToObject(root, "ssid", wifi.GetSsid().c_str());
    cJSON_AddNumberToObject(root, "rssi", wifi.GetRssi());
    cJSON_AddNumberToObject(root, "uptime_s", static_cast<double>(esp_timer_get_time() / 1000000LL));
    cJSON_AddNumberToObject(root, "free_sram", heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    cJSON_AddNumberToObject(root, "free_psram", heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    std::string chassis_str = RoverChassis::GetInstance().GetStatusJson();
    cJSON* chassis_obj = cJSON_Parse(chassis_str.c_str());
    if (chassis_obj) {
        cJSON_AddItemToObject(root, "chassis", chassis_obj);
    }

    char* str = cJSON_PrintUnformatted(root);
    std::string out(str ? str : "{}");
    if (str) cJSON_free(str);
    cJSON_Delete(root);
    return SendJson(req, out);
}

esp_err_t RoverOtaServer::HandleMove(httpd_req_t* req) {
    std::string body = ReadReqBody(req, 512);
    cJSON* root = cJSON_Parse(body.c_str());
    if (!root) {
        return SendJson(req, R"({"ok":false,"error":"invalid_json"})", HTTPD_400);
    }

    auto& chassis = RoverChassis::GetInstance();
    bool ok = false;
    cJSON* emote = cJSON_GetObjectItem(root, "emote");
    cJSON* action = cJSON_GetObjectItem(root, "action");
    cJSON* left = cJSON_GetObjectItem(root, "left");
    cJSON* right = cJSON_GetObjectItem(root, "right");

    int speed = 55;
    int duration = 600;
    if (auto* s = cJSON_GetObjectItem(root, "speed"); cJSON_IsNumber(s)) speed = s->valueint;
    if (auto* d = cJSON_GetObjectItem(root, "duration_ms"); cJSON_IsNumber(d)) duration = d->valueint;

    if (cJSON_IsString(emote)) {
        std::string em = emote->valuestring;
        ok = chassis.PerformAction(em);
        if (ok) {
            Application::GetInstance().Schedule([em]() {
                auto display = Board::GetInstance().GetDisplay();
                if (!display) return;
                if (em == "wiggle" || em == "dance") display->SetEmotion("loving");
                else if (em == "spin_happy" || em == "spin") display->SetEmotion("laughing");
                else if (em == "patrol") display->SetEmotion("thinking");
                else if (em == "shy_retreat" || em == "shy") display->SetEmotion("embarrassed");
                else display->SetEmotion("happy");
            });
        }
    } else if (cJSON_IsString(action)) {
        ok = chassis.Move(action->valuestring, speed, duration);
    } else if (cJSON_IsNumber(left) && cJSON_IsNumber(right)) {
        ok = chassis.DriveRaw(left->valueint, right->valueint, duration, false);
    }
    cJSON_Delete(root);

    return SendJson(req, ok ? R"({"ok":true})" : R"({"ok":false,"error":"pca9685_offline_or_bad_action"})");
}

esp_err_t RoverOtaServer::HandleCalibrate(httpd_req_t* req) {
    std::string body = ReadReqBody(req, 512);
    cJSON* root = cJSON_Parse(body.c_str());
    if (!root) {
        return SendJson(req, R"({"ok":false,"error":"invalid_json"})", HTTPD_400);
    }
    auto& chassis = RoverChassis::GetInstance();
    RoverCalibration cal = chassis.GetCalibration();
    if (auto* v = cJSON_GetObjectItem(root, "left_invert"); cJSON_IsBool(v)) cal.left_invert = cJSON_IsTrue(v);
    if (auto* v = cJSON_GetObjectItem(root, "right_invert"); cJSON_IsBool(v)) cal.right_invert = cJSON_IsTrue(v);
    if (auto* v = cJSON_GetObjectItem(root, "left_trim_pct"); cJSON_IsNumber(v)) cal.left_trim_pct = v->valueint;
    if (auto* v = cJSON_GetObjectItem(root, "right_trim_pct"); cJSON_IsNumber(v)) cal.right_trim_pct = v->valueint;
    if (auto* v = cJSON_GetObjectItem(root, "max_speed_pct"); cJSON_IsNumber(v)) cal.max_speed_pct = v->valueint;
    cJSON_Delete(root);

    chassis.SetCalibration(cal);
    return SendJson(req, R"({"ok":true,"saved":true})");
}

esp_err_t RoverOtaServer::HandleProbeI2c(httpd_req_t* req) {
    bool online = RoverChassis::GetInstance().ProbeDevices();
    return SendJson(req, online ? R"({"ok":true,"pca9685_online":true})" : R"({"ok":true,"pca9685_online":false})");
}

esp_err_t RoverOtaServer::HandleOtaPush(httpd_req_t* req) {
    size_t total_len = req->content_len;
    if (total_len < 65536) {
        return SendJson(req, R"({"ok":false,"error":"binary_too_small"})", HTTPD_400);
    }

    // Safety first: immediately stop motors and audio before writing flash!
    RoverChassis::GetInstance().EmergencyStop();
    Application::GetInstance().GetAudioService().Stop();

    const esp_partition_t* update_part = esp_ota_get_next_update_partition(nullptr);
    if (!update_part) {
        Application::GetInstance().GetAudioService().Start();
        return SendJson(req, R"({"ok":false,"error":"no_ota_partition"})", HTTPD_500);
    }
    if (total_len > update_part->size) {
        Application::GetInstance().GetAudioService().Start();
        return SendJson(req, R"({"ok":false,"error":"firmware_exceeds_partition"})", HTTPD_400);
    }

    ESP_LOGI(TAG, "Direct HTTP OTA push started: %u bytes -> partition %s (0x%lx)",
             (unsigned)total_len, update_part->label, update_part->address);

    auto display = Board::GetInstance().GetDisplay();
    if (display) {
        display->SetStatus("远程升级中...");
        display->SetChatMessage("system", "正在接收远程固件...");
    }

    constexpr size_t CHUNK_SZ = 4096;
    std::unique_ptr<char, decltype(&heap_caps_free)> buf(
        static_cast<char*>(heap_caps_malloc(CHUNK_SZ, MALLOC_CAP_INTERNAL)), &heap_caps_free);
    if (!buf) {
        Application::GetInstance().GetAudioService().Start();
        return SendJson(req, R"({"ok":false,"error":"oom"})", HTTPD_500);
    }

    esp_ota_handle_t ota_handle = 0;
    esp_err_t err = esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        Application::GetInstance().GetAudioService().Start();
        return SendJson(req, R"({"ok":false,"error":"ota_begin_failed"})", HTTPD_500);
    }

    size_t received = 0;
    int last_pct = -1;
    while (received < total_len) {
        size_t to_read = std::min(CHUNK_SZ, total_len - received);
        int r = httpd_req_recv(req, buf.get(), to_read);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT) {
                continue;
            }
            ESP_LOGE(TAG, "OTA recv interrupted at %u/%u", (unsigned)received, (unsigned)total_len);
            esp_ota_abort(ota_handle);
            Application::GetInstance().GetAudioService().Start();
            if (display) display->SetStatus("升级中断");
            return SendJson(req, R"({"ok":false,"error":"recv_failed"})", HTTPD_500);
        }
        err = esp_ota_write(ota_handle, buf.get(), static_cast<size_t>(r));
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
            esp_ota_abort(ota_handle);
            Application::GetInstance().GetAudioService().Start();
            return SendJson(req, R"({"ok":false,"error":"ota_write_failed"})", HTTPD_500);
        }
        received += static_cast<size_t>(r);
        int pct = static_cast<int>((received * 100ULL) / total_len);
        if (pct != last_pct && (pct % 5 == 0 || pct == 100)) {
            last_pct = pct;
            if (display) {
                char msg[48];
                snprintf(msg, sizeof(msg), "远程更新中 %d%%", pct);
                display->SetChatMessage("system", msg);
            }
        }
    }

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end validation failed: %s", esp_err_to_name(err));
        Application::GetInstance().GetAudioService().Start();
        if (display) display->SetChatMessage("system", "固件校验失败!");
        return SendJson(req, R"({"ok":false,"error":"ota_validation_failed"})", HTTPD_400);
    }

    err = esp_ota_set_boot_partition(update_part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        Application::GetInstance().GetAudioService().Start();
        return SendJson(req, R"({"ok":false,"error":"set_boot_partition_failed"})", HTTPD_500);
    }

    ESP_LOGI(TAG, "Direct HTTP OTA succeeded! Rebooting into %s...", update_part->label);
    if (display) {
        display->SetStatus("升级完成，即将重启");
        display->SetChatMessage("system", "新内核校验通过，正在重启...");
    }

    char resp_json[128];
    snprintf(resp_json, sizeof(resp_json),
             R"({"ok":true,"bytes":%u,"next_partition":"%s","rebooting":true})",
             (unsigned)received, update_part->label);
    SendJson(req, resp_json);

    Application::GetInstance().Schedule([]() {
        vTaskDelay(pdMS_TO_TICKS(1200));
        Application::GetInstance().Reboot();
    });
    return ESP_OK;
}

struct UpgradeTaskArgs {
    std::string url;
    std::string version;
    uint32_t delay_ms;
};

static void SpawnUpgradeTask(const std::string& url, const std::string& version, uint32_t delay_ms) {
    auto* args = new UpgradeTaskArgs{url, version, delay_ms};
    BaseType_t ok = xTaskCreate(
        [](void* arg) {
            std::unique_ptr<UpgradeTaskArgs> task_args(static_cast<UpgradeTaskArgs*>(arg));
            if (task_args->delay_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(task_args->delay_ms));
            }
            RoverChassis::GetInstance().EmergencyStop();
            Application::GetInstance().UpgradeFirmware(task_args->url, task_args->version);
            vTaskDelete(nullptr);
        },
        "rover_ota_pull", 8192, args, 4, nullptr);
    if (ok != pdPASS) {
        delete args;
        ESP_LOGE(TAG, "Failed to spawn rover_ota_pull task");
    }
}

esp_err_t RoverOtaServer::HandleOtaUrl(httpd_req_t* req) {
    std::string body = ReadReqBody(req, 512);
    cJSON* root = cJSON_Parse(body.c_str());
    if (!root) {
        return SendJson(req, R"({"ok":false,"error":"invalid_json"})", HTTPD_400);
    }
    cJSON* url_item = cJSON_GetObjectItem(root, "url");
    if (!cJSON_IsString(url_item) || strlen(url_item->valuestring) < 8) {
        cJSON_Delete(root);
        return SendJson(req, R"({"ok":false,"error":"missing_url"})", HTTPD_400);
    }
    std::string url = url_item->valuestring;
    cJSON_Delete(root);

    RoverChassis::GetInstance().EmergencyStop();
    SpawnUpgradeTask(url, "", 300);
    return SendJson(req, R"({"ok":true,"status":"upgrade_scheduled"})");
}

std::string RoverOtaServer::TriggerServerOtaCheck(uint32_t upgrade_delay_ms) {
    RoverChassis::GetInstance().EmergencyStop();
    auto ota = std::make_unique<Ota>();
    auto res = ota->CheckVersion();
    if (!res) {
        return R"({"ok":false,"error":"ota_server_unreachable"})";
    }
    cJSON* root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    cJSON_AddStringToObject(root, "current", ota->GetCurrentVersion().c_str());
    cJSON_AddStringToObject(root, "latest", ota->GetFirmwareVersion().c_str());
    if (ota->HasNewVersion()) {
        cJSON_AddBoolToObject(root, "has_update", true);
        cJSON_AddBoolToObject(root, "upgrading", true);
        SpawnUpgradeTask(ota->GetFirmwareUrl(), ota->GetFirmwareVersion(), upgrade_delay_ms);
    } else {
        cJSON_AddBoolToObject(root, "has_update", false);
    }
    char* str = cJSON_PrintUnformatted(root);
    std::string out(str ? str : "{}");
    if (str) cJSON_free(str);
    cJSON_Delete(root);
    return out;
}

esp_err_t RoverOtaServer::HandleOtaCheck(httpd_req_t* req) {
    std::string res = TriggerServerOtaCheck(400);
    return SendJson(req, res);
}

esp_err_t RoverOtaServer::HandleAssetsUrl(httpd_req_t* req) {
    std::string body = ReadReqBody(req, 512);
    cJSON* root = cJSON_Parse(body.c_str());
    if (!root) {
        return SendJson(req, R"({"ok":false,"error":"invalid_json"})", HTTPD_400);
    }
    cJSON* url_item = cJSON_GetObjectItem(root, "url");
    if (!cJSON_IsString(url_item) || strlen(url_item->valuestring) < 8) {
        cJSON_Delete(root);
        return SendJson(req, R"({"ok":false,"error":"missing_url"})", HTTPD_400);
    }
    std::string url = url_item->valuestring;
    cJSON_Delete(root);

    RoverChassis::GetInstance().EmergencyStop();
    {
        Settings settings("assets", true);
        settings.SetString("download_url", url);
    }
    SendJson(req, R"({"ok":true,"status":"assets_ota_scheduled_rebooting"})");
    Application::GetInstance().Schedule([]() {
        vTaskDelay(pdMS_TO_TICKS(1000));
        Application::GetInstance().Reboot();
    });
    return ESP_OK;
}

void RoverOtaServer::SetPowerCallbacks(PowerModeSetter setter, PowerModeGetter getter) {
    power_setter_ = std::move(setter);
    power_getter_ = std::move(getter);
}

std::string RoverOtaServer::GetPowerMode() const {
    return power_getter_ ? power_getter_() : "active";
}

bool RoverOtaServer::RequestPowerMode(const std::string& mode, uint32_t delay_ms) {
    if (mode != "sleep" && mode != "wake" && mode != "active" && mode != "deep_sleep") {
        return false;
    }
    if (!power_setter_) {
        return false;
    }
    auto setter = power_setter_;
    if (delay_ms == 0) {
        Application::GetInstance().Schedule([setter, mode]() { setter(mode); });
        return true;
    }
    struct PowerArgs {
        PowerModeSetter setter;
        std::string mode;
        uint32_t delay_ms;
    };
    auto* args = new PowerArgs{setter, mode, delay_ms};
    BaseType_t ok = xTaskCreate(
        [](void* arg) {
            std::unique_ptr<PowerArgs> a(static_cast<PowerArgs*>(arg));
            vTaskDelay(pdMS_TO_TICKS(a->delay_ms));
            Application::GetInstance().Schedule([s = a->setter, m = a->mode]() { s(m); });
            vTaskDelete(nullptr);
        },
        "rover_pwr", 4096, args, 3, nullptr);
    if (ok != pdPASS) {
        delete args;
        return false;
    }
    return true;
}

esp_err_t RoverOtaServer::HandlePower(httpd_req_t* req) {
    std::string body = ReadReqBody(req, 256);
    cJSON* root = cJSON_Parse(body.c_str());
    if (!root) {
        return SendJson(req, R"({"ok":false,"error":"invalid_json"})", HTTPD_400);
    }
    cJSON* mode_item = cJSON_GetObjectItem(root, "mode");
    if (!cJSON_IsString(mode_item)) {
        cJSON_Delete(root);
        return SendJson(req, R"({"ok":false,"error":"missing_mode"})", HTTPD_400);
    }
    std::string mode = mode_item->valuestring;
    cJSON_Delete(root);

    uint32_t delay = (mode == "deep_sleep") ? 600 : 150;
    bool ok = GetInstance().RequestPowerMode(mode, delay);
    if (!ok) {
        return SendJson(req, R"({"ok":false,"error":"invalid_mode"})", HTTPD_400);
    }
    return SendJson(req, std::string(R"({"ok":true,"mode":")") + mode + R"("})");
}

esp_err_t RoverOtaServer::HandleReboot(httpd_req_t* req) {
    RoverChassis::GetInstance().EmergencyStop();
    SendJson(req, R"({"ok":true,"rebooting":true})");
    Application::GetInstance().Schedule([]() {
        vTaskDelay(pdMS_TO_TICKS(800));
        Application::GetInstance().Reboot();
    });
    return ESP_OK;
}
