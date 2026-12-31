#include "phone_remote.h"

#include <esp_log.h>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>

#define TAG "PhoneRemote"

static const char* kPageTemplate = R"HTML(<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>双轮机器人遥控</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;padding:12px;background:#11161d;color:#e8edf4;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
h1{font-size:16px;margin:4px 0 10px;font-weight:600}
.card{background:#1b232e;border:1px solid #2c3746;border-radius:12px;padding:12px;margin-bottom:10px}
.row{display:flex;align-items:center;gap:8px;flex-wrap:wrap}
button{border:1px solid #3a485a;background:#263242;color:#e8edf4;border-radius:9px;padding:10px 12px;font-size:14px;cursor:pointer;min-height:42px}
button:active{background:#3a4d63}
button.primary{background:#2563eb;border-color:#2563eb;color:#fff}
button.danger{background:#b91c1c;border-color:#b91c1c;color:#fff;flex:1;font-size:16px}
button.small{padding:7px 10px;min-height:34px;font-size:13px}
button.on{background:#15803d;border-color:#15803d;color:#fff}
label{font-size:13px;color:#a9b8ca}
.val{font-size:13px;color:#7dd3fc;min-width:28px;text-align:right;font-variant-numeric:tabular-nums}
input[type=range]{width:100%;accent-color:#38bdf8;height:28px}
.cam{width:100%;border-radius:8px;display:block;background:#0b0f14;aspect-ratio:4/3;object-fit:contain}
#joy{width:190px;height:190px;border-radius:50%;background:#131b25;border:2px solid #33445a;position:relative;touch-action:none;margin:0 auto;user-select:none}
#joy::before,#joy::after{content:"";position:absolute;background:#2b3a4d}
#joy::before{left:50%;top:14px;bottom:14px;width:1px}
#joy::after{top:50%;left:14px;right:14px;height:1px}
#knob{width:74px;height:74px;border-radius:50%;background:#2563eb;border:2px solid #93c5fd;position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);pointer-events:none}
#status{font-size:12px;color:#93a4b8;margin-top:6px}
</style></head><body>
<h1>双轮机器人 · 手机遥控 <span id="link" style="font-size:12px;color:#4ade80">已连接</span></h1>
<div class="card">
  <img id="cam" class="cam" src="__CAM_BASE__/capture" alt="摄像头画面">
  <div id="status">等待状态…</div>
</div>
<div class="card">
  <div class="row" style="justify-content:center;margin-bottom:10px"><span style="font-size:13px;color:#a9b8ca">拖动摇杆控制前进/后退/转向，松手即停</span></div>
  <div id="joy"><div id="knob"></div></div>
  <div class="row" style="margin-top:10px"><button class="danger" onclick="stopCar()">紧急停车</button></div>
</div>
<div class="card">
  <div class="row"><label style="width:42px">左臂</label><input type="range" min="20" max="160" id="l" value="20"><span class="val" id="lv">20</span></div>
  <div class="row"><label style="width:42px">右臂</label><input type="range" min="20" max="160" id="r" value="20"><span class="val" id="rv">20</span></div>
  <div class="row" style="margin-top:6px">
    <button class="small" onclick="preset(20)">双臂下垂</button>
    <button class="small" onclick="preset(90)">双臂平举</button>
    <button class="small" onclick="preset(160)">双臂高举</button>
  </div>
</div>
<div class="card">
  <div class="row">
    <button class="small" onclick="emotion('dance')">跳舞</button>
    <button class="small" onclick="emotion('happy')">开心</button>
    <button class="small" onclick="emotion('wakeup')">打招呼</button>
    <button class="small" onclick="emotion('curious')">好奇</button>
    <button class="small" onclick="emotion('love')">亲昵</button>
    <button class="small" onclick="emotion('shy')">害羞</button>
  </div>
  <div class="row" style="margin-top:8px"><button class="small" id="ledbtn" onclick="toggleLed()">补光灯：关</button></div>
</div>
<script>
var CAM='__CAM_BASE__';
var ledOn=false;
function post(body){return fetch('/cmd',{method:'POST',headers:{'Content-Type':'text/plain'},body:body}).catch(function(){document.getElementById('link').textContent='连接中断';});}
function stopCar(){active=false;tx=ty=0;knob.style.left='50%';knob.style.top='50%';if(timer){clearInterval(timer);timer=null;}post('t=stop');}
function arm(l,r){post('t=arm&left='+l+'&right='+r);}
function preset(a){document.getElementById('l').value=a;document.getElementById('r').value=a;upd();arm(a,a);}
function emotion(n){stopCar();post('t=emotion&name='+n);}
function toggleLed(){ledOn=!ledOn;var b=document.getElementById('ledbtn');b.textContent='补光灯：'+(ledOn?'开':'关');b.className=ledOn?'small on':'small';post('t=flash&on='+(ledOn?1:0));}
function upd(){document.getElementById('lv').textContent=document.getElementById('l').value;document.getElementById('r').textContent=document.getElementById('r').value;}
['l','r'].forEach(function(x){document.getElementById(x).addEventListener('change',function(){arm(document.getElementById('l').value,document.getElementById('r').value);});document.getElementById(x).addEventListener('input',upd);});
var joy=document.getElementById('joy'),knob=document.getElementById('knob');
var active=false,tx=0,ty=0,timer=null;
function moveKnob(dx,dy){knob.style.left=(50+dx*35)+'%';knob.style.top=(50+dy*35)+'%';}
function pointer(e){var r=joy.getBoundingClientRect(),cx=r.left+r.width/2,cy=r.top+r.height/2;var dx=(e.clientX-cx)/(r.width/2),dy=(e.clientY-cy)/(r.height/2);var len=Math.hypot(dx,dy);if(len>1){dx/=len;dy/=len;}tx=dx;ty=-dy;moveKnob(dx,dy);}
function driveTick(){var th=Math.round(ty*750),turn=Math.round(tx*600);var l=Math.max(-1000,Math.min(1000,th+turn)),r=Math.max(-1000,Math.min(1000,th-turn));post('t=drive&l='+l+'&r='+r);}
joy.addEventListener('pointerdown',function(e){active=true;document.getElementById('link').textContent='已连接';joy.setPointerCapture(e.pointerId);pointer(e);driveTick();if(!timer)timer=setInterval(driveTick,150);});
joy.addEventListener('pointermove',function(e){if(active)pointer(e);});
joy.addEventListener('pointerup',stopCar);
joy.addEventListener('pointercancel',stopCar);
setInterval(function(){var img=document.getElementById('cam');img.src=CAM+'/capture?t='+Date.now();},1400);
setInterval(function(){fetch('/status').then(function(r){return r.json();}).then(function(j){document.getElementById('link').textContent='已连接';document.getElementById('status').textContent='电机:'+(j.motor==='moving'?'运行中':'停止')+' · 电量:'+j.battery+'%'+(j.charging?' 充电中':'')+' · 状态:'+j.state;}).catch(function(){document.getElementById('link').textContent='连接中断';});},2000);
upd();
</script></body></html>)HTML";

static int GetIntParam(const std::string& body, const char* key, int def) {
    std::string token = std::string(key) + "=";
    size_t p = body.find(token);
    if (p == std::string::npos) return def;
    p += token.size();
    const char* s = body.c_str() + p;
    char* end = nullptr;
    long v = strtol(s, &end, 10);
    if (end == s) return def;
    return (int)v;
}

static std::string GetStrParam(const std::string& body, const char* key) {
    std::string token = std::string(key) + "=";
    size_t p = body.find(token);
    if (p == std::string::npos) return "";
    p += token.size();
    size_t e = body.find('&', p);
    return body.substr(p, e == std::string::npos ? std::string::npos : e - p);
}

PhoneRemote& PhoneRemote::GetInstance() {
    static PhoneRemote instance;
    return instance;
}

std::string PhoneRemote::RenderPage(const std::string& cam_base) {
    std::string page(kPageTemplate);
    const std::string placeholder = "__CAM_BASE__";
    size_t pos = 0;
    while ((pos = page.find(placeholder, pos)) != std::string::npos) {
        page.replace(pos, placeholder.size(), cam_base);
        pos += cam_base.size();
    }
    return page;
}

void PhoneRemote::Initialize(const Handlers& handlers) {
    handlers_ = handlers;
    if (server_ != nullptr) return;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 8080;                 // 80 留给配网 AP，避免冲突
    config.task_priority = 3;                  // 低优先级，不抢音频线程
    config.stack_size = 8192;                  // 处理函数可能同步调用 CameraActions::Send()
    config.max_uri_handlers = 3;
    config.max_open_sockets = 2;               // 严格限制并发连接
    config.lru_purge_enable = true;

    if (httpd_start(&server_, &config) != ESP_OK) {
        ESP_LOGE(TAG, "手机遥控 HTTP 服务启动失败 (:8080)");
        return;
    }

    httpd_uri_t root = {};
    root.uri = "/";
    root.method = HTTP_GET;
    root.handler = HandleRoot;
    root.user_ctx = nullptr;
    httpd_register_uri_handler(server_, &root);

    httpd_uri_t status = {};
    status.uri = "/status";
    status.method = HTTP_GET;
    status.handler = HandleStatus;
    status.user_ctx = nullptr;
    httpd_register_uri_handler(server_, &status);

    httpd_uri_t cmd = {};
    cmd.uri = "/cmd";
    cmd.method = HTTP_POST;
    cmd.handler = HandleCmd;
    cmd.user_ctx = nullptr;
    httpd_register_uri_handler(server_, &cmd);

    xTaskCreate(WatchdogTask, "phone_wdt", 2048, nullptr, 2, nullptr);
    ESP_LOGI(TAG, "手机遥控就绪: http://<主控IP>:8080/ (局域网)");
}

esp_err_t PhoneRemote::HandleRoot(httpd_req_t* req) {
    auto& self = GetInstance();
    std::string cam_base = self.handlers_.camera_base_url ? self.handlers_.camera_base_url() : "";
    std::string page = RenderPage(cam_base);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, page.c_str(), page.length());
}

esp_err_t PhoneRemote::HandleStatus(httpd_req_t* req) {
    auto& self = GetInstance();
    std::string body = self.handlers_.status_json ? self.handlers_.status_json() : std::string("{\"ok\":true}");
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body.c_str(), body.length());
}

esp_err_t PhoneRemote::HandleCmd(httpd_req_t* req) {
    auto& self = GetInstance();
    char buf[256] = {0};
    size_t len = req->content_len;
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    if (len > 0) {
        int received = httpd_req_recv(req, buf, len);
        if (received <= 0) {
            httpd_resp_set_status(req, "400 Bad Request");
            return httpd_resp_send(req, "read failed", 11);
        }
        buf[received] = '\0';
    }
    std::string body(buf);
    std::string t = GetStrParam(body, "t");

    if (t == "drive") {
        int l = std::clamp(GetIntParam(body, "l", 0), -1000, 1000);
        int r = std::clamp(GetIntParam(body, "r", 0), -1000, 1000);
        self.driving_.store(true);
        self.last_drive_tick_.store(xTaskGetTickCount());
        if (self.handlers_.drive) self.handlers_.drive(l, r);
    } else if (t == "stop") {
        self.driving_.store(false);
        if (self.handlers_.stop) self.handlers_.stop();
    } else if (t == "arm") {
        int l = GetIntParam(body, "left", -1);
        int r = GetIntParam(body, "right", -1);
        if (l >= 0 || r >= 0) {
            if (l >= 0) l = std::clamp(l, 20, 160);
            if (r >= 0) r = std::clamp(r, 20, 160);
            if (self.handlers_.arm) self.handlers_.arm(l, r);
        }
    } else if (t == "emotion") {
        std::string name = GetStrParam(body, "name");
        static const char* kAllowed[] = {"dance", "happy", "love", "curious",
                                         "angry", "shy", "sad", "wakeup"};
        for (auto* allowed : kAllowed) {
            if (name == allowed) {
                if (self.handlers_.emotion) self.handlers_.emotion(name.c_str());
                break;
            }
        }
    } else if (t == "flash") {
        bool on = GetIntParam(body, "on", 0) != 0;
        if (self.handlers_.flash) self.handlers_.flash(on);
    } else {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_send(req, "unknown cmd", 11);
    }
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, "ok", 2);
}

void PhoneRemote::WatchdogTask(void* arg) {
    (void)arg;
    auto& self = GetInstance();
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (self.driving_.load() &&
            (int32_t)(xTaskGetTickCount() - self.last_drive_tick_.load()) > pdMS_TO_TICKS(450)) {
            self.driving_.store(false);
            if (self.handlers_.stop) self.handlers_.stop();
            ESP_LOGW(TAG, "手机遥控指令超时，自动停车");
        }
    }
}
