#include "maint_portal.h"
#include "daikin_sensors.h"
#include "airm_logic.h"
#include "gatt_miot.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_gap.h"
#include "nimble/nimble_port.h"
#include "nvs.h"

static const char *TAG = "PORTAL";

static bool s_active;
static daikin_user_cfg_t s_cfg;
static uint8_t s_bt_mac[6];
static bool s_bound;
static char s_did_hex[32];
static uint32_t s_login_cnt;
static gatt_miot_stats_t s_ble_stats;
static int64_t s_last_http_us;
static httpd_handle_t s_httpd;
static bool s_has_ble_raw;
static float s_ble_raw_t;
static float s_ble_raw_h;

static void touch_activity(void) { s_last_http_us = esp_timer_get_time(); }

static void delayed_restart_task(void *arg)
{
    uint32_t ms = (uint32_t)(uintptr_t)arg;
    vTaskDelay(pdMS_TO_TICKS(ms));
    esp_restart();
}

static void schedule_restart(uint32_t ms)
{
    xTaskCreate(delayed_restart_task, "reboot", 2048, (void *)(uintptr_t)ms, 5, NULL);
}

static void save_cfg_nvs(const daikin_user_cfg_t *cfg)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, AIRM_NVS_KEY_CFG, cfg, sizeof(*cfg)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static void erase_ident_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(AIRM_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_erase_key(h, AIRM_NVS_KEY_ID);
    nvs_commit(h);
    nvs_close(h);
}

static esp_err_t send_json(httpd_req_t *req, const char *json)
{
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static const char INDEX_HTML[] =
"<!doctype html><html lang='zh-CN'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>大金空气检测仪 · 树色维护面板</title><style>"
"body{font-family:system-ui,sans-serif;max-width:680px;margin:16px auto;padding:0 12px;background:#f4f6f8;color:#1f2328}"
".c{background:#fff;border-radius:10px;padding:14px;margin-bottom:12px;box-shadow:0 1px 4px rgba(0,0,0,.08)}"
"h2{margin:0 0 10px;font-size:17px}h3{margin:0 0 8px;font-size:15px}"
".g{display:grid;grid-template-columns:repeat(2,1fr);gap:8px}"
".m{background:#f8fafc;border-radius:8px;padding:8px}.m b{font-size:18px;display:block}"
"label{display:flex;justify-content:space-between;align-items:center;margin:7px 0;font-size:14px}"
"input,select{width:130px;padding:5px;border:1px solid #d0d7de;border-radius:6px}"
".bs{display:flex;flex-wrap:wrap;gap:8px;margin-top:10px}"
"button{padding:8px 12px;border:0;border-radius:7px;background:#0969da;color:#fff;cursor:pointer;font-size:13px}"
"button.w{background:#cf222e}button.s{background:#1a7f37}button.g2{background:#6e7781}"
"details.c{border:1px solid #f0b8b8}summary{font-size:15px;font-weight:600;color:#cf222e;cursor:pointer}"
"#msg,#smsg,#dmsg{font-size:13px;color:#0969da;margin-top:8px;min-height:18px}"
"</style></head><body>"
"<div class='c'><h2>大金 BRY88 空气检测仪（树色 0x6651）</h2>"
"<div style='font-size:12px;color:#cf222e;margin-bottom:6px'>提示: 维护热点开启期间蓝牙已暂停，改完请点下方按钮重启恢复米家连接（平时按1下RESET也可退出维护并重启回BLE）</div>"
"<div id='meta' style='font-size:12px;color:#57606a;margin-bottom:8px'>读取中...</div>"
"<div class='g' id='vals'></div>"
"<div class='bs'><button class='g2' type='button' onclick=\"post('/api/reboot','smsg')\">完成维护 · 重启回BLE模式</button></div>"
"<div id='smsg'></div></div>"
"<div class='c'><h3>温湿度长期稳态一键标定</h3>"
"<div style='font-size:12px;color:#57606a;margin-bottom:6px'>纯BLE静置1小时后进页：系统已锁定进页瞬间无Wi-Fi自发热的原始底数，直接填旁边标准表读数即可自动反算（安全可逆）。</div>"
"<label>标准表实际温度 (℃)<input id='rt' type='number' step='0.1' min='-20' max='60' placeholder='如 23.8'></label>"
"<label>标准表实际湿度 (%)<input id='rh' type='number' step='0.1' min='1' max='99' placeholder='如 50.5'></label>"
"<div class='bs'><button class='s' type='button' onclick='doCalTh()'>一键标定温湿度</button></div>"
"<div id='thmsg' style='font-size:13px;color:#0969da;margin-top:6px'></div></div>"
"<div class='c'><h3>常规参数设置</h3><form id='cf'>"
"<label>温度负偏移 (0.1℃, 默认45=-4.5℃)<input name='temp_off' type='number' min='-50' max='150'></label>"
"<label>湿度微调 (0.1%, 默认0)<input name='hum_off' type='number' min='-200' max='200'></label>"
"<label>TVOC系数 (0.1 ug/m3/ppb, 默认30=0.003mg)<input name='tvoc_scale' type='number' min='5' max='100'></label>"
"<label>AQI槽位模式<select name='aqi_mode'><option value='0'>国标 IAQI (0-500)</option><option value='1'>PM2.5 原始值</option></select></label>"
"<label>甲醛检测(ZE08)<select name='hcho_mode'><option value='0'>自动探测</option><option value='1'>禁用(恒0)</option></select></label>"
"<label>前面板空气指示灯<select name='led'><option value='1'>启用</option><option value='0'>关闭</option></select></label>"
"<div class='bs'><button type='submit'>保存常规参数</button></div></form>"
"<div id='msg'></div></div>"
"<div class='c'><h3>网页 OTA 升级 (仅限应用镜像 .bin &le; 1.5MB)</h3>"
"<input id='fw' type='file' accept='.bin'> <button onclick='doOta()'>上传并升级</button>"
"<div id='op' style='font-size:13px;margin-top:6px'></div></div>"
"<details class='c'><summary>进阶硬件标定与高危重置区（点击展开）</summary>"
"<div style='font-size:12px;color:#cf222e;margin:8px 0'>警告: CO2 硬件校准写入传感器永久 EEPROM，解绑/重置操作会清除配对或基线数据，请确认后再执行。</div>"
"<label>CO2手动校准基准 (400~1500 ppm, 默认420)<input id='co2_cal' type='number' min='400' max='1500' step='1'></label>"
"<div class='bs'>"
"<button class='s' type='button' onclick='doCalCo2()'>执行 CO2 硬件标定 (需通风预热3分钟)</button>"
"<button type='button' onclick=\"confirmPost('/api/reset_tvoc','确认清除 SGP30 TVOC 基线吗？重置后需保持通风连续运行 12 小时以上重建基线。')\">重置 TVOC 基线</button>"
"<button class='w' type='button' onclick=\"confirmPost('/api/unbind','确认清除米家绑定身份并重启吗？清除后需在米家 App 重新绑定设备。')\">解绑米家并重启</button>"
"<button class='w' type='button' onclick=\"confirmPost('/api/rotate_mac','确认轮换蓝牙 MAC 地址并解绑重启吗？设备将被识别为全新未绑定设备。')\">轮换蓝牙MAC并解绑重启</button>"
"</div><div id='dmsg'></div></details>"
"<script>"
"const $=id=>document.getElementById(id);"
"let loaded=false,curCo2=0;"
"async function load(){try{const r=await(await fetch('/api/status')).json();curCo2=r.co2;"
"$('meta').textContent=`固件: v${r.fw} | MAC: ${r.mac} | 米家: ${r.bound?'已绑定('+r.did+')':'未绑定'} | BLE: ${r.ble} | PM: ${r.pm_type} | SGP: ${r.sgp_hours}h${r.sgp_base?'(有基线)':''} | 运行: ${r.uptime}s`;"
"$('vals').innerHTML=`"
"<div class='m'>温度<b>${r.temp.toFixed(1)} ℃</b></div>"
"<div class='m'>湿度<b>${r.hum.toFixed(1)} %</b></div>"
"<div class='m'>CO2 (${r.co2_warm?'预热':'就绪'})<b>${r.co2} ppm</b></div>"
"<div class='m'>PM2.5 / AQI<b>${r.pm25} / ${r.aqi}</b></div>"
"<div class='m'>TVOC (${r.tvoc_warm?'预热':r.tvoc_ppb+'ppb'})<b>${r.tvoc.toFixed(2)} mg/m³</b></div>"
"<div class='m'>甲醛 (${r.hcho_det?'已接':'未接'})<b>${r.hcho.toFixed(2)} mg/m³</b></div>`;"
"if(!loaded){loaded=true;const f=$('cf');f.temp_off.value=r.cfg.temp_off;f.hum_off.value=r.cfg.hum_off;"
"f.tvoc_scale.value=r.cfg.tvoc_scale;$('co2_cal').value=r.cfg.co2_cal;f.aqi_mode.value=r.cfg.aqi_mode;"
"f.hcho_mode.value=r.cfg.hcho_mode;f.led.value=r.cfg.led;}}catch(e){}}"
"$('cf').onsubmit=async e=>{e.preventDefault();const p=new URLSearchParams(new FormData(e.target)).toString();"
"const r=await(await fetch('/api/config',{method:'POST',body:p})).json();$('msg').textContent=r.msg||'已保存';load();};"
"async function post(u,id='msg'){$(id).textContent='执行中...';const r=await(await fetch(u,{method:'POST'})).json();"
"$(id).textContent=r.msg||'完成';}"
"async function confirmPost(u,t){if(!confirm(t))return;await post(u,'dmsg');load();}"
"async function doCalCo2(){const v=Number($('co2_cal').value);"
"if(!Number.isInteger(v)||v<400||v>1500){$('dmsg').textContent='CO2校准基准须为 400~1500 ppm 整数';return;}"
"if(!confirm(`确认将传感器当前读数 ${curCo2} ppm 永久写入校准为基准 ${v} ppm 吗？\\n请确认已通风静置 10 分钟以上并已预热满 3 分钟。`))return;"
"$('dmsg').textContent='正在按 '+v+' ppm 校准 CO2...';"
"const r=await(await fetch('/api/cal_co2',{method:'POST',body:'ppm='+v})).json();"
"$('dmsg').textContent=r.msg||'完成';load();}"
"async function doCalTh(){const t=$('rt').value.trim(),h=$('rh').value.trim();"
"if(!t||!h){$('thmsg').textContent='请填写标准表温度与湿度';return;}"
"$('thmsg').textContent='正在反算并保存补偿参数...';"
"const r=await(await fetch('/api/cal_th',{method:'POST',body:'temp='+encodeURIComponent(t)+'&hum='+encodeURIComponent(h)})).json();"
"$('thmsg').textContent=r.msg||'完成';if(r.ok){$('cf').temp_off.value=r.temp_off;$('cf').hum_off.value=r.hum_off;load();}}"
"async function doOta(){const f=$('fw').files[0];if(!f){alert('请选择 .bin 文件');return;}"
"$('op').textContent='正在上传校验 '+f.size+' 字节，请勿断电...';"
"const res=await fetch('/api/ota',{method:'POST',body:f});const j=await res.json();"
"$('op').textContent=j.ok?'升级成功，设备正在重启回 BLE 模式！':'失败: '+(j.msg||res.status);}"
"load();setInterval(load,3000);"
"</script></body></html>";

static esp_err_t h_index(httpd_req_t *req)
{
    touch_activity();
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_status(httpd_req_t *req)
{
    touch_activity();
    daikin_readings_t r;
    daikin_sensors_get_readings(&r);
    const char *pm_s = (r.pm_type == AIRM_PM_2105) ? "PM2105" :
                       (r.pm_type == AIRM_PM_2005) ? "PM2005" : "未检出";
    char ble_s[72];
    snprintf(ble_s, sizeof(ble_s), "连%lu/断%lu/登%lu 写10:%lu/19:%lu/1A:%lu",
             (unsigned long)s_ble_stats.conn_cnt, (unsigned long)s_ble_stats.disc_cnt,
             (unsigned long)s_login_cnt, (unsigned long)s_ble_stats.wr10,
             (unsigned long)s_ble_stats.wr19, (unsigned long)s_ble_stats.wr1a);
    char buf[680];
    snprintf(buf, sizeof(buf),
        "{\"fw\":\"%s\",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"bound\":%s,\"did\":\"%s\",\"ble\":\"%s\","
        "\"pm_type\":\"%s\",\"uptime\":%lu,\"sgp_hours\":%lu,\"sgp_base\":%s,"
        "\"temp\":%.1f,\"hum\":%.1f,\"pm25\":%u,\"aqi\":%u,\"co2\":%u,\"co2_warm\":%s,"
        "\"tvoc\":%.3f,\"tvoc_ppb\":%u,\"tvoc_warm\":%s,\"hcho\":%.3f,\"hcho_det\":%s,"
        "\"cfg\":{\"temp_off\":%d,\"hum_off\":%d,\"tvoc_scale\":%u,\"co2_cal\":%u,"
        "\"aqi_mode\":%u,\"hcho_mode\":%u,\"led\":%u}}",
        AIRM_FW_VERSION,
        s_bt_mac[0], s_bt_mac[1], s_bt_mac[2], s_bt_mac[3], s_bt_mac[4], s_bt_mac[5],
        s_bound ? "true" : "false", s_did_hex, ble_s, pm_s,
        (unsigned long)r.uptime_sec, (unsigned long)r.sgp_hours,
        r.sgp_base_valid ? "true" : "false",
        r.temp_c, r.hum_pct, r.pm25_ug_m3, r.aqi, r.co2_ppm,
        (r.flags & DAIKIN_F_CO2_WARMUP) ? "true" : "false",
        r.tvoc_mg_m3, r.tvoc_ppb,
        (r.flags & DAIKIN_F_TVOC_WARMUP) ? "true" : "false",
        r.hcho_mg_m3, (r.flags & DAIKIN_F_HCHO_DETECTED) ? "true" : "false",
        s_cfg.temp_offset_x10, s_cfg.hum_offset_x10, s_cfg.tvoc_ug_per_ppb_x10,
        s_cfg.co2_cal_ppm, s_cfg.aqi_mode, s_cfg.hcho_mode, s_cfg.led_enable);
    return send_json(req, buf);
}

static int clamp_int(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static esp_err_t h_config(httpd_req_t *req)
{
    touch_activity();
    char body[256], v[24];
    int len = req->content_len;
    if (len <= 0 || len >= (int)sizeof(body)) {
        return send_json(req, "{\"ok\":false,\"msg\":\"请求体无效\"}");
    }
    int got = httpd_req_recv(req, body, len);
    if (got <= 0) return send_json(req, "{\"ok\":false,\"msg\":\"读取失败\"}");
    body[got] = '\0';
    if (httpd_query_key_value(body, "co2_cal", v, sizeof(v)) == ESP_OK) {
        uint16_t ppm = 0;
        if (!airm_parse_co2_cal_ppm(v, &ppm)) {
            return send_json(req, "{\"ok\":false,\"msg\":\"CO2校准基准须为 400~1500 ppm 整数\"}");
        }
        s_cfg.co2_cal_ppm = ppm;
    }
    if (httpd_query_key_value(body, "temp_off", v, sizeof(v)) == ESP_OK)
        s_cfg.temp_offset_x10 = (int16_t)clamp_int(atoi(v), -50, 150);
    if (httpd_query_key_value(body, "hum_off", v, sizeof(v)) == ESP_OK)
        s_cfg.hum_offset_x10 = (int16_t)clamp_int(atoi(v), -200, 200);
    if (httpd_query_key_value(body, "tvoc_scale", v, sizeof(v)) == ESP_OK)
        s_cfg.tvoc_ug_per_ppb_x10 = (uint16_t)clamp_int(atoi(v), 5, 100);
    if (httpd_query_key_value(body, "aqi_mode", v, sizeof(v)) == ESP_OK)
        s_cfg.aqi_mode = (atoi(v) == 1) ? DAIKIN_AQI_MODE_PM25 : DAIKIN_AQI_MODE_IAQI;
    if (httpd_query_key_value(body, "hcho_mode", v, sizeof(v)) == ESP_OK)
        s_cfg.hcho_mode = (atoi(v) == 1) ? DAIKIN_HCHO_OFF : DAIKIN_HCHO_AUTO;
    if (httpd_query_key_value(body, "led", v, sizeof(v)) == ESP_OK)
        s_cfg.led_enable = (atoi(v) != 0) ? 1u : 0u;
    save_cfg_nvs(&s_cfg);
    daikin_sensors_apply_cfg(&s_cfg);
    return send_json(req, "{\"ok\":true,\"msg\":\"参数已保存并生效\"}");
}

static esp_err_t h_cal_co2(httpd_req_t *req)
{
    touch_activity();
    if (req->content_len > 0) {
        char body[64], v[24];
        if (req->content_len >= (int)sizeof(body)) {
            return send_json(req, "{\"ok\":false,\"msg\":\"请求体无效\"}");
        }
        int got = httpd_req_recv(req, body, req->content_len);
        if (got <= 0) return send_json(req, "{\"ok\":false,\"msg\":\"读取失败\"}");
        body[got] = '\0';
        if (httpd_query_key_value(body, "ppm", v, sizeof(v)) == ESP_OK) {
            uint16_t ppm = 0;
            if (!airm_parse_co2_cal_ppm(v, &ppm)) {
                return send_json(req, "{\"ok\":false,\"msg\":\"CO2校准基准须为 400~1500 ppm 整数\"}");
            }
            if (ppm != s_cfg.co2_cal_ppm) {
                s_cfg.co2_cal_ppm = ppm;
                save_cfg_nvs(&s_cfg);
                daikin_sensors_apply_cfg(&s_cfg);
            }
        }
    }
    int rc = daikin_sensors_calibrate_co2(s_cfg.co2_cal_ppm);
    if (rc == 0) {
        char ok_msg[96];
        snprintf(ok_msg, sizeof(ok_msg), "{\"ok\":true,\"msg\":\"CO2 已按 %u ppm 校准成功！\"}", s_cfg.co2_cal_ppm);
        return send_json(req, ok_msg);
    }
    if (rc == 1) return send_json(req, "{\"ok\":false,\"msg\":\"CO2 预热未满 180 秒，请稍候\"}");
    return send_json(req, "{\"ok\":false,\"msg\":\"CO2 串口校准失败\"}");
}

static esp_err_t h_cal_th(httpd_req_t *req)
{
    touch_activity();
    char body[96], ts[24], hs[24];
    int len = req->content_len;
    if (len <= 0 || len >= (int)sizeof(body)) {
        return send_json(req, "{\"ok\":false,\"msg\":\"请求体无效\"}");
    }
    int got = httpd_req_recv(req, body, len);
    if (got <= 0) return send_json(req, "{\"ok\":false,\"msg\":\"读取失败\"}");
    body[got] = '\0';
    float target_t = 0.0f, target_rh = 0.0f;
    if (httpd_query_key_value(body, "temp", ts, sizeof(ts)) != ESP_OK ||
        httpd_query_key_value(body, "hum", hs, sizeof(hs)) != ESP_OK ||
        !airm_parse_float_range(ts, -20.0f, 60.0f, &target_t) ||
        !airm_parse_float_range(hs, 1.0f, 99.0f, &target_rh)) {
        return send_json(req, "{\"ok\":false,\"msg\":\"温度须为-20~60℃、湿度须为1~99%\"}");
    }
    daikin_readings_t r;
    daikin_sensors_get_readings(&r);
    float raw_t = s_has_ble_raw ? s_ble_raw_t : r.raw_temp_c;
    float raw_h = s_has_ble_raw ? s_ble_raw_h : r.raw_hum_pct;
    if (!s_has_ble_raw && !(r.flags & DAIKIN_F_TH)) {
        return send_json(req, "{\"ok\":false,\"msg\":\"温湿度传感器尚未就绪\"}");
    }
    int16_t toff = 0, hoff = 0;
    if (!airm_solve_th_cal(raw_t, raw_h, target_t, target_rh, &toff, &hoff)) {
        return send_json(req, "{\"ok\":false,\"msg\":\"原始读数异常或超出有效范围\"}");
    }
    s_cfg.temp_offset_x10 = toff;
    s_cfg.hum_offset_x10 = hoff;
    save_cfg_nvs(&s_cfg);
    daikin_sensors_apply_cfg(&s_cfg);
    char resp[192];
    snprintf(resp, sizeof(resp),
             "{\"ok\":true,\"temp_off\":%d,\"hum_off\":%d,\"msg\":\"标定完成：温度偏移=%d(%.1f℃)，湿度微调=%d(%.1f%%)\"}",
             (int)toff, (int)hoff, (int)toff, -(double)toff / 10.0, (int)hoff, (double)hoff / 10.0);
    return send_json(req, resp);
}

static esp_err_t h_reset_tvoc(httpd_req_t *req)
{
    touch_activity();
    daikin_sensors_reset_tvoc_baseline();
    return send_json(req, "{\"ok\":true,\"msg\":\"已清除 TVOC 基线，请保持通风 1 小时\"}");
}

static esp_err_t h_rotate_mac(httpd_req_t *req)
{
    touch_activity();
    s_cfg.mac_idx++;
    save_cfg_nvs(&s_cfg);
    erase_ident_nvs();
    send_json(req, "{\"ok\":true,\"msg\":\"已轮换 MAC 并解绑，1 秒后重启\"}");
    schedule_restart(1000);
    return ESP_OK;
}

static esp_err_t h_unbind(httpd_req_t *req)
{
    touch_activity();
    erase_ident_nvs();
    send_json(req, "{\"ok\":true,\"msg\":\"已清除米家绑定身份，1 秒后重启\"}");
    schedule_restart(1000);
    return ESP_OK;
}

static esp_err_t h_reboot(httpd_req_t *req)
{
    touch_activity();
    send_json(req, "{\"ok\":true,\"msg\":\"正在重启回到纯 BLE 模式\"}");
    schedule_restart(600);
    return ESP_OK;
}

static bool verify_app_hdr(const uint8_t hdr[36])
{
    if (hdr[0] != 0xE9u) return false;
    uint32_t magic = 0;
    memcpy(&magic, hdr + 0x20, 4);
    return magic == ESP_APP_DESC_MAGIC_WORD;
}

static esp_err_t h_ota(httpd_req_t *req)
{
    touch_activity();
    if (req->content_len < 36 || req->content_len > 0x180000) {
        return send_json(req, "{\"ok\":false,\"msg\":\"固件体积须在36B~1.5MB之间\"}");
    }
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) return send_json(req, "{\"ok\":false,\"msg\":\"未找到备用OTA分区\"}");

    uint8_t buf[1024], hdr[36];
    size_t hdr_got = 0, rem = (size_t)req->content_len;
    esp_ota_handle_t ota_h = 0;
    bool began = false;
    while (rem > 0) {
        size_t ask = rem > sizeof(buf) ? sizeof(buf) : rem;
        int n = httpd_req_recv(req, (char *)buf, ask);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (n <= 0) {
            if (began) esp_ota_abort(ota_h);
            return send_json(req, "{\"ok\":false,\"msg\":\"接收中断\"}");
        }
        touch_activity();
        rem -= (size_t)n;
        if (!began) {
            size_t need = 36u - hdr_got;
            size_t take = (size_t)n < need ? (size_t)n : need;
            memcpy(hdr + hdr_got, buf, take);
            hdr_got += take;
            if (hdr_got < 36u) continue;
            if (!verify_app_hdr(hdr)) {
                return send_json(req, "{\"ok\":false,\"msg\":\"非ESP32应用镜像(禁止上传factory.bin)\"}");
            }
            if (esp_ota_begin(part, (size_t)req->content_len, &ota_h) != ESP_OK) {
                return send_json(req, "{\"ok\":false,\"msg\":\"esp_ota_begin失败\"}");
            }
            began = true;
            if (esp_ota_write(ota_h, hdr, 36u) != ESP_OK ||
                ((size_t)n > take && esp_ota_write(ota_h, buf + take, (size_t)n - take) != ESP_OK)) {
                esp_ota_abort(ota_h);
                return send_json(req, "{\"ok\":false,\"msg\":\"写入Flash失败\"}");
            }
        } else if (esp_ota_write(ota_h, buf, (size_t)n) != ESP_OK) {
            esp_ota_abort(ota_h);
            return send_json(req, "{\"ok\":false,\"msg\":\"写入Flash失败\"}");
        }
    }
    if (!began || esp_ota_end(ota_h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK) {
        if (began) esp_ota_abort(ota_h);
        return send_json(req, "{\"ok\":false,\"msg\":\"镜像校验或切换启动槽失败\"}");
    }
    send_json(req, "{\"ok\":true,\"msg\":\"升级成功，即将重启\"}");
    schedule_restart(1200);
    return ESP_OK;
}

static void portal_watchdog_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if ((esp_timer_get_time() - s_last_http_us) >= 600LL * 1000LL * 1000LL) {
            ESP_LOGW(TAG, "维护门户 10 分钟无操作，自动重启回纯 BLE 模式");
            esp_restart();
        }
    }
}

bool maint_portal_is_active(void) { return s_active; }

void maint_portal_start(const daikin_user_cfg_t *cfg, const uint8_t bt_mac_msb[6],
                        bool bound, const char *did_hex, uint32_t login_cnt)
{
    if (s_active) return;
    s_active = true;
    s_cfg = *cfg;
    memcpy(s_bt_mac, bt_mac_msb, 6);
    s_bound = bound;
    s_login_cnt = login_cnt;
    memset(&s_ble_stats, 0, sizeof(s_ble_stats));
    gatt_miot_get_stats(&s_ble_stats);
    strncpy(s_did_hex, did_hex ? did_hex : "none", sizeof(s_did_hex) - 1);
    s_did_hex[sizeof(s_did_hex) - 1] = '\0';
    touch_activity();

    daikin_readings_t r0;
    daikin_sensors_get_readings(&r0);
    s_has_ble_raw = (r0.flags & DAIKIN_F_TH) != 0;
    s_ble_raw_t = r0.raw_temp_c;
    s_ble_raw_h = r0.raw_hum_pct;

    ESP_LOGW(TAG, "正在关闭 BLE 并启动 Wi-Fi 维护与 OTA 门户...");
    if (ble_gap_adv_active()) ble_gap_adv_stop();
    if (nimble_port_stop() == 0) {
        vTaskDelay(pdMS_TO_TICKS(120));
        nimble_port_deinit();
    }

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t ev_err = esp_event_loop_create_default();
    if (ev_err != ESP_OK && ev_err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(ev_err);
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t winit = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&winit));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));

    wifi_config_t wcfg;
    memset(&wcfg, 0, sizeof(wcfg));
    snprintf((char *)wcfg.ap.ssid, sizeof(wcfg.ap.ssid),
             "DAIKIN-AIRM-%02X%02X", s_bt_mac[4], s_bt_mac[5]);
    wcfg.ap.ssid_len = (uint8_t)strlen((const char *)wcfg.ap.ssid);
    strcpy((char *)wcfg.ap.password, "12345678");
    wcfg.ap.channel = 6;
    wcfg.ap.max_connection = 4;
    wcfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wcfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.max_uri_handlers = 12;
    hcfg.stack_size = 6144;
    hcfg.recv_wait_timeout = 30;
    ESP_ERROR_CHECK(httpd_start(&s_httpd, &hcfg));

    static const httpd_uri_t uris[] = {
        { "/",               HTTP_GET,  h_index,      NULL },
        { "/api/status",     HTTP_GET,  h_status,     NULL },
        { "/api/config",     HTTP_POST, h_config,     NULL },
        { "/api/cal_co2",    HTTP_POST, h_cal_co2,    NULL },
        { "/api/cal_th",     HTTP_POST, h_cal_th,     NULL },
        { "/api/reset_tvoc", HTTP_POST, h_reset_tvoc, NULL },
        { "/api/rotate_mac", HTTP_POST, h_rotate_mac, NULL },
        { "/api/unbind",     HTTP_POST, h_unbind,     NULL },
        { "/api/reboot",     HTTP_POST, h_reboot,     NULL },
        { "/api/ota",        HTTP_POST, h_ota,        NULL },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s_httpd, &uris[i]);
    }
    xTaskCreate(portal_watchdog_task, "portal_wd", 2048, NULL, 2, NULL);
    ESP_LOGW(TAG, "维护热点已开启: SSID=%s 密码=12345678 地址=http://192.168.4.1/",
             (const char *)wcfg.ap.ssid);
}
