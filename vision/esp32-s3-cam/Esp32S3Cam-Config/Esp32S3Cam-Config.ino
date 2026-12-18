/*
 * ESP32-S3 CAM Video Stream + WiFi Config (Single-File Sketch)
 *
 * Target Hardware:
 *   - Board  : ESP32-S3-WROOM-1-N16R8 CAM (16MB Flash, 8MB OPI PSRAM)
 *   - Sensor : OV3660 (also compatible with OV2640, auto-detected via SCCB)
 *
 * Features ported from Esp32Cam-Config + S3 upgrades:
 *   - Inline ESP32-S3 CAM GPIO pinout (no external pin mapping header needed)
 *   - Dual-port serial logging (Serial + UART0 Serial0) so logs show on both OTG and COM4
 *   - Pre-allocates QXGA PSRAM buffers then steps down to SVGA to prevent cam_hal: FB-OVF
 *   - 16MHz XCLK (dedicated OV3660 PLL profile + exact 160MHz/10 divider on S3)
 *   - URL-decoded WiFi config form + NVS ("wifi" namespace) persistence
 *   - Dual HTTP servers + camera mutex:
 *       Port 80: /, /capture, /set, /wifi_config, and /stream (302 -> :81)
 *       Port 81: /stream (MJPEG) — yields immediately on capture_pending
 */

#include "esp_camera.h"
#include <WiFi.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "img_converters.h"
#include "Arduino.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdarg.h>

// Access Point credentials (used when no saved station WiFi works)
const char* ap_ssid     = "ESP32-S3-CAM";
const char* ap_password = "123456789";

#define PART_BOUNDARY "123456789000000000000987654321"

// ESP32-S3 WROOM N16R8 CAM inline pinout (OV3660 / OV2640 24P DVP)
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     15
#define SIOD_GPIO_NUM      4
#define SIOC_GPIO_NUM      5
#define Y9_GPIO_NUM       16
#define Y8_GPIO_NUM       17
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       12
#define Y5_GPIO_NUM       10
#define Y4_GPIO_NUM        8
#define Y3_GPIO_NUM        9
#define Y2_GPIO_NUM       11
#define VSYNC_GPIO_NUM     6
#define HREF_GPIO_NUM      7
#define PCLK_GPIO_NUM     13

static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY     = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART         = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

httpd_handle_t camera_httpd = NULL;
httpd_handle_t stream_httpd = NULL;
SemaphoreHandle_t cam_mutex = NULL;

String        new_ip_address  = "";
bool          isConnected     = false;
bool          g_has_psram     = false;
volatile bool capture_pending = false;

// ---------------------------------------------------------------- dual-port serial logging

static void logPrint(const String &s) {
  Serial.print(s);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial0.print(s);
#endif
}

static void logPrintln(const String &s) {
  Serial.println(s);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial0.println(s);
#endif
}

static void logPrintln() {
  Serial.println();
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial0.println();
#endif
}

static void logPrintf(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial0.print(buf);
#endif
}

// ---------------------------------------------------------------- helpers

// URL decode: %40 -> @, + -> space
static String urlDecode(const String &src) {
  String out;
  out.reserve(src.length());
  for (size_t i = 0; i < src.length(); i++) {
    char c = src[i];
    if (c == '%' && i + 2 < src.length()) {
      char hex[3] = { src[i + 1], src[i + 2], 0 };
      char *end = nullptr;
      long v = strtol(hex, &end, 16);
      if (end && *end == '\0') {
        out += (char)v;
        i += 2;
      } else {
        out += c;
      }
    } else if (c == '+') {
      out += ' ';
    } else {
      out += c;
    }
  }
  return out;
}

// Extract "key=value" from application/x-www-form-urlencoded body
static String formGet(const String &body, const String &key) {
  String pat = key + "=";
  int start = body.indexOf(pat);
  if (start < 0) return String();
  start += pat.length();
  int end = body.indexOf('&', start);
  if (end < 0) end = body.length();
  return urlDecode(body.substring(start, end));
}

static bool lockCamera(uint32_t timeoutMs) {
  if (!cam_mutex) return true;
  return xSemaphoreTake(cam_mutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

static void unlockCamera() {
  if (cam_mutex) xSemaphoreGive(cam_mutex);
}

static void applyLowLatencyWifi() {
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setTxPower(WIFI_POWER_15dBm);
}

// ---------------------------------------------------------------- stream (:81)

static esp_err_t stream_handler(httpd_req_t *req) {
  if (!isConnected) {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not connected");
    return ESP_FAIL;
  }

  esp_err_t res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  const size_t kMaxStreamJpg = 262144;
  uint8_t *copy_buf = g_has_psram
    ? (uint8_t *)heap_caps_malloc(kMaxStreamJpg, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
    : NULL;

  char part_buf[64];

  while (true) {
    if (capture_pending) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    if (!lockCamera(2000)) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      unlockCamera();
      logPrintln("Camera capture failed");
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    size_t _jpg_buf_len = 0;
    uint8_t *_jpg_buf = NULL;
    bool copied_to_psram = false;
    bool heap_allocated = false;

    if (fb->format != PIXFORMAT_JPEG) {
      heap_allocated = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
      esp_camera_fb_return(fb);
      fb = NULL;
      unlockCamera();
      if (!heap_allocated) {
        logPrintln("JPEG conversion failed");
        break;
      }
    } else if (copy_buf != NULL && fb->len <= kMaxStreamJpg) {
      _jpg_buf_len = fb->len;
      memcpy(copy_buf, fb->buf, _jpg_buf_len);
      _jpg_buf = copy_buf;
      copied_to_psram = true;
      esp_camera_fb_return(fb);
      fb = NULL;
      unlockCamera();  // release camera mutex before slow TCP sends
    } else {
      _jpg_buf_len = fb->len;
      _jpg_buf = fb->buf;
    }

    size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART, _jpg_buf_len);
    res = httpd_resp_send_chunk(req, part_buf, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));

    if (fb) {
      esp_camera_fb_return(fb);
      fb = NULL;
      unlockCamera();
    } else if (heap_allocated && _jpg_buf) {
      free(_jpg_buf);
      _jpg_buf = NULL;
    } else if (copied_to_psram) {
      _jpg_buf = NULL;
    }

    if (res != ESP_OK) break;   // client disconnected
    if (capture_pending) {
      vTaskDelay(pdMS_TO_TICKS(10));
    } else {
      taskYIELD();
    }
  }

  if (copy_buf) {
    free(copy_buf);
  }
  return res;
}

// Redirect :80/stream -> :81/stream so port 80 stays responsive for /capture
static esp_err_t stream_redirect_handler(httpd_req_t *req) {
  char host_buf[64] = {0};
  String host;
  if (httpd_req_get_hdr_value_str(req, "Host", host_buf, sizeof(host_buf)) == ESP_OK) {
    host = String(host_buf);
    int colon = host.indexOf(':');
    if (colon >= 0) host = host.substring(0, colon);
  }
  if (host.length() == 0) {
    host = isConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  }
  String location = "http://" + host + ":81/stream";
  httpd_resp_set_status(req, "302 Found");
  httpd_resp_set_hdr(req, "Location", location.c_str());
  httpd_resp_send(req, NULL, 0);
  return ESP_OK;
}

// ---------------------------------------------------------------- capture (:80)

static esp_err_t capture_handler(httpd_req_t *req) {
  capture_pending = true;
  bool locked = lockCamera(2000);
  capture_pending = false;

  if (!locked) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera busy");
    return ESP_FAIL;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    unlockCamera();
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  size_t jpg_len = 0;
  uint8_t *jpg_buf = NULL;
  bool allocated = false;

  if (fb->format != PIXFORMAT_JPEG) {
    allocated = frame2jpg(fb, 80, &jpg_buf, &jpg_len);
    esp_camera_fb_return(fb);
    fb = NULL;
    if (!allocated) {
      unlockCamera();
      httpd_resp_send_500(req);
      return ESP_FAIL;
    }
  } else {
    jpg_len = fb->len;
    jpg_buf = fb->buf;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
  esp_err_t res = httpd_resp_send(req, (const char *)jpg_buf, jpg_len);

  if (fb) {
    esp_camera_fb_return(fb);
  } else if (allocated && jpg_buf) {
    free(jpg_buf);
  }
  unlockCamera();
  return res;
}

// ---------------------------------------------------------------- sensor control (/set)

static esp_err_t set_handler(httpd_req_t *req) {
  char query[160] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing query");
    return ESP_FAIL;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  char val[32];
  int rc = 0;

  if (httpd_query_key_value(query, "toggle", val, sizeof(val)) == ESP_OK) {
    if (strcmp(val, "vflip") == 0) {
      rc |= s->set_vflip(s, s->status.vflip ? 0 : 1);
    } else if (strcmp(val, "hmirror") == 0) {
      rc |= s->set_hmirror(s, s->status.hmirror ? 0 : 1);
    }
  }
  if (httpd_query_key_value(query, "vflip", val, sizeof(val)) == ESP_OK) {
    rc |= s->set_vflip(s, atoi(val) ? 1 : 0);
  }
  if (httpd_query_key_value(query, "hmirror", val, sizeof(val)) == ESP_OK) {
    rc |= s->set_hmirror(s, atoi(val) ? 1 : 0);
  }
  if (httpd_query_key_value(query, "framesize", val, sizeof(val)) == ESP_OK) {
    int fs = atoi(val);
    if (!g_has_psram && fs > FRAMESIZE_CIF) {
      httpd_resp_set_type(req, "text/plain");
      httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
      httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "PSRAM disabled: max CIF");
      return ESP_FAIL;
    }
    if (fs >= 0 && fs <= FRAMESIZE_UXGA) {
      rc |= s->set_framesize(s, (framesize_t)fs);
    }
  }
  if (httpd_query_key_value(query, "quality", val, sizeof(val)) == ESP_OK) {
    int q = atoi(val);
    if (q >= 4 && q <= 63) {
      rc |= s->set_quality(s, q);
    }
  }
  if (httpd_query_key_value(query, "ae_level", val, sizeof(val)) == ESP_OK) {
    int ae = atoi(val);
    if (ae >= -5 && ae <= 5) {
      rc |= s->set_ae_level(s, ae);
    }
  }
  if (httpd_query_key_value(query, "xclk", val, sizeof(val)) == ESP_OK) {
    int mhz = atoi(val);
    if ((mhz == 10 || mhz == 20) && s->set_xclk) {
      rc |= s->set_xclk(s, LEDC_TIMER_0, mhz);
    }
  }

  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  if (rc != 0) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Sensor set failed");
    return ESP_FAIL;
  }
  httpd_resp_send(req, "ok", HTTPD_RESP_USE_STRLEN);
  return ESP_OK;
}

// ---------------------------------------------------------------- wifi config

static esp_err_t wifi_config_handler(httpd_req_t *req) {
  if (isConnected) {
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
  }

  // 256 bytes: SSID(32) + password(64) + url-encoding overhead + field names
  static char buf[256];
  int total = req->content_len;
  if (total <= 0 || total >= (int)sizeof(buf)) {
    httpd_resp_set_status(req, "413 Payload Too Large");
    httpd_resp_send(req, "Form too large", HTTPD_RESP_USE_STRLEN);
    return ESP_FAIL;
  }

  int got = 0;
  while (got < total) {
    int r = httpd_req_recv(req, buf + got, total - got);
    if (r <= 0) {
      httpd_resp_set_status(req, "400 Bad Request");
      httpd_resp_send(req, "Recv failed", HTTPD_RESP_USE_STRLEN);
      return ESP_FAIL;
    }
    got += r;
  }
  buf[got] = '\0';

  String body(buf);
  String ssid     = formGet(body, "ssid");
  String password = formGet(body, "password");

  logPrintln("SSID= [" + ssid + "] Pass= [" + password + "]");

  if (ssid.length() == 0) {
    httpd_resp_send(req, "<html><body><h2>Empty SSID</h2></body></html>", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
  }

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  applyLowLatencyWifi();
  WiFi.begin(ssid.c_str(), password.c_str());

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    logPrint(".");
    attempts++;
  }
  logPrintln();

  String response;
  if (WiFi.status() == WL_CONNECTED) {
    applyLowLatencyWifi();
    new_ip_address = WiFi.localIP().toString();
    isConnected = true;

    Preferences prefs;
    prefs.begin("wifi", false);
    prefs.putString("ssid", ssid);
    prefs.putString("pass", password);
    prefs.end();

    response  = "<html><head><meta charset='utf-8'></head><body style='font-family:sans-serif'>";
    response += "<h2>Connection Successful</h2>";
    response += "<p>SSID: <b>" + ssid + "</b> &nbsp; IP: <b>" + new_ip_address + "</b></p>";
    response += "<p>Dashboard: <a href='http://" + new_ip_address + "/'>http://"
                + new_ip_address + "/</a></p>";
    response += "<p>Stream (:81): <a href='http://" + new_ip_address + ":81/stream'>http://"
                + new_ip_address + ":81/stream</a></p>";
    response += "<p>Still (:80): <a href='http://" + new_ip_address + "/capture'>http://"
                + new_ip_address + "/capture</a></p>";
    response += "</body></html>";
    logPrintln("Connected. capture= http://" + new_ip_address + "/capture  stream= http://" + new_ip_address + ":81/stream");
  } else {
    int st = (int)WiFi.status();
    response  = "<html><head><meta charset='utf-8'></head><body style='font-family:sans-serif'>";
    response += "<h2>Connection Failed</h2>";
    response += "<p>SSID: <b>" + ssid + "</b></p>";
    response += "<p>WiFi.status() = " + String(st) + " ( 1=SSID not found, 4=fail, 6=disconnected )</p>";
    response += "<p>Check that the SSID is 2.4GHz and the password is correct.</p>";
    response += "<p><a href='/'>Back</a></p></body></html>";
    logPrintln("Failed!! status=" + String(st));
  }

  httpd_resp_set_type(req, "text/html");
  httpd_resp_send(req, response.c_str(), response.length());
  return ESP_OK;
}

// ---------------------------------------------------------------- status & root

static esp_err_t status_handler(httpd_req_t *req) {
  wifi_ps_type_t ps = WIFI_PS_NONE;
  esp_wifi_get_ps(&ps);
  String ip = isConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  int rssi = isConnected ? WiFi.RSSI() : 0;
  char buf[160];
  snprintf(buf, sizeof(buf),
           "{\"ip\":\"%s\",\"rssi\":%d,\"ps\":%d,\"psram\":%s}",
           ip.c_str(), rssi, (int)ps, g_has_psram ? "true" : "false");
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
  return ESP_OK;
}

static esp_err_t root_handler(httpd_req_t *req) {
  if (isConnected) {
    int rssi = WiFi.RSSI();
    String ip = WiFi.localIP().toString();
    String psramBanner = g_has_psram
      ? "<div id='banner' style='background:#e8f5e9;color:#2e7d32;padding:8px 12px;border-radius:5px;margin-bottom:10px;font-size:14px'>✅ 8MB OPI PSRAM 已启用（SVGA/XGA 流畅模式） | IP: " + ip + " | <span id='rssi'>RSSI: " + String(rssi) + " dBm</span></div>"
      : "<div id='banner' style='background:#ffebee;color:#c62828;padding:10px 12px;border:1px solid #ef9a9a;border-radius:5px;margin-bottom:10px;font-size:14px;font-weight:bold'>⚠️ 当前固件烧录时未开启 OPI PSRAM（已降级为小分辨率防溢出）！请在当前 Arduino 窗口：工具 -> PSRAM -> 选择 OPI PSRAM 后重新上传！ | <span id='rssi'>RSSI: " + String(rssi) + " dBm</span></div>";

    String fsOptions = g_has_psram
      ? "<option value='8' selected>SVGA (800x600)</option><option value='9'>XGA (1024x768)</option>"
      : "<option value='6' selected>CIF (400x296 - 无PSRAM限流)</option>";

    String html;
    html.reserve(2600);
    html  = "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += "<title>ESP32-S3 CAM</title><style>";
    html += "body{font-family:Arial,sans-serif;background:#f4f4f4;margin:0;padding:18px}";
    html += ".c{max-width:820px;margin:0 auto;background:#fff;padding:18px;border-radius:8px;box-shadow:0 2px 10px rgba(0,0,0,.08)}";
    html += ".bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:12px 0}";
    html += "button,select,a.btn{padding:7px 12px;border:1px solid #ccc;border-radius:5px;background:#fff;cursor:pointer;font-size:14px;text-decoration:none;color:#222}";
    html += "button.pri{background:#1976d2;color:#fff;border-color:#1976d2}";
    html += "button:hover,a.btn:hover{opacity:.9}";
    html += "img{width:100%;max-height:70vh;object-fit:contain;border:1px solid #ddd;border-radius:4px;background:#111;display:block}";
    html += ".note{color:#666;font-size:13px;margin-top:8px}</style></head><body><div class='c'>";
    html += "<h2 style='margin:0 0 8px'>ESP32-S3 CAM (OV3660)</h2>";
    html += psramBanner;
    html += "<div class='bar'>";
    html += "<button id='toggleBtn' class='pri' onclick='toggleStream()'>暂停实时预览</button>";
    html += "<a class='btn' href='/capture' target='_blank'>单帧抓图 (/capture)</a>";
    html += "<button onclick=\"setParam('toggle=vflip')\">上下翻转 (V-Flip)</button>";
    html += "<button onclick=\"setParam('toggle=hmirror')\">左右镜像 (H-Mirror)</button>";
    html += "<select id='fs' onchange=\"setParam('framesize='+this.value)\">" + fsOptions + "</select>";
    html += "<select id='xclk' onchange=\"setParam('xclk='+this.value)\"><option value='10' selected>10MHz (稳定)</option><option value='20'>20MHz (高帧率)</option></select>";
    html += "<span id='msg' style='color:#1976d2;font-size:13px'></span></div>";
    html += "<img id='view' style='display:block'>";
    html += "<p class='note'>提示：实时预览在独立端口 :81 运行，香橙派随时抓取 :80/capture 不会超时。</p></div>";
    html += "<script>let streaming=true;const img=document.getElementById('view'),btn=document.getElementById('toggleBtn'),msg=document.getElementById('msg'),rssiEl=document.getElementById('rssi');";
    html += "img.src='http://'+location.hostname+':81/stream?t='+Date.now();";
    html += "function refreshStatus(){fetch('/status').then(r=>r.json()).then(d=>{if(rssiEl)rssiEl.textContent='RSSI: '+d.rssi+' dBm (ps='+d.ps+')';}).catch(()=>{});}";
    html += "function toggleStream(){streaming=!streaming;if(streaming){img.style.display='block';img.src='http://'+location.hostname+':81/stream?t='+Date.now();btn.textContent='暂停实时预览';}else{img.removeAttribute('src');img.style.display='none';btn.textContent='开启实时预览 (:81/stream)';}refreshStatus();}";
    html += "function setParam(q){fetch('/set?'+q).then(r=>r.text().then(t=>{if(!r.ok)throw t;msg.textContent='已更新: '+q+' ('+t+')';refreshStatus();})).catch(e=>{msg.textContent='设置失败: '+e;});}";
    html += "</script></body></html>";

    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html.c_str(), html.length());
    return ESP_OK;
  }

  const char* html = R"rawliteral(
<html><head><meta charset="utf-8"><title>Wi-Fi Configuration</title>
<style>
body{font-family:Arial,sans-serif;background:#f4f4f4;margin:0;padding:20px}
h2{color:#333}
.container{max-width:400px;margin:0 auto;background:#fff;padding:20px;border-radius:6px;box-shadow:0 2px 10px rgba(0,0,0,.1)}
input[type=text],input[type=password]{width:100%;padding:10px;margin:10px 0;border:1px solid #ccc;border-radius:4px;box-sizing:border-box}
input[type=submit]{background:#4CAF50;color:#fff;padding:10px;border:none;border-radius:4px;cursor:pointer;width:100%}
input[type=submit]:hover{background:#45a049}
</style></head><body><div class="container">
<h2>Wi-Fi Configuration (ESP32-S3)</h2>
<form action="/wifi_config" method="POST">
  <label for="ssid">SSID (2.4GHz only):</label>
  <input type="text" id="ssid" name="ssid" required>
  <label for="password">Password:</label>
  <input type="password" id="password" name="password">
  <input type="submit" value="Submit">
</form>
<p style="color:#666;font-size:13px">Symbols in the password are fine ('@' encodes to %40 and is decoded on the board).</p>
</div></body></html>
)rawliteral";
  httpd_resp_set_type(req, "text/html");
  httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
  return ESP_OK;
}

// ---------------------------------------------------------------- server

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port      = 80;
  config.ctrl_port        = 32768;
  config.max_open_sockets = 5;
  config.lru_purge_enable = true;
  config.stack_size       = 8192;

  httpd_uri_t root_uri    = { .uri = "/",            .method = HTTP_GET,  .handler = root_handler,            .user_ctx = NULL };
  httpd_uri_t capture_uri = { .uri = "/capture",     .method = HTTP_GET,  .handler = capture_handler,         .user_ctx = NULL };
  httpd_uri_t set_uri     = { .uri = "/set",         .method = HTTP_GET,  .handler = set_handler,             .user_ctx = NULL };
  httpd_uri_t status_uri  = { .uri = "/status",      .method = HTTP_GET,  .handler = status_handler,          .user_ctx = NULL };
  httpd_uri_t redir_uri   = { .uri = "/stream",      .method = HTTP_GET,  .handler = stream_redirect_handler, .user_ctx = NULL };
  httpd_uri_t config_uri  = { .uri = "/wifi_config", .method = HTTP_POST, .handler = wifi_config_handler,     .user_ctx = NULL };

  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &root_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &set_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
    httpd_register_uri_handler(camera_httpd, &redir_uri);
    httpd_register_uri_handler(camera_httpd, &config_uri);
  }

  httpd_config_t stream_cfg = HTTPD_DEFAULT_CONFIG();
  stream_cfg.server_port      = 81;
  stream_cfg.ctrl_port        = 32769;
  stream_cfg.max_open_sockets = 3;
  stream_cfg.lru_purge_enable = true;
  stream_cfg.stack_size       = 8192;

  httpd_uri_t stream_uri = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };

  if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}

// ---------------------------------------------------------------- boot wifi

static bool trySavedSta() {
  Preferences prefs;
  prefs.begin("wifi", true);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  prefs.end();

  if (ssid.length() == 0) return false;

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  applyLowLatencyWifi();
  WiFi.begin(ssid.c_str(), pass.c_str());

  logPrintf("Trying saved WiFi: [%s]", ssid.c_str());
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 30) {
    delay(500);
    logPrint(".");
    tries++;
  }
  logPrintln();

  if (WiFi.status() == WL_CONNECTED) {
    applyLowLatencyWifi();
    isConnected    = true;
    new_ip_address = WiFi.localIP().toString();
    logPrintln("STA OK  ip=" + new_ip_address + "  rssi=" + String(WiFi.RSSI()));
    return true;
  }

  logPrintln("Saved WiFi failed, status=" + String((int)WiFi.status()));
  WiFi.disconnect(true);
  return false;
}

// ---------------------------------------------------------------- setup

void setup() {
  Serial.begin(115200);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial0.begin(115200);
#endif
  Serial.setDebugOutput(true);
  delay(800);  // allow USB-CDC enumeration on OTG port
  logPrintln();
  logPrintln("=== ESP32-S3 CAM boot ===");
  logPrintf("reset reason = %d | Flash: %u MB | PSRAM: %u bytes\n",
            (int)esp_reset_reason(),
            ESP.getFlashChipSize() / (1024 * 1024),
            ESP.getPsramSize());

  cam_mutex = xSemaphoreCreateMutex();

  camera_config_t config;
  config.ledc_channel   = LEDC_CHANNEL_0;
  config.ledc_timer     = LEDC_TIMER_0;
  config.pin_d0         = Y2_GPIO_NUM;
  config.pin_d1         = Y3_GPIO_NUM;
  config.pin_d2         = Y4_GPIO_NUM;
  config.pin_d3         = Y5_GPIO_NUM;
  config.pin_d4         = Y6_GPIO_NUM;
  config.pin_d5         = Y7_GPIO_NUM;
  config.pin_d6         = Y8_GPIO_NUM;
  config.pin_d7         = Y9_GPIO_NUM;
  config.pin_xclk       = XCLK_GPIO_NUM;
  config.pin_pclk       = PCLK_GPIO_NUM;
  config.pin_vsync      = VSYNC_GPIO_NUM;
  config.pin_href       = HREF_GPIO_NUM;
  config.pin_sccb_sda   = SIOD_GPIO_NUM;
  config.pin_sccb_scl   = SIOC_GPIO_NUM;
  config.pin_pwdn       = PWDN_GPIO_NUM;
  config.pin_reset      = RESET_GPIO_NUM;
  config.xclk_freq_hz   = 10000000;  // 10MHz: exact integer divider (40MHz / 4), zero LEDC jitter
  config.pixel_format   = PIXFORMAT_JPEG;

  framesize_t target_fs;
  if (psramFound()) {
    g_has_psram = true;
    logPrintf("PSRAM OK: %u bytes\n", ESP.getPsramSize());
    // Pre-allocate UXGA buffers in 8MB PSRAM so SVGA/XGA never trigger cam_hal: FB-OVF
    config.frame_size    = FRAMESIZE_UXGA;
    config.jpeg_quality  = 12;
    config.fb_count      = 2;
    config.fb_location   = CAMERA_FB_IN_PSRAM;
    config.grab_mode     = CAMERA_GRAB_LATEST;
    target_fs            = FRAMESIZE_SVGA;  // 800x600
  } else {
    g_has_psram = false;
    logPrintln("[ERROR] OPI PSRAM 未开启！请在当前 Arduino 窗口选择 Tools -> PSRAM -> OPI PSRAM 重新烧录！");
    config.frame_size    = FRAMESIZE_VGA;
    config.jpeg_quality  = 24;
    config.fb_count      = 1;
    config.fb_location   = CAMERA_FB_IN_DRAM;
    config.grab_mode     = CAMERA_GRAB_WHEN_EMPTY;
    target_fs            = FRAMESIZE_CIF;   // 400x296 safe fallback to prevent FB-OVF
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    logPrintf("Camera init failed 0x%x\n", err);
  } else {
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      uint16_t pid = s->id.PID;
      logPrintf("Camera OK! Sensor PID = 0x%04X\n", pid);
      s->set_framesize(s, target_fs);
      if (pid == OV3660_PID) {
        s->set_hmirror(s, 1);
        s->set_vflip(s, 0);
        s->set_brightness(s, 1);
        s->set_contrast(s, 1);
        s->set_saturation(s, 0);
        s->set_ae_level(s, 0);
        s->set_bpc(s, 1);
        s->set_wpc(s, 1);
        s->set_lenc(s, 1);
      } else if (pid == OV2640_PID) {
        s->set_hmirror(s, 1);
        s->set_vflip(s, 1);
        s->set_brightness(s, 0);
      }
    }
  }

  if (!trySavedSta()) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);
    logPrintln("Access Point started");
    logPrintln("Connect to WiFi \"" + String(ap_ssid) + "\" then open http://" + WiFi.softAPIP().toString());
  }

  startCameraServer();
  logPrintln("HTTP server started: port 80 (/capture, /set, /), port 81 (/stream)");
}

void loop() {
  static unsigned long lastWarn = 0;
  if (!g_has_psram && millis() - lastWarn >= 5000) {
    lastWarn = millis();
    logPrintln("[ERROR] OPI PSRAM 未开启！请在当前 Arduino 窗口选择 Tools -> PSRAM -> OPI PSRAM 重新烧录！");
  }
  if (isConnected && WiFi.status() != WL_CONNECTED) {
    logPrintln("STA link lost -> rebooting to re-pick saved WiFi");
    delay(1000);
    ESP.restart();
  }
  delay(1000);
}
