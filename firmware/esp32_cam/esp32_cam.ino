/*
  ESP32-CAM (AI-Thinker) with RHYX M21-45 (GC2145) Sensor
- Software-encodes RGB565 frames to JPEG for backend AI processing
- Auto-discovery via UDP Broadcast (Port 4210) -> replies "ESP32_CAM:<IP>"
- Saved WiFi networks + setup portal ("GC-CAM-SETUP") + mDNS http://gc-cam.local  (see wifi_manager.h)
  Endpoints:
    http://<cam-ip>:81/stream   MJPEG stream
    http://<cam-ip>/capture     Single JPEG snapshot (Recommended for AI polling)
    http://<cam-ip>/control?var=flash&val=1  (framesize | vflip | hmirror | flash)
*/
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_http_server.h"
#include "img_converters.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#include "wifi_manager.h"
// Default network (used only if nothing better is saved). Others are added via the setup portal.
const GCWifiCfg CAM_WIFI = {"gc-cam", "GC-CAM-SETUP", "gc12345678", "oppoA6x", "oppoa6x4"};

// UDP Auto-Discovery Config
WiFiUDP udp;
const unsigned int UDP_PORT = 4210;
const char* DEVICE_ID = "ESP32_CAM";
char udpBuffer[64];

#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_GPIO 4

httpd_handle_t cam_httpd = NULL, stream_httpd = NULL;

static const char* STREAM_TYPE = "multipart/x-mixed-replace;boundary=frame";
static const char* STREAM_BOUNDARY = "\r\n--frame\r\n";
static const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

void handleDiscovery() {
  int packetSize = udp.parsePacket();
  if (packetSize) {
    int len = udp.read(udpBuffer, sizeof(udpBuffer) - 1);
    if (len > 0) udpBuffer[len] = '\0';

    if (String(udpBuffer) == "DISCOVER_DEVICES") {
      udp.beginPacket(udp.remoteIP(), udp.remotePort());
      udp.print(String(DEVICE_ID) + ":" + WiFi.localIP().toString());
      udp.endPacket();
    }
  }
}

// Helper: Grab RGB565 frame and convert to JPEG in software
bool get_jpeg_frame(uint8_t **jpg_buf, size_t *jpg_len) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return false;
  bool ok = frame2jpg(fb, 80, jpg_buf, jpg_len);
  esp_camera_fb_return(fb);
  return ok;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  esp_err_t res = httpd_resp_set_type(req, STREAM_TYPE);
  if (res != ESP_OK) return res;
  char part[64];

  while (true) {
    uint8_t *jpg_buf = NULL;
    size_t jpg_len = 0;

    if (!get_jpeg_frame(&jpg_buf, &jpg_len)) {
      res = ESP_FAIL;
      break;
    }

    size_t hl = snprintf(part, sizeof(part), STREAM_PART, jpg_len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hl);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)jpg_buf, jpg_len);

    free(jpg_buf);
    if (res != ESP_OK) break;
  }
  return res;
}

static esp_err_t capture_handler(httpd_req_t *req) {
  uint8_t *jpg_buf = NULL;
  size_t jpg_len = 0;

  if (!get_jpeg_frame(&jpg_buf, &jpg_len)) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  esp_err_t r = httpd_resp_send(req, (const char*)jpg_buf, jpg_len);
  free(jpg_buf);
  return r;
}

static esp_err_t control_handler(httpd_req_t *req) {
  char query[100], var[24], val[12];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(query, "val", val, sizeof(val)) != ESP_OK) {
    httpd_resp_send_404(req); return ESP_FAIL;
  }
  int v = atoi(val);
  sensor_t *s = esp_camera_sensor_get();
  if (!strcmp(var, "framesize"))      s->set_framesize(s, (framesize_t)v);
  else if (!strcmp(var, "vflip"))     s->set_vflip(s, v);
  else if (!strcmp(var, "hmirror"))   s->set_hmirror(s, v);
  else if (!strcmp(var, "flash"))     digitalWrite(FLASH_GPIO, v ? HIGH : LOW);
  else { httpd_resp_send_404(req); return ESP_FAIL; }

  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
}

void startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  httpd_uri_t cap = {"/capture", HTTP_GET, capture_handler, NULL};
  httpd_uri_t ctl = {"/control", HTTP_GET, control_handler, NULL};
  if (httpd_start(&cam_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(cam_httpd, &cap);
    httpd_register_uri_handler(cam_httpd, &ctl);
  }
  config.server_port = 81;
  config.ctrl_port += 1;
  httpd_uri_t str = {"/stream", HTTP_GET, stream_handler, NULL};
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &str);
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  pinMode(FLASH_GPIO, OUTPUT);
  digitalWrite(FLASH_GPIO, LOW);

  camera_config_t c;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM; c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;

  // CRITICAL FOR RHYX M21-45 (GC2145): Must use RGB565 + low resolution
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_QVGA; // 320x240 (keeps RGB565 buffer small & fast)
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&c) != ESP_OK) {
    Serial.println("Camera init failed! Restarting...");
    delay(3000);
    ESP.restart();
  }

  gcWifiBegin(CAM_WIFI);                       // saved networks, setup portal, mDNS (portal runs BEFORE the camera servers start)

  udp.begin(UDP_PORT);
  startServers();
  Serial.print("\nCAM IP: "); Serial.println(WiFi.localIP());
  Serial.println("Snapshot: http://" + WiFi.localIP().toString() + "/capture");
  Serial.println("Stream:   http://" + WiFi.localIP().toString() + ":81/stream");
}

void loop() {
  handleDiscovery();

  gcWifiLoop(CAM_WIFI);
}