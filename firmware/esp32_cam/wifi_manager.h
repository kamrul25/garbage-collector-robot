/*
  wifi_manager.h  (identical copy lives in esp32_main/ and esp32_cam/)

  - Remembers up to 2 WiFi networks in flash (newest first) + one compile-time default.
    -> you never have to re-upload code just because the hotspot / router changed.
  - Boot: tries all known networks for 25 s (picks the strongest).
  - If none works: opens its own setup WiFi  "<apName>"  (password in config), open http://192.168.4.1
    pick SSID + password, Save -> reboots and connects. The portal also keeps trying the saved networks,
    and closes by itself if one appears. After 3 minutes it reboots and tries again (hotspot may have been off).
  - Running: if WiFi drops it reconnects; after 90 s without WiFi it reboots (-> reconnect or setup portal).
  - mDNS: http://<hostname>.local
*/
#pragma once
#include <WiFi.h>
#include <WiFiMulti.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>

struct GCWifiCfg {
  const char* hostname;   // mDNS name  -> http://<hostname>.local
  const char* apName;     // setup WiFi name
  const char* apPass;     // setup WiFi password (>= 8 characters)
  const char* defSsid;    // compile-time fallback network ("" = none)
  const char* defPass;
};

static WiFiMulti gcMulti;
static bool gcLost = false;
static unsigned long gcLostSince = 0, gcLastRetry = 0;

static String gcGet(const char* key) {
  Preferences p;
  p.begin("gcwifi", true);
  String v = p.getString(key, "");
  p.end();
  return v;
}

static void gcSaveNetwork(const String& ssid, const String& pass) {
  Preferences p;
  p.begin("gcwifi", false);
  String s0 = p.getString("s0", ""), p0 = p.getString("p0", "");
  if (s0.length() && s0 != ssid) {          // keep the previous network as backup
    p.putString("s1", s0);
    p.putString("p1", p0);
  }
  p.putString("s0", ssid);
  p.putString("p0", pass);
  p.end();
}

static void gcAddNetworks(const GCWifiCfg& c) {
  String s0 = gcGet("s0"), p0 = gcGet("p0"), s1 = gcGet("s1"), p1 = gcGet("p1");
  bool haveDef = false;
  if (s0.length()) { gcMulti.addAP(s0.c_str(), p0.c_str()); if (s0 == c.defSsid) haveDef = true; }
  if (s1.length()) { gcMulti.addAP(s1.c_str(), p1.c_str()); if (s1 == c.defSsid) haveDef = true; }
  if (!haveDef && strlen(c.defSsid)) gcMulti.addAP(c.defSsid, c.defPass);
}

static bool gcConnect(uint32_t timeoutMs) {
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (gcMulti.run(8000) == WL_CONNECTED) return true;
    delay(200);
  }
  return WiFi.status() == WL_CONNECTED;
}

static String gcEsc(String s) {
  s.replace("&", "&amp;");
  s.replace("<", "&lt;");
  s.replace(">", "&gt;");
  s.replace("\"", "&quot;");
  return s;
}

static void gcPortal(const GCWifiCfg& c, uint32_t portalMs) {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(c.apName, c.apPass);
  Serial.printf("\nSETUP PORTAL: join WiFi '%s' (password '%s'), open http://192.168.4.1\n", c.apName, c.apPass);

  String options;
  int n = WiFi.scanNetworks();
  for (int i = 0; i < n; i++) options += "<option value=\"" + gcEsc(WiFi.SSID(i)) + "\">";

  WebServer* srv = new WebServer(80);
  bool saved = false;

  srv->on("/", HTTP_GET, [&]() {
    String h = "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>"
               "<body style='font-family:sans-serif;max-width:420px;margin:20px auto'>"
               "<h3>" + String(c.hostname) + " WiFi setup</h3><form method=POST action=/save>"
               "SSID<br><input name=ssid list=n style='width:100%'><datalist id=n>" + options + "</datalist><br><br>"
               "Password<br><input name=pass type=password style='width:100%'><br><br>"
               "<button>Save &amp; reboot</button></form></body>";
    srv->send(200, "text/html", h);
  });
  srv->on("/save", HTTP_POST, [&]() {
    String s = srv->arg("ssid"), p = srv->arg("pass");
    if (s.length() == 0) { srv->send(400, "text/plain", "SSID required"); return; }
    gcSaveNetwork(s, p);
    srv->send(200, "text/html", "<body style='font-family:sans-serif'>Saved. Rebooting...</body>");
    saved = true;
  });
  srv->begin();

  unsigned long start = millis(), lastTry = 0;
  while (millis() - start < portalMs) {
    srv->handleClient();
    if (saved) { delay(800); ESP.restart(); }
    if (millis() - lastTry > 15000) {                    // keep trying the saved networks meanwhile
      lastTry = millis();
      if (gcMulti.run(4000) == WL_CONNECTED) break;
    }
    delay(5);
  }
  srv->stop();
  delete srv;
  WiFi.softAPdisconnect(true);
  if (WiFi.status() != WL_CONNECTED) ESP.restart();       // try everything again from the start
}

static void gcStartMdns(const GCWifiCfg& c) {
  if (MDNS.begin(c.hostname)) MDNS.addService("http", "tcp", 80);
}

static void gcWifiBegin(const GCWifiCfg& c) {
  WiFi.persistent(false);
  WiFi.setHostname(c.hostname);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  gcAddNetworks(c);
  Serial.println("Connecting to WiFi...");
  if (!gcConnect(25000)) gcPortal(c, 180000UL);           // returns only when connected, otherwise reboots
  Serial.print("WiFi OK, IP: ");
  Serial.println(WiFi.localIP());
  gcStartMdns(c);
  Serial.printf("mDNS: http://%s.local\n", c.hostname);
}

static void gcWifiLoop(const GCWifiCfg& c) {              // call from loop()
  unsigned long now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    if (gcLost) {
      gcLost = false;
      MDNS.end();
      gcStartMdns(c);
    }
    return;
  }
  if (!gcLost) { gcLost = true; gcLostSince = now; gcLastRetry = now; }
  if (now - gcLastRetry > 5000UL) { gcLastRetry = now; WiFi.reconnect(); }
  if (now - gcLostSince > 90000UL) ESP.restart();
}
