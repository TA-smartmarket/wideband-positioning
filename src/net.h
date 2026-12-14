// ============================================================================
//  net.h — WiFi, setup portal, REST client and MQTT client
//
//  Both transports are always available; MQTT is preferred when connected and
//  REST is the fallback. The server is the source of truth for configuration.
//  Wire formats: docs/API.md.
// ============================================================================
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <time.h>
#include "config.h"
#include "mqtt_ca.h"

// ---- JSON helpers (shared with main.cpp) ----------------------------------
//
// MUST be a template taking the object by reference. A `JsonDocument`
// parameter would be passed BY VALUE, which makes ArduinoJson deep-copy the
// subtree — every write then lands in the copy and is silently discarded
// (symptom: range/rx_power arrive as 0 while ts/src/dst are fine).
template <typename TJson>
inline void jsonPutFloat(TJson &obj, const char *k, float v)
{
    if (!isnan(v)) obj[k] = v;
}

// ---- network state --------------------------------------------------------

struct Net {
    bool  wifi_up   = false;
    bool  mqtt_up   = false;
    bool  portal_on = false;
    bool  portal_forced = false;     // opened by hand (serial / BOOT button)
    unsigned long portal_since = 0;
    bool  sta_paused = false;        // station stopped while a phone is on the portal
    unsigned long last_retry = 0;
    unsigned long last_cfg   = 0;
    uint32_t cfg_version = 0;
};

extern Config cfg;
extern Net    net;

extern WiFiClient       g_wifi_client;
extern WiFiClientSecure g_tls_client;   // MQTTS
extern PubSubClient     g_mqtt;
extern WebServer    g_portal;

// implemented in main.cpp
void onServerConfig(JsonObjectConst doc);
void onServerCommand(const char *cmd, JsonObjectConst args);

// ---- MQTT topics ----------------------------------------------------------

inline void topic(char *out, size_t n, const char *suffix)
{
    snprintf(out, n, "%s/%s", cfg.mqtt_base, suffix);
}

inline void topicDevice(char *out, size_t n, const char *kind, const char *suffix)
{
    snprintf(out, n, "%s/%s/%s-%u/%s", cfg.mqtt_base, kind,
             roleName(cfg.role), (unsigned)cfg.id, suffix);
}

// Config topic for this device: "<base>/config/<role>-<id>" (must match the
// server's publish topic in server/app.py).
inline void topicConfig(char *out, size_t n)
{
    snprintf(out, n, "%s/config/%s-%u", cfg.mqtt_base,
             roleName(cfg.role), (unsigned)cfg.id);
}

// ---- REST -----------------------------------------------------------------

// POST json to "<server_url><path>". Returns true on HTTP 2xx.
inline bool httpPostJson(const char *path, const String &body)
{
    if (!net.wifi_up || cfg.server_url[0] == 0) return false;
    HTTPClient http;
    String url = String(cfg.server_url) + path;
    if (!http.begin(url)) return false;
    http.setTimeout(1500);
    http.addHeader("Content-Type", "application/json");
    if (cfg.api_token[0]) http.addHeader("Authorization", String("Bearer ") + cfg.api_token);
    int code = http.POST(body);
    http.end();
    return code >= 200 && code < 300;
}

// GET json from "<server_url><path>" into doc. Returns true on HTTP 2xx.
inline bool httpGetJson(const char *path, JsonDocument &doc)
{
    if (!net.wifi_up || cfg.server_url[0] == 0) return false;
    HTTPClient http;
    String url = String(cfg.server_url) + path;
    if (!http.begin(url)) return false;
    http.setTimeout(1500);
    if (cfg.api_token[0]) http.addHeader("Authorization", String("Bearer ") + cfg.api_token);
    int code = http.GET();
    bool ok = false;
    if (code >= 200 && code < 300) {
        DeserializationError e = deserializeJson(doc, http.getStream());
        ok = !e;
    }
    http.end();
    return ok;
}

// ---- MQTT -----------------------------------------------------------------

inline void mqttPublish(const char *topic_name, const String &payload, bool retained = false)
{
    if (!net.mqtt_up) return;
    g_mqtt.publish(topic_name, payload.c_str(), retained);
}

inline void mqttCallback(char *t, byte *payload, unsigned int len)
{
    char cfg_topic[80], cmd_topic[80];
    topicConfig(cfg_topic, sizeof(cfg_topic));
    snprintf(cmd_topic, sizeof(cmd_topic), "%s/cmd/%s-%u", cfg.mqtt_base,
             roleName(cfg.role), (unsigned)cfg.id);

    JsonDocument doc;
    if (deserializeJson(doc, payload, len)) return;

    if (!strcmp(t, cfg_topic)) {
        onServerConfig(doc.as<JsonObjectConst>());
    } else if (!strcmp(t, cmd_topic)) {
        onServerCommand(doc["cmd"] | "", doc["args"].as<JsonObjectConst>());
    }
}

// ---- MQTTS ------------------------------------------------------------------
//
// Port 8883 means MQTT over TLS. The broker's certificate is checked against
// the Let's Encrypt roots in mqtt_ca.h, and that check needs the real date (a
// certificate is only valid between two dates), so the clock is set over NTP
// before the first TLS connect. Host, user, password and base topic are set the
// usual way (serial, setup portal or server config).
constexpr uint16_t MQTTS_PORT = 8883;

inline bool mqttUsesTls() { return cfg.mqtt_port == MQTTS_PORT; }

// true once NTP has given the clock a real date (it starts at 1970)
inline bool clockIsSet() { return time(nullptr) > 1700000000; }

inline void ntpStart()
{
    static bool started = false;
    if (started) return;
    started = true;
    configTime(0, 0, "pool.ntp.org", "time.google.com");   // UTC: only the date matters
    Serial.println("[ntp] syncing the clock for TLS");
}

inline void mqttEnsureConnected()
{
    if (!cfg.mqtt_enabled || !net.wifi_up || cfg.mqtt_host[0] == 0) return;
    if (g_mqtt.connected()) { net.mqtt_up = true; return; }
    net.mqtt_up = false;
    // A failed connect blocks the loop (TCP timeout, or the TLS handshake), so
    // the wait doubles after each failure: 3 s, 6 s, ... up to 60 s.
    static unsigned long retry_ms = 3000;
    if (millis() - net.last_retry < retry_ms) return;
    net.last_retry = millis();

    const bool tls = mqttUsesTls();
    if (tls) {
        ntpStart();
        if (!clockIsSet()) {
            Serial.println("[mqtt] waiting for the NTP clock before TLS");
            return;
        }
        static bool ca_set = false;
        if (!ca_set) {
            g_tls_client.setCACert(MQTT_ROOT_CA);
            g_tls_client.setHandshakeTimeout(10);
            ca_set = true;
        }
    }

    // PubSubClient's default buffer is 256 bytes. A telemetry batch (and the
    // config the server pushes) is several times that, and publish() simply
    // returns false for anything bigger -- so over MQTT nothing arrived.
    static bool sized = false;
    if (!sized) sized = g_mqtt.setBufferSize(4096);

    char id[24];
    deviceId(cfg, id, sizeof(id));
    g_mqtt.setClient(tls ? static_cast<Client &>(g_tls_client)
                         : static_cast<Client &>(g_wifi_client));
    g_mqtt.setServer(cfg.mqtt_host, cfg.mqtt_port);
    g_mqtt.setCallback(mqttCallback);
    bool ok = cfg.mqtt_user[0]
                  ? g_mqtt.connect(id, cfg.mqtt_user, cfg.mqtt_pass)
                  : g_mqtt.connect(id);

    net.mqtt_up = ok;
    if (!ok) {
        char err[96] = "";
        if (tls) g_tls_client.lastError(err, sizeof(err));
        Serial.printf("[mqtt] connect to %s:%u failed (state %d)%s%s, retry in %lu s\n",
                      cfg.mqtt_host, (unsigned)cfg.mqtt_port, g_mqtt.state(),
                      err[0] ? ", TLS: " : "", err, retry_ms / 1000);
        retry_ms = retry_ms >= 30000 ? 60000 : retry_ms * 2;
        return;
    }
    retry_ms = 3000;

    char t[80];
    topicConfig(t, sizeof(t));
    g_mqtt.subscribe(t);
    snprintf(t, sizeof(t), "%s/cmd/%s-%u", cfg.mqtt_base, roleName(cfg.role), (unsigned)cfg.id);
    g_mqtt.subscribe(t);

    // retained online status (LWT marks offline)
    snprintf(t, sizeof(t), "%s/status/%s-%u", cfg.mqtt_base, roleName(cfg.role), (unsigned)cfg.id);
    String st = String("{\"online\":true,\"fw\":\"") + FW_VERSION + "\"}";
    g_mqtt.publish(t, st.c_str(), true);
    Serial.printf("[mqtt] connected to %s:%u%s\n", cfg.mqtt_host, cfg.mqtt_port,
                  tls ? " (TLS)" : "");
}

inline void mqttLoop()
{
    if (cfg.mqtt_enabled && net.wifi_up) g_mqtt.loop();
}

// ---- server configuration sync -------------------------------------------

inline void syncConfigFromServer(bool force = false)
{
    if (!net.wifi_up) return;
    if (!force && millis() - net.last_cfg < 15000) return;
    net.last_cfg = millis();

    char path[96];
    snprintf(path, sizeof(path), "/api/v1/config/device?role=%s&id=%u",
             roleName(cfg.role), (unsigned)cfg.id);

    JsonDocument doc;
    if (!httpGetJson(path, doc)) return;
    onServerConfig(doc.as<JsonObjectConst>());
}

// ---- setup portal (captive AP) -------------------------------------------
//
// IMPORTANT: the WebServer socket may only be opened AFTER the network
// interface exists, otherwise lwIP aborts with
//   "assert failed: tcpip_send_msg_wait_sem (Invalid mbox)".
// So: bring up WiFi (AP) first, give lwIP a moment, then begin() the server.
// WIFI_AP_STA keeps the STA connection attempt alive while the portal is up.

// forced = opened by hand (serial "portal" / BOOT held 3 s): it stays open even
// while the node is on the network, until a save, "portal off" or 10 minutes.
inline void portalStart(bool forced = false)
{
    if (net.portal_on) { net.portal_forced |= forced; return; }

    char ssid[48];
    apSsid(ssid, sizeof(ssid));
    const uint8_t ch = apChannel();

    // The station's automatic reconnect rescans every channel after each
    // failure and drags the soft-AP along, which dropped the phone on the
    // portal over and over. wifiLoop() retries on its own, gently, instead.
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(ssid, nullptr, ch);
    delay(300);                 // let the AP + lwIP come up before opening the socket
    g_portal.begin();
    net.portal_on = true;
    net.portal_forced = forced;
    net.portal_since = millis();
    Serial.printf("[ap] setup portal '%s' ch%u at http://192.168.4.1%s\n", ssid, ch,
                  forced ? " (opened by hand)" : "");
}

// Close the portal AND drop the access point. Previously the WebServer was
// stopped but the soft-AP stayed up, so "UWB-Setup" kept broadcasting forever
// even after the node had joined the real network.
inline void portalStop()
{
    if (!net.portal_on && WiFi.getMode() != WIFI_AP && WiFi.getMode() != WIFI_AP_STA) return;
    if (net.portal_on) g_portal.stop();
    WiFi.softAPdisconnect(true);
    // back to plain station mode once we are on the network
    if (net.wifi_up) WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    net.portal_on = false;
    net.portal_forced = false;
    net.sta_paused = false;
    Serial.println("[ap] portal closed, access point down");
}

inline void portalLoop()
{
    if (net.portal_on) g_portal.handleClient();
}

// ---- wifi -----------------------------------------------------------------

inline void wifiBegin()
{
    if (cfg.wifi_ssid[0] == 0) {
        portalStart();          // nothing to join -> go straight to the portal
        return;
    }
    WiFi.mode(WIFI_AP_STA);     // STA now, AP only if the portal is needed
    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
    // Modem sleep (the ESP32 default) holds outgoing frames until the next
    // beacon: LAN round trips were ~60 ms and the tag's 5 Hz uplink stalled
    // for seconds, after which the server saw a 1.7-s-old backlog. The nodes
    // are USB powered, so keep the radio awake.
    WiFi.setSleep(false);
    Serial.printf("[wifi] connecting to %s\n", cfg.wifi_ssid);
}

inline void wifiLoop()
{
    static unsigned long last = 0;
    static uint8_t fails = 0;

    // A portal opened by hand closes itself after 10 minutes once the node is
    // on the network anyway, so an open AP is never left behind.
    if (net.portal_on && net.portal_forced && net.wifi_up &&
        millis() - net.portal_since > 600000UL) {
        Serial.println(F("[ap] manual portal timed out"));
        portalStop();
    }

    if (net.wifi_up) {
        if (WiFi.status() != WL_CONNECTED) {
            net.wifi_up = false;
            Serial.println("[wifi] lost");
        }
        // Safety net: if the soft-AP is still broadcasting (e.g. it was started
        // before WiFi came up), take it down now. Otherwise "UWB-Setup" lingers
        // on the air forever after the node has joined the real network.
        // A portal opened by hand is left alone (it is being used).
        if (!net.portal_forced && (WiFi.getMode() == WIFI_AP_STA || WiFi.getMode() == WIFI_AP))
            portalStop();
        return;
    }
    if (WiFi.status() == WL_CONNECTED) {
        net.wifi_up = true;
        fails = 0;
        Serial.printf("[wifi] connected, ip %s\n", WiFi.localIP().toString().c_str());
        if (!net.portal_forced) portalStop();   // reached the network, drop the AP
        syncConfigFromServer(true);
        return;
    }

    // While a phone is on the setup portal the station must leave the radio
    // alone: every connection attempt scans all channels and the soft-AP has
    // to follow, so the phone was dropped every 10 s and the portal page kept
    // failing. Retry only once nobody is connected to the portal.
    if (net.portal_on && WiFi.softAPgetStationNum() > 0) {
        if (!net.sta_paused) {
            WiFi.disconnect();
            net.sta_paused = true;
            Serial.println(F("[wifi] portal in use: station paused"));
        }
        last = millis();
        return;
    }

    // Retry the network: every 10 s normally, the portal opens after the
    // second failure (~20 s); with the portal open only once a minute, since
    // each attempt briefly disturbs the access point.
    const unsigned long every = net.portal_on ? 60000UL : 10000UL;
    if (millis() - last > every) {
        last = millis();
        if (cfg.wifi_ssid[0]) {
            WiFi.disconnect();
            WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
            WiFi.setSleep(false);
            net.sta_paused = false;
        }
        if (++fails >= 2 && !net.portal_on) {
            Serial.println(F("[wifi] cannot connect -> starting setup portal"));
            portalStart();
        }
    }
}