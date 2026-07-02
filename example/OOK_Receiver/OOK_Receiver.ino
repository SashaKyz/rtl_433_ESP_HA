/*
 Basic rtl_433_ESP example for OOK/ASK Devices

*/

#include <ArduinoJson.h>
#include <ArduinoLog.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <rtl_433_ESP.h>

#include "config.h"

#ifndef RF_MODULE_FREQUENCY
#  define RF_MODULE_FREQUENCY 433.92
#endif

#define RF_MODULE_CS    5
#define RF_MODULE_GDO0  22
#define RF_MODULE_GDO2  4

#define JSON_MSG_BUFFER 512

char messageBuffer[JSON_MSG_BUFFER];

rtl_433_ESP rf; // use -1 to disable transmitter
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

int count = 0;
unsigned long nextMqttReconnectAttempt = 0;

void ensureWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Log.notice(F("Connecting WiFi SSID %s" CR), WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(250);
    Log.notice(F("."));
  }
  Log.notice(F(CR));

  if (WiFi.status() == WL_CONNECTED) {
    Log.notice(F("WiFi connected, IP %s" CR), WiFi.localIP().toString().c_str());
  } else {
    Log.warning(F("WiFi connection timed out" CR));
  }
}

bool ensureMqtt() {
  if (mqttClient.connected()) {
    return true;
  }

  if (millis() < nextMqttReconnectAttempt) {
    return false;
  }
  nextMqttReconnectAttempt = millis() + 5000;

  ensureWiFi();
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  Log.notice(F("Connecting MQTT %s:%d" CR), MQTT_HOST, MQTT_PORT);
  mqttClient.setServer(MQTT_HOST, MQTT_PORT);
  mqttClient.setBufferSize(768);
  if (mqttClient.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASSWORD,
                         MQTT_BASE_TOPIC "/status", 0, true, "offline")) {
    mqttClient.publish(MQTT_BASE_TOPIC "/status", "online", true);
    Log.notice(F("MQTT connected" CR));
    return true;
  }

  Log.warning(F("MQTT connect failed, rc=%d" CR), mqttClient.state());
  return false;
}

void rtl_433_Callback(char* message) {
  JsonDocument jsonDocument;
  DeserializationError error = deserializeJson(jsonDocument, message);
  if (error) {
    Log.warning(F("JSON parse failed: %s" CR), error.c_str());
    return;
  }

  logJson(jsonDocument);
  publishJson(jsonDocument);
  count++;
}

void logJson(JsonDocument jsondata) {
#if defined(ESP8266) || defined(ESP32) || defined(__AVR_ATmega2560__) || defined(__AVR_ATmega1280__)
  char JSONmessageBuffer[measureJson(jsondata) + 1];
  serializeJson(jsondata, JSONmessageBuffer, measureJson(jsondata) + 1);
#else
  char JSONmessageBuffer[JSON_MSG_BUFFER];
  serializeJson(jsondata, JSONmessageBuffer, JSON_MSG_BUFFER);
#endif
#if defined(setBitrate) || defined(setFreqDev) || defined(setRxBW)
  Log.setShowLevel(false);
  Log.notice(F("."));
  Log.setShowLevel(true);
#else
  Log.notice(F("Received message : %s" CR), JSONmessageBuffer);
#endif
}

void publishJson(JsonDocument jsondata) {
  if (!mqttClient.connected()) {
    return;
  }

  const char* model = jsondata["model"] | "unknown";
  const char* esn = jsondata["esn"] | "";
  const int id = jsondata["id"] | 0;

  char deviceId[24];
  if (strlen(esn) > 0) {
    strlcpy(deviceId, esn, sizeof(deviceId));
  } else {
    snprintf(deviceId, sizeof(deviceId), "%d", id);
  }

  char topic[128];
  snprintf(topic, sizeof(topic), "%s/%s/%s", MQTT_BASE_TOPIC, model, deviceId);

  char payload[JSON_MSG_BUFFER];
  serializeJson(jsondata, payload, sizeof(payload));

  if (!mqttClient.publish(topic, payload, true)) {
    Log.warning(F("MQTT publish failed: %s" CR), topic);
  }
}

void setup() {
  Serial.begin(460800);
  delay(1000);
#ifndef LOG_LEVEL
  LOG_LEVEL_SILENT
#endif
  Log.begin(LOG_LEVEL, &Serial);
  Log.notice(F(" " CR));
  Log.notice(F("****** setup ******" CR));
  rf.initReceiver(RF_MODULE_RECEIVER_GPIO, RF_MODULE_FREQUENCY);
  rf.setCallback(rtl_433_Callback, messageBuffer, JSON_MSG_BUFFER);
  rf.enableReceiver();
  ensureWiFi();
  ensureMqtt();
  Log.notice(F("****** setup complete ******" CR));
  rf.getModuleStatus();
}

unsigned long uptime() {
  static unsigned long lastUptime = 0;
  static unsigned long uptimeAdd = 0;
  unsigned long uptime = millis() / 1000 + uptimeAdd;
  if (uptime < lastUptime) {
    uptime += 4294967;
    uptimeAdd += 4294967;
  }
  lastUptime = uptime;
  return uptime;
}

int next = uptime() + 30;

#if defined(setBitrate) || defined(setFreqDev) || defined(setRxBW)

#  ifdef setBitrate
#    define TEST    "setBitrate" // 17.24 was suggested
#    define STEP    2
#    define stepMin 1
#    define stepMax 300
// #    define STEP    1
// #    define stepMin 133
// #    define stepMax 138
#  elif defined(setFreqDev) // 40 kHz was suggested
#    define TEST    "setFrequencyDeviation"
#    define STEP    1
#    define stepMin 5
#    define stepMax 200
#  elif defined(setRxBW)
#    define TEST "setRxBandwidth"

#    ifdef defined(RF_SX1276) || defined(RF_SX1278)
#      define STEP    5
#      define stepMin 5
#      define stepMax 250
#    else
#      define STEP    5
#      define stepMin 58
#      define stepMax 812
// #      define STEP    0.01
// #      define stepMin 202.00
// #      define stepMax 205.00
#    endif
#  endif
float step = stepMin;
#endif

void loop() {
  rf.loop();
  if (mqttClient.connected()) {
    mqttClient.loop();
  } else {
    ensureMqtt();
  }
#if defined(setBitrate) || defined(setFreqDev) || defined(setRxBW)
  char stepPrint[8];
  if (uptime() > next) {
    next = uptime() + 120; // 60 seconds
    dtostrf(step, 7, 2, stepPrint);
    Log.notice(F(CR "Finished %s: %s, count: %d" CR), TEST, stepPrint, count);
    step += STEP;
    if (step > stepMax) {
      step = stepMin;
    }
    dtostrf(step, 7, 2, stepPrint);
    Log.notice(F("Starting %s with %s" CR), TEST, stepPrint);
    count = 0;

    int16_t state = 0;
#  ifdef setBitrate
    state = rf.setBitRate(step);
    RADIOLIB_STATE(state, TEST);
#  elif defined(setFreqDev)
    state = rf.setFrequencyDeviation(step);
    RADIOLIB_STATE(state, TEST);
#  elif defined(setRxBW)
    state = rf.setRxBandwidth(step);
    if ((state) != RADIOLIB_ERR_NONE) {
      Log.notice(F(CR "Setting  %s: to %s, failed" CR), TEST, stepPrint);
      next = uptime() - 1;
    }
#  endif

    rf.receiveDirect();
    // rf.getModuleStatus();
  }
#endif
}
