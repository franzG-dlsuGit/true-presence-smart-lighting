/*
- Project: True Presence Smart Lighting System (Group 6)
- Board 2: ESP32-S3 FreeRTOS IoT Gateway (Meets R1, R2, R4, R5, R9, R11, R12)
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include "secrets.h"

#define UART_RX_PIN 18
#define UART_TX_PIN 8

// --- Documented MQTT Topic Table (R9) ---
const char* TOPIC_TELEMETRY = "group6/lighting/telemetry";
const char* TOPIC_ALERT     = "group6/lighting/alert";
const char* TOPIC_CMD       = "group6/lighting/cmd";
const char* TOPIC_SETPOINT  = "group6/lighting/setpoint";

// --- Shared Telemetry Protected by Mutex (R5) ---
struct RoomTelemetry {
  String state = "BOOT";
  float zoneTempC = 0.0;
  int lux = 0;
  int lightPct = 0;
  float thresholdC = 28.0;
  int doorOpen = 0;
  int relayOn = 0;
  float gatewayTempC = 0.0;   // 3rd physical sensed quantity (digital sensor, R2)
  unsigned long periodUs = 50000;
  long jitterUs = 0;
  String fault = "NONE";
};

RoomTelemetry sharedData;
SemaphoreHandle_t dataMutex;
QueueHandle_t cmdQueue;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

void onUartError(hardwareSerial_error_t err) {
  Serial.printf("[UART ERR] Hardware UART error code: %d\n", (int)err);
}

String extractField(const String& frame, const String& key) {
  int start = frame.indexOf(key + ":");
  if (start < 0) return "";
  start += key.length() + 1;
  int end = frame.indexOf(',', start);
  return (end < 0) ? frame.substring(start) : frame.substring(start, end);
}

// --- MQTT Incoming Callback with Range Checks (R10, R12) ---
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg = "";
  for (unsigned int i = 0; i < length && i < 32; i++) msg += (char)payload[i];
  msg.trim();

  Serial.print("[MQTT RX] ");
  Serial.print(topic);
  Serial.print(" -> ");
  Serial.println(msg);

  String t = String(topic);
  char outbound[32] = {0};

  if (t == TOPIC_SETPOINT) {
    float val = msg.toFloat();
    if (val >= 24.0 && val <= 36.0) {
      snprintf(outbound, sizeof(outbound), "SET_T:%.1f", val);
      xQueueSend(cmdQueue, outbound, 0);
    }
  } else if (t == TOPIC_CMD) {
    if (msg == "OVR_ON" || msg == "OVR_OFF" || msg == "ACT_FAULT" || msg == "CLR_FAULT") {
      msg.toCharArray(outbound, sizeof(outbound));
      xQueueSend(cmdQueue, outbound, 0);
    }
  }
}

// --- FreeRTOS Task 1: UART Acquisition & Parsing (R1, R2, R5) ---
void taskUartRx(void* pvParameters) {
  String rxLine = "";
  for (;;) {
    while (Serial1.available() > 0) {
      char c = (char)Serial1.read();
      if (c == '\n' || c == '\r') {
        if (rxLine.length() > 0) {
          Serial.print("[UART RX] ");
          Serial.println(rxLine);

          int stateIdx = rxLine.indexOf("STATE:");
          if (stateIdx >= 0) {
            String cleanFrame = rxLine.substring(stateIdx);
            float chipTemp = temperatureRead();
            if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
              sharedData.state        = extractField(cleanFrame, "STATE");
              sharedData.zoneTempC    = extractField(cleanFrame, "TEMP").toFloat();
              sharedData.lux          = extractField(cleanFrame, "LUX").toInt();
              sharedData.lightPct     = extractField(cleanFrame, "LPCT").toInt();
              sharedData.thresholdC   = extractField(cleanFrame, "TH").toFloat();
              sharedData.doorOpen     = extractField(cleanFrame, "DOOR").toInt();
              sharedData.relayOn      = extractField(cleanFrame, "RLY").toInt();
              sharedData.periodUs     = extractField(cleanFrame, "DT_US").toInt();
              sharedData.jitterUs     = extractField(cleanFrame, "JIT_US").toInt();
              sharedData.fault        = extractField(cleanFrame, "FLT");
              sharedData.gatewayTempC = chipTemp;
              xSemaphoreGive(dataMutex);
            }
          }
        }
        rxLine = "";
      } else if (c >= 0x20 && c <= 0x7E && rxLine.length() < 220) {
        rxLine += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// --- FreeRTOS Task 2: Command Dispatch & UART TX (R5) ---
void taskControlDispatch(void* pvParameters) {
  char cmdBuf[32];
  for (;;) {
    if (xQueueReceive(cmdQueue, cmdBuf, pdMS_TO_TICKS(100)) == pdTRUE) {
      Serial1.println(cmdBuf);
      Serial1.flush();
      Serial.print("[UART TX] Sent to Uno: ");
      Serial.println(cmdBuf);
    }
  }
}

// --- FreeRTOS Task 3: Non-Blocking Wi-Fi & Periodic MQTT Publish (R4, R5, R9, R11) ---
void taskMqttComms(void* pvParameters) {
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t publishInterval = pdMS_TO_TICKS(2000); // 2.0s deterministic period
  unsigned long lastWifiAttempt = 0;
  unsigned long lastReconnectAttempt = 0;
  bool wifiAnnounced = false;

  WiFi.mode(WIFI_STA);
  Serial.print("[WiFi] Connecting to ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);

  for (;;) {
    unsigned long now = millis();

    // Non-blocking Wi-Fi & MQTT reconnect without rebooting (R11)
    if (WiFi.status() != WL_CONNECTED) {
      wifiAnnounced = false;
      if (now - lastWifiAttempt > 6000) {
        lastWifiAttempt = now;
        Serial.print("[WiFi] Still connecting to ");
        Serial.print(WIFI_SSID);
        Serial.print(" (status=");
        Serial.print(WiFi.status());
        Serial.println(")...");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASS);
      }
    } else {
      if (!wifiAnnounced) {
        wifiAnnounced = true;
        Serial.print("[WiFi] Connected! ESP32 IP: ");
        Serial.println(WiFi.localIP());
      }

      if (!mqttClient.connected()) {
        if (now - lastReconnectAttempt > 5000) {
          lastReconnectAttempt = now;
          String clientId = "Group6-ESP32S3-" + String((uint32_t)ESP.getEfuseMac(), HEX);
          Serial.print("[MQTT] Connecting to ");
          Serial.print(MQTT_BROKER);
          Serial.print(":");
          Serial.println(MQTT_PORT);

          if (mqttClient.connect(clientId.c_str(), MQTT_USER, MQTT_PASS)) {
            Serial.println("[MQTT] Connected to broker!");
            mqttClient.subscribe(TOPIC_CMD);
            mqttClient.subscribe(TOPIC_SETPOINT);
          } else {
            Serial.print("[MQTT] Failed, rc=");
            Serial.println(mqttClient.state());
          }
        }
      } else {
        mqttClient.loop();

        RoomTelemetry snap;
        if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
          snap = sharedData;
          xSemaphoreGive(dataMutex);
        }

        char json[256];
        snprintf(json, sizeof(json),
                 "{\"state\":\"%s\",\"temp_c\":%.1f,\"lux\":%d,\"light_pct\":%d,"
                 "\"threshold_c\":%.1f,\"door\":%d,\"relay\":%d,\"gw_temp_c\":%.1f,"
                 "\"period_us\":%lu,\"jitter_us\":%ld,\"fault\":\"%s\"}",
                 snap.state.c_str(), snap.zoneTempC, snap.lux, snap.lightPct,
                 snap.thresholdC, snap.doorOpen, snap.relayOn, snap.gatewayTempC,
                 snap.periodUs, snap.jitterUs, snap.fault.c_str());

        if (mqttClient.publish(TOPIC_TELEMETRY, json)) {
          Serial.print("[MQTT TX] ");
          Serial.println(json);
        }

        if (snap.state == "FAULT" || snap.zoneTempC > snap.thresholdC + 5.0) {
          mqttClient.publish(TOPIC_ALERT, snap.fault.c_str());
        }
      }
    }
    vTaskDelayUntil(&lastWakeTime, publishInterval);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n[BOOT] ESP32-S3 Gateway starting...");

  pinMode(UART_RX_PIN, INPUT_PULLUP);
  Serial1.setRxBufferSize(512);
  Serial1.begin(9600, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial1.setRxFIFOFull(1);
  Serial1.onReceiveError(onUartError);
  Serial.printf("[BOOT] Serial1 UART ready (RX=%d, TX=%d)\n", UART_RX_PIN, UART_TX_PIN);

  dataMutex = xSemaphoreCreateMutex();
  cmdQueue  = xQueueCreate(8, sizeof(char[32]));

  xTaskCreatePinnedToCore(taskUartRx,          "UART_RX",  4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(taskControlDispatch, "CTRL_TX",  2048, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(taskMqttComms,       "MQTT_IO",  8192, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000)); // Handled by FreeRTOS tasks
}