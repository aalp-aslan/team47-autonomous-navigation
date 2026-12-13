#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>

#include <cstdio>

namespace {
constexpr char kAccessPointName[] = "Team47-Robot";
constexpr char kAccessPointPassword[] = "team47-test";
constexpr char kJson[] = "application/json";

WebServer server(80);
bool networkReady = false;
bool stopRequested = false;

void sendStatus() {
  char status[256];
  std::snprintf(status, sizeof(status),
           "{\"mode\":\"bench\",\"hardware_ready\":false,"
           "\"stop_requested\":%s,\"uptime_ms\":%lu,"
           "\"left_ticks\":null,\"right_ticks\":null,\"yaw_deg\":null,"
           "\"distance_mm\":null,\"servo_angle_deg\":null}",
           stopRequested ? "true" : "false",
           static_cast<unsigned long>(millis()));
  server.send(200, kJson, status);
}

void recordStopRequest() {
  stopRequested = true;
  server.send(200, kJson,
              "{\"acknowledged\":true,\"motor_control_available\":false}");
}

void rejectHardwareCommand() {
  server.send(503, kJson, "{\"error\":\"hardware_not_ready\"}");
}
}  // namespace

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(kAccessPointName, kAccessPointPassword)) {
    Serial.println("Wi-Fi access point failed to start.");
    return;
  }

  server.on("/api/v1/status", HTTP_GET, sendStatus);
  server.on("/api/v1/stop", HTTP_POST, recordStopRequest);
  server.on("/api/v1/move", HTTP_POST, rejectHardwareCommand);
  server.on("/api/v1/measure", HTTP_POST, rejectHardwareCommand);
  server.onNotFound([] {
    server.send(404, kJson, "{\"error\":\"unknown_endpoint\"}");
  });
  server.begin();
  networkReady = true;

  Serial.print("Team 47 ESP32 HTTP endpoint: http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  if (networkReady) {
    server.handleClient();
  }
  delay(2);
}
