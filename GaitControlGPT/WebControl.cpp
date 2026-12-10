#include "WebControl.h"
#include <Arduino.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WiFi.h>
#include <math.h>
#include <stdlib.h>


namespace {
const uint32_t JOYSTICK_TIMEOUT_MS = 700;
WebServer server(80);
ControlInput latest;
bool started = false;
bool motionEnabled = false;
bool balanceAvailable = false;
uint32_t lastCommandMs = 0;

bool readAxis(const char* name, float& output) {
  const String value = server.arg(name);
  char* end;
  output = strtof(value.c_str(), &end);
  return end != value.c_str() && *end == 0 && isfinite(output) && fabsf(output) <= 1;
}

void handleDriveRequest() {
  if (!motionEnabled) {
    server.send(503, "text/plain", "Robot unavailable");
    return;
  }
  ControlInput next;
  const String mode = server.arg("mode");
  // Older joystick pages send only an angle, a turn, or an empty stop.
  if (!server.hasArg("mode")) {
    if (server.hasArg("turn")) {
      String turn = server.arg("turn");
      if (server.hasArg("angle") || (turn != "left" && turn != "right")) {
        server.send(400, "text/plain", "Invalid turn");
        return;
      }
      next.yaw = turn == "left" ? 1 : -1;
    } else if (server.hasArg("angle")) {
      const String value = server.arg("angle");
      char* end;
      const float angle = strtof(value.c_str(), &end);
      if (end == value.c_str() || *end || !isfinite(angle) || fabsf(angle) > 180) {
        server.send(400, "text/plain", "Invalid angle");
        return;
      }
      next.forward = cosf(angle * DEG_TO_RAD);
      next.left = sinf(angle * DEG_TO_RAD);
    }
    latest = next;
    lastCommandMs = millis();
    server.send(204);
    return;
  }
  if (mode == "body") next.mode = ControlMode::Body;
  else if (mode == "balance") next.mode = ControlMode::Balance;
  else if (mode != "walk") {
    server.send(400, "text/plain", "Invalid mode");
    return;
  }
  if (next.mode == ControlMode::Balance && !balanceAvailable) {
    latest = ControlInput{};
    server.send(503, "text/plain", "IMU unavailable");
    return;
  }
  if (!readAxis("forward", next.forward) || !readAxis("left", next.left) ||
      !readAxis("up", next.up) || !readAxis("roll", next.roll) ||
      !readAxis("pitch", next.pitch) || !readAxis("yaw", next.yaw)) {
    server.send(400, "text/plain", "Invalid stick input");
    return;
  }
  latest = next;
  lastCommandMs = millis();
  server.send(204);
}
} // namespace

bool beginWebControl(const char* networkName, const char* password) {
  if (!LittleFS.begin() || !LittleFS.exists("/index.html")) {
    Serial.println("Upload data/index.html to LittleFS and reset");
    return false;
  }
  if (!WiFi.softAP(networkName, password)) {
    Serial.println("Could not start Wi-Fi access point");
    return false;
  }

  server.serveStatic("/", LittleFS, "/index.html");
  server.on("/drive", HTTP_POST, handleDriveRequest);

  server.on("/battery", HTTP_GET, []() {
    if (batteryLevel < 0) {
      server.send(503, "text/plain", "Battery unavailable");
      return;
    }

    String result = "{\"voltage\":";
    result += String(batteryVoltage, 2);
    result += ",\"percent\":";
    result += String(batteryLevel, 0);
    result += "}";

    server.send(200, "application/json", result);
  });

  server.begin();
  started = true;
  Serial.println(WiFi.softAPIP());
  return true;
}

ControlInput updateWebControl(bool enabled, bool imuAvailable) {
  if (!started) return ControlInput{};
  motionEnabled = enabled;
  balanceAvailable = imuAvailable;
  server.handleClient();
  if (millis() - lastCommandMs > JOYSTICK_TIMEOUT_MS) latest = ControlInput{};
  return latest;
}
