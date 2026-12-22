#include "WebControl.h"
#include "Telemetry.h"
#include <esp_system.h>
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

uint32_t telemetryBootId;

void handleTelemetry() {
  constexpr uint32_t maxBatchSize = 64;
  const uint32_t count = attitudeSampleCount();
  if (!balanceAvailable || count == 0) {
    server.send(503, "text/plain", "No IMU samples available");
    return;
  }
  uint32_t first = count - 1; // New recorders start at the newest sample.
  if (server.hasArg("from")) {
    String arg = server.arg("from");
    char* end;
    first = strtoul(arg.c_str(), &end, 10);
    if (end == arg.c_str() || *end || first > count) {
      server.send(409, "text/plain", "Invalid cursor or robot restarted");
      return;
    }
  }
  const uint32_t available = count - first;
  const uint32_t batchSize = available < maxBatchSize ? available : maxBatchSize;
  server.sendHeader("X-Next-Sequence", String(count));
  server.sendHeader("X-Buffer-Capacity", String(attitudeBufferCapacity()));
  server.sendHeader("X-Max-Batch-Size", String(maxBatchSize));
  String rows;
  rows.reserve(batchSize * 40);
  for (uint32_t seq = first; seq < first + batchSize; ++seq) {
    AttitudeSample sample;
    if (!readAttitudeSample(seq, sample)) {
      server.send(409, "text/plain", "Sample buffer overrun: requested " + String(first) +
                  ", next " + String(count) + ", capacity " + String(attitudeBufferCapacity()));
      return;
    }
    char row[96];
    snprintf(row, sizeof(row), "%lu,%s,%.2f,%.2f\n",
             (unsigned long)sample.timeMs, sample.mode, sample.rollDeg, sample.pitchDeg);
    rows += row;
  }
  server.sendHeader("X-First-Sequence", String(first));
  server.sendHeader("X-Boot-Id", String(telemetryBootId));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/csv", rows);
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
  telemetryBootId = esp_random();
  server.on("/telemetry", HTTP_GET, handleTelemetry);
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
