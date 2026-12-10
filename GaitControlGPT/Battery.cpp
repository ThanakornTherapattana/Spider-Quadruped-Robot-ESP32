#include "Battery.h"

// Battery sense pin
const uint8_t BATTERY_PIN = 34;

const int R1 = 100500; const int R2 = 45500;              // step down resistor
const float LIPO_MAX = 8.40; const float LIPO_MIN = 7.00; // Max/Min voltage of 2s LIPO battery.


const uint8_t  SAMPLE_NUM = 50;

unsigned long lastReportTime = 0;

uint32_t voltageSum = 0;
uint8_t sampleCount = 0;

float batteryLevel = -1; // No completed measurement yet
float batteryVoltage = 0;


void getBatteryLevel() {
  
  voltageSum += analogReadMilliVolts(BATTERY_PIN);
  sampleCount++;

  if(sampleCount >= SAMPLE_NUM){
    float pinVoltage = voltageSum / (SAMPLE_NUM * 1000.0f);
    batteryVoltage = pinVoltage * (R1 + R2) / R2;

    if (pinVoltage <= 0) {
      batteryLevel = -1; // Unavailable, rather than a misleading 0%
    } else {
      batteryLevel = 100.0f * (batteryVoltage - LIPO_MIN) / (LIPO_MAX - LIPO_MIN);
      batteryLevel = constrain(batteryLevel, 0.0f, 100.0f);
    }
    
    sampleCount = 0;
    voltageSum = 0;
  }
    
}

void initBattery(){
  pinMode(BATTERY_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_PIN, ADC_11db);
}
