#ifndef AYAP2_SENSORS_H
#define AYAP2_SENSORS_H

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

// ============================================================================
// AYAP-2 Donanim Soyutlama Katmani: Sensor Suruculeri (Klon MPU6050 Uyumlu)
// Ozellik: Orijinal + klon (HW-123E vb.) MPU6050 ciplerini dogrudan Wire ile okur.
// ============================================================================

struct RawSensorSnapshot {
  float distance_cm;        // HC-SR04 ham mesafe (< 0 ise okuma zaman asimi / kablo yok)
  bool ultrasonic_valid;
  float pitch_deg;          // MPU6050 ham yunuslama acisi
  float roll_deg;           // MPU6050 ham yatis acisi
  bool imu_online;
  int ldr_raw;              // 0..4095 analog isik degeri
  int pot_raw;              // 0..4095 potansiyometre degeri
  bool button_pressed;      // Anlik buton basili mi?
  bool button_just_clicked; // Tek basista bir kez tetiklenen (debounced) kenar sinyali
};

class AyapSensors {
public:
  bool begin() {
    pinMode(AyapConfig::PIN_ULTRA_TRIG, OUTPUT);
    digitalWrite(AyapConfig::PIN_ULTRA_TRIG, LOW);
    pinMode(AyapConfig::PIN_ULTRA_ECHO, INPUT);

    pinMode(AyapConfig::PIN_CALIB_BUTTON, INPUT_PULLUP);
    pinMode(AyapConfig::PIN_ONBOARD_BOOT_BUTTON, INPUT_PULLUP);

    analogReadResolution(12);

    // Kapat-ac sonrasi OLED ve MPU6050'nin uyanmasi icin kisa bekleme
    delay(250);

    pinMode(AyapConfig::PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(AyapConfig::PIN_I2C_SCL, INPUT_PULLUP);
    Wire.begin(AyapConfig::PIN_I2C_SDA, AyapConfig::PIN_I2C_SCL, 100000UL);

    // Acilista tek seferlik I2C tarama raporu (Serial Monitor teshisi icin)
    Serial.println(F("\n[I2C TARAMA] Bulunan adresler:"));
    for (uint8_t addr = 1; addr < 127; addr++) {
      if (probeI2CAddress(addr)) {
        Serial.print(F("  -> 0x"));
        Serial.println(addr, HEX);
      }
    }

    imu_online_ = initImuDirect();
    return imu_online_;
  }

  static bool probeI2CAddress(uint8_t address) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();
    return (error == 0);
  }

  bool retryImuIfOffline() {
    if (imu_online_) return true;
    imu_online_ = initImuDirect();
    return imu_online_;
  }

  float readUltrasonicCm() {
    static uint32_t lastPingMs = 0;
    static float lastDistCm = -1.0f;

    // HC-SR04'un kilitlenmemesi icin iki olcum arasi en az 65 ms bekle
    if (millis() - lastPingMs < 65) {
      return lastDistCm;
    }
    lastPingMs = millis();

    // Klon HC-SR04'te Echo pini HIGH takili kaldiysa otomatik temizle
    if (digitalRead(AyapConfig::PIN_ULTRA_ECHO) == HIGH) {
      delay(40);
      if (digitalRead(AyapConfig::PIN_ULTRA_ECHO) == HIGH) {
        pinMode(AyapConfig::PIN_ULTRA_ECHO, OUTPUT);
        digitalWrite(AyapConfig::PIN_ULTRA_ECHO, LOW);
        delayMicroseconds(100);
        pinMode(AyapConfig::PIN_ULTRA_ECHO, INPUT);
        delay(5);
      }
    }

    digitalWrite(AyapConfig::PIN_ULTRA_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(AyapConfig::PIN_ULTRA_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(AyapConfig::PIN_ULTRA_TRIG, LOW);

    // Sensorun 38 ms'lik ic dongusunu kacirmamak icin 40000 us
    unsigned long durationUs = pulseIn(
      AyapConfig::PIN_ULTRA_ECHO,
      HIGH,
      40000UL
    );

    if (durationUs == 0) {
      lastDistCm = -1.0f;
      return lastDistCm;
    }

    float distCm = (static_cast<float>(durationUs) * 0.0343f) * 0.5f;
    if (distCm < 2.0f || distCm > 400.0f) {
      lastDistCm = -1.0f;
      return lastDistCm;
    }

    lastDistCm = distCm;
    return lastDistCm;
  }

  RawSensorSnapshot readAll() {
    RawSensorSnapshot snap{};

    // 1. Ultrasonik Mesafe
    snap.distance_cm = readUltrasonicCm();
    snap.ultrasonic_valid = (snap.distance_cm > 0.0f);

    // 2. MPU6050 Egim Acilari (Dogrudan Wire ile 6 byte ivme okumasi)
    snap.imu_online = imu_online_;
    snap.pitch_deg = 0.0f;
    snap.roll_deg = 0.0f;

    if (imu_online_) {
      float ax = 0.0f, ay = 0.0f, az = 0.0f;
      if (readAccelRaw(ax, ay, az)) {
        snap.roll_deg  = atan2f(ay, sqrtf(ax * ax + az * az)) * 57.29578f;
        snap.pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
      } else {
        imu_online_ = false;
        snap.imu_online = false;
      }
    }

    // 3. LDR ve Potansiyometre
    snap.ldr_raw = analogRead(AyapConfig::PIN_LDR_ANALOG);
    snap.pot_raw = analogRead(AyapConfig::PIN_POT_ANALOG);

    // 4. Ark Sondurmeli (Debounced) Buton Okuma
    const bool rawPressed =
      (digitalRead(AyapConfig::PIN_CALIB_BUTTON) == LOW) ||
      (digitalRead(AyapConfig::PIN_ONBOARD_BOOT_BUTTON) == LOW);
    const uint32_t nowMs = millis();
    snap.button_pressed = rawPressed;
    snap.button_just_clicked = false;

    if (rawPressed != last_raw_btn_) {
      last_debounce_ms_ = nowMs;
      last_raw_btn_ = rawPressed;
    }

    if ((nowMs - last_debounce_ms_) >= AyapConfig::BUTTON_DEBOUNCE_MS) {
      if (rawPressed && !stable_btn_pressed_) {
        snap.button_just_clicked = true;
      }
      stable_btn_pressed_ = rawPressed;
    }

    return snap;
  }

private:
  bool initImuDirect() {
    uint8_t candidate = 0;
    if (probeI2CAddress(0x68)) {
      candidate = 0x68;
    } else if (probeI2CAddress(0x69)) {
      candidate = 0x69;
    } else {
      return false;
    }

    imu_addr_ = candidate;

    // MPU6050'yi uyku modundan cikar (PWR_MGMT_1 = 0x6B -> 0x00)
    Wire.beginTransmission(imu_addr_);
    Wire.write(0x6B);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0) return false;
    delay(20);

    // Ivmeolcer araligi +-4G (ACCEL_CONFIG = 0x1C -> 0x08)
    Wire.beginTransmission(imu_addr_);
    Wire.write(0x1C);
    Wire.write(0x08);
    Wire.endTransmission();

    // Teshis icin WHO_AM_I kaydini yazdir
    Wire.beginTransmission(imu_addr_);
    Wire.write(0x75);
    Wire.endTransmission(false);
    Wire.requestFrom(imu_addr_, static_cast<uint8_t>(1));
    if (Wire.available()) {
      uint8_t who = Wire.read();
      Serial.print(F("[IMU] Adres 0x"));
      Serial.print(imu_addr_, HEX);
      Serial.print(F(" aktif! WHO_AM_I=0x"));
      Serial.println(who, HEX);
    }
    return true;
  }

  bool readAccelRaw(float &ax, float &ay, float &az) {
    Wire.beginTransmission(imu_addr_);
    Wire.write(0x3B); // ACCEL_XOUT_H
    if (Wire.endTransmission(false) != 0) return false;

    uint8_t count = Wire.requestFrom(imu_addr_, static_cast<uint8_t>(6));
    if (count != 6) return false;

    int16_t rawX = (static_cast<int16_t>(Wire.read()) << 8) | Wire.read();
    int16_t rawY = (static_cast<int16_t>(Wire.read()) << 8) | Wire.read();
    int16_t rawZ = (static_cast<int16_t>(Wire.read()) << 8) | Wire.read();

    ax = static_cast<float>(rawX);
    ay = static_cast<float>(rawY);
    az = static_cast<float>(rawZ);
    return true;
  }

  uint8_t imu_addr_ = AyapConfig::ADDR_MPU6050;
  bool imu_online_ = false;
  bool last_raw_btn_ = false;
  bool stable_btn_pressed_ = false;
  uint32_t last_debounce_ms_ = 0;
};

#endif // AYAP2_SENSORS_H