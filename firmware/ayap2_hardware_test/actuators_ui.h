#ifndef AYAP2_ACTUATORS_UI_H
#define AYAP2_ACTUATORS_UI_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>
#include "config.h"
#include "sensors.h"

// ============================================================================
// AYAP-2 Donanim Soyutlama Katmani: Eyleyiciler ve Yerel Arayuz (Asama 5)
// OLED (0x3C), Kirmizi/Sari/Yesil LED, Non-Blocking Buzzer ve Lineer Servo
// ============================================================================

class AyapActuators {
public:
  // Not: Adafruit_SSD1306 varsayilan 400kHz I2C hizi uzun breadboard jumper kablolarinda
  // paket dusurup ekranin titremesine/kaymasina yol acar; 100kHz (100000UL) kaya gibi saglam calisir!
  AyapActuators()
    : oled_(AyapConfig::OLED_WIDTH, AyapConfig::OLED_HEIGHT, &Wire, -1, 100000UL, 100000UL) {}

  bool begin() {
    pinMode(AyapConfig::PIN_LED_RED, OUTPUT);
    pinMode(AyapConfig::PIN_LED_YELLOW, OUTPUT);
    pinMode(AyapConfig::PIN_LED_GREEN, OUTPUT);
    pinMode(AyapConfig::PIN_BUZZER, OUTPUT);

    setLeds(false, false, false);
    digitalWrite(AyapConfig::PIN_BUZZER, LOW);

    // Lineer Servo kurulumu (50 Hz standart servo PWM: 500..2400 us)
    ESP32PWM::allocateTimer(0);
    servo_.setPeriodHertz(50);
    servo_.attach(AyapConfig::PIN_SERVO_PWM, 500, 2400);
    setServoDeployed(false);

    // OLED I2C hatta bagli mi kontrol et (Bagli degilse takilmadan devam et)
    oled_online_ = AyapSensors::probeI2CAddress(AyapConfig::ADDR_OLED);
    if (oled_online_) {
      if (oled_.begin(SSD1306_SWITCHCAPVCC, AyapConfig::ADDR_OLED)) {
        oled_.clearDisplay();
        oled_.setTextColor(SSD1306_WHITE);
        oled_.setTextSize(1);
        oled_.setCursor(0, 0);
        oled_.println(F("AYAP-2 UCUS SISTEMI"));
        oled_.println(F("Donanim Testi Aktif"));
        oled_.display();
      } else {
        oled_online_ = false;
      }
    }

    return oled_online_;
  }

  bool isOledOnline() const { return oled_online_; }

  bool retryOledIfOffline() {
    if (oled_online_) return true;
    if (AyapSensors::probeI2CAddress(AyapConfig::ADDR_OLED)) {
      if (oled_.begin(SSD1306_SWITCHCAPVCC, AyapConfig::ADDR_OLED)) {
        oled_.setTextColor(SSD1306_WHITE);
        oled_online_ = true;
      }
    }
    return oled_online_;
  }

  void setLeds(bool redOn, bool yellowOn, bool greenOn) {
    digitalWrite(AyapConfig::PIN_LED_RED, redOn ? HIGH : LOW);
    digitalWrite(AyapConfig::PIN_LED_YELLOW, yellowOn ? HIGH : LOW);
    digitalWrite(AyapConfig::PIN_LED_GREEN, greenOn ? HIGH : LOW);
  }

  void setServoDeployed(bool deploy) {
    servo_deployed_ = deploy;
    servo_.write(deploy ? AyapConfig::SERVO_DEPLOYED_ANGLE
                        : AyapConfig::SERVO_LOCKED_ANGLE);
  }

  bool isServoDeployed() const { return servo_deployed_; }

  // Bloklamayan (delay kullanmayan) kisa bip tetikleyici
  void triggerShortBeep(uint32_t durationMs = 90) {
    buzzer_off_at_ms_ = millis() + durationMs;
    digitalWrite(AyapConfig::PIN_BUZZER, HIGH);
  }

  // Ana loop() icinde her turda cagrilir; suresi dolunca buzzer'i susturur
  void updateNonBlockingBuzzer() {
    if (buzzer_off_at_ms_ != 0 && millis() >= buzzer_off_at_ms_) {
      digitalWrite(AyapConfig::PIN_BUZZER, LOW);
      buzzer_off_at_ms_ = 0;
    }
  }

  // Asama 5 Donanim Doktoru ekrani cizimi
  void renderDiagnosticScreen(const RawSensorSnapshot& snap) {
    if (!oled_online_) return;
    if (!AyapSensors::probeI2CAddress(AyapConfig::ADDR_OLED)) {
      oled_online_ = false;
      return;
    }

    oled_.clearDisplay();
    oled_.setTextSize(1);
    oled_.setCursor(0, 0);
    oled_.println(F("AYAP-2 DONANIM TESTI"));
    oled_.drawLine(0, 10, 127, 10, SSD1306_WHITE);

    oled_.setCursor(0, 14);
    oled_.print(F("ALT : "));
    if (snap.ultrasonic_valid) {
      oled_.print(snap.distance_cm, 1);
      oled_.println(F(" cm"));
    } else {
      oled_.println(F("YOK / KONTROL"));
    }

    oled_.setCursor(0, 25);
    oled_.print(F("IMU : "));
    if (snap.imu_online) {
      oled_.print(F("P:"));
      oled_.print(snap.pitch_deg, 0);
      oled_.print(F(" R:"));
      oled_.println(snap.roll_deg, 0);
    } else {
      oled_.println(F("BAGLI DEGIL!"));
    }

    oled_.setCursor(0, 36);
    oled_.print(F("LDR : "));
    oled_.print(snap.ldr_raw);
    oled_.print(F(" POT:"));
    oled_.println(snap.pot_raw);

    oled_.setCursor(0, 48);
    oled_.print(F("BTN : "));
    oled_.print(snap.button_pressed ? F("BASILI ") : F("SERBEST"));
    oled_.print(servo_deployed_ ? F(" [ACIK]") : F(" [KILIT]"));

    oled_.display();
  }

private:
  Adafruit_SSD1306 oled_;
  Servo servo_;
  bool oled_online_ = false;
  bool servo_deployed_ = false;
  uint32_t buzzer_off_at_ms_ = 0;
};

#endif // AYAP2_ACTUATORS_UI_H
