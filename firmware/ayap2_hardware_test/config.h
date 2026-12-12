#ifndef AYAP2_CONFIG_H
#define AYAP2_CONFIG_H

#include <Arduino.h>

// ============================================================================
// AYAP-2 Otonom Ay Yumusak Inis Sistemi — ESP32-S3-N16R8 Konfigurasyon (Asama 5)
// Tum pinler breadboard uzerinde erisilebilir olan UST KENAR (J1) pinleridir!
// Yasakli Octal PSRAM pinlerine (GPIO 35, 36, 37) kesinlikle dokunulmamistir.
// ============================================================================

namespace AyapConfig {

  // --- Seri Haberlesme ---
  constexpr uint32_t SERIAL_BAUD_RATE     = 115200;
  constexpr uint32_t TELEMETRY_PERIOD_MS  = 100;   // 10 Hz telemetri yayini

  // --- I2C Veri Yolu (MPU6050 + 0.96" OLED Ortak Hat) ---
  constexpr int PIN_I2C_SDA               = 8;
  constexpr int PIN_I2C_SCL               = 9;
  constexpr uint8_t ADDR_MPU6050          = 0x68;
  constexpr uint8_t ADDR_OLED             = 0x3C;
  constexpr int OLED_WIDTH                = 128;
  constexpr int OLED_HEIGHT               = 64;

  // --- HC-SR04 Ultrasonik Mesafe Sensoru ---
  constexpr int PIN_ULTRA_TRIG            = 4;
  constexpr int PIN_ULTRA_ECHO            = 5;     // 5V -> 3.3V gerilim bolucu uzerinden!
  constexpr uint32_t ULTRA_TIMEOUT_US     = 25000; // 25 ms (~425 cm) bloklama siniri

  // --- Analog Girisler (ESP32-S3 ADC1 12-bit: 0..4095) ---
  constexpr int PIN_LDR_ANALOG            = 6;     // ADC1_CH5 - Krater / Albedo sensoru
  constexpr int PIN_POT_ANALOG            = 7;     // ADC1_CH6 - Golge hassasiyet ayari

  // --- Kalibrasyon & Sifirlama Butonu ---
  constexpr int PIN_CALIB_BUTTON          = 14;    // Harici buton (INPUT_PULLUP, basildiginda LOW)
  constexpr int PIN_ONBOARD_BOOT_BUTTON   = 0;     // Kartin ustundeki hazir BOOT tusu (Yedek buton!)
  constexpr uint32_t BUTTON_DEBOUNCE_MS   = 45;

  // --- Durum LED'leri ---
  constexpr int PIN_LED_RED               = 10;    // HAZARD ABORT
  constexpr int PIN_LED_YELLOW            = 11;    // CAUTION / DESCENDING
  constexpr int PIN_LED_GREEN             = 12;    // SAFE TOUCHDOWN

  // --- Lineer Servo Motor (Inis Ayagi / Rover Rampasi) ---
  constexpr int PIN_SERVO_PWM             = 13;
  constexpr int SERVO_LOCKED_ANGLE        = 15;    // Kilitli / Geri cekilmis konum (derece)
  constexpr int SERVO_DEPLOYED_ANGLE      = 155;   // Acilmis / Inis konumu (derece)

  // --- Aktif Buzzer ---
  constexpr int PIN_BUZZER                = 15;

  // --- Guvenlik Esikleri (Veri Sozlesmesi contract.js ile Birebir Ayni) ---
  constexpr float TILT_SAFE_MAX_DEG       = 12.0f;
  constexpr float TILT_ABORT_MIN_DEG      = 18.0f;
  constexpr float ALBEDO_DEFAULT_SAFE_MIN = 0.65f;
  constexpr float TOUCHDOWN_ALT_MAX_CM    = 8.0f;
  constexpr float MAX_SAFE_DESCENT_CMS    = 12.0f;
  constexpr float TERRAIN_SPIKE_MAX_CM    = 6.0f;
  constexpr uint32_t TOUCHDOWN_HOLD_MS    = 500;

} // namespace AyapConfig

#endif // AYAP2_CONFIG_H
