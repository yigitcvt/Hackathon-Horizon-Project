// ============================================================================
// AYAP-2 Otonom Ay Yumusak Inis Sistemi
// FINAL HIL v4.2: Iniste Ayak Acik Kalir + Guvenli Inis Uyarisi + 3 Parametre
// ============================================================================

#include <math.h>
#include "config.h"
#include "sensors.h"
#include "actuators_ui.h"

AyapSensors gSensors;
AyapActuators gActuators;

constexpr uint8_t  BUZZER_PIN             = 15;
constexpr uint32_t TELEMETRY_INTERVAL_MS  = 100;  // 10 Hz Web Serial JSON
constexpr uint32_t OLED_INTERVAL_MS       = 250;  // 4 Hz OLED yenileme
constexpr uint32_t SERVO_CONFIRM_LOCK_MS  = 400;  // 400 ms <= 20 cm onayi
constexpr uint32_t LANDING_CONFIRM_MS     = 300;  // 300 ms kesintisiz 0 cm -> Inis Onayi

// --- 3 PARAMETRE KARAR ESIKLERI ---
constexpr float ENGEL_YAKINLIK_CM     = 10.0f; // < 10 cm -> KIRMIZI + Kesintisiz Bip
constexpr int   LDR_KRATER_ESIGI      = 850;   // < 850   -> SARI (Albedo < 0.65)
constexpr float EGIM_DIKKAT_DEG       = 15.0f; // > 15 deg-> SARI (Dikkat)
constexpr float EGIM_KRITIK_DEG       = 28.0f; // > 28 deg-> KIRMIZI + Kesintisiz Bip

// --- SERVO & INIS IRTIFA ESIKLERI ---
constexpr float SERVO_DEPLOY_ALT_CM   = 20.0f; // <= 20 cm -> Servo ACILIR
constexpr float SERVO_RETRACT_ALT_CM  = 24.0f; // >  24 cm -> Servo KILITLENIR
constexpr float TAKEOFF_ALT_CM        = 4.0f;  // >= 4 cm gecerli okuma -> Tekrar havalandi

enum class LandingDecision : uint8_t {
  SAFE_GREEN = 0,
  CAUTION_YELLOW = 1,
  CRITICAL_RED = 2
};

uint32_t gLastTelemetryMs     = 0;
uint32_t gLastOledMs          = 0;
uint32_t gServoAltHoldStartMs = 0;
uint32_t gInvalidUsStartMs    = 0;

bool  gIsLanded        = false;
float gLastValidAltCm  = 30.0f;
float gLastValidAlbedo = 1.00f;

static float clampf(float val, float lo, float hi) {
  if (isnan(val) || isinf(val)) return lo;
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

// Inis ve havalanma durumunu yonetir
void updateLandingState(bool ultrasonicValid, float validAltCm, uint32_t nowMs) {
  if (ultrasonicValid) {
    gInvalidUsStartMs = 0;
    // Arac yerden kaldirilip >= 4 cm okununca inis durumundan cikar
    if (gIsLanded && validAltCm >= TAKEOFF_ALT_CM) {
      gIsLanded = false;
    }
    return;
  }

  // !ultrasonicValid: Sadece alcak irtifadan (<= 20 cm) veya ayak acikken gelindiyse inis say
  const bool cameFromLowAlt = (gLastValidAltCm <= SERVO_DEPLOY_ALT_CM) || gActuators.isServoDeployed();
  if (cameFromLowAlt) {
    if (gInvalidUsStartMs == 0) {
      gInvalidUsStartMs = nowMs;
    }
    if (nowMs - gInvalidUsStartMs >= LANDING_CONFIRM_MS) {
      gIsLanded = true;
    }
  }
}

// YALNIZCA 3 Parametre: Yakinlik (<10 cm), Egim (MPU6050), Isik (LDR - iniste pasif)
LandingDecision evaluateLandingSafety(
  const RawSensorSnapshot& snap,
  bool isLanded,
  bool obstacleTooClose,
  float totalTiltDeg,
  float altCm,
  bool servoDeployed,
  const char*& reasonCodeOut
) {
  // 1) KIRMIZI (Kesintisiz Bip): 10 cm alti yakin cisim, asiri egim veya IMU kopuk
  if (obstacleTooClose) {
    reasonCodeOut = "TERRAIN_HAZARD";
    return LandingDecision::CRITICAL_RED;
  }
  if (!snap.imu_online || totalTiltDeg > EGIM_KRITIK_DEG) {
    reasonCodeOut = "EXCESSIVE_TILT";
    return LandingDecision::CRITICAL_RED;
  }

  // 2) SARI (Kesikli Bip): Orta egim veya (arac henuz inmemisse) dusuk isik/krater
  if (totalTiltDeg > EGIM_DIKKAT_DEG) {
    reasonCodeOut = "ALIGNING_TILT";
    return LandingDecision::CAUTION_YELLOW;
  }
  if (!isLanded && snap.ldr_raw < LDR_KRATER_ESIGI) {
    reasonCodeOut = "BORDERLINE_ALBEDO";
    return LandingDecision::CAUTION_YELLOW;
  }

  // 3) YESIL (Sessiz): Inis tamamlandiysa ozel "Guvenli Inis Yapildi" uyarisi ver
  if (isLanded) {
    reasonCodeOut = "SAFE_LANDING";
  } else if (servoDeployed) {
    reasonCodeOut = "TOUCHDOWN_LOCK";
  } else if (altCm > SERVO_DEPLOY_ALT_CM) {
    reasonCodeOut = "HIGH_ALT";
  } else {
    reasonCodeOut = "NOMINAL_DESCENT";
  }
  return LandingDecision::SAFE_GREEN;
}

void updateBuzzerByDecision(LandingDecision decision, uint32_t nowMs) {
  if (decision == LandingDecision::CRITICAL_RED) {
    digitalWrite(BUZZER_PIN, HIGH);                   // Kesintisiz bip
  } else if (decision == LandingDecision::CAUTION_YELLOW) {
    const bool beepOn = (nowMs % 600) < 200;          // Kesikli bip
    digitalWrite(BUZZER_PIN, beepOn ? HIGH : LOW);
  } else {
    digitalWrite(BUZZER_PIN, LOW);                    // Sessiz
  }
}

// Microservo: <= 20 cm'de acilir, iniste ACIK KALIR, yalnizca > 24 cm yukselince kapanir
void updateServoByAltitude(bool ultrasonicValid, float altCm, bool isLanded, uint32_t nowMs) {
  if (isLanded) {
    // Inis yapildiysa ayak kesinlikle acik tutulur, asla kapatilmaz
    if (!gActuators.isServoDeployed()) {
      gActuators.setServoDeployed(true);
    }
    return;
  }

  if (ultrasonicValid && altCm <= SERVO_DEPLOY_ALT_CM) {
    if (gServoAltHoldStartMs == 0) {
      gServoAltHoldStartMs = nowMs;
    }
    if ((nowMs - gServoAltHoldStartMs >= SERVO_CONFIRM_LOCK_MS) && !gActuators.isServoDeployed()) {
      gActuators.setServoDeployed(true);
    }
  } else if (ultrasonicValid && altCm > SERVO_RETRACT_ALT_CM) {
    // Yalnizca gercekten 24 cm ustune yukseldiyse ayagi kilitle
    gServoAltHoldStartMs = 0;
    if (gActuators.isServoDeployed()) {
      gActuators.setServoDeployed(false);
    }
  }
}

void sendTelemetryJson(
  uint32_t tsMs,
  float altCm,
  float pitchDeg,
  float rollDeg,
  float albedo,
  LandingDecision decision,
  const char* reasonCode,
  bool servoDeployed,
  bool gateTilt,
  bool gateAlbedo,
  bool gateTerrain
) {
  const char* stateStr = "GREEN";
  if (decision == LandingDecision::CRITICAL_RED) stateStr = "RED";
  else if (decision == LandingDecision::CAUTION_YELLOW) stateStr = "YELLOW";

  Serial.print(F("{\"ts\":"));       Serial.print(tsMs);
  Serial.print(F(",\"alt_cm\":"));   Serial.print(altCm, 2);
  Serial.print(F(",\"vel_cms\":0.00"));
  Serial.print(F(",\"pitch\":"));    Serial.print(pitchDeg, 2);
  Serial.print(F(",\"roll\":"));     Serial.print(rollDeg, 2);
  Serial.print(F(",\"albedo\":"));   Serial.print(albedo, 3);
  Serial.print(F(",\"state\":\""));  Serial.print(stateStr);
  Serial.print(F("\",\"reason\":\"")); Serial.print(reasonCode);
  Serial.print(F("\",\"servo\":"));  Serial.print(servoDeployed ? 1 : 0);
  Serial.print(F(",\"gates\":{\"tilt\":"));    Serial.print(gateTilt ? F("true") : F("false"));
  Serial.print(F(",\"albedo\":"));             Serial.print(gateAlbedo ? F("true") : F("false"));
  Serial.print(F(",\"terrain\":"));            Serial.print(gateTerrain ? F("true") : F("false"));
  Serial.println(F(",\"speed\":true}}"));
}

void setup() {
  Serial.begin(AyapConfig::SERIAL_BAUD_RATE);
  delay(600);

  gSensors.begin();
  gActuators.begin();
  gActuators.setServoDeployed(false);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, HIGH);
  delay(100);
  digitalWrite(BUZZER_PIN, LOW);
}

void loop() {
  const uint32_t nowMs = millis();

  gSensors.retryImuIfOffline();
  gActuators.retryOledIfOffline();

  const RawSensorSnapshot snap = gSensors.readAll();

  const float pitchDeg = clampf(snap.pitch_deg, -180.0f, 180.0f);
  const float rollDeg  = clampf(snap.roll_deg, -180.0f, 180.0f);
  const float totalTiltDeg = sqrtf(pitchDeg * pitchDeg + rollDeg * rollDeg);

  if (snap.ultrasonic_valid) {
    gLastValidAltCm = clampf(snap.distance_cm, 0.0f, 400.0f);
  }

  // 1) Inis / havalanma durumunu guncelle
  updateLandingState(snap.ultrasonic_valid, gLastValidAltCm, nowMs);

  // Inis yapildiysa ekrana temiz 0.00 cm gonder
  const float altCm = gIsLanded ? 0.0f : gLastValidAltCm;

  // Sadece ucustayken 10 cm altindaki cisimde engel uyarisi ver (iniste pasif)
  const bool obstacleTooClose = (!gIsLanded && snap.ultrasonic_valid && altCm < ENGEL_YAKINLIK_CM);

  // LDR -> Albedo donusumu (Sadece inis yapilmamisken guncellenir)
  if (!gIsLanded) {
    gLastValidAlbedo = clampf(
      (static_cast<float>(snap.ldr_raw) / static_cast<float>(LDR_KRATER_ESIGI)) * 0.65f,
      0.0f, 1.50f
    );
  }
  const float albedo = gLastValidAlbedo;

  // 2) Microservo kontrolu (<= 20 cm acik, iniste acik kalir, > 24 cm kilitli)
  updateServoByAltitude(snap.ultrasonic_valid, altCm, gIsLanded, nowMs);

  // 3) Karar ve Buzzer kontrolu
  const char* reasonCode = "NOMINAL_DESCENT";
  const LandingDecision decision = evaluateLandingSafety(
    snap, gIsLanded, obstacleTooClose, totalTiltDeg, altCm, gActuators.isServoDeployed(), reasonCode
  );

  gActuators.setLeds(
    decision == LandingDecision::CRITICAL_RED,
    decision == LandingDecision::CAUTION_YELLOW,
    decision == LandingDecision::SAFE_GREEN
  );

  updateBuzzerByDecision(decision, nowMs);

  // OLED ekrani 4 Hz yenile
  if (nowMs - gLastOledMs >= OLED_INTERVAL_MS) {
    gLastOledMs = nowMs;
    gActuators.renderDiagnosticScreen(snap);
  }

  // 10 Hz (100 ms) Web Serial JSON yayini
  if (nowMs - gLastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    gLastTelemetryMs = nowMs;

    const bool gateTilt    = (snap.imu_online && totalTiltDeg <= EGIM_DIKKAT_DEG);
    const bool gateAlbedo  = gIsLanded ? true : (snap.ldr_raw >= LDR_KRATER_ESIGI);
    const bool gateTerrain = !obstacleTooClose;

    sendTelemetryJson(
      nowMs,
      altCm,
      pitchDeg,
      rollDeg,
      albedo,
      decision,
      reasonCode,
      gActuators.isServoDeployed(),
      gateTilt,
      gateAlbedo,
      gateTerrain
    );
  }
}