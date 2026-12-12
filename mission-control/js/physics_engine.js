/**
 * AYAP-2 Autonomous Lunar Soft-Landing & Hazard-Avoidance System
 * Module: Astrophysics & Telemetry Engine (3-Parameter HIL Mode)
 *
 * Bu modül, ESP32-S3'ten gelen doğrulanmış telemetri verilerini Ay ölçeğine
 * dönüştürür, titreşim (jitter) ve 0-100% İniş Hazırlık Skoru hesaplar.
 * Hız/Kinematik İptal zorlaması devre dışıdır; karar yalnızca ESP32'nin
 * 3 fiziksel parametresine (Eğim, Işık/Albedo, Yakınlık < 10 cm) bağlıdır.
 */
(function (root) {
  'use strict';

  const Contract = root.AYAP2 && root.AYAP2.Contract;
  if (!Contract) {
    throw new Error('AYAP2.Physics yüklenmeden önce AYAP2.Contract (contract.js) yüklenmelidir.');
  }

  const PHYSICS_CONFIG = Object.freeze({
    MIN_BRAKING_HEIGHT_M: 1.0,       // h -> 0 iken sıfıra bölmeyi önleyen alt sınır (m)
    HISTORY_WINDOW_SIZE: 10,         // Jitter analizi için son 10 paket (1.0 sn @ 10Hz)
    INITIAL_FUEL_PCT: 100.0,         // Başlangıç yakıt yüzdesi
    FUEL_BURN_COEFF_PER_SEC: 0.42,   // Görsel yakıt tüketim katsayısı
    JITTER_MAX_STD_DEG: 5.0,         // >= 5° açı standart sapması -> 0 stabilite puanı
    ALBEDO_NOMINAL_REF: 0.85,        // Tam puan alınan düz Ay regoliti referans yansıması
    ALBEDO_CRITICAL_MIN: 0.45,       // 0 puan verilen derin krater karanlık sınırı
    OBSTACLE_MIN_CM: 10.0,           // < 10 cm yakınlık/engel eşiği (Arduino ile birebir)
  });

  function clamp(value, min, max) {
    return Math.min(Math.max(value, min), max);
  }

  function computeStandardDeviation(values) {
    if (!Array.isArray(values) || values.length < 2) {
      return 0.0;
    }
    let sum = 0;
    for (let i = 0; i < values.length; i++) {
      sum += values[i];
    }
    const mean = sum / values.length;

    let sqDiffSum = 0;
    for (let i = 0; i < values.length; i++) {
      const diff = values[i] - mean;
      sqDiffSum += diff * diff;
    }
    return Math.sqrt(sqDiffSum / values.length);
  }

  function scaleToLunar(altCm, velCms) {
    const scale = Contract.LUNAR_CONSTANTS.CM_TO_LUNAR_M;
    const lunarAltM = Math.max(0, altCm * scale);
    const lunarVelMs = velCms * scale;

    const descentSpeedMs = lunarVelMs < 0 ? -lunarVelMs : 0;
    const timeToContactSec =
      descentSpeedMs > 0.2 ? Number((lunarAltM / descentSpeedMs).toFixed(1)) : null;

    return {
      lunar_alt_m: Number(lunarAltM.toFixed(2)),
      lunar_vel_ms: Number(lunarVelMs.toFixed(2)),
      descent_speed_ms: Number(descentSpeedMs.toFixed(2)),
      time_to_contact_s: timeToContactSec,
    };
  }

  function computeBrakingKinematics(lunarAltM, lunarVelMs) {
    const gMoon = Contract.LUNAR_CONSTANTS.GRAVITY_MS2;
    const maxThrust = Contract.LUNAR_CONSTANTS.MAX_THRUSTER_ACCEL_MS2;

    const descentSpeedMs = lunarVelMs < 0 ? -lunarVelMs : 0.0;
    const effectiveHeightM = Math.max(lunarAltM, PHYSICS_CONFIG.MIN_BRAKING_HEIGHT_M);

    const netBrakingDecelMs2 =
      descentSpeedMs > 0
        ? (descentSpeedMs * descentSpeedMs) / (2.0 * effectiveHeightM)
        : 0.0;

    const requiredAccelMs2 = gMoon + netBrakingDecelMs2;
    const maxNetDecelMs2 = Math.max(0.1, maxThrust - gMoon);
    const minStoppingDistM =
      descentSpeedMs > 0
        ? (descentSpeedMs * descentSpeedMs) / (2.0 * maxNetDecelMs2)
        : 0.0;

    const thrustUtilizationPct = (requiredAccelMs2 / maxThrust) * 100.0;
    const brakingMarginMs2 = maxThrust - requiredAccelMs2;

    return {
      required_accel_ms2: Number(requiredAccelMs2.toFixed(2)),
      net_decel_ms2: Number(netBrakingDecelMs2.toFixed(2)),
      max_accel_ms2: maxThrust,
      braking_margin_ms2: Number(brakingMarginMs2.toFixed(2)),
      thrust_pct: Number(clamp(thrustUtilizationPct, 0, 200).toFixed(1)),
      min_stopping_dist_m: Number(minStoppingDistM.toFixed(2)),
      kinematic_abort: false, // Hız/kinematik iptal devre dışı
    };
  }

  /**
   * 3 fiziksel parametre (Eğim, Albedo, Yakınlık) ve titreşim verisiyle
   * 0-100 arası İniş Hazırlık Skoru üretir.
   */
  function computeReadinessScore(params) {
    const totalTiltDeg = params.totalTiltDeg;
    const albedo = params.albedo;
    const terrainOk = params.terrainOk !== false;
    const altCm = typeof params.altCm === 'number' ? params.altCm : 30.0;
    const isSafeLanding = params.isSafeLanding === true;
    const tiltStdDeg = params.tiltStdDeg || 0;
    const albedoStd = params.albedoStd || 0;

    const safeTilt = Contract.THRESHOLDS.TILT_SAFE_MAX_DEG;
    const abortTilt = Contract.THRESHOLDS.TILT_ABORT_MIN_DEG;

    // 1. Eğim Alt Skoru (0..100) — Ağırlık: %35
    let tiltScore = 0;
    if (totalTiltDeg <= safeTilt) {
      tiltScore = 100 - (totalTiltDeg / safeTilt) * 30;
    } else if (totalTiltDeg < abortTilt) {
      const ratio = (totalTiltDeg - safeTilt) / (abortTilt - safeTilt);
      tiltScore = 70 * (1 - ratio);
    } else {
      tiltScore = 0;
    }

    // 2. Yüzey Albedo Alt Skoru (0..100) — Ağırlık: %30
    let albedoScore = 0;
    if (albedo >= PHYSICS_CONFIG.ALBEDO_NOMINAL_REF) {
      albedoScore = 100;
    } else if (albedo > PHYSICS_CONFIG.ALBEDO_CRITICAL_MIN) {
      const span = PHYSICS_CONFIG.ALBEDO_NOMINAL_REF - PHYSICS_CONFIG.ALBEDO_CRITICAL_MIN;
      albedoScore = ((albedo - PHYSICS_CONFIG.ALBEDO_CRITICAL_MIN) / span) * 100;
    } else {
      albedoScore = 0;
    }
    albedoScore = clamp(albedoScore - albedoStd * 80, 0, 100);

    // 3. Yakınlık / Engel Alt Skoru (0..100) — Ağırlık: %25
    const obstacleClear = terrainOk && (isSafeLanding || altCm >= PHYSICS_CONFIG.OBSTACLE_MIN_CM);
    const proximityScore = obstacleClear ? 100 : 0;

    // 4. Titreşim / Gövde Kararlılığı Alt Skoru (0..100) — Ağırlık: %10
    const jitterRatio = clamp(tiltStdDeg / PHYSICS_CONFIG.JITTER_MAX_STD_DEG, 0, 1);
    const stabilityScore = (1 - jitterRatio) * 100;

    let weightedTotal =
      tiltScore * 0.35 +
      albedoScore * 0.30 +
      proximityScore * 0.25 +
      stabilityScore * 0.10;

    // 10 cm altı kritik yakınlık engelinde toplam hazırlık skoru doğrudan 0'a çekilir
    if (!obstacleClear) {
      weightedTotal = 0;
    }

    return {
      readiness_score: Math.round(clamp(weightedTotal, 0, 100)),
      components: {
        tilt_score: Math.round(tiltScore),
        albedo_score: Math.round(albedoScore),
        kinematic_score: Math.round(proximityScore),
        stability_score: Math.round(stabilityScore),
      },
    };
  }

  function createPhysicsSession() {
    let tiltHistory = [];
    let albedoHistory = [];
    let fuelPct = PHYSICS_CONFIG.INITIAL_FUEL_PCT;
    let lastTimestampMs = null;
    let packetCount = 0;

    function reset() {
      tiltHistory = [];
      albedoHistory = [];
      fuelPct = PHYSICS_CONFIG.INITIAL_FUEL_PCT;
      lastTimestampMs = null;
      packetCount = 0;
    }

    function processPacket(packet) {
      if (!packet || typeof packet !== 'object') {
        throw new Error('processPacket yalnızca doğrulanmış telemetri nesnesi kabul eder.');
      }

      // 1. Zaman farkı (Δt) hesabı (saniye)
      let dtSec = Contract.SERIAL_CONFIG.SAMPLE_INTERVAL_MS / 1000.0;
      if (lastTimestampMs !== null && packet.ts > lastTimestampMs) {
        const measuredDt = (packet.ts - lastTimestampMs) / 1000.0;
        dtSec = clamp(measuredDt, 0.01, 0.5);
      }
      lastTimestampMs = packet.ts;
      packetCount++;

      // 2. Kayan pencere güncellemesi
      tiltHistory.push(packet.total_tilt_deg);
      albedoHistory.push(packet.albedo);
      if (tiltHistory.length > PHYSICS_CONFIG.HISTORY_WINDOW_SIZE) {
        tiltHistory.shift();
        albedoHistory.shift();
      }

      // 3. Ay ölçekleme (Hız & kinematik iptal kapalı)
      const lunar = scaleToLunar(packet.alt_cm, packet.vel_cms);
      const engineActive = !(packet.state === Contract.FLIGHT_STATES.GREEN && packet.servo === 1);

      const kinematics = engineActive
        ? computeBrakingKinematics(lunar.lunar_alt_m, lunar.lunar_vel_ms)
        : {
            required_accel_ms2: 0.0,
            net_decel_ms2: 0.0,
            max_accel_ms2: Contract.LUNAR_CONSTANTS.MAX_THRUSTER_ACCEL_MS2,
            braking_margin_ms2: Contract.LUNAR_CONSTANTS.MAX_THRUSTER_ACCEL_MS2,
            thrust_pct: 0.0,
            min_stopping_dist_m: 0.0,
            kinematic_abort: false,
          };

      // 4. Sanal yakıt tüketimi
      if (engineActive) {
        const fuelBurn =
          kinematics.required_accel_ms2 * dtSec * PHYSICS_CONFIG.FUEL_BURN_COEFF_PER_SEC;
        fuelPct = clamp(fuelPct - fuelBurn, 0.0, 100.0);
      }

      // 5. Titreşim (Jitter) ve 3-Parametreli İniş Hazırlık Skoru
      const tiltStdDeg = computeStandardDeviation(tiltHistory);
      const albedoStd = computeStandardDeviation(albedoHistory);
      const isSafeLanding = packet.reason === 'SAFE_LANDING';
      const readiness = computeReadinessScore({
        totalTiltDeg: packet.total_tilt_deg,
        albedo: packet.albedo,
        altCm: packet.alt_cm,
        terrainOk: packet.gates.terrain,
        isSafeLanding: isSafeLanding,
        tiltStdDeg: tiltStdDeg,
        albedoStd: albedoStd,
      });

      // 6. Birleşik Durum: ESP32'nin 3-parametreli kararı doğrudan korunur
      const effectiveGates = {
        tilt: packet.gates.tilt,
        albedo: packet.gates.albedo,
        terrain: packet.gates.terrain,
        speed: true,
      };

      return {
        packet_index: packetCount,
        dt_s: Number(dtSec.toFixed(3)),
        raw: packet,
        lunar: lunar,
        kinematics: kinematics,
        stability: {
          tilt_jitter_deg: Number(tiltStdDeg.toFixed(2)),
          albedo_jitter: Number(albedoStd.toFixed(3)),
          readiness_score: readiness.readiness_score,
          score_breakdown: readiness.components,
        },
        propulsion: {
          engine_active: engineActive,
          fuel_pct: Number(fuelPct.toFixed(1)),
        },
        effective: {
          state: packet.state,
          reason: packet.reason,
          reason_label: packet.reason_label,
          gates: effectiveGates,
        },
      };
    }

    function getStats() {
      return {
        packet_count: packetCount,
        fuel_pct: Number(fuelPct.toFixed(1)),
        window_fill: tiltHistory.length,
      };
    }

    return {
      processPacket,
      reset,
      getStats,
    };
  }

  const PhysicsModule = Object.freeze({
    PHYSICS_CONFIG,
    scaleToLunar,
    computeBrakingKinematics,
    computeStandardDeviation,
    computeReadinessScore,
    createPhysicsSession,
  });

  root.AYAP2 = root.AYAP2 || {};
  root.AYAP2.Physics = PhysicsModule;

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = PhysicsModule;
  }
})(typeof window !== 'undefined' ? window : globalThis);