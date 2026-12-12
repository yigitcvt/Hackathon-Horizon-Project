/**
 * AYAP-2 Autonomous Lunar Soft-Landing & Hazard-Avoidance System
 * Module: Telemetry Data Contract & Validator (Stage 1)
 *
 * Bu modül, ESP32-S3 uçuş bilgisayarı (veya Mock Simülatör) ile Görev Kontrol
 * arayüzü arasındaki veri sözleşmesini, sistem sabitlerini ve paket doğrulama
 * kurallarını tek bir merkezde tanımlar.
 *
 * Neden IIFE + window.AYAP2 yapısı?
 * Bilgisayarda ek bir yerel sunucu (Node/Python) kurmadan index.html dosyasına
 * doğrudan çift tıklayarak (file:// protokolü üzerinden) tarayıcıda CORS hatası
 * almadan modüler çalışabilmek için global bir ad alanı (namespace) kullanıyoruz.
 */
(function (root) {
  'use strict';

  const SERIAL_CONFIG = Object.freeze({
    BAUD_RATE: 115200,
    SAMPLE_INTERVAL_MS: 100, // 10 Hz telemetri akışı
  });

  // Masaüstü sensör eşikleri (ESP32-S3 FSM ve Görev Kontrol ortak referansı)
  const THRESHOLDS = Object.freeze({
    TILT_SAFE_MAX_DEG: 15.0,          // <= 15° -> Güvenli eğim (GREEN)
    TILT_ABORT_MIN_DEG: 28.0,         // > 28°  -> Tehlikeli eğim (RED)
    ALBEDO_SAFE_MIN: 0.65,            // < 0.65 -> Krater gölgesi (LDR < 850)
    TOUCHDOWN_ALT_MAX_CM: 20.0,       // <= 20 cm -> Microservo açılma irtifası
    MAX_SAFE_DESCENT_SPEED_CMS: 35.0, // Masaüstü demo hız kapısı limiti
    TERRAIN_SPIKE_MAX_CM: 18.0,       // 50 cm altında > 18 cm ani sıçrama -> kaya/engel
  });

  // Astrofizik ve Ay ölçekleme sabitleri (Aşama 2 Fizik Motoru için temel referans)
  const LUNAR_CONSTANTS = Object.freeze({
    GRAVITY_MS2: 1.62,                // Ay yerçekimi ivmesi (m/s²)
    CM_TO_LUNAR_M: 2.0,               // Ölçek: 1 cm masaüstü yüksekliği = 2 m Ay irtifası
    MAX_THRUSTER_ACCEL_MS2: 4.80,     // Simüle edilen iniş motoru maksimum frenleme ivmesi (m/s²)
  });

  // Fiziksel sensör doğrulama sınırları (Bozuk seri port verilerini elemek için)
  const SANITY_LIMITS = Object.freeze({
    MIN_ALT_CM: 0.0,
    MAX_ALT_CM: 500.0,
    MAX_ABS_VEL_CMS: 300.0,
    MAX_ABS_ANGLE_DEG: 180.0,
    MIN_ALBEDO: 0.0,
    MAX_ALBEDO: 3.0,
  });

  const FLIGHT_STATES = Object.freeze({
    RED: 'RED',
    YELLOW: 'YELLOW',
    GREEN: 'GREEN',
  });

  // Durum neden kodları ve ekranda gösterilecek Türkçe açıklamaları
  const REASON_LABELS = Object.freeze({
    NOMINAL_DESCENT: 'NOMİNAL ALÇALMA',
    HIGH_ALT: 'YÜKSEK İRTİFA — YAKLAŞMA FAZI',
    DESCENDING: 'ALÇALMA DEVAM EDİYOR',
    ALIGNING_TILT: 'EĞİM DÜZELTİLİYOR (DİKKAT)',
    BORDERLINE_ALBEDO: 'YÜZEY YANSIMASI SINIRDA',
    CRATER_SHADOW: 'KRATER GÖLGESİ TESPİT EDİLDİ — İPTAL',
    EXCESSIVE_TILT: 'AŞIRI EĞİM AÇISI — İPTAL',
    TERRAIN_HAZARD: 'ENGEBELİ ARAZİ / YAKIN ENGEL — İPTAL',
    EXCESSIVE_SPEED: 'AŞIRI İNİŞ HIZI — İPTAL',
    TOUCHDOWN_LOCK: 'İNİŞ HAZIRLIĞI — AYAKLAR AÇILDI',
    SAFE_LANDING: 'GÜVENLİ İNİŞ YAPILDI — AYAKLAR AÇIK',
    CALIBRATING: 'SENSÖR KALİBRASYONU YAPILIYOR',
  });

  const REQUIRED_NUMERIC_FIELDS = ['alt_cm', 'vel_cms', 'pitch', 'roll', 'albedo'];

  /**
   * Bileşke eğim açısını hesaplar: theta = sqrt(pitch^2 + roll^2)
   */
  function computeTotalTiltDeg(pitch, roll) {
    return Math.sqrt(pitch * pitch + roll * roll);
  }

  /**
   * Eğer gelen pakette `gates` nesnesi yoksa (ör. erken aşama minimal Arduino kodu),
   * tanımlı eşik değerlerini kullanarak 4 güvenlik kapısının durumunu otomatik çıkarır.
   */
  function deriveGates(packet, rawGates) {
    const totalTilt = computeTotalTiltDeg(packet.pitch, packet.roll);

    const defaultTiltOk = totalTilt <= THRESHOLDS.TILT_SAFE_MAX_DEG;
    const defaultAlbedoOk = packet.albedo >= THRESHOLDS.ALBEDO_SAFE_MIN;
    const defaultSpeedOk = packet.vel_cms >= -THRESHOLDS.MAX_SAFE_DESCENT_SPEED_CMS;
    const defaultTerrainOk = packet.reason !== 'TERRAIN_HAZARD';

    if (!rawGates || typeof rawGates !== 'object') {
      return {
        tilt: defaultTiltOk,
        albedo: defaultAlbedoOk,
        terrain: defaultTerrainOk,
        speed: defaultSpeedOk,
      };
    }

    return {
      tilt: rawGates.tilt !== undefined ? Boolean(rawGates.tilt) : defaultTiltOk,
      albedo: rawGates.albedo !== undefined ? Boolean(rawGates.albedo) : defaultAlbedoOk,
      terrain: rawGates.terrain !== undefined ? Boolean(rawGates.terrain) : defaultTerrainOk,
      speed: rawGates.speed !== undefined ? Boolean(rawGates.speed) : defaultSpeedOk,
    };
  }

  /**
   * Ham JSON satırını (veya nesnesini) ayrıştırır, doğrular ve standart formata dönüştürür.
   *
   * @param {string|object} rawInput - Seri porttan gelen tek satır JSON veya JS nesnesi
   * @returns {{ ok: boolean, data?: object, code?: string, error?: string }}
   */
  function validateTelemetryPacket(rawInput) {
    let parsed = null;

    if (typeof rawInput === 'string') {
      const trimmed = rawInput.trim();
      if (trimmed.length === 0) {
        return {
          ok: false,
          code: 'EMPTY_LINE',
          error: 'Boş satır alındı.',
        };
      }

      try {
        parsed = JSON.parse(trimmed);
      } catch (err) {
        return {
          ok: false,
          code: 'INVALID_JSON',
          error: 'Bozuk veya yarım JSON paketi: ' + err.message,
        };
      }
    } else if (rawInput && typeof rawInput === 'object' && !Array.isArray(rawInput)) {
      parsed = rawInput;
    } else {
      return {
        ok: false,
        code: 'INVALID_INPUT',
        error: 'Telemetri girdisi metin veya nesne olmalıdır.',
      };
    }

    if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
      return {
        ok: false,
        code: 'INVALID_JSON_ROOT',
        error: 'JSON kök yapısı bir nesne (object) olmalıdır.',
      };
    }

    // 1. Zorunlu sayısal alanların varlık ve sonluluk (finite number) kontrolü
    for (let i = 0; i < REQUIRED_NUMERIC_FIELDS.length; i++) {
      const field = REQUIRED_NUMERIC_FIELDS[i];
      if (!(field in parsed)) {
        return {
          ok: false,
          code: 'MISSING_FIELD',
          error: 'Zorunlu alan eksik: ' + field,
        };
      }
      if (typeof parsed[field] !== 'number' || !Number.isFinite(parsed[field])) {
        return {
          ok: false,
          code: 'INVALID_NUMBER',
          error: 'Geçersiz sayısal değer (' + field + '): ' + String(parsed[field]),
        };
      }
    }

    // 2. Fiziksel mantık sınırları (Sanity Check) kontrolü
    if (
      parsed.alt_cm < SANITY_LIMITS.MIN_ALT_CM ||
      parsed.alt_cm > SANITY_LIMITS.MAX_ALT_CM
    ) {
      return {
        ok: false,
        code: 'OUT_OF_RANGE',
        error: 'İrtifa (alt_cm) fiziksel sınırlar dışında: ' + parsed.alt_cm,
      };
    }

    if (Math.abs(parsed.vel_cms) > SANITY_LIMITS.MAX_ABS_VEL_CMS) {
      return {
        ok: false,
        code: 'OUT_OF_RANGE',
        error: 'Hız (vel_cms) fiziksel sınırlar dışında: ' + parsed.vel_cms,
      };
    }

    if (
      Math.abs(parsed.pitch) > SANITY_LIMITS.MAX_ABS_ANGLE_DEG ||
      Math.abs(parsed.roll) > SANITY_LIMITS.MAX_ABS_ANGLE_DEG
    ) {
      return {
        ok: false,
        code: 'OUT_OF_RANGE',
        error: 'Eğim açıları (-180..+180) sınırları dışında.',
      };
    }

    if (
      parsed.albedo < SANITY_LIMITS.MIN_ALBEDO ||
      parsed.albedo > SANITY_LIMITS.MAX_ALBEDO
    ) {
      return {
        ok: false,
        code: 'OUT_OF_RANGE',
        error: 'Albedo değeri sınırlar dışında: ' + parsed.albedo,
      };
    }

    // 3. Otonom karar durumu (RED / YELLOW / GREEN) kontrolü
    if (typeof parsed.state !== 'string') {
      return {
        ok: false,
        code: 'MISSING_FIELD',
        error: 'Zorunlu alan eksik veya metin değil: state',
      };
    }

    const normalizedState = parsed.state.trim().toUpperCase();
    if (!(normalizedState in FLIGHT_STATES)) {
      return {
        ok: false,
        code: 'INVALID_STATE',
        error: 'Bilinmeyen uçuş durumu (state): ' + parsed.state,
      };
    }

    // 4. Opsiyonel/yardımcı alanların standartlaştırılması
    const timestampMs =
      typeof parsed.ts === 'number' && Number.isFinite(parsed.ts) && parsed.ts >= 0
        ? Math.round(parsed.ts)
        : Date.now();

    const reasonCode =
      typeof parsed.reason === 'string' && parsed.reason.trim().length > 0
        ? parsed.reason.trim().toUpperCase()
        : 'NOMINAL_DESCENT';

    const servoDeployed =
      parsed.servo === 1 || parsed.servo === true || parsed.servo === '1' ? 1 : 0;

    const normalizedPacket = {
      ts: timestampMs,
      alt_cm: parsed.alt_cm,
      vel_cms: parsed.vel_cms,
      pitch: parsed.pitch,
      roll: parsed.roll,
      total_tilt_deg: Number(computeTotalTiltDeg(parsed.pitch, parsed.roll).toFixed(2)),
      albedo: parsed.albedo,
      state: normalizedState,
      reason: reasonCode,
      reason_label: REASON_LABELS[reasonCode] || reasonCode,
      servo: servoDeployed,
      gates: null,
    };

    normalizedPacket.gates = deriveGates(normalizedPacket, parsed.gates);

    return {
      ok: true,
      data: normalizedPacket,
    };
  }

  const ContractModule = Object.freeze({
    SERIAL_CONFIG,
    THRESHOLDS,
    LUNAR_CONSTANTS,
    SANITY_LIMITS,
    FLIGHT_STATES,
    REASON_LABELS,
    computeTotalTiltDeg,
    validateTelemetryPacket,
  });

  // Tarayıcı ad alanına (window.AYAP2.Contract) kaydet
  root.AYAP2 = root.AYAP2 || {};
  root.AYAP2.Contract = ContractModule;

  // İleride Node.js vb. bir test ortamında da çalıştırılırsa uyumlu olsun
  if (typeof module !== 'undefined' && module.exports) {
    module.exports = ContractModule;
  }
})(typeof window !== 'undefined' ? window : globalThis);
