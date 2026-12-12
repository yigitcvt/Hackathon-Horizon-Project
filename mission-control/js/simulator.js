/**
 * AYAP-2 Autonomous Lunar Soft-Landing & Hazard-Avoidance System
 * Module: Hardware-in-the-Loop (HIL) Flight Simulator / Mock Telemetry Engine (Stage 3)
 *
 * Bu modül iki temel görevi üstlenir:
 *   1. Fiziksel ESP32-S3 henüz bağlı değilken (veya yarışmada yedek Simülasyon Modunda)
 *      gerçek sensör davranışı ve 10 Hz NDJSON telemetri akışı üretir.
 *   2. ESP32-S3 üzerinde koşturacağımız 3-Durumlu Otonom Karar Makinesini (FSM) ve
 *      "500 ms kesintisiz güvenli temas doğrulaması" algoritmasını birebir modeller.
 */
(function (root) {
  'use strict';

  const Contract = root.AYAP2 && root.AYAP2.Contract;
  if (!Contract) {
    throw new Error('AYAP2.Simulator yüklenmeden önce AYAP2.Contract yüklenmelidir.');
  }

  const SCENARIOS = Object.freeze({
    FULL_DEMO_3_ACT: 'FULL_DEMO_3_ACT',           // Jüri sunumundaki 3 perdelik tam senaryo
    NOMINAL_LANDING: 'NOMINAL_LANDING',           // Doğrudan pürüzsüz yumuşak iniş
    CRATER_ABORT: 'CRATER_ABORT',                 // Karanlık krater gölgesi iptali
    FAST_KINEMATIC_ABORT: 'FAST_KINEMATIC_ABORT', // Aşırı hız / kinematik frenleme iptali
    MANUAL_CONTROL: 'MANUAL_CONTROL',             // Kullanıcının kaydırıcılarla yönettiği mod
  });

  const FSM_CONFIG = Object.freeze({
    TOUCHDOWN_HOLD_REQUIRED_MS: 500, // İniş onayı için <= 8 cm bölgesinde kesintisiz güvenli süre
    BORDERLINE_ALBEDO_WARN: 0.75,    // 0.65..0.75 arası sarı (dikkat) bölgesi
  });

  function clamp(val, min, max) {
    return Math.min(Math.max(val, min), max);
  }

  function lerp(a, b, t) {
    return a + (b - a) * clamp(t, 0, 1);
  }

  function randomSymmetric(amplitude) {
    return (Math.random() * 2 - 1) * amplitude;
  }

  /**
   * ESP32-S3 Uçuş Bilgisayarının 3-Durumlu Otonom Güvenlik Karar Makinesi (FSM).
   * Gömülü C++ kodunda da birebir aynı öncelik sırası kullanılacaktır:
   *   Öncelik 1: İniş kilidi (Touchdown Lock) gerçekleştiyse GREEN koru.
   *   Öncelik 2: Kritik tehlike kapıları (Eğim > 18° -> Krater < 0.65 -> Arazi -> Aşırı Hız) -> RED
   *   Öncelik 3: Dikkat bölgesi (Eğim 12°..18° veya sınırda albedo veya yüksek irtifa) -> YELLOW
   *   Öncelik 4: <= 8 cm temas penceresinde 500 ms kesintisiz güvenlik -> GREEN + Servo Açık
   */
  function createFsmEvaluator() {
    let safeTouchdownHoldMs = 0;
    let touchdownLocked = false;

    function reset() {
      safeTouchdownHoldMs = 0;
      touchdownLocked = false;
    }

    function evaluate(inputs) {
      const altCm = inputs.alt_cm;
      const velCms = inputs.vel_cms;
      const pitch = inputs.pitch;
      const roll = inputs.roll;
      const albedo = inputs.albedo;
      const altDeltaCm = Math.abs(inputs.alt_delta_cm || 0);
      const dtMs = inputs.dt_ms || Contract.SERIAL_CONFIG.SAMPLE_INTERVAL_MS;

      const totalTilt = Contract.computeTotalTiltDeg(pitch, roll);
      const T = Contract.THRESHOLDS;

      // 4 Güvenlik Kapısının Anlık Durumu
      const gates = {
        tilt: totalTilt <= T.TILT_SAFE_MAX_DEG,
        albedo: albedo >= T.ALBEDO_SAFE_MIN,
        terrain: altDeltaCm <= T.TERRAIN_SPIKE_MAX_CM,
        speed: velCms >= -T.MAX_SAFE_DESCENT_SPEED_CMS,
      };

      // İniş gerçekleşip ayak açıldıysa reset gelene kadar kilidi koru
      if (touchdownLocked) {
        return {
          state: Contract.FLIGHT_STATES.GREEN,
          reason: 'TOUCHDOWN_LOCK',
          servo: 1,
          gates: { tilt: true, albedo: true, terrain: true, speed: true },
          hold_ms: safeTouchdownHoldMs,
        };
      }

      // 1. RED — ABORT Kontrolleri (Güvenlik Kritik Öncelik Sırasıyla)
      if (totalTilt > T.TILT_ABORT_MIN_DEG) {
        safeTouchdownHoldMs = 0;
        return {
          state: Contract.FLIGHT_STATES.RED,
          reason: 'EXCESSIVE_TILT',
          servo: 0,
          gates: gates,
          hold_ms: 0,
        };
      }

      if (!gates.albedo) {
        safeTouchdownHoldMs = 0;
        return {
          state: Contract.FLIGHT_STATES.RED,
          reason: 'CRATER_SHADOW',
          servo: 0,
          gates: gates,
          hold_ms: 0,
        };
      }

      if (!gates.terrain) {
        safeTouchdownHoldMs = 0;
        return {
          state: Contract.FLIGHT_STATES.RED,
          reason: 'TERRAIN_HAZARD',
          servo: 0,
          gates: gates,
          hold_ms: 0,
        };
      }

      if (!gates.speed) {
        safeTouchdownHoldMs = 0;
        return {
          state: Contract.FLIGHT_STATES.RED,
          reason: 'EXCESSIVE_SPEED',
          servo: 0,
          gates: gates,
          hold_ms: 0,
        };
      }

      // 2. YELLOW — DİKKAT / HİZALAMA Kontrolleri (12° < eğim <= 18° veya sınırda albedo)
      if (!gates.tilt) {
        safeTouchdownHoldMs = 0;
        return {
          state: Contract.FLIGHT_STATES.YELLOW,
          reason: 'ALIGNING_TILT',
          servo: 0,
          gates: gates,
          hold_ms: 0,
        };
      }

      if (albedo < FSM_CONFIG.BORDERLINE_ALBEDO_WARN) {
        safeTouchdownHoldMs = 0;
        return {
          state: Contract.FLIGHT_STATES.YELLOW,
          reason: 'BORDERLINE_ALBEDO',
          servo: 0,
          gates: gates,
          hold_ms: 0,
        };
      }

      // 3. İrtifa Penceresi Kontrolü
      if (altCm > T.TOUCHDOWN_ALT_MAX_CM) {
        safeTouchdownHoldMs = 0;
        return {
          state: Contract.FLIGHT_STATES.YELLOW,
          reason: altCm > 20.0 ? 'HIGH_ALT' : 'NOMINAL_DESCENT',
          servo: 0,
          gates: gates,
          hold_ms: 0,
        };
      }

      // 4. Temas Penceresi İçi (alt_cm <= 8.0 cm ve tüm kapılar açık):
      // Yanlış tetiklemeyi önlemek için 500 ms kesintisiz güvenlik onayı bekle
      safeTouchdownHoldMs += dtMs;
      if (safeTouchdownHoldMs >= FSM_CONFIG.TOUCHDOWN_HOLD_REQUIRED_MS) {
        touchdownLocked = true;
        return {
          state: Contract.FLIGHT_STATES.GREEN,
          reason: 'TOUCHDOWN_LOCK',
          servo: 1,
          gates: gates,
          hold_ms: safeTouchdownHoldMs,
        };
      }

      return {
        state: Contract.FLIGHT_STATES.YELLOW,
        reason: 'DESCENDING',
        servo: 0,
        gates: gates,
        hold_ms: safeTouchdownHoldMs,
      };
    }

    return {
      evaluate,
      reset,
    };
  }

  /**
   * Seçilen senaryoya ve geçen süreye (tSec) göre ideal masaüstü sensör konumunu üretir.
   */
  function sampleScenarioPose(scenario, tSec, manualState) {
    if (scenario === SCENARIOS.MANUAL_CONTROL) {
      return {
        alt_cm: manualState.alt_cm,
        pitch: manualState.pitch,
        roll: manualState.roll,
        albedo: manualState.albedo,
      };
    }

    if (scenario === SCENARIOS.NOMINAL_LANDING) {
      // 45 cm'den 4.0 cm'ye -3.2 cm/s hızla sakin iniş (~12.8 sn)
      const alt = Math.max(4.0, 45.0 - 3.2 * tSec);
      return {
        alt_cm: alt,
        pitch: Math.sin(tSec * 0.8) * 1.5,
        roll: Math.cos(tSec * 0.6) * 1.2,
        albedo: 0.94,
      };
    }

    if (scenario === SCENARIOS.CRATER_ABORT) {
      // 40 cm'den 14 cm'ye inerken Zone A karanlık kratere girer ve orada asılı kalır
      const alt = Math.max(14.0, 40.0 - 3.5 * tSec);
      const inCrater = tSec >= 3.5;
      return {
        alt_cm: alt,
        pitch: 1.5,
        roll: -1.0,
        albedo: inCrater ? 0.31 : 0.93,
      };
    }

    if (scenario === SCENARIOS.FAST_KINEMATIC_ABORT) {
      // 50 cm'den -14.5 cm/s aşırı hızla tehlikeli serbest düşüş
      const alt = Math.max(9.0, 50.0 - 14.5 * tSec);
      return {
        alt_cm: alt,
        pitch: 2.0,
        roll: -2.5,
        albedo: 0.91,
      };
    }

    // Varsayılan: FULL_DEMO_3_ACT (Jüri 3 Perdelik Canlı Demo Akışı — ~30 sn)
    // Kurulum (0..3s): 40 cm sabit
    if (tSec < 3.0) {
      return { alt_cm: 40.0, pitch: 0.4, roll: -0.3, albedo: 0.94 };
    }
    // Perde 1 (3..8s): Zone A karanlık kratere alçalış -> CRATER_SHADOW ABORT
    if (tSec < 8.0) {
      const p = (tSec - 3.0) / 5.0;
      const alt = lerp(40.0, 15.0, p);
      const albedo = tSec >= 5.0 ? 0.30 : lerp(0.94, 0.72, (tSec - 3.0) / 2.0);
      return { alt_cm: alt, pitch: 1.0, roll: -0.8, albedo: albedo };
    }
    // Toparlanma 1 (8..11s): Krater üzerinden güvenli irtifaya (32 cm) geri çekiliş
    if (tSec < 11.0) {
      const p = (tSec - 8.0) / 3.0;
      return { alt_cm: lerp(15.0, 32.0, p), pitch: 0.8, roll: 0.0, albedo: lerp(0.35, 0.93, p) };
    }
    // Perde 2 (11..16.5s): Alçalırken ~22° yana yatma -> EXCESSIVE_TILT ABORT
    if (tSec < 16.5) {
      const p = (tSec - 11.0) / 5.5;
      const roll = tSec >= 13.0 ? 22.0 : lerp(0.0, 16.0, (tSec - 11.0) / 2.0);
      return { alt_cm: lerp(32.0, 18.0, p), pitch: 2.5, roll: roll, albedo: 0.92 };
    }
    // Toparlanma 2 (16.5..19s): Zone C üzerinde düzeltme ve hizalanma (26 cm)
    if (tSec < 19.0) {
      const p = (tSec - 16.5) / 2.5;
      return { alt_cm: lerp(18.0, 26.0, p), pitch: lerp(2.5, 0.5, p), roll: lerp(22.0, -0.5, p), albedo: 0.95 };
    }
    // Perde 3 (19..30s): Zone C düz güvenli zemine -3.0 cm/s hızla yumuşak iniş (26 -> 4.0 cm)
    const descentElapsed = tSec - 19.0;
    const alt = Math.max(4.0, 26.0 - 3.0 * descentElapsed);
    return {
      alt_cm: alt,
      pitch: 0.4,
      roll: -0.4,
      albedo: 0.95,
    };
  }

  /**
   * İnteraktif Simülatör Örneği Oluşturucu.
   * Hem gerçek zamanlı zamanlayıcıyla (`start`/`stop`), hem de birim testlerde
   * deterministik adım adım (`step(dtMs)`) çalıştırılabilir.
   */
  function createSimulator(options) {
    const opts = options || {};
    let currentScenario = opts.scenario || SCENARIOS.FULL_DEMO_3_ACT;
    let noiseEnabled = opts.noiseEnabled !== undefined ? Boolean(opts.noiseEnabled) : true;
    const onLineCallback = typeof opts.onLine === 'function' ? opts.onLine : null;
    const onPacketCallback = typeof opts.onPacket === 'function' ? opts.onPacket : null;

    const fsm = createFsmEvaluator();
    let timerId = null;
    let elapsedMs = 0;
    let prevAltCm = null;

    let manualControls = {
      alt_cm: 35.0,
      pitch: 0.0,
      roll: 0.0,
      albedo: 0.94,
    };

    function reset(newScenario) {
      if (newScenario && newScenario in SCENARIOS) {
        currentScenario = newScenario;
      }
      elapsedMs = 0;
      prevAltCm = null;
      fsm.reset();
    }

    function setScenario(scenarioName) {
      if (!(scenarioName in SCENARIOS)) {
        throw new Error('Geçersiz simülasyon senaryosu: ' + scenarioName);
      }
      reset(scenarioName);
    }

    function setManualControls(partial) {
      if (!partial || typeof partial !== 'object') return;
      if (typeof partial.alt_cm === 'number') manualControls.alt_cm = clamp(partial.alt_cm, 0, 120);
      if (typeof partial.pitch === 'number') manualControls.pitch = clamp(partial.pitch, -45, 45);
      if (typeof partial.roll === 'number') manualControls.roll = clamp(partial.roll, -45, 45);
      if (typeof partial.albedo === 'number') manualControls.albedo = clamp(partial.albedo, 0.05, 1.5);
    }

    function setNoiseEnabled(enabled) {
      noiseEnabled = Boolean(enabled);
    }

    /**
     * Simülasyonu `dtMs` (varsayılan 100 ms) ilerletir ve tek bir NDJSON satırı + paket üretir.
     */
    function step(dtMs) {
      const stepMs = typeof dtMs === 'number' && dtMs > 0 ? dtMs : Contract.SERIAL_CONFIG.SAMPLE_INTERVAL_MS;
      elapsedMs += stepMs;
      const tSec = elapsedMs / 1000.0;

      const idealPose = sampleScenarioPose(currentScenario, tSec, manualControls);

      // İniş kilitlendiyse (servo açıldıysa) sensör okuması yüzeyde sabitlenir
      const jitterScale = noiseEnabled ? 1.0 : 0.0;
      const altCm = Number(
        clamp(idealPose.alt_cm + randomSymmetric(0.10) * jitterScale, 0.0, 200.0).toFixed(2)
      );
      const pitch = Number((idealPose.pitch + randomSymmetric(0.15) * jitterScale).toFixed(2));
      const roll = Number((idealPose.roll + randomSymmetric(0.15) * jitterScale).toFixed(2));
      const albedo = Number(
        clamp(idealPose.albedo + randomSymmetric(0.01) * jitterScale, 0.05, 1.5).toFixed(2)
      );

      const altDeltaCm = prevAltCm !== null ? altCm - prevAltCm : 0.0;
      const rawVelCms = (altDeltaCm / stepMs) * 1000.0;
      const velCms = Number(clamp(rawVelCms, -250.0, 250.0).toFixed(2));
      prevAltCm = altCm;

      const decision = fsm.evaluate({
        alt_cm: altCm,
        vel_cms: velCms,
        pitch: pitch,
        roll: roll,
        albedo: albedo,
        alt_delta_cm: Math.abs(altDeltaCm),
        dt_ms: stepMs,
      });

      const rawPacket = {
        ts: elapsedMs,
        alt_cm: altCm,
        vel_cms: velCms,
        pitch: pitch,
        roll: roll,
        albedo: albedo,
        state: decision.state,
        reason: decision.reason,
        servo: decision.servo,
        gates: {
          tilt: decision.gates.tilt ? 1 : 0,
          albedo: decision.gates.albedo ? 1 : 0,
          terrain: decision.gates.terrain ? 1 : 0,
          speed: decision.gates.speed ? 1 : 0,
        },
      };

      const ndjsonLine = JSON.stringify(rawPacket) + '\n';

      if (onLineCallback) {
        onLineCallback(ndjsonLine);
      }
      if (onPacketCallback) {
        const validated = Contract.validateTelemetryPacket(ndjsonLine);
        if (validated.ok) {
          onPacketCallback(validated.data);
        }
      }

      return {
        line: ndjsonLine,
        packet: rawPacket,
      };
    }

    function start() {
      if (timerId !== null) return;
      const interval = Contract.SERIAL_CONFIG.SAMPLE_INTERVAL_MS;
      timerId = setInterval(() => {
        step(interval);
      }, interval);
    }

    function stop() {
      if (timerId !== null) {
        clearInterval(timerId);
        timerId = null;
      }
    }

    function isRunning() {
      return timerId !== null;
    }

    function getState() {
      return {
        running: isRunning(),
        scenario: currentScenario,
        elapsed_ms: elapsedMs,
        noise_enabled: noiseEnabled,
        manual_controls: Object.assign({}, manualControls),
      };
    }

    return {
      start,
      stop,
      step,
      reset,
      setScenario,
      setManualControls,
      setNoiseEnabled,
      isRunning,
      getState,
    };
  }

  const SimulatorModule = Object.freeze({
    SCENARIOS,
    FSM_CONFIG,
    createFsmEvaluator,
    createSimulator,
  });

  root.AYAP2 = root.AYAP2 || {};
  root.AYAP2.Simulator = SimulatorModule;

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = SimulatorModule;
  }
})(typeof window !== 'undefined' ? window : globalThis);
