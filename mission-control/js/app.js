/**
 * AYAP-2 Autonomous Lunar Soft-Landing & Hazard-Avoidance System
 * Module: Mission Control Main Application Controller (Stage 4)
 *
 * Veri Kaynaklarını (Simülatör veya USB Web Serial), Astrofizik Motorunu ve
 * 5 Görsel Operasyon Panelini birbirine bağlayan ana orkestrasyon katmanıdır.
 */
(function (root) {
  'use strict';

  const Contract = root.AYAP2.Contract;
  const Physics = root.AYAP2.Physics;
  const Simulator = root.AYAP2.Simulator;
  const SerialManager = root.AYAP2.SerialManager;
  const Renderers = root.AYAP2.UIRenderers;

  const MAX_CHART_HISTORY = 180;   // Son 18 saniyelik canlı grafik penceresi (10 Hz)
  const MAX_LOG_ENTRIES = 120;     // Görsel konsol maksimum satır sayısı
  const MAX_CSV_RECORDS = 3000;    // İndirilebilir uçuş kaydı kapasitesi (~5 dakika)

  function initMissionControl() {
    // DOM Referansları
    const el = {
      sourcePill: document.getElementById('source-pill'),
      sourceText: document.getElementById('source-text'),
      scenarioSelect: document.getElementById('scenario-select'),
      btnSimToggle: document.getElementById('btn-sim-toggle'),
      btnReset: document.getElementById('btn-reset'),
      btnUsb: document.getElementById('btn-usb'),
      btnExportCsv: document.getElementById('btn-export-csv'),

      statusBanner: document.getElementById('status-banner'),
      bannerTag: document.getElementById('banner-state-tag'),
      bannerHeadline: document.getElementById('banner-headline'),
      bannerSubtext: document.getElementById('banner-subtext'),
      statReadiness: document.getElementById('stat-readiness'),
      statFuel: document.getElementById('stat-fuel'),
      statPacketRate: document.getElementById('stat-packet-rate'),

      manualDrawer: document.getElementById('manual-drawer'),
      sliderAlt: document.getElementById('slider-alt'),
      sliderPitch: document.getElementById('slider-pitch'),
      sliderRoll: document.getElementById('slider-roll'),
      sliderAlbedo: document.getElementById('slider-albedo'),
      valSliderAlt: document.getElementById('val-slider-alt'),
      valSliderPitch: document.getElementById('val-slider-pitch'),
      valSliderRoll: document.getElementById('val-slider-roll'),
      valSliderAlbedo: document.getElementById('val-slider-albedo'),

      // Panel 1: İrtifa ve Frenleme
      kpiLunarAlt: document.getElementById('kpi-lunar-alt'),
      kpiTableAlt: document.getElementById('kpi-table-alt'),
      kpiLunarVel: document.getElementById('kpi-lunar-vel'),
      kpiTableVel: document.getElementById('kpi-table-vel'),
      kpiThruster: document.getElementById('kpi-thruster'),
      kpiThrustPct: document.getElementById('kpi-thrust-pct'),
      kpiStopDist: document.getElementById('kpi-stop-dist'),
      kpiTtf: document.getElementById('kpi-ttf'),
      canvasAltitude: document.getElementById('canvas-altitude'),

      // Panel 2: Yapay Ufuk & Tutum
      canvasHorizon: document.getElementById('canvas-horizon'),
      valPitch: document.getElementById('val-pitch'),
      valRoll: document.getElementById('val-roll'),
      valTotalTilt: document.getElementById('val-total-tilt'),
      valJitter: document.getElementById('val-jitter'),

      // Panel 3: Albedo Tarayıcı
      albedoTag: document.getElementById('albedo-tag'),
      albedoNeedle: document.getElementById('albedo-needle'),
      canvasAlbedo: document.getElementById('canvas-albedo'),

      // Panel 4: Güvenlik Kapıları & Servo
      gateTilt: document.getElementById('gate-tilt'),
      gateTiltDetail: document.getElementById('gate-tilt-detail'),
      gateTiltBadge: document.getElementById('gate-tilt-badge'),
      gateAlbedo: document.getElementById('gate-albedo'),
      gateAlbedoDetail: document.getElementById('gate-albedo-detail'),
      gateAlbedoBadge: document.getElementById('gate-albedo-badge'),
      gateTerrain: document.getElementById('gate-terrain'),
      gateTerrainBadge: document.getElementById('gate-terrain-badge'),
      gateSpeed: document.getElementById('gate-speed'),
      gateSpeedDetail: document.getElementById('gate-speed-detail'),
      gateSpeedBadge: document.getElementById('gate-speed-badge'),
      servoBox: document.getElementById('servo-box'),
      servoStatusPill: document.getElementById('servo-status-pill'),

      // Panel 5: Olay Günlüğü
      eventLog: document.getElementById('event-log'),
    };

    const physicsSession = Physics.createPhysicsSession();
    let frameHistory = [];
    let csvRecords = [];
    let activeMode = 'SIMULATION'; // 'SIMULATION' | 'USB_LIVE'
    let missionStartMs = Date.now();
    let lastLoggedSignature = '';
    let renderScheduled = false;

    // Saniyedeki paket hızı (Hz) ölçümü
    let packetsInLastSec = 0;
    let measuredHz = 0;
    setInterval(() => {
      measuredHz = packetsInLastSec;
      packetsInLastSec = 0;
      el.statPacketRate.textContent = measuredHz + ' Hz';
    }, 1000);

    function formatMissionClock() {
      const elapsedSec = Math.max(0, (Date.now() - missionStartMs) / 1000);
      const mins = String(Math.floor(elapsedSec / 60)).padStart(2, '0');
      const secs = (elapsedSec % 60).toFixed(1).padStart(4, '0');
      return 'T+' + mins + ':' + secs;
    }

    function appendLog(level, message) {
      const row = document.createElement('div');
      row.className = 'log-entry';

      const timeSpan = document.createElement('span');
      timeSpan.className = 'log-time';
      timeSpan.textContent = '[' + formatMissionClock() + ']';

      const msgSpan = document.createElement('span');
      msgSpan.className = 'log-msg ' + level;
      msgSpan.textContent = message;

      row.appendChild(timeSpan);
      row.appendChild(msgSpan);
      el.eventLog.appendChild(row);

      while (el.eventLog.children.length > MAX_LOG_ENTRIES) {
        el.eventLog.removeChild(el.eventLog.firstChild);
      }
      el.eventLog.scrollTop = el.eventLog.scrollHeight;
    }

    /**
     * Saniyede 10 kez aynı satırı basmak yerine anlamlı durum ve neden
     * değişimlerini yakalayıp Olay Günlüğüne (Panel 5) kaydeder.
     */
    function evaluateTransitionLogging(frame) {
      const eff = frame.effective;
      const sig = eff.state + ':' + eff.reason + ':' + frame.raw.servo;
      if (sig === lastLoggedSignature) {
        return;
      }
      lastLoggedSignature = sig;

      if (eff.state === 'RED') {
        appendLog(
          'abort',
          'TEHLİKE İPTALİ — ' +
            eff.reason_label +
            ' (İrtifa: ' +
            frame.lunar.lunar_alt_m +
            'm, Eğim: ' +
            frame.raw.total_tilt_deg +
            '°, Albedo: ' +
            frame.raw.albedo.toFixed(2) +
            ')'
        );
      } else if (eff.state === 'GREEN' && frame.raw.servo === 1) {
        appendLog(
          'success',
          'GÜVENLİ İNİŞ KİLİTLENDİ — LİNEER SERVO MEKANİZMASI AÇILDI! AYAP-2 ROVER HAZIR.'
        );
      } else if (eff.reason === 'ALIGNING_TILT' || eff.reason === 'BORDERLINE_ALBEDO') {
        appendLog('warn', 'DİKKAT — ' + eff.reason_label);
      } else {
        appendLog('info', 'DURUM GÜNCELLEMESİ: ' + eff.reason_label);
      }
    }

    function updateGateCard(cardEl, badgeEl, detailEl, isOk, detailText) {
      cardEl.className = 'gate-item ' + (isOk ? 'gate-ok' : 'gate-fail');
      badgeEl.textContent = isOk ? 'GEÇTİ (OK)' : 'İHLAL';
      if (detailEl && detailText !== null) {
        detailEl.textContent = detailText;
      }
    }

    function renderLatestFrame() {
      renderScheduled = false;
      if (frameHistory.length === 0) return;

      const frame = frameHistory[frameHistory.length - 1];
      const raw = frame.raw;
      const lunar = frame.lunar;
      const kin = frame.kinematics;
      const eff = frame.effective;

      // 1. Üst Durum Bandı
      const stateLower = eff.state.toLowerCase();
      el.statusBanner.className = 'status-banner state-' + stateLower;
      if (eff.state === 'RED') {
        el.bannerTag.textContent = 'HAZARD ABORT';
        el.bannerHeadline.textContent = 'İNİŞ İPTALİ: ' + eff.reason_label;
      } else if (eff.state === 'GREEN') {
        el.bannerTag.textContent = 'TOUCHDOWN';
        el.bannerHeadline.textContent = 'İNİŞ ONAYLANDI — AYAP-2 ROVER DAĞITIMINA HAZIR';
      } else {
        el.bannerTag.textContent = 'DESCENT ACTIVE';
        el.bannerHeadline.textContent = eff.reason_label;
      }
      el.bannerSubtext.textContent =
        'Kaynak: ' +
        (activeMode === 'USB_LIVE' ? 'ESP32-S3 USB DONANIM' : 'HİL SİMÜLATÖR') +
        ' | Paket #' +
        frame.packet_index +
        ' | Ay Yerçekimi: 1.62 m/s²';

      el.statReadiness.textContent = frame.stability.readiness_score + '%';
      el.statFuel.textContent = frame.propulsion.fuel_pct.toFixed(1) + '%';

      // 2. Panel 1 — İrtifa & Kinematik KPI'lar
      el.kpiLunarAlt.textContent = lunar.lunar_alt_m.toFixed(1) + ' m';
      el.kpiTableAlt.textContent = 'Masaüstü: ' + raw.alt_cm.toFixed(1) + ' cm';

      el.kpiLunarVel.textContent =
        (lunar.lunar_vel_ms >= 0 ? '+' : '') + lunar.lunar_vel_ms.toFixed(1) + ' m/s';
      el.kpiTableVel.textContent = 'Masaüstü: ' + raw.vel_cms.toFixed(1) + ' cm/s';

      el.kpiThruster.textContent = kin.required_accel_ms2.toFixed(2) + ' m/s²';
      el.kpiThruster.style.color = kin.kinematic_abort ? '#f87171' : '#f1f5f9';
      el.kpiThrustPct.textContent =
        'İtki Yükü: %' + kin.thrust_pct.toFixed(0) + ' (Lim: 4.80)';

      el.kpiStopDist.textContent = kin.min_stopping_dist_m.toFixed(1) + ' m';
      el.kpiTtf.textContent =
        lunar.time_to_contact_s !== null
          ? 'Temas (TTF): ' + lunar.time_to_contact_s + ' sn'
          : 'Temas (TTF): ∞';

      Renderers.renderAltitudeBrakingChart(el.canvasAltitude, frameHistory);

      // 3. Panel 2 — Yapay Ufuk & Tutum
      Renderers.renderArtificialHorizon(
        el.canvasHorizon,
        raw.pitch,
        raw.roll,
        raw.total_tilt_deg,
        eff.state
      );
      el.valPitch.textContent = (raw.pitch >= 0 ? '+' : '') + raw.pitch.toFixed(1) + '°';
      el.valRoll.textContent = (raw.roll >= 0 ? '+' : '') + raw.roll.toFixed(1) + '°';
      el.valTotalTilt.textContent = raw.total_tilt_deg.toFixed(1) + '°';
      el.valTotalTilt.style.color =
        raw.total_tilt_deg > 18 ? '#f87171' : raw.total_tilt_deg > 12 ? '#fbbf24' : '#4ade80';
      el.valJitter.textContent = frame.stability.tilt_jitter_deg.toFixed(2) + '°';

      // 4. Panel 3 — Albedo Krater Tarayıcı
      el.albedoTag.textContent =
        'Albedo İndeksi: ' +
        raw.albedo.toFixed(2) +
        (raw.albedo < Contract.THRESHOLDS.ALBEDO_SAFE_MIN ? ' (KRATER GÖLGESİ!)' : ' (GÜVENLİ YÜZEY)');
      const needlePct = Math.min(Math.max((raw.albedo / 1.5) * 100, 0), 100);
      el.albedoNeedle.style.left = needlePct.toFixed(1) + '%';
      Renderers.renderAlbedoProfileChart(el.canvasAlbedo, frameHistory);

      // 5. Panel 4 — 4'lü Güvenlik Kapısı Rozetleri & Servo Mekanizması
      updateGateCard(
        el.gateTilt,
        el.gateTiltBadge,
        el.gateTiltDetail,
        eff.gates.tilt,
        'θ = ' + raw.total_tilt_deg.toFixed(1) + '° (Eşik <= 12.0°)'
      );
      updateGateCard(
        el.gateAlbedo,
        el.gateAlbedoBadge,
        el.gateAlbedoDetail,
        eff.gates.albedo,
        'A = ' + raw.albedo.toFixed(2) + ' (Eşik >= 0.65)'
      );
      updateGateCard(
        el.gateTerrain,
        el.gateTerrainBadge,
        null,
        eff.gates.terrain,
        null
      );
      updateGateCard(
        el.gateSpeed,
        el.gateSpeedBadge,
        el.gateSpeedDetail,
        eff.gates.speed,
        'a = ' + kin.required_accel_ms2.toFixed(2) + ' m/s² (<= 4.80)'
      );

      if (raw.servo === 1) {
        el.servoBox.className = 'servo-box deployed';
        el.servoStatusPill.textContent = 'AÇIK (DEPLOYED)';
      } else {
        el.servoBox.className = 'servo-box';
        el.servoStatusPill.textContent = 'KİLİTLİ (LOCKED)';
      }
    }

    /**
     * Hem Simülatörden hem gerçek USB Seri Porttan gelen doğrulanmış paketlerin
     * birleştiği ortak giriş kapısı.
     */
    function handleIncomingValidatedPacket(validatedPacket) {
      packetsInLastSec++;
      const frame = physicsSession.processPacket(validatedPacket);

      frameHistory.push(frame);
      if (frameHistory.length > MAX_CHART_HISTORY) {
        frameHistory.shift();
      }

      if (csvRecords.length < MAX_CSV_RECORDS) {
        csvRecords.push({
          ts: frame.raw.ts,
          alt_cm: frame.raw.alt_cm,
          lunar_alt_m: frame.lunar.lunar_alt_m,
          vel_cms: frame.raw.vel_cms,
          lunar_vel_ms: frame.lunar.lunar_vel_ms,
          a_thruster_ms2: frame.kinematics.required_accel_ms2,
          pitch: frame.raw.pitch,
          roll: frame.raw.roll,
          total_tilt_deg: frame.raw.total_tilt_deg,
          albedo: frame.raw.albedo,
          readiness_score: frame.stability.readiness_score,
          fuel_pct: frame.propulsion.fuel_pct,
          state: frame.effective.state,
          reason: frame.effective.reason,
          servo: frame.raw.servo,
        });
      }

      evaluateTransitionLogging(frame);

      if (!renderScheduled) {
        renderScheduled = true;
        window.requestAnimationFrame(renderLatestFrame);
      }
    }

    // Simülatör Kurulumu
    const simulator = Simulator.createSimulator({
      scenario: Simulator.SCENARIOS.FULL_DEMO_3_ACT,
      noiseEnabled: true,
      onPacket: (packet) => {
        if (activeMode === 'SIMULATION') {
          handleIncomingValidatedPacket(packet);
        }
      },
    });

    // USB Web Serial Kurulumu
    const serialConn = SerialManager.createSerialConnection({
      onPacket: (packet) => {
        if (activeMode === 'USB_LIVE') {
          handleIncomingValidatedPacket(packet);
        }
      },
      onStatusChange: (status) => {
        if (status.state === 'CONNECTED') {
          activeMode = 'USB_LIVE';
          simulator.stop();
          resetMissionData('ESP32-S3 USB DONANIM BAĞLANTISI KURULDU (115200 baud)');
          el.sourcePill.className = 'source-pill usb-live';
          el.sourceText.textContent = 'KAYNAK: ESP32-S3 USB CANLI';
          el.btnUsb.className = 'btn-usb connected';
          el.btnUsb.textContent = 'USB Bağlantıyı Kes';
          el.btnSimToggle.textContent = 'Simülasyona Dön';
          el.manualDrawer.classList.remove('visible');
        } else if (status.state === 'ERROR') {
          appendLog('abort', status.message);
          switchToSimulationMode();
        } else if (status.state === 'DISCONNECTED' && activeMode === 'USB_LIVE') {
          appendLog('warn', status.message || 'USB bağlantısı kapatıldı.');
          switchToSimulationMode();
        }
      },
      onInvalidLine: (info) => {
        // İlk bağlantıda tek bir yarım satır normaldir; sık tekrarlarsa günlüğe bildir
        if (info.dropped_total === 1 || info.dropped_total % 10 === 0) {
          appendLog('warn', 'Seri port bozuk paket filtrelendi (' + info.code + ')');
        }
      },
    });

    function resetMissionData(logMsg) {
      physicsSession.reset();
      frameHistory = [];
      csvRecords = [];
      missionStartMs = Date.now();
      lastLoggedSignature = '';
      if (logMsg) {
        appendLog('info', logMsg);
      }
    }

    function switchToSimulationMode() {
      activeMode = 'SIMULATION';
      el.sourcePill.className = 'source-pill';
      el.sourceText.textContent = 'KAYNAK: HİL SİMÜLATÖR';
      el.btnUsb.className = 'btn-usb';
      el.btnUsb.textContent = 'ESP32-S3 USB Bağla';
      updateManualDrawerVisibility();
      simulator.reset(el.scenarioSelect.value);
      simulator.start();
      el.btnSimToggle.textContent = 'Duraklat';
    }

    function updateManualDrawerVisibility() {
      const isManual =
        activeMode === 'SIMULATION' &&
        el.scenarioSelect.value === Simulator.SCENARIOS.MANUAL_CONTROL;
      if (isManual) {
        el.manualDrawer.classList.add('visible');
      } else {
        el.manualDrawer.classList.remove('visible');
      }
    }

    function syncManualSlidersToSim() {
      const alt = parseFloat(el.sliderAlt.value);
      const pitch = parseFloat(el.sliderPitch.value);
      const roll = parseFloat(el.sliderRoll.value);
      const albedo = parseFloat(el.sliderAlbedo.value);

      el.valSliderAlt.textContent = alt.toFixed(1) + ' cm';
      el.valSliderPitch.textContent = pitch.toFixed(0) + '°';
      el.valSliderRoll.textContent = roll.toFixed(0) + '°';
      el.valSliderAlbedo.textContent = albedo.toFixed(2);

      simulator.setManualControls({
        alt_cm: alt,
        pitch: pitch,
        roll: roll,
        albedo: albedo,
      });
    }

    // Olay Dinleyicileri (Event Listeners)
    el.scenarioSelect.addEventListener('change', () => {
      if (activeMode === 'USB_LIVE') {
        serialConn.disconnect();
      }
      const chosen = el.scenarioSelect.value;
      resetMissionData('Simülasyon senaryosu seçildi: ' + chosen);
      simulator.setScenario(chosen);
      updateManualDrawerVisibility();
      syncManualSlidersToSim();
      if (!simulator.isRunning()) {
        simulator.start();
        el.btnSimToggle.textContent = 'Duraklat';
      }
    });

    el.btnSimToggle.addEventListener('click', () => {
      if (activeMode === 'USB_LIVE') {
        serialConn.disconnect();
        return;
      }
      if (simulator.isRunning()) {
        simulator.stop();
        el.btnSimToggle.textContent = 'Devam Et';
        appendLog('warn', 'Simülasyon akışı duraklatıldı.');
      } else {
        simulator.start();
        el.btnSimToggle.textContent = 'Duraklat';
        appendLog('info', 'Simülasyon akışı devam ediyor.');
      }
    });

    el.btnReset.addEventListener('click', () => {
      resetMissionData('Görev verileri, yakıt sayacı ve iniş kilidi sıfırlandı.');
      if (activeMode === 'SIMULATION') {
        simulator.reset(el.scenarioSelect.value);
        syncManualSlidersToSim();
        if (!simulator.isRunning()) {
          simulator.start();
          el.btnSimToggle.textContent = 'Duraklat';
        }
      }
    });

    el.btnUsb.addEventListener('click', async () => {
      if (activeMode === 'USB_LIVE') {
        await serialConn.disconnect();
      } else {
        await serialConn.connect({ baudRate: Contract.SERIAL_CONFIG.BAUD_RATE });
      }
    });

    el.btnExportCsv.addEventListener('click', () => {
      if (csvRecords.length === 0) {
        appendLog('warn', 'İndirilecek telemetri kaydı henüz oluşmadı.');
        return;
      }
      const headers = Object.keys(csvRecords[0]);
      const rows = [headers.join(',')];
      for (let i = 0; i < csvRecords.length; i++) {
        const rec = csvRecords[i];
        rows.push(headers.map((h) => rec[h]).join(','));
      }
      const blob = new Blob([rows.join('\n')], { type: 'text/csv;charset=utf-8;' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = 'ayap2_telemetri_kaydi.csv';
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
      URL.revokeObjectURL(url);
      appendLog('info', csvRecords.length + ' satırlık uçuş verisi CSV olarak indirildi.');
    });

    // Manuel Kontrol Kaydırıcıları & Hızlı Hazır Tuşları
    [el.sliderAlt, el.sliderPitch, el.sliderRoll, el.sliderAlbedo].forEach((inp) => {
      inp.addEventListener('input', syncManualSlidersToSim);
    });

    document.getElementById('preset-level').addEventListener('click', () => {
      el.sliderPitch.value = '0';
      el.sliderRoll.value = '0';
      el.sliderAlbedo.value = '0.95';
      syncManualSlidersToSim();
    });

    document.getElementById('preset-crater').addEventListener('click', () => {
      el.sliderAlt.value = '18';
      el.sliderPitch.value = '1';
      el.sliderRoll.value = '-1';
      el.sliderAlbedo.value = '0.28';
      syncManualSlidersToSim();
    });

    document.getElementById('preset-tilt').addEventListener('click', () => {
      el.sliderAlt.value = '20';
      el.sliderPitch.value = '5';
      el.sliderRoll.value = '23';
      el.sliderAlbedo.value = '0.92';
      syncManualSlidersToSim();
    });

    document.getElementById('preset-touchdown').addEventListener('click', () => {
      el.sliderAlt.value = '5';
      el.sliderPitch.value = '0';
      el.sliderRoll.value = '0';
      el.sliderAlbedo.value = '0.96';
      syncManualSlidersToSim();
    });

    window.addEventListener('resize', () => {
      if (!renderScheduled) {
        renderScheduled = true;
        window.requestAnimationFrame(renderLatestFrame);
      }
    });

    // Başlangıç
    appendLog('info', 'AYAP-2 Görev Kontrol Sistemi başlatıldı. 3 Perdelik Jüri Demosu aktif.');
    syncManualSlidersToSim();
    simulator.start();
  }

  document.addEventListener('DOMContentLoaded', initMissionControl);
})(typeof window !== 'undefined' ? window : globalThis);
