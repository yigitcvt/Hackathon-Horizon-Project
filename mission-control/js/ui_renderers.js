/**
 * AYAP-2 Autonomous Lunar Soft-Landing & Hazard-Avoidance System
 * Module: High-DPI HTML5 Canvas Avionics & Telemetry Renderers (Stage 4)
 *
 * Sıfır harici kütüphane (100% çevrimdışı çalışabilirlik) prensibiyle üç özel
 * uzay aviyonik göstergesini doğrudan GPU hızlandırmalı Canvas üzerine çizer:
 *   1. Akan Ay İrtifası (m) & İtici Frenleme İvmesi (m/s²) Çift Eksenli Grafiği
 *   2. Yapay Ufuk (Artificial Horizon / Attitude Director Indicator - Pitch & Roll)
 *   3. Yüzey Albedo / Krater Gölge Kesit Tarayıcısı
 */
(function (root) {
  'use strict';

  const Contract = root.AYAP2 && root.AYAP2.Contract;

  function clamp(val, min, max) {
    return Math.min(Math.max(val, min), max);
  }

  /**
   * Windows %125 / %150 ekran ölçeklemesinde bulanıklığı önlemek için
   * Canvas çözünürlüğünü `devicePixelRatio` ile eşitler.
   */
  function prepareCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    const width = Math.max(20, Math.floor(rect.width));
    const height = Math.max(20, Math.floor(rect.height));
    const targetW = Math.floor(width * dpr);
    const targetH = Math.floor(height * dpr);

    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, width, height };
  }

  /**
   * PANEL 1: Ay İrtifası (Sol Eksen: 0..110 m) ve Frenleme İvmesi (Sağ Eksen: 0..8 m/s²)
   */
  function renderAltitudeBrakingChart(canvas, frames) {
    if (!canvas) return;
    const { ctx, width, height } = prepareCanvas(canvas);

    ctx.clearRect(0, 0, width, height);

    const pad = { top: 18, right: 44, bottom: 22, left: 42 };
    const plotW = Math.max(10, width - pad.left - pad.right);
    const plotH = Math.max(10, height - pad.top - pad.bottom);

    const maxAltM = 110.0;
    const maxAccel = 8.0;
    const touchdownLunarM =
      Contract.THRESHOLDS.TOUCHDOWN_ALT_MAX_CM * Contract.LUNAR_CONSTANTS.CM_TO_LUNAR_M; // 16 m
    const maxEngineThrust = Contract.LUNAR_CONSTANTS.MAX_THRUSTER_ACCEL_MS2; // 4.80 m/s²

    function yForAlt(altM) {
      return pad.top + plotH * (1 - clamp(altM / maxAltM, 0, 1));
    }

    function yForAccel(acc) {
      return pad.top + plotH * (1 - clamp(acc / maxAccel, 0, 1));
    }

    // 1. Arka plan kılavuz çizgileri
    ctx.strokeStyle = 'rgba(51, 73, 122, 0.35)';
    ctx.lineWidth = 1;
    ctx.font = '10px Consolas, monospace';
    ctx.fillStyle = '#64748b';

    const altTicks = [0, 25, 50, 75, 100];
    for (let i = 0; i < altTicks.length; i++) {
      const val = altTicks[i];
      const y = yForAlt(val);
      ctx.beginPath();
      ctx.moveTo(pad.left, y);
      ctx.lineTo(pad.left + plotW, y);
      ctx.stroke();

      ctx.textAlign = 'right';
      ctx.fillStyle = '#7dd3fc';
      ctx.fillText(val + 'm', pad.left - 6, y + 3);
    }

    const accTicks = [0, 2, 4.8, 8];
    for (let i = 0; i < accTicks.length; i++) {
      const val = accTicks[i];
      const y = yForAccel(val);
      ctx.textAlign = 'left';
      ctx.fillStyle = val === 4.8 ? '#f87171' : '#fbbf24';
      ctx.fillText(val.toFixed(1), pad.left + plotW + 5, y + 3);
    }

    // 2. Temas Penceresi Bölgesi (<= 16 m Ay / <= 8 cm Masaüstü)
    const yTouchdown = yForAlt(touchdownLunarM);
    ctx.fillStyle = 'rgba(34, 197, 94, 0.08)';
    ctx.fillRect(pad.left, yTouchdown, plotW, pad.top + plotH - yTouchdown);

    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = 'rgba(74, 222, 128, 0.65)';
    ctx.beginPath();
    ctx.moveTo(pad.left, yTouchdown);
    ctx.lineTo(pad.left + plotW, yTouchdown);
    ctx.stroke();

    // 3. Maksimum Motor Frenleme Limiti (4.80 m/s²)
    const yMaxThrust = yForAccel(maxEngineThrust);
    ctx.strokeStyle = 'rgba(248, 113, 113, 0.7)';
    ctx.beginPath();
    ctx.moveTo(pad.left, yMaxThrust);
    ctx.lineTo(pad.left + plotW, yMaxThrust);
    ctx.stroke();
    ctx.restore();

    // Lejant etiketleri
    ctx.textAlign = 'left';
    ctx.fillStyle = '#38bdf8';
    ctx.fillText('● Ay İrtifası (m)', pad.left + 6, pad.top - 5);
    ctx.fillStyle = '#fbbf24';
    ctx.fillText('● Frenleme a_thruster (m/s²)', pad.left + 122, pad.top - 5);
    ctx.fillStyle = '#4ade80';
    ctx.fillText('--- Temas <=16m', pad.left + plotW - 102, yTouchdown - 4);

    if (!frames || frames.length < 2) {
      return;
    }

    const maxPoints = frames.length;

    // 4. Ay İrtifası Eğrisi (Mavi dolgulu alan)
    ctx.beginPath();
    for (let i = 0; i < maxPoints; i++) {
      const x = pad.left + (i / (maxPoints - 1)) * plotW;
      const y = yForAlt(frames[i].lunar.lunar_alt_m);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.2;
    ctx.stroke();

    ctx.lineTo(pad.left + plotW, pad.top + plotH);
    ctx.lineTo(pad.left, pad.top + plotH);
    ctx.closePath();
    const grad = ctx.createLinearGradient(0, pad.top, 0, pad.top + plotH);
    grad.addColorStop(0, 'rgba(56, 189, 248, 0.26)');
    grad.addColorStop(1, 'rgba(56, 189, 248, 0.01)');
    ctx.fillStyle = grad;
    ctx.fill();

    // 5. İtici Frenleme İvmesi Eğrisi (Turuncu / Limit aşımında Kırmızı)
    ctx.beginPath();
    let anyKinematicAbort = false;
    for (let i = 0; i < maxPoints; i++) {
      const x = pad.left + (i / (maxPoints - 1)) * plotW;
      const acc = frames[i].kinematics.required_accel_ms2;
      if (frames[i].kinematics.kinematic_abort) anyKinematicAbort = true;
      const y = yForAccel(acc);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = anyKinematicAbort ? '#f87171' : '#fbbf24';
    ctx.lineWidth = 1.8;
    ctx.stroke();
  }

  /**
   * PANEL 2: Yapay Ufuk (Artificial Horizon / Attitude Director Indicator)
   * Hem ufuk çizgisinin Roll/Pitch hareketini hem de ±12° yeşil güvenli koniyi gösterir.
   */
  function renderArtificialHorizon(canvas, pitchDeg, rollDeg, totalTiltDeg, effectiveState) {
    if (!canvas) return;
    const { ctx, width, height } = prepareCanvas(canvas);
    ctx.clearRect(0, 0, width, height);

    const cx = width / 2;
    const cy = height / 2;
    const radius = Math.min(width, height) * 0.43;
    const degToPx = radius / 30.0; // 30° tam yarıçapa karşılık gelir

    // 1. Dairesel Ufuk Küresi Kesiti (Clipping Mask)
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.clip();

    // Roll ve Pitch dönüşümüyle Gökyüzü (Uzay) vs Ay Yüzeyi
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate((-rollDeg * Math.PI) / 180.0);
    const pitchOffsetPx = clamp(pitchDeg, -35, 35) * degToPx;

    // Uzay karanlığı (Üst yarı)
    ctx.fillStyle = '#081126';
    ctx.fillRect(-radius * 2, -radius * 2 + pitchOffsetPx, radius * 4, radius * 2);

    // Ay regolit yüzeyi (Alt yarı)
    const groundGrad = ctx.createLinearGradient(0, pitchOffsetPx, 0, radius * 2 + pitchOffsetPx);
    groundGrad.addColorStop(0, '#334155');
    groundGrad.addColorStop(1, '#1e293b');
    ctx.fillStyle = groundGrad;
    ctx.fillRect(-radius * 2, pitchOffsetPx, radius * 4, radius * 2);

    // Ufuk Çizgisi
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-radius * 1.6, pitchOffsetPx);
    ctx.lineTo(radius * 1.6, pitchOffsetPx);
    ctx.stroke();

    // Pitch Merdiveni (±10°, ±20°)
    ctx.strokeStyle = 'rgba(226, 232, 240, 0.45)';
    ctx.fillStyle = 'rgba(226, 232, 240, 0.7)';
    ctx.font = '9px Consolas, monospace';
    ctx.lineWidth = 1;
    const ladderSteps = [-20, -10, 10, 20];
    for (let i = 0; i < ladderSteps.length; i++) {
      const deg = ladderSteps[i];
      const y = pitchOffsetPx - deg * degToPx;
      const halfW = Math.abs(deg) === 20 ? 24 : 15;
      ctx.beginPath();
      ctx.moveTo(-halfW, y);
      ctx.lineTo(halfW, y);
      ctx.stroke();
      ctx.fillText(Math.abs(deg) + '°', halfW + 4, y + 3);
    }
    ctx.restore();

    // 2. Sabit Güvenlik Konisi Halkaları (±12° Güvenli Yeşil, 18° İptal Kırmızı)
    const safeRadius = 12.0 * degToPx;
    const abortRadius = 18.0 * degToPx;

    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = 'rgba(74, 222, 128, 0.75)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(cx, cy, safeRadius, 0, Math.PI * 2);
    ctx.stroke();

    ctx.strokeStyle = 'rgba(248, 113, 113, 0.65)';
    ctx.beginPath();
    ctx.arc(cx, cy, abortRadius, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);

    // 3. Anlık Eğim Vektör Noktası (Roll -> X, Pitch -> Y)
    const vecX = cx + clamp(rollDeg, -28, 28) * degToPx;
    const vecY = cy - clamp(pitchDeg, -28, 28) * degToPx;

    let dotColor = '#4ade80';
    if (totalTiltDeg > 18.0 || effectiveState === 'RED') {
      dotColor = '#ef4444';
    } else if (totalTiltDeg > 12.0) {
      dotColor = '#fbbf24';
    }

    // Merkez nişangah (Crosshair)
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - 12, cy);
    ctx.lineTo(cx + 12, cy);
    ctx.moveTo(cx, cy - 12);
    ctx.lineTo(cx, cy + 12);
    ctx.stroke();

    // Eğim vektör çizgisi ve parlak hedef noktası
    ctx.strokeStyle = dotColor;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(vecX, vecY);
    ctx.stroke();

    ctx.fillStyle = dotColor;
    ctx.beginPath();
    ctx.arc(vecX, vecY, 5.5, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();

    // 4. Dış Çerçeve Çemberi
    ctx.strokeStyle =
      totalTiltDeg > 18.0
        ? '#ef4444'
        : totalTiltDeg > 12.0
        ? '#f59e0b'
        : '#33497a';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.stroke();

    // Köşe bilgi etiketleri
    ctx.font = '10px Consolas, monospace';
    ctx.fillStyle = '#4ade80';
    ctx.textAlign = 'left';
    ctx.fillText('Yeşil Halka: <=12°', 8, height - 8);
    ctx.fillStyle = '#f87171';
    ctx.textAlign = 'right';
    ctx.fillText('Kırmızı: >18° İptal', width - 8, height - 8);
  }

  /**
   * PANEL 3: Yüzey Albedo / Krater Gölge Tarayıcı Geçmiş Grafiği
   */
  function renderAlbedoProfileChart(canvas, frames) {
    if (!canvas) return;
    const { ctx, width, height } = prepareCanvas(canvas);
    ctx.clearRect(0, 0, width, height);

    const pad = { top: 12, right: 12, bottom: 16, left: 34 };
    const plotW = Math.max(10, width - pad.left - pad.right);
    const plotH = Math.max(10, height - pad.top - pad.bottom);
    const maxAlbedo = 1.3;
    const safeMin = Contract.THRESHOLDS.ALBEDO_SAFE_MIN; // 0.65

    function yForAlbedo(a) {
      return pad.top + plotH * (1 - clamp(a / maxAlbedo, 0, 1));
    }

    // Karanlık Krater Tehlike Bölgesi (< 0.65) kırmızı gölgeleme
    const ySafe = yForAlbedo(safeMin);
    ctx.fillStyle = 'rgba(239, 68, 68, 0.14)';
    ctx.fillRect(pad.left, ySafe, plotW, pad.top + plotH - ySafe);

    ctx.save();
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = 'rgba(248, 113, 113, 0.8)';
    ctx.beginPath();
    ctx.moveTo(pad.left, ySafe);
    ctx.lineTo(pad.left + plotW, ySafe);
    ctx.stroke();
    ctx.restore();

    ctx.font = '10px Consolas, monospace';
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'right';
    ctx.fillText('1.0', pad.left - 5, yForAlbedo(1.0) + 3);
    ctx.fillStyle = '#f87171';
    ctx.fillText('0.65', pad.left - 5, ySafe + 3);
    ctx.fillStyle = '#64748b';
    ctx.fillText('0.0', pad.left - 5, pad.top + plotH + 2);

    ctx.textAlign = 'left';
    ctx.fillStyle = '#fca5a5';
    ctx.fillText('KRATER GÖLGE EŞİĞİ (0.65)', pad.left + 6, ySafe + 12);

    if (!frames || frames.length < 2) return;

    ctx.beginPath();
    for (let i = 0; i < frames.length; i++) {
      const x = pad.left + (i / (frames.length - 1)) * plotW;
      const y = yForAlbedo(frames[i].raw.albedo);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }

    const latestAlbedo = frames[frames.length - 1].raw.albedo;
    ctx.strokeStyle = latestAlbedo < safeMin ? '#ef4444' : '#38bdf8';
    ctx.lineWidth = 2.2;
    ctx.stroke();
  }

  const UIRenderersModule = Object.freeze({
    renderAltitudeBrakingChart,
    renderArtificialHorizon,
    renderAlbedoProfileChart,
  });

  root.AYAP2 = root.AYAP2 || {};
  root.AYAP2.UIRenderers = UIRenderersModule;
})(typeof window !== 'undefined' ? window : globalThis);
