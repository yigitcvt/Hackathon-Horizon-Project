/**
 * AYAP-2 Autonomous Lunar Soft-Landing & Hazard-Avoidance System
 * Module: Web Serial API Manager & Stream Line Buffer (Stage 3)
 *
 * Bu modül, ESP32-S3-N16R8 kartından USB Type-C (115200 baud) üzerinden akan
 * bayt (byte) parçalarını satır bazlı birleştirir, `Contract.validateTelemetryPacket`
 * ile doğrular ve Görev Kontrol arayüzüne temiz telemetri paketleri olarak iletir.
 */
(function (root) {
  'use strict';

  const Contract = root.AYAP2 && root.AYAP2.Contract;
  if (!Contract) {
    throw new Error('AYAP2.SerialManager yüklenmeden önce AYAP2.Contract yüklenmelidir.');
  }

  const SERIAL_LIMITS = Object.freeze({
    MAX_LINE_BUFFER_CHARS: 8192, // '\n' olmadan bozuk veri akarsa bellek taşmasını önleyen üst sınır
  });

  /**
   * Parçalı (fragmented) USB seri metin akışını '\n' karakterine göre tam satırlara ayırır.
   *
   * Neden gerekli?
   * İşletim sistemi USB tamponu JSON satırını tek seferde göndermeyebilir:
   *   1. Parça: '{"ts":1000,"alt_'
   *   2. Parça: 'cm":24.5,...}\r\n{"ts":1100,'
   * Bu yapı yarım kalan parçayı tamponda bekletir, yalnızca tamamlanan satırları dışarı verir.
   */
  function createLineBuffer(onCompleteLine, onOverflow) {
    let buffer = '';

    function pushChunk(textChunk) {
      if (typeof textChunk !== 'string' || textChunk.length === 0) {
        return;
      }

      buffer += textChunk;

      // Güvenlik koruması: Hiç '\n' gelmeden tampon aşırı büyürse sıfırla
      if (buffer.length > SERIAL_LIMITS.MAX_LINE_BUFFER_CHARS && buffer.indexOf('\n') === -1) {
        const droppedLen = buffer.length;
        buffer = '';
        if (typeof onOverflow === 'function') {
          onOverflow(droppedLen);
        }
        return;
      }

      const parts = buffer.split('\n');
      // Dizinin son elemanı henüz '\n' almamış yarım kuyruktur (veya tam bittiyse '')
      buffer = parts.pop();

      for (let i = 0; i < parts.length; i++) {
        const cleanLine = parts[i].replace(/\r$/, '');
        if (cleanLine.trim().length > 0 && typeof onCompleteLine === 'function') {
          onCompleteLine(cleanLine);
        }
      }
    }

    function clear() {
      buffer = '';
    }

    function getPendingLength() {
      return buffer.length;
    }

    return {
      pushChunk,
      clear,
      getPendingLength,
    };
  }

  /**
   * Tarayıcının Web Serial API (`navigator.serial`) desteğini kontrol eder.
   * Chrome ve Microsoft Edge masaüstü sürümlerinde desteklenir.
   */
  function isWebSerialSupported() {
    return typeof navigator !== 'undefined' && 'serial' in navigator;
  }

  /**
   * ESP32-S3 USB Seri Port Bağlantı Yöneticisi.
   *
   * @param {object} callbacks
   *   - onPacket(validatedData): Geçerli her telemetri paketinde çağrılır
   *   - onStatusChange(statusObj): Bağlantı durumu değiştiğinde çağrılır ('DISCONNECTED' | 'CONNECTING' | 'CONNECTED' | 'ERROR')
   *   - onInvalidLine(errorInfo): Bozuk/yarım satır yakalandığında istatistik ve tanı için çağrılır
   */
  function createSerialConnection(callbacks) {
    const cb = callbacks || {};
    let port = null;
    let reader = null;
    let keepReading = false;
    let connectionState = 'DISCONNECTED';

    const stats = {
      valid_packets: 0,
      dropped_packets: 0,
      buffer_overflows: 0,
      bytes_received: 0,
    };

    function emitStatus(newState, message) {
      connectionState = newState;
      if (typeof cb.onStatusChange === 'function') {
        cb.onStatusChange({
          state: connectionState,
          message: message || '',
          stats: Object.assign({}, stats),
        });
      }
    }

    const lineBuffer = createLineBuffer(
      (line) => {
        const result = Contract.validateTelemetryPacket(line);
        if (result.ok) {
          stats.valid_packets++;
          if (typeof cb.onPacket === 'function') {
            cb.onPacket(result.data);
          }
        } else if (result.code !== 'EMPTY_LINE') {
          // Not: USB kablosu akış ortasında takıldığında ilk satırın yarım gelmesi normaldir.
          stats.dropped_packets++;
          if (typeof cb.onInvalidLine === 'function') {
            cb.onInvalidLine({
              code: result.code,
              error: result.error,
              raw_preview: line.slice(0, 120),
              dropped_total: stats.dropped_packets,
            });
          }
        }
      },
      (droppedLen) => {
        stats.buffer_overflows++;
        if (typeof cb.onInvalidLine === 'function') {
          cb.onInvalidLine({
            code: 'BUFFER_OVERFLOW',
            error: 'Yeni satır (\\n) bulunamayan ' + droppedLen + ' karakterlik tampon temizlendi.',
            raw_preview: '',
            dropped_total: stats.dropped_packets,
          });
        }
      }
    );

    // Fiziksel USB kablosunun aniden çekilmesini yakala
    function handlePhysicalDisconnect(event) {
      if (port && event && event.target === port) {
        cleanupPortResources().then(() => {
          emitStatus('ERROR', 'ESP32-S3 USB bağlantısı koptu! Kabloyu kontrol edip tekrar bağlanın.');
        });
      }
    }

    async function cleanupPortResources() {
      keepReading = false;
      lineBuffer.clear();

      if (reader) {
        try {
          await reader.cancel();
        } catch (_) {
          // Okuyucu zaten kapanmış olabilir
        }
        try {
          reader.releaseLock();
        } catch (_) {}
        reader = null;
      }

      if (port) {
        try {
          await port.close();
        } catch (_) {}
        port = null;
      }

      if (isWebSerialSupported() && navigator.serial.removeEventListener) {
        navigator.serial.removeEventListener('disconnect', handlePhysicalDisconnect);
      }
    }

    async function readLoop() {
      const decoder = new TextDecoder('utf-8');

      while (port && port.readable && keepReading) {
        reader = port.readable.getReader();
        try {
          while (keepReading) {
            const { value, done } = await reader.read();
            if (done) {
              break;
            }
            if (value) {
              stats.bytes_received += value.byteLength;
              // { stream: true } çok baytlı UTF-8 karakterlerin parça sınırında bozulmasını önler
              const chunkText = decoder.decode(value, { stream: true });
              lineBuffer.pushChunk(chunkText);
            }
          }
        } catch (err) {
          if (keepReading) {
            await cleanupPortResources();
            emitStatus('ERROR', 'Seri port okuma hatası: ' + err.message);
            return;
          }
        } finally {
          if (reader) {
            try {
              reader.releaseLock();
            } catch (_) {}
            reader = null;
          }
        }
      }
    }

    async function connect(options) {
      if (!isWebSerialSupported()) {
        emitStatus(
          'ERROR',
          'Bu tarayıcı Web Serial API desteklemiyor. Lütfen Google Chrome veya Microsoft Edge kullanın.'
        );
        return false;
      }

      if (connectionState === 'CONNECTED' || connectionState === 'CONNECTING') {
        await disconnect();
      }

      const baudRate = (options && options.baudRate) || Contract.SERIAL_CONFIG.BAUD_RATE;

      try {
        emitStatus('CONNECTING', 'COM port seçimi bekleniyor...');
        port = await navigator.serial.requestPort();
        await port.open({ baudRate: baudRate });

        if (navigator.serial.addEventListener) {
          navigator.serial.addEventListener('disconnect', handlePhysicalDisconnect);
        }

        lineBuffer.clear();
        keepReading = true;
        emitStatus('CONNECTED', 'ESP32-S3 bağlı (' + baudRate + ' baud)');

        // Okuma döngüsünü arka planda başlat (UI'ı bloklamaz)
        readLoop();
        return true;
      } catch (err) {
        await cleanupPortResources();
        // Kullanıcı port seçme penceresini iptal ettiyse ('NotFoundError') sessizce DISCONNECTED dön
        if (err && err.name === 'NotFoundError') {
          emitStatus('DISCONNECTED', 'Port seçimi iptal edildi.');
        } else {
          emitStatus('ERROR', 'Port açılamadı: ' + (err ? err.message : 'Bilinmeyen hata'));
        }
        return false;
      }
    }

    async function disconnect() {
      await cleanupPortResources();
      emitStatus('DISCONNECTED', 'Seri port bağlantısı kapatıldı.');
    }

    function resetStats() {
      stats.valid_packets = 0;
      stats.dropped_packets = 0;
      stats.buffer_overflows = 0;
      stats.bytes_received = 0;
    }

    function getStatus() {
      return {
        state: connectionState,
        supported: isWebSerialSupported(),
        stats: Object.assign({}, stats),
      };
    }

    return {
      connect,
      disconnect,
      resetStats,
      getStatus,
    };
  }

  const SerialManagerModule = Object.freeze({
    SERIAL_LIMITS,
    isWebSerialSupported,
    createLineBuffer,
    createSerialConnection,
  });

  root.AYAP2 = root.AYAP2 || {};
  root.AYAP2.SerialManager = SerialManagerModule;

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = SerialManagerModule;
  }
})(typeof window !== 'undefined' ? window : globalThis);
