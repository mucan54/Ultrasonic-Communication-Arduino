/**
 * UltrasonicComm — data over ultrasonic sound for ESP32 / Arduino
 *
 * Wire-compatible with the companion browser JS library (FSK 18-20 kHz).
 *
 * TX: ESP32 (LEDC). AVR tone() is too coarse at 18-20 kHz for the 100 Hz grid.
 * RX: ESP32 only. Requires arduinoFFT >= 2.0.0 and an I2S MEMS mic (INMP441).
 *
 * Protocol v3:
 *   - 16 data tones, 18.4–19.9 kHz, 100 Hz spacing (4 bits/symbol)
 *   - START marker 18.0 kHz, END marker 18.3 kHz
 *   - Symbol duration 150 ms, markers 300 ms
 *   - CRC-16/CCITT-FALSE suffix (4 nibbles, high nibble first)
 * The receiver also accepts v2 frames (XOR byte, END marker 18.2 kHz).
 */

#pragma once

#include <Arduino.h>
#include <string.h>

// ===== Default protocol parameters =====
#define UC_SYMBOL_MS     150
#define UC_BASE_FREQ     18400
#define UC_FREQ_STEP     100
#define UC_START_FREQ    18000
#define UC_END_FREQ      18300
#define UC_LEGACY_END_FREQ 18200  // v2 frames
#define UC_NUM_SYMBOLS   16
#define UC_MARKER_SCALE  2

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF ("123456789" -> 0x29B1).
inline uint16_t uc_crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

// ============================================================
// Transmitter
// ESP32 (LEDC). Other cores fall back to tone(), which must hit the 100 Hz grid.
// ============================================================
class UltrasonicTx {
public:
  explicit UltrasonicTx(int outputPin) : _pin(outputPin) {}

  void begin() {
    pinMode(_pin, OUTPUT);
#if defined(ESP32) && defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    // Arduino-ESP32 3.x: attach LEDC, freq updated per tone
    ledcAttach(_pin, _baseFreq, 8);
#endif
  }

  void send(const char* text) {
    send(reinterpret_cast<const uint8_t*>(text), strlen(text));
  }

  void send(const uint8_t* data, size_t len) {
    // Start marker (2x symbol duration)
    playTone(_startFreq, _symbolMs * UC_MARKER_SCALE);

    // Data nibbles
    for (size_t i = 0; i < len; i++) {
      playSymbol((data[i] >> 4) & 0x0F);
      playSymbol(data[i] & 0x0F);
    }

    // CRC-16 nibbles, high first
    uint16_t crc = uc_crc16(data, len);
    playSymbol((crc >> 12) & 0x0F);
    playSymbol((crc >> 8) & 0x0F);
    playSymbol((crc >> 4) & 0x0F);
    playSymbol(crc & 0x0F);

    // End marker
    playTone(_endFreq, _symbolMs * UC_MARKER_SCALE);
  }

  // Tuning
  void setSymbolDuration(uint16_t ms) { _symbolMs = ms; }
  void setBaseFreq(uint16_t hz)       { _baseFreq = hz; }
  void setFreqStep(uint16_t hz)       { _freqStep = hz; }
  void setStartFreq(uint16_t hz)      { _startFreq = hz; }
  void setEndFreq(uint16_t hz)        { _endFreq = hz; }

private:
  int _pin;
  uint16_t _symbolMs  = UC_SYMBOL_MS;
  uint16_t _baseFreq  = UC_BASE_FREQ;
  uint16_t _freqStep  = UC_FREQ_STEP;
  uint16_t _startFreq = UC_START_FREQ;
  uint16_t _endFreq   = UC_END_FREQ;

  inline uint16_t symbolFreq(uint8_t s) const {
    return _baseFreq + (uint16_t)s * _freqStep;
  }

  void playSymbol(uint8_t s) {
    playTone(symbolFreq(s), _symbolMs);
  }

  void playTone(uint16_t freq, uint16_t durationMs) {
#if defined(ESP32) && defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteTone(_pin, freq);
    delay(durationMs);
    ledcWriteTone(_pin, 0);
#else
    tone(_pin, freq);
    delay(durationMs);
    noTone(_pin);
#endif
  }
};

// ============================================================
// Receiver (ESP32 only)
// ============================================================
#ifdef ESP32

#include <arduinoFFT.h>
#include <driver/i2s.h>

class UltrasonicRx {
public:
  // Callback signature: data buffer, length, CRC valid (XOR byte for v2 frames)
  typedef void (*MessageCallback)(const uint8_t* data, size_t len, bool crcOk);

  UltrasonicRx();
  ~UltrasonicRx();

  // Initialize I2S microphone. Typical INMP441 wiring:
  //   WS  -> GPIO 25  (LRCL)
  //   SCK -> GPIO 32  (BCLK)
  //   SD  -> GPIO 33  (DOUT)
  //   L/R -> GND      (selects LEFT channel)
  bool begin(int wsPin, int sckPin, int sdPin, i2s_port_t port = I2S_NUM_0);

  void end();

  // Call frequently in loop()
  void update();

  void onMessage(MessageCallback cb) { _callback = cb; }

  // Tuning
  void setSymbolDuration(uint16_t ms) { _symbolMs = ms; }
  void setBaseFreq(uint16_t hz)       { _baseFreq = hz; }
  void setFreqStep(uint16_t hz)       { _freqStep = hz; }
  void setStartFreq(uint16_t hz)      { _startFreq = hz; }
  void setEndFreq(uint16_t hz)        { _endFreq = hz; }
  void setLegacyEndFreq(uint16_t hz)  { _legacyEndFreq = hz; }

  // Peak must be at least this multiple of the mean magnitude in the
  // symbol band to count as a detection. Default 5.0. Increase if you
  // get false detections, decrease if signal is missed.
  void setPeakRatio(float r) { _peakRatio = r; }

private:
  static constexpr uint16_t FFT_SIZE      = 2048;
  static constexpr uint32_t SAMPLE_RATE   = 48000;
  static constexpr uint8_t  TICK_MS       = 15;
  static constexpr uint16_t MAX_SYMBOLS   = 512;

  // I2S
  i2s_port_t _i2sPort   = I2S_NUM_0;
  bool       _i2sStarted = false;

  // FFT
  ArduinoFFT<float>* _fft = nullptr;
  float   _vReal[FFT_SIZE];
  float   _vImag[FFT_SIZE];
  int32_t _circBuf[FFT_SIZE];
  uint16_t _circHead = 0;
  uint32_t _lastTickMs = 0;

  // State machine
  enum State { IDLE, IN_START, RECEIVING };
  State    _state         = IDLE;
  uint32_t _startBeginMs  = 0;
  uint8_t  _startConfirms = 0;
  float    _dataStartMs   = 0;  // float for sub-ms FFT-lag correction
  uint16_t _slotIndex     = 0;
  uint16_t _tally[19]     = {0};  // 0-15 data, 16=START, 17=END, 18=v2 END
  uint8_t  _symbols[MAX_SYMBOLS];
  uint16_t _symbolCount   = 0;
  uint8_t  _emptySlots    = 0;

  // Params
  uint16_t _symbolMs  = UC_SYMBOL_MS;
  uint16_t _baseFreq  = UC_BASE_FREQ;
  uint16_t _freqStep  = UC_FREQ_STEP;
  uint16_t _startFreq = UC_START_FREQ;
  uint16_t _endFreq   = UC_END_FREQ;
  uint16_t _legacyEndFreq = UC_LEGACY_END_FREQ;
  float    _peakRatio = 5.0f;

  MessageCallback _callback = nullptr;

  // Internals
  void drainI2S();
  void runTick(uint32_t nowMs);
  int  findPeak(float& outFreqHz);
  int  classify(float freqHz);
  void tallyFor(uint32_t nowMs, int sym);
  void commitSlot();
  void resetState();
  void emitMessage(uint8_t version);
};

#endif  // ESP32
