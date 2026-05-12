/**
 * UltrasonicComm — data over ultrasonic sound for ESP32 / Arduino
 *
 * Wire-compatible with the companion browser JS library (FSK 18-20 kHz).
 *
 * TX: ESP32 (LEDC), AVR Arduino (tone()), and most cores with tone() support.
 * RX: ESP32 only. Requires arduinoFFT >= 2.0.0 and an I2S MEMS mic (INMP441).
 *
 * Protocol:
 *   - 16 data tones, 18.4–19.9 kHz, 100 Hz spacing (4 bits/symbol)
 *   - START marker 18.0 kHz, END marker 18.2 kHz
 *   - Symbol duration 150 ms, markers 300 ms
 *   - 8-bit XOR CRC suffix
 */

#pragma once

#include <Arduino.h>
#include <string.h>

// ===== Default protocol parameters =====
#define UC_SYMBOL_MS     150
#define UC_BASE_FREQ     18400
#define UC_FREQ_STEP     100
#define UC_START_FREQ    18000
#define UC_END_FREQ      18200
#define UC_NUM_SYMBOLS   16
#define UC_MARKER_SCALE  2

// ============================================================
// Transmitter
// Works on ESP32 (LEDC) and AVR (tone()).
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

    // Data nibbles + running CRC
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
      playSymbol((data[i] >> 4) & 0x0F);
      playSymbol(data[i] & 0x0F);
      crc ^= data[i];
    }

    // CRC nibbles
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
  // Callback signature: data buffer, length, CRC valid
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
  uint16_t _tally[18]     = {0};  // 0-15 data, 16=START, 17=END
  uint8_t  _symbols[MAX_SYMBOLS];
  uint16_t _symbolCount   = 0;
  uint8_t  _emptySlots    = 0;

  // Params
  uint16_t _symbolMs  = UC_SYMBOL_MS;
  uint16_t _baseFreq  = UC_BASE_FREQ;
  uint16_t _freqStep  = UC_FREQ_STEP;
  uint16_t _startFreq = UC_START_FREQ;
  uint16_t _endFreq   = UC_END_FREQ;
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
  void emitMessage();
};

#endif  // ESP32
