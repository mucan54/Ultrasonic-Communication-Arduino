#include "UltrasonicComm.h"

#ifdef ESP32

UltrasonicRx::UltrasonicRx() {
  _fft = new ArduinoFFT<float>(_vReal, _vImag, FFT_SIZE, (float)SAMPLE_RATE);
  memset(_circBuf, 0, sizeof(_circBuf));
}

UltrasonicRx::~UltrasonicRx() {
  end();
  delete _fft;
}

bool UltrasonicRx::begin(int wsPin, int sckPin, int sdPin, i2s_port_t port) {
  _i2sPort = port;

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = 512;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = false;
  cfg.fixed_mclk = 0;

  i2s_pin_config_t pins = {};
  pins.bck_io_num = sckPin;
  pins.ws_io_num  = wsPin;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = sdPin;

  if (i2s_driver_install(_i2sPort, &cfg, 0, NULL) != ESP_OK) return false;
  if (i2s_set_pin(_i2sPort, &pins) != ESP_OK) {
    i2s_driver_uninstall(_i2sPort);
    return false;
  }
  if (i2s_start(_i2sPort) != ESP_OK) {
    i2s_driver_uninstall(_i2sPort);
    return false;
  }

  _i2sStarted = true;
  resetState();
  return true;
}

void UltrasonicRx::end() {
  if (_i2sStarted) {
    i2s_driver_uninstall(_i2sPort);
    _i2sStarted = false;
  }
}

void UltrasonicRx::update() {
  if (!_i2sStarted) return;
  drainI2S();

  uint32_t nowMs = millis();
  if (nowMs - _lastTickMs < TICK_MS) return;
  _lastTickMs = nowMs;

  // Linearize circular buffer (oldest first) into FFT input.
  // INMP441 outputs 24-bit MSB-aligned in a 32-bit slot.
  for (uint16_t i = 0; i < FFT_SIZE; i++) {
    uint16_t idx = (_circHead + i) % FFT_SIZE;
    _vReal[i] = (float)(_circBuf[idx] >> 14);  // scale to manageable range
    _vImag[i] = 0.0f;
  }

  _fft->dcRemoval();
  _fft->windowing(FFTWindow::Hamming, FFTDirection::Forward);
  _fft->compute(FFTDirection::Forward);
  _fft->complexToMagnitude();

  runTick(nowMs);
}

void UltrasonicRx::drainI2S() {
  static int32_t tmp[128];
  size_t bytesRead = 0;

  // Non-blocking read loop until DMA buffer is empty.
  while (true) {
    esp_err_t err = i2s_read(_i2sPort, tmp, sizeof(tmp), &bytesRead, 0);
    if (err != ESP_OK || bytesRead == 0) break;

    int samples = bytesRead / sizeof(int32_t);
    for (int i = 0; i < samples; i++) {
      _circBuf[_circHead] = tmp[i];
      _circHead = (_circHead + 1) % FFT_SIZE;
    }
    if ((size_t)samples < sizeof(tmp) / sizeof(int32_t)) break;
  }
}

int UltrasonicRx::findPeak(float& outFreqHz) {
  const float binWidth = (float)SAMPLE_RATE / FFT_SIZE;
  const float minF = (float)min(_startFreq, min(_endFreq, _legacyEndFreq)) - (float)_freqStep;
  const float maxF = (float)_baseFreq + 16.0f * _freqStep + _freqStep;
  int minB = max(1, (int)(minF / binWidth));
  int maxB = min((int)(FFT_SIZE / 2 - 2), (int)(maxF / binWidth + 1));
  if (maxB <= minB) return -1;

  // Compute mean magnitude across band for relative threshold
  float sum = 0;
  for (int i = minB; i <= maxB; i++) sum += _vReal[i];
  float mean = sum / (float)(maxB - minB + 1);
  float threshold = mean * _peakRatio;

  // Find peak above threshold
  int pBin = -1;
  float pVal = threshold;
  for (int i = minB; i <= maxB; i++) {
    if (_vReal[i] > pVal) {
      pVal = _vReal[i];
      pBin = i;
    }
  }
  if (pBin < 0) return -1;

  // Parabolic interpolation for sub-bin frequency
  float a = _vReal[pBin - 1];
  float b = _vReal[pBin];
  float c = _vReal[pBin + 1];
  float off = 0;
  float denom = a - 2 * b + c;
  if (denom != 0) off = 0.5f * (a - c) / denom;
  if (off < -0.5f) off = -0.5f;
  if (off >  0.5f) off =  0.5f;

  outFreqHz = ((float)pBin + off) * binWidth;
  return pBin;
}

int UltrasonicRx::classify(float freqHz) {
  const float half = (float)_freqStep / 2.0f;
  if (fabsf(freqHz - (float)_startFreq) < half) return 16; // START
  if (fabsf(freqHz - (float)_endFreq)   < half) return 17; // END
  if (fabsf(freqHz - (float)_legacyEndFreq) < half) return 18; // v2 END

  int idx = (int)roundf((freqHz - (float)_baseFreq) / (float)_freqStep);
  if (idx >= 0 && idx < 16) {
    float expected = (float)_baseFreq + (float)idx * _freqStep;
    if (fabsf(freqHz - expected) < half) return idx;
  }
  return -1;
}

void UltrasonicRx::runTick(uint32_t nowMs) {
  float freqHz = 0;
  int peakBin = findPeak(freqHz);
  int sym = (peakBin >= 0) ? classify(freqHz) : -1;

  switch (_state) {
    case IDLE:
      if (sym == 16) {  // START
        if (_startConfirms == 0) _startBeginMs = nowMs;
        _startConfirms++;
        if (_startConfirms >= 3) {
          _state = IN_START;
        }
      } else {
        _startConfirms = 0;
      }
      break;

    case IN_START:
      if (sym >= 0 && sym != 16) {
        // Falling edge of START → first data sample detected.
        // Correct for FFT detection lag (window is FFT_SIZE / SAMPLE_RATE seconds).
        const float fftWindowMs = 1000.0f * FFT_SIZE / SAMPLE_RATE;
        _dataStartMs = (float)nowMs - fftWindowMs / 2.0f;
        _state = RECEIVING;
        _slotIndex = 0;
        memset(_tally, 0, sizeof(_tally));
        _symbolCount = 0;
        _emptySlots = 0;
        tallyFor(nowMs, sym);
      } else if (sym < 0) {
        if (nowMs - _startBeginMs > (uint32_t)(_symbolMs * UC_MARKER_SCALE + 200)) {
          resetState();
        }
      }
      break;

    case RECEIVING:
      tallyFor(nowMs, sym);
      break;
  }
}

void UltrasonicRx::tallyFor(uint32_t nowMs, int sym) {
  float elapsed = (float)nowMs - _dataStartMs;
  if (elapsed < 0) return;

  uint16_t slot = (uint16_t)(elapsed / (float)_symbolMs);
  float slotElapsed = elapsed - (float)slot * (float)_symbolMs;

  if (slot > _slotIndex) {
    commitSlot();
    _slotIndex = slot;
    memset(_tally, 0, sizeof(_tally));
  }

  // Only count votes from the CLEAN portion of the slot: after the FFT window
  // has flushed the previous symbol. This is the key ISI fix.
  const float fftWindowMs = 1000.0f * FFT_SIZE / SAMPLE_RATE;
  if (slotElapsed >= fftWindowMs && sym >= 0) {
    _tally[sym]++;
  }

  if (_symbolCount >= MAX_SYMBOLS) {
    resetState();
  }
}

void UltrasonicRx::commitSlot() {
  int best = -1;
  uint16_t bestN = 0;
  for (int i = 0; i < 19; i++) {
    if (_tally[i] > bestN) {
      bestN = _tally[i];
      best = i;
    }
  }

  if (bestN < 1) {
    _emptySlots++;
    if (_emptySlots >= 3) {
      resetState();
      return;
    }
    if (_symbolCount < MAX_SYMBOLS) {
      _symbols[_symbolCount++] = 0;  // placeholder, keeps nibble alignment
    }
    return;
  }
  _emptySlots = 0;

  if (best == 17 || best == 18) {  // END (v3) or v2 END
    emitMessage(best == 17 ? 3 : 2);
    resetState();
  } else if (best != 16) { // not START
    if (_symbolCount < MAX_SYMBOLS) {
      _symbols[_symbolCount++] = (uint8_t)best;
    }
  }
}

void UltrasonicRx::emitMessage(uint8_t version) {
  if (!_callback) return;
  // v3 ends with 4 CRC-16 nibbles, v2 with 2 XOR nibbles.
  const uint16_t checkLen = version == 3 ? 4 : 2;
  if (_symbolCount < checkLen || (_symbolCount % 2) != 0) return;

  uint16_t dataLen = (_symbolCount - checkLen) / 2;
  uint8_t data[MAX_SYMBOLS / 2];

  for (uint16_t i = 0; i < dataLen; i++) {
    data[i] = (uint8_t)((_symbols[i * 2] << 4) | _symbols[i * 2 + 1]);
  }
  const uint8_t* check = &_symbols[_symbolCount - checkLen];

  bool ok;
  if (version == 3) {
    uint16_t recvCrc = (uint16_t)((check[0] << 12) | (check[1] << 8) | (check[2] << 4) | check[3]);
    ok = recvCrc == uc_crc16(data, dataLen);
  } else {
    uint8_t calc = 0;
    for (uint16_t i = 0; i < dataLen; i++) calc ^= data[i];
    ok = (uint8_t)((check[0] << 4) | check[1]) == calc;
  }

  _callback(data, dataLen, ok);
}

void UltrasonicRx::resetState() {
  _state = IDLE;
  _startConfirms = 0;
  _slotIndex = 0;
  memset(_tally, 0, sizeof(_tally));
  _symbolCount = 0;
  _emptySlots = 0;
}

#endif  // ESP32
