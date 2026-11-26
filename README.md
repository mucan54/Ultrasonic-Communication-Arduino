# UltrasonicComm

Data transmission over inaudible (18–20 kHz) ultrasonic sound for ESP32
boards. Speaks protocol v3, like the browser demo
(https://p.projesayfam.com/ultrasonic-transfer.html) and the Send By Sound app
(https://sbs.kaffesoftware.com), so an ESP32 can talk to a browser tab and vice
versa.

## Protocol v3

16-FSK (16 tones, 4 bits per symbol) with start/end markers and a CRC-16:

| Element              | Frequency / Duration                |
|----------------------|-------------------------------------|
| START marker         | 18 000 Hz · 300 ms                  |
| Data symbols (16)    | 18 400 – 19 900 Hz · 150 ms each    |
| CRC-16/CCITT-FALSE   | 4 nibbles, high first (600 ms)      |
| END marker           | 18 300 Hz · 300 ms                  |

Frame layout: `[START] [hi-nibble lo-nibble ...] [crc15..12 crc11..8 crc7..4 crc3..0] [END]`

Approx. throughput: ~27 bps. Slow but robust under typical room noise.

### Upgrading from 1.x (protocol v2)

v2 frames carried an XOR byte (2 nibbles) and ended on 18 200 Hz. The XOR byte
misses errors that repeat: in a reverberant room every `a` can be read as `f`
and the frame still checks out. 2.0 sends v3 only. Its receiver still accepts
v2 frames, and v2 receivers ignore v3 frames, because they do not know the new
END tone. The callback's `crcOk` is the CRC-16 for v3 frames and the XOR byte
for v2 frames.

## Hardware

### Transmitter

| Pin role | ESP32          |
|----------|----------------|
| Output   | Any PWM GPIO   |

AVR boards (Uno/Nano) compile, but cannot transmit this protocol: `tone()` on a
16 MHz AVR rounds 18–20 kHz to about five frequencies (18 000 Hz comes out as
18 182 Hz, 18 400 and 18 500 Hz both as 18 519 Hz), far coarser than the 100 Hz
tone grid.

Drive a small piezo or speaker. A series resistor (100–470 Ω) is fine for
small piezos. For louder/larger speakers use a transistor or audio amplifier
stage. Most piezo buzzers reproduce 18–20 kHz cleanly.

### Receiver (ESP32 only)

Requires an I2S MEMS microphone. Tested with **INMP441**.

| INMP441 | ESP32       |
|---------|-------------|
| VDD     | 3.3 V       |
| GND     | GND         |
| L/R     | GND (LEFT)  |
| WS      | GPIO 25     |
| SCK     | GPIO 32     |
| SD      | GPIO 33     |

(Pins are configurable in `rx.begin(ws, sck, sd)`.)

Analog electret mics through ADC are not recommended — INMP441's flat
response up to ~20 kHz and clean digital output give vastly better results.

## Installation

1. Copy this folder to your Arduino `libraries/` directory, **or** Sketch
   → Include Library → Add .ZIP Library if you have it zipped.
2. Install the dependency **arduinoFFT** (>= 2.0.0) via the Library Manager.
3. For ESP32 boards: install the ESP32 Arduino core (espressif/arduino-esp32).
   Tested with cores 2.0.x and 3.0.x.

## Usage

### Sending

```cpp
#include <UltrasonicComm.h>

UltrasonicTx tx(25);  // output pin

void setup() {
  tx.begin();
}

void loop() {
  tx.send("Hello!");
  delay(2000);
}
```

### Receiving

```cpp
#include <UltrasonicComm.h>

UltrasonicRx rx;

void onMessage(const uint8_t* data, size_t len, bool crcOk) {
  Serial.print(crcOk ? "OK: " : "CORRUPT: ");
  for (size_t i = 0; i < len; i++) Serial.write(data[i]);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  rx.begin(25, 32, 33);  // WS, SCK, SD
  rx.onMessage(onMessage);
}

void loop() {
  rx.update();   // must be called frequently
}
```

## Tuning

Both TX and RX must agree on the protocol parameters. Defaults match the JS
library exactly so cross-talk works out of the box.

```cpp
// Slower but more robust under noise / longer distance
tx.setSymbolDuration(200);
rx.setSymbolDuration(200);

// Move band lower if your speakers can't do 18 kHz cleanly
// (the browser apps use the default band only)
tx.setBaseFreq(16400);  tx.setStartFreq(16000);  tx.setEndFreq(16300);
rx.setBaseFreq(16400);  rx.setStartFreq(16000);  rx.setEndFreq(16300);
rx.setLegacyEndFreq(16200);

// Stricter detection (less false-positives, may miss weak signals)
rx.setPeakRatio(8.0f);  // default 5.0
```

## Browser interop

The browser demo (https://p.projesayfam.com/ultrasonic-transfer.html) and the
Send By Sound app (https://sbs.kaffesoftware.com) speak the same protocol v3.
You can:

- Send from browser → ESP32 receives and prints to Serial.
- Send from ESP32 → browser tab decodes and displays.

Make sure both sides use the same `symbolDuration` and frequency set.

## Performance notes

- FFT size 2048 @ 48 kHz sample rate → 42.7 ms window, ~23 Hz bin width.
- arduinoFFT 2.x on ESP32 (240 MHz with FPU): one FFT ≈ 4–6 ms.
- Tick rate 15 ms (loop must call `update()` at least that often).
- RAM use: ~24 KB for FFT + sample buffers.

## Troubleshooting

| Symptom                            | Likely cause / fix                                                  |
|------------------------------------|---------------------------------------------------------------------|
| Nothing received                   | Check INMP441 wiring (especially L/R = GND), and TX speaker         |
| All messages [BAD] CRC             | Increase `setSymbolDuration(200)` on both ends, or lower base freq  |
| Random spurious receptions         | Increase `setPeakRatio(8.0f)` to reject background noise            |
| ESP32 reboots / crashes            | RAM pressure — reduce FFT_SIZE in source if you have a small variant |
| Works on bench, fails at distance  | Speaker too quiet at ultrasonic — try a tweeter or piezo tweeter    |

## License

MIT
