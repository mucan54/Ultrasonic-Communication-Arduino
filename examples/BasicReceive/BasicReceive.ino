/**
 * BasicReceive — receive ultrasonic data and print to Serial.
 *
 * Required hardware: ESP32 + I2S MEMS microphone (e.g. INMP441).
 *
 * Default wiring (INMP441 → ESP32):
 *   VDD -> 3V3
 *   GND -> GND
 *   L/R -> GND      (selects LEFT channel)
 *   WS  -> GPIO 25  (LRCL)
 *   SCK -> GPIO 32  (BCLK)
 *   SD  -> GPIO 33  (DOUT)
 *
 * Compatible with both the Arduino BasicSend example and the browser JS sender.
 */

#include <UltrasonicComm.h>

constexpr int PIN_WS  = 25;
constexpr int PIN_SCK = 32;
constexpr int PIN_SD  = 33;

UltrasonicRx rx;

void onMessage(const uint8_t* data, size_t len, bool crcOk) {
  Serial.print(crcOk ? "[OK]  " : "[BAD] ");
  Serial.print('"');
  for (size_t i = 0; i < len; i++) {
    Serial.write(data[i]);
  }
  Serial.print('"');
  Serial.print("  (");
  Serial.print(len);
  Serial.println(" bytes)");
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("UltrasonicComm — BasicReceive");

  if (!rx.begin(PIN_WS, PIN_SCK, PIN_SD)) {
    Serial.println("ERROR: I2S init failed. Check wiring.");
    while (true) delay(1000);
  }
  rx.onMessage(onMessage);

  // Optional tuning if you get false detections / missed messages:
  // rx.setPeakRatio(8.0f);        // require stronger peak (default 5.0)
  // rx.setSymbolDuration(200);    // slower but more robust (must match TX)

  Serial.println("Listening...");
}

void loop() {
  rx.update();
}
