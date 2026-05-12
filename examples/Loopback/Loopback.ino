/**
 * Loopback — one ESP32 transmits and receives on itself.
 * Useful for bench testing without two boards.
 *
 * Hardware:
 *   - ESP32
 *   - Piezo/speaker on OUTPUT_PIN (e.g. GPIO 26)
 *   - INMP441 wired to PIN_WS / PIN_SCK / PIN_SD
 *
 * The speaker and mic should be a few cm apart, facing each other.
 */

#include <UltrasonicComm.h>

constexpr int OUTPUT_PIN = 26;
constexpr int PIN_WS  = 25;
constexpr int PIN_SCK = 32;
constexpr int PIN_SD  = 33;

UltrasonicTx tx(OUTPUT_PIN);
UltrasonicRx rx;

void onMessage(const uint8_t* data, size_t len, bool crcOk) {
  Serial.print(crcOk ? "RX [OK]  " : "RX [BAD] ");
  for (size_t i = 0; i < len; i++) Serial.write(data[i]);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(200);

  tx.begin();
  if (!rx.begin(PIN_WS, PIN_SCK, PIN_SD)) {
    Serial.println("I2S init failed");
    while (true) delay(1000);
  }
  rx.onMessage(onMessage);

  Serial.println("Loopback ready.");
}

uint32_t lastSendMs = 0;
int counter = 0;

void loop() {
  rx.update();

  if (millis() - lastSendMs > 5000) {
    lastSendMs = millis();
    char msg[40];
    snprintf(msg, sizeof(msg), "ping #%d", counter++);
    Serial.print("TX: ");
    Serial.println(msg);
    tx.send(msg);
  }
}
