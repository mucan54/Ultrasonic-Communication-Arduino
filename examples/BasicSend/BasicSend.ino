/**
 * BasicSend — transmit a text message over ultrasonic sound.
 *
 * Wiring:
 *   - ESP32: connect a piezo buzzer or small speaker between OUTPUT_PIN and GND.
 *     A small driver (transistor + resistor) helps if your speaker draws current.
 *   - AVR (Uno/Nano): same, between OUTPUT_PIN and GND.
 *
 * The receiver can be either:
 *   - another ESP32 running BasicReceive.ino
 *   - the browser JS demo (ultrasonic-transfer-v2.html) — it's wire-compatible.
 */

#include <UltrasonicComm.h>

constexpr int OUTPUT_PIN = 25;  // any PWM-capable pin on ESP32; e.g. 9 on Uno

UltrasonicTx tx(OUTPUT_PIN);

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("UltrasonicComm — BasicSend");
  tx.begin();
}

void loop() {
  Serial.println("Sending: Hello ultrasonic!");
  tx.send("Hello ultrasonic!");
  delay(3000);

  Serial.println("Sending: Yasir Baba Nasilsin");
  tx.send("Yasir Baba Nasilsin");
  delay(3000);
}
