// BM53A367A diagnostic: built-in LED + periodic D1/TX output.
// Adapter RXD -> D1, GND -> GND. Adapter TXD and VCC disconnected.
#include <Arduino.h>

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
}

void loop() {
  digitalWrite(LED_BUILTIN, HIGH);
  delay(500);
  digitalWrite(LED_BUILTIN, LOW);
  delay(500);
  Serial.println("BMduino DIAG D1 alive");
}
