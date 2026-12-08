/*
 * BM53A367A UART-only test.
 * Serial: D0/RX, D1/TX, 115200 baud, 8N1.
 * Disconnect motor/servo power before uploading: no vehicle or E-stop logic.
 * Jetson physical pin 8/TX -> BMduino D0/RX.
 * Jetson physical pin 10/RX <- BMduino D1/TX.
 * Connect GND and use compatible 3.3V signal levels.
 * Disconnect USB-ICE when testing with Jetson on the same Serial interface.
 */

unsigned long lastHeartbeat = 0;
unsigned long receivedBytes = 0;

void setup() {
  Serial.begin(115200);
  Serial.println("UART_TEST READY: Serial D0/RX D1/TX, 115200 8N1");
}

void loop() {
  // Bound each batch so continuous input cannot starve the heartbeat.
  for (int count = 0; count < 32 && Serial.available() > 0; count++) {
    int value = Serial.read();
    if (value < 0) break;
    receivedBytes++;
    Serial.print("RX byte=0x");
    if (value < 16) Serial.print('0');
    Serial.print(value, HEX);
    if (value >= 32 && value <= 126) {
      Serial.print(" char='");
      Serial.write((uint8_t)value);
      Serial.print('\'');
    }
    Serial.print(" total=");
    Serial.println(receivedBytes);
    if (value == '?') Serial.println("PONG: query received by BMduino");
  }

  unsigned long now = millis();
  if (now - lastHeartbeat >= 2000UL) {
    lastHeartbeat = now;
    Serial.print("UART_TEST ALIVE rx_total=");
    Serial.println(receivedBytes);
  }
}
