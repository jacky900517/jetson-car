/* BM53A367A: Orin physical Pin 8/TX -> D3/RX; Pin 10/RX <- D2/TX; Pin 6 -> GND.
 * 115200 baud, 8N1. Both boards powered separately; do not connect VCC.
 * Serial5 uses USART0 on PB0/D2 (TX), PB1/D3 (RX), away from D0/D1 e-Link nets.
 * D2/D3 must be free of other modules. Do not initialize Serial or Serial8.
 * RX internal pull is disabled after begin(); keep a powered TX connected for testing.
 * Compatible with uart_test.py test --size 1..256 (default: 64).
 * No external libraries. LF or CRLF terminates each input line.
 * v1.3-S5: LED startup stages before UART output; bounded queued transmission.
 */
#include <Arduino.h>
#include <string.h>

#if !defined(ARDUINO_BM53A367A)
#error "Select BM53A367A (HT32F52367) for this sketch."
#endif

#define TEST_UART Serial5
static const unsigned long BAUD = 115200;
static const char FIRMWARE_ID[] = "BM-UART-DIAG-1.3-S5";

// Do not let a full core TX buffer block loop() and hide the running LED.
// This queue is independent of the HT32 core's 255-byte usable TX ring.
class BufferedUartOutput : public Print {
 public:
  BufferedUartOutput() : head(0), tail(0), rejectedWrites(0) {}
  using Print::write;
  size_t write(uint8_t value) override {
    const uint16_t next = (head + 1) & 1023;
    if (next == tail) {
      ++rejectedWrites;
      return 0;
    }
    bytes[head] = value;
    head = next;
    return 1;
  }
  void service() {
    unsigned int budget = 16;
    while (budget-- && tail != head && TEST_UART.availableForWrite() > 0) {
      if (TEST_UART.write(bytes[tail]) != 1) break;
      tail = (tail + 1) & 1023;
    }
  }
  unsigned long overflowEvents() const { return rejectedWrites; }

 private:
  uint8_t bytes[1024];
  uint16_t head;
  uint16_t tail;
  unsigned long rejectedWrites;
};

static BufferedUartOutput TEST_OUTPUT;
static char lineBuffer[768];
static size_t used = 0;
static bool dropping = false;
static bool heartbeat = true;
static unsigned long bootTime = 0;
static unsigned long lastBeat = 0;
static unsigned long lastByte = 0;
static unsigned long receivedLines = 0;
static unsigned long receivedBytes = 0;
static unsigned long pingReplies = 0;
static unsigned long testReplies = 0;
static unsigned char lastRx = 0;
static bool haveRx = false;

// Running indication never delays the receive/transmit service loop.
static void updateLed() {
  const unsigned long elapsed = (unsigned long)(millis() - bootTime);
  const bool on = (elapsed % 1000 < 500);
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
}

static void reportStatus() {
  TEST_OUTPUT.print(FIRMWARE_ID);
  TEST_OUTPUT.print(" Serial5 D3/RX D2/TX rx_pull=none uptime_ms=");
  TEST_OUTPUT.print(millis());
  TEST_OUTPUT.print(" rx_bytes=");
  TEST_OUTPUT.print(receivedBytes);
  TEST_OUTPUT.print(" lines=");
  TEST_OUTPUT.print(receivedLines);
  TEST_OUTPUT.print(" pong=");
  TEST_OUTPUT.print(pingReplies);
  TEST_OUTPUT.print(" auto=");
  TEST_OUTPUT.print(testReplies);
  TEST_OUTPUT.print(" last_rx=");
  if (haveRx) {
    const char hex[] = "0123456789ABCDEF";
    const char value[] = {hex[lastRx >> 4], hex[lastRx & 15], '\0'};
    TEST_OUTPUT.print(value);
  } else TEST_OUTPUT.print("--");
  TEST_OUTPUT.print(" tx_overflows=");
  TEST_OUTPUT.println(TEST_OUTPUT.overflowEvents());
}

static bool take(const char *&p, const char *literal) {
  const size_t length = strlen(literal);
  if (strncmp(p, literal, length) != 0) return false;
  p += length;
  return true;
}

static bool hexDigit(char c) {
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
}

// Parse the exact compact frame emitted by uart_test.py, not arbitrary JSON.
// Only change ping to pong; preserve session, sequence and payload byte-for-byte.
static bool replyToTest(char *line) {
  const char *p = line;
  if (!take(p, "{\"protocol\":\"uart-test-v1\",\"type\":\"")) return false;
  const size_t typeOffset = p - line;
  if (!take(p, "ping\",\"session\":\"")) return false;
  for (unsigned int i = 0; i < 32; ++i) {
    if (!hexDigit(*p)) return false;
    ++p;
  }
  if (!take(p, "\",\"seq\":")) return false;
  if (*p < '1' || *p > '9') return false;
  while (*p >= '0' && *p <= '9') ++p;
  if (!take(p, ",\"payload\":\"")) return false;
  unsigned int digits = 0;
  while (hexDigit(*p)) { ++digits; ++p; }
  if (digits < 2 || digits > 512 || (digits % 2) != 0) return false;
  if (!take(p, "\"}") || *p != '\0') return false;
  heartbeat = false;
  ++testReplies;
  line[typeOffset + 1] = 'o';
  TEST_OUTPUT.println(line);
  return true;
}

static void handleLine() {
  lineBuffer[used] = '\0';
  if (used == 0) return;
  ++receivedLines;
  if (replyToTest(lineBuffer)) return;
  if (lineBuffer[0] == '{') {
    TEST_OUTPUT.println("ERROR invalid test frame; use uart_test.py --size 1..256");
  } else if (strcmp(lineBuffer, "/start") == 0) {
    heartbeat = true;
    lastBeat = millis();
    TEST_OUTPUT.println("OK heartbeat ON (every 2 seconds)");
  } else if (strcmp(lineBuffer, "/stop") == 0) {
    heartbeat = false;
    TEST_OUTPUT.println("OK heartbeat OFF");
  } else if (strcmp(lineBuffer, "/ping") == 0) {
    ++pingReplies;
    TEST_OUTPUT.println("PONG BM53A367A");
  } else if (strcmp(lineBuffer, "/status") == 0) {
    reportStatus();
  } else {
    TEST_OUTPUT.print("BMduino RX: ");
    TEST_OUTPUT.println(lineBuffer);
  }
}

// These brief blocking flashes deliberately occur before UART traffic starts.
// Three flashes prove setup() was entered; two more prove UART initialization returned.
static void bootFlash(unsigned int count) {
  for (unsigned int i = 0; i < count; ++i) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
    delay(150);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  bootFlash(3);
  delay(500);
  digitalWrite(LED_BUILTIN, HIGH);  // Remains on if UART initialization does not return.
  TEST_UART.begin(BAUD);
  // HT32 begin() enables an RX pull-up. Disable only that pull resistor;
  // preserve the UART alternate function and input receiver configuration.
  GPIO_PullResistorConfig(digitalPinToPort(SERIAL5_RX_PIN),
                          digitalPinToBitMask(SERIAL5_RX_PIN), GPIO_PR_DISABLE);
  digitalWrite(LED_BUILTIN, LOW);
  bootFlash(2);
  delay(500);
  bootTime = millis();
  lastBeat = bootTime;
  TEST_OUTPUT.print("BM53A367A READY | ");
  TEST_OUTPUT.print(FIRMWARE_ID);
  TEST_OUTPUT.println(" | Serial5 D3/RX D2/TX | 115200 8N1");
  TEST_OUTPUT.println("Commands: /ping /status /start /stop; text is echoed");
  reportStatus();
}

void loop() {
  updateLed();
  // Discard abandoned partial frames, allowing the next complete line to recover.
  if ((used || dropping) && (unsigned long)(millis() - lastByte) >= 2000) {
    used = 0;
    dropping = false;
    TEST_OUTPUT.println("ERROR incomplete line timeout");
  }
  // Bound each batch so a continuous input stream cannot starve the LED.
  unsigned int budget = 128;
  while (budget-- > 0 && TEST_UART.available() > 0) {
    const int value = TEST_UART.read();
    if (value < 0) break;
    const char c = (char)value;
    ++receivedBytes;
    lastRx = (unsigned char)value;
    haveRx = true;
    lastByte = millis();
    if (c == '\n') {
      if (dropping) TEST_OUTPUT.println("ERROR invalid or oversized line");
      else {
        if (used && lineBuffer[used - 1] == '\r') --used;
        handleLine();
      }
      used = 0;
      dropping = false;
    } else if (!dropping) {
      if (c == '\0' || used >= sizeof(lineBuffer) - 1) {
        dropping = true;
        used = 0;
      } else lineBuffer[used++] = c;
    }
  }
  if (heartbeat && used == 0 && !dropping && TEST_UART.available() == 0 &&
      (!haveRx || (unsigned long)(millis() - lastByte) >= 20) &&
      (unsigned long)(millis() - lastBeat) >= 2000) {
    lastBeat = millis();
    reportStatus();
  }
  TEST_OUTPUT.service();
}
