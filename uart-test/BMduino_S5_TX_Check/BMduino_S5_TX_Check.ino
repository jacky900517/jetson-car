/* BM53A367A / HT32 1.3.0: isolate Serial5 transmission on D2 (PB0).
 * Connect D2 -> USB-UART RXD and GND -> GND. Adapter TXD/VCC unconnected.
 * Mac: 115200 baud, 8N1. Open receiver, then reset BMduino.
 * Leaves D3 as an input; Orin TX may remain connected, but is not read here.
 * Does not initialize Serial, other UARTs, motors, or other modules.
 */
#include <Arduino.h>

#if !defined(ARDUINO_BM53A367A)
#error "Select BM53A367A (HT32F52367) for this sketch."
#endif

static const char MESSAGE[] = "BM-S5-TX-CHECK-1\r\n";
static const unsigned long CYCLE_MS = 6000;
static const unsigned long CHECK_MS = 2000;
static unsigned long cycleStart = 0;
static size_t submitted = 0;
static bool initialized = false;
static bool finished = false;
static unsigned int result = 0;

// Result, repeated as a group on D13:
// 1 = begin rejected; 2 = bytes still pending; 3 = TXC not set;
// 4 = bytes accepted, core queue empty and peripheral TX complete.
// Result 4 is NOT proof that Mac received data or that D2 is wired correctly.
static void showResult(unsigned long elapsed) {
  const unsigned long phase = elapsed - CHECK_MS;
  const unsigned int pulse = phase / 400;
  const bool on = pulse < result && phase % 400 < 180;
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  for (unsigned int i = 0; i < 3; ++i) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(120);
    digitalWrite(LED_BUILTIN, LOW);
    delay(120);
  }
  delay(500);
  digitalWrite(LED_BUILTIN, HIGH);  // Steady ON if begin() never returns.
  Serial5.begin(115200);
  initialized = (bool)Serial5;
  // RX is not used in this transmit-only probe. Disable its IRQ sources so
  // incoming traffic/noise cannot dominate the test; TX interrupts stay enabled.
  if (initialized) {
    USART_IntConfig(SERIAL5_PORT, USART_INT_RXDR | USART_INT_FE, DISABLE);
    USART_RxCmd(SERIAL5_PORT, DISABLE);
    GPIO_PullResistorConfig(digitalPinToPort(SERIAL5_RX_PIN),
                            digitalPinToBitMask(SERIAL5_RX_PIN), GPIO_PR_DISABLE);
  }
  digitalWrite(LED_BUILTIN, LOW);
  cycleStart = millis();
}

void loop() {
  unsigned long elapsed = (unsigned long)(millis() - cycleStart);
  if (elapsed >= CYCLE_MS) {
    cycleStart = millis();
    elapsed = 0;
    // Repeat only after a successful peripheral-level transmission. Do not
    // accumulate more bytes on top of a failed/stalled attempt.
    if (result == 4) {
      submitted = 0;
      finished = false;
      result = 0;
    }
  }

  if (!finished && elapsed < CHECK_MS) {
    digitalWrite(LED_BUILTIN, LOW);
    if (initialized && submitted < sizeof(MESSAGE) - 1 &&
        Serial5.availableForWrite() > 0) {
      if (Serial5.write((uint8_t)MESSAGE[submitted]) == 1) ++submitted;
    }
    return;
  }

  if (!finished) {
    if (!initialized) result = 1;
    else if (submitted != sizeof(MESSAGE) - 1 || Serial5.length() != 0) result = 2;
    else if (USART_GetFlagStatus(SERIAL5_PORT, USART_FLAG_TXC) == RESET) result = 3;
    else result = 4;
    finished = true;
  }
  if (elapsed < CHECK_MS) digitalWrite(LED_BUILTIN, LOW);
  else showResult(elapsed);
}
