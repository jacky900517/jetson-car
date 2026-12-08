"""Fault-inject the real transmit-only sketch through a host Arduino shim.

This verifies bounded control flow and LED reports, not target compilation,
USART register behavior, baud accuracy, or the electrical D2 signal.
"""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parent
SKETCH = ROOT / "BMduino_S5_TX_Check" / "BMduino_S5_TX_Check.ino"

HEADER = r'''
#pragma once
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#define ARDUINO_BM53A367A 1
#define LED_BUILTIN 13
#define SERIAL5_RX_PIN 3
#define SERIAL5_PORT 5
#define OUTPUT 1
#define HIGH 1
#define LOW 0
#define DISABLE 0
#define GPIO_PR_DISABLE 0
#define USART_INT_RXDR 0x01
#define USART_INT_FE 0x20
#define USART_FLAG_TXC 0x100
#define RESET 0
#define SET 1
static unsigned long nowMs = 0;
static int led = LOW;
static std::vector<std::pair<unsigned long, int>> ledEdges;
static std::vector<int> configuredPins;
void pinMode(int pin, int mode) {
  if (mode != OUTPUT) throw std::runtime_error("Unexpected pin mode");
  configuredPins.push_back(pin);
}
void digitalWrite(int pin, int value) {
  if (pin != LED_BUILTIN) throw std::runtime_error("Unexpected GPIO output");
  if (value != led) ledEdges.push_back({nowMs, value});
  led = value;
}
unsigned long millis() { return nowMs; }
void delay(unsigned long ms) { nowMs += ms; }

struct MockSerial {
  bool rejectBegin = false, begun = false;
  bool drainEnabled = true, completionEnabled = true, rejectWrite = false;
  unsigned int capacity = 255, queued = 0;
  unsigned int begins = 0, writes = 0, spaceChecks = 0, lengthChecks = 0;
  unsigned long baud = 0;
  std::string accepted, transmitted;
  void begin(unsigned long value) { ++begins; baud = value; begun = !rejectBegin; }
  explicit operator bool() const { return begun; }
  int availableForWrite() {
    if (!begun) throw std::runtime_error("Space checked on inactive UART");
    ++spaceChecks;
    return capacity - queued;
  }
  size_t write(uint8_t value) {
    if (!begun || queued >= capacity)
      throw std::runtime_error("Write would block or UART is inactive");
    ++writes;
    if (rejectWrite) return 0;
    accepted.push_back((char)value);
    ++queued;
    return 1;
  }
  int length() {
    if (!begun) throw std::runtime_error("Length checked on inactive UART");
    ++lengthChecks;
    return queued;
  }
  void advance() {
    if (drainEnabled && queued) {
      transmitted.push_back(accepted[transmitted.size()]);
      --queued;
    }
  }
};
static MockSerial Serial, Serial1, Serial2, Serial3, Serial4, Serial5,
                  Serial6, Serial7, Serial8;
static unsigned int rxInterruptDisables = 0, receiverDisables = 0, flagReads = 0;
static unsigned int pullDisables = 0;
void USART_IntConfig(int port, unsigned int mask, int enable) {
  if (port != SERIAL5_PORT || mask != (USART_INT_RXDR | USART_INT_FE) || enable != DISABLE)
    throw std::runtime_error("Unexpected interrupt configuration");
  ++rxInterruptDisables;
}
void USART_RxCmd(int port, int enable) {
  if (port != SERIAL5_PORT || enable != DISABLE)
    throw std::runtime_error("Unexpected receiver configuration");
  ++receiverDisables;
}
int digitalPinToPort(int pin) { return pin + 100; }
unsigned int digitalPinToBitMask(int pin) { return 1u << pin; }
void GPIO_PullResistorConfig(int port, unsigned int mask, int mode) {
  if (port != 103 || mask != (1u << 3) || mode != GPIO_PR_DISABLE)
    throw std::runtime_error("Unexpected pull configuration");
  ++pullDisables;
}
int USART_GetFlagStatus(int port, unsigned int flag) {
  if (!Serial5.begun || port != SERIAL5_PORT || flag != USART_FLAG_TXC)
    throw std::runtime_error("Unexpected hardware flag access");
  ++flagReads;
  return Serial5.completionEnabled && Serial5.queued == 0 ? SET : RESET;
}
'''

HARNESS = r'''
#include <iostream>
#include "Arduino.h"
#include "sketch.ino"

static void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}
static unsigned long probeStart;
static const std::string signature = "BM-S5-TX-CHECK-1\r\n";
static void runTo(unsigned long relativeMs) {
  const unsigned long end = probeStart + relativeMs;
  while (nowMs <= end) {
    const unsigned int writesBefore = Serial5.writes;
    loop();
    require(Serial5.writes - writesBefore <= 1, "More than one byte submitted per loop");
    Serial5.advance();
    ++nowMs;
  }
}
static unsigned int resultPulses(unsigned long cycleOffset) {
  unsigned int count = 0;
  const unsigned long from = probeStart + cycleOffset + 2000;
  const unsigned long to = probeStart + cycleOffset + 6000;
  for (const auto &edge : ledEdges)
    if (edge.first >= from && edge.first < to && edge.second == HIGH) ++count;
  return count;
}
static void checkOnlyS5() {
  require(Serial5.begins == 1 && Serial5.baud == 115200, "Wrong Serial5 setup");
  for (const auto *uart : {&Serial, &Serial1, &Serial2, &Serial3, &Serial4,
                           &Serial6, &Serial7, &Serial8})
    require(uart->begins == 0 && uart->writes == 0, "Another UART was activated");
  require(configuredPins.size() == 1 && configuredPins[0] == LED_BUILTIN,
          "Unexpected GPIO output configured");
}
int main(int argc, char **argv) {
  try {
    require(argc == 2, "Missing test case");
    const std::string scenario = argv[1];
    if (scenario == "begin_rejected") Serial5.rejectBegin = true;
    else if (scenario == "no_capacity") Serial5.capacity = 0;
    else if (scenario == "queued_stall") Serial5.drainEnabled = false;
    else if (scenario == "incomplete") Serial5.completionEnabled = false;
    else if (scenario == "rejected_writes") Serial5.rejectWrite = true;
    else if (scenario == "tiny_buffer") Serial5.capacity = 1;
    setup();
    probeStart = nowMs;
    checkOnlyS5();
    require(Serial5.writes == 0, "Setup transmitted before main loop");
    require(led == LOW, "LED should be off after setup");
    unsigned int visibleStartupPulses = 0;
    for (size_t i = 1; i < ledEdges.size(); ++i)
      if (ledEdges[i - 1].second == HIGH && ledEdges[i].second == LOW &&
          ledEdges[i].first > ledEdges[i - 1].first) ++visibleStartupPulses;
    require(visibleStartupPulses == 3, "Wrong startup blink pattern");

    if (scenario == "begin_rejected") {
      require(rxInterruptDisables == 0 && receiverDisables == 0 && pullDisables == 0,
              "Failed begin must not touch peripheral configuration");
    } else {
      require(rxInterruptDisables == 1 && receiverDisables == 1 && pullDisables == 1,
              "RX isolation was not configured exactly once");
    }

    runTo(5999);
    const unsigned int writesAfterFirst = Serial5.writes;
    if (scenario == "begin_rejected") {
      require(resultPulses(0) == 1, "Initialization rejection must blink once");
      require(Serial5.writes == 0 && Serial5.spaceChecks == 0 && flagReads == 0,
              "Inactive UART was accessed");
    } else if (scenario == "no_capacity" || scenario == "queued_stall" ||
               scenario == "rejected_writes") {
      require(resultPulses(0) == 2, "Pending data must blink twice");
      require(flagReads == 0, "Pending data must not be reported as hardware complete");
      if (scenario == "no_capacity") require(Serial5.writes == 0, "Guard failed at zero capacity");
      if (scenario == "queued_stall") {
        require(Serial5.accepted == signature && Serial5.transmitted.empty(),
                "Stalled transmitter should only buffer one signature");
      }
      if (scenario == "rejected_writes") {
        require(Serial5.accepted.empty() && Serial5.writes > 1,
                "Rejected writes must be retried, not treated as accepted");
      }
    } else if (scenario == "incomplete") {
      require(resultPulses(0) == 3, "Missing TXC must blink three times");
      require(Serial5.transmitted == signature && flagReads == 1,
              "Completion check happened at the wrong stage");
    } else {
      require(resultPulses(0) == 4, "Internal completion must blink four times");
      require(Serial5.transmitted == signature, "Signature corrupted or incomplete");
    }

    runTo(17999);
    const bool success = scenario == "healthy" || scenario == "tiny_buffer";
    if (success) {
      require(Serial5.transmitted == signature + signature + signature,
              "Successful probe did not repeat once per cycle");
      require(resultPulses(6000) == 4 && resultPulses(12000) == 4,
              "Success LED pattern not repeated");
    } else {
      require(Serial5.writes == writesAfterFirst, "Failed probe kept submitting bytes");
      require(resultPulses(6000) == resultPulses(0) &&
              resultPulses(12000) == resultPulses(0), "Failure report not latched");
    }
    checkOnlyS5();
    std::cout << "PASS " << scenario << "\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
}
'''


class Serial5TxCheckTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not shutil.which("g++"):
            raise unittest.SkipTest("g++ is required for host sketch tests")
        cls.directory = tempfile.TemporaryDirectory(prefix="bm-s5-tx-check-")
        directory = Path(cls.directory.name)
        (directory / "Arduino.h").write_text(HEADER)
        (directory / "sketch.ino").write_text(SKETCH.read_text())
        (directory / "main.cpp").write_text(HARNESS)
        cls.binary = directory / "tx-check-test"
        subprocess.run(
            ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", str(directory),
             str(directory / "main.cpp"), "-o", str(cls.binary)],
            check=True, capture_output=True, text=True, timeout=20,
        )

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def run_case(self, scenario):
        completed = subprocess.run(
            [str(self.binary), scenario], capture_output=True, text=True, timeout=3,
        )
        self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)

    def test_begin_rejection_reports_one_and_never_accesses_uart(self):
        self.run_case("begin_rejected")

    def test_zero_capacity_never_calls_blocking_write(self):
        self.run_case("no_capacity")

    def test_halted_transmitter_reports_two_without_retries_or_accumulation(self):
        self.run_case("queued_stall")

    def test_empty_queue_without_hardware_completion_reports_three(self):
        self.run_case("incomplete")

    def test_write_rejections_are_not_counted_as_accepted(self):
        self.run_case("rejected_writes")

    def test_success_reports_four_and_repeats_signature(self):
        self.run_case("healthy")

    def test_one_byte_buffer_preserves_message_and_bounded_service(self):
        self.run_case("tiny_buffer")


if __name__ == "__main__":
    unittest.main()
