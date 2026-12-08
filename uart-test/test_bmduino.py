"""Compile the real sketch against a minimal host Arduino API, then exercise it.
Requires g++; does not prove target board compilation or hardware operation.
"""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parent
HEADER = r'''
#pragma once
#include <string>
#include <sstream>
#include <iostream>
#include <vector>
#include <cstdlib>
#include <cstdint>
#include <stdexcept>
#define ARDUINO_BM53A367A 1
#define LED_BUILTIN 13
#define SERIAL5_RX_PIN 3
#define OUTPUT 1
#define HIGH 1
#define LOW 0
#define GPIO_PR_DISABLE 0
static int ledValue = LOW;
static unsigned long clockMs = 0;
static std::vector<std::pair<unsigned long, int>> ledEvents;
void pinMode(int, int) {}
void digitalWrite(int, int value) {
  if (value != ledValue) ledEvents.push_back({clockMs, value});
  ledValue = value;
}
unsigned long millis() { return clockMs; }
void delay(unsigned long ms) { clockMs += ms; }
static std::vector<std::string> initEvents;
static std::vector<unsigned long> initTimes;
class Print {
public:
  virtual ~Print() {}
  virtual size_t write(uint8_t byte) = 0;
  template<class T> size_t print(T value) {
    std::ostringstream rendered;
    rendered << value;
    size_t sent = 0;
    for (unsigned char byte : rendered.str()) sent += write(byte);
    return sent;
  }
  size_t println() {
    const size_t sent = write('\r');
    return sent + write('\n');
  }
  template<class T> size_t println(T value) {
    const size_t sent = print(value);
    return sent + println();
  }
};
struct MockSerial : Print {
  const char *name;
  std::string input;
  std::ostringstream output;
  unsigned int beginCount = 0;
  int ledAtBegin = -1;
  unsigned long baud = 0;
  bool txReady = true;
  unsigned long writeCount = 0;
  explicit MockSerial(const char *portName) : name(portName) {}
  void begin(unsigned long value) {
    ++beginCount;
    ledAtBegin = ledValue;
    baud = value;
    initEvents.push_back(std::string(name) + ".begin");
    initTimes.push_back(clockMs);
  }
  int available() { return input.size(); }
  int read() { char c=input[0]; input.erase(0,1); return (unsigned char)c; }
  int availableForWrite() { return txReady ? 1 : 0; }
  size_t write(uint8_t byte) override {
    if (!txReady) throw std::runtime_error("UART write called while TX blocked");
    ++writeCount;
    output << static_cast<char>(byte);
    return 1;
  }
};
static MockSerial Serial("Serial"), Serial5("Serial5");
// Deliberately synthetic host mappings, not target MCU register definitions.
int digitalPinToPort(int pin) { return 100 + pin; }
unsigned int digitalPinToBitMask(int pin) { return 1u << pin; }
static unsigned int pullCount = 0;
static int pullPort = -1, pullMode = -1;
static unsigned int pullMask = 0;
void GPIO_PullResistorConfig(int port, unsigned int mask, int mode) {
  ++pullCount;
  pullPort = port;
  pullMask = mask;
  pullMode = mode;
  initEvents.push_back("pull");
  initTimes.push_back(clockMs);
}
'''
HARNESS = r'''
#include "Arduino.h"
#include HOST_SKETCH
static MockSerial &inactivePort(MockSerial &active) {
  return &active == &Serial ? Serial5 : Serial;
}
static void drainOutput() {
  // HOST_UART is chosen by the test, independently of the sketch's TEST_UART.
  // Responses emitted on any other port must never satisfy a protocol check.
  for (MockSerial *port : {&Serial, &Serial5}) {
    if (port != &HOST_UART && !port->output.str().empty()) {
      std::cerr << "Unexpected output on " << port->name << '\n';
      std::exit(2);
    }
  }
  std::cout << HOST_UART.output.str();
  HOST_UART.output.str("");
}
static void pump() {
  // Let queued output drain without advancing time or supplying more input.
  for (unsigned int i = 0; i < 128; ++i) loop();
  drainOutput();
}
int main() {
  if (std::getenv("HOST_TX_BLOCKED")) HOST_UART.txReady = false;
  setup();
  const auto bootLedEvents = ledEvents;
  const unsigned long setupTime = clockMs;
  const unsigned long setupWrites = HOST_UART.writeCount;
  pump();
  std::string chunk;
  while (std::getline(std::cin, chunk)) {
    if (chunk == "@tick") clockMs += 2100;
    else if (chunk.compare(0, 9, "@advance ") == 0) clockMs += std::stoul(chunk.substr(9));
    else if (chunk == "@led") {
      loop();
      drainOutput();
      std::cout << "[LED] " << ledValue << '\n';
    }
    else if (chunk == "@tx_block") HOST_UART.txReady = false;
    else if (chunk == "@tx_resume") HOST_UART.txReady = true;
    else if (chunk == "@tx_step") {
      HOST_UART.txReady = true;
      const unsigned long before = HOST_UART.writeCount;
      loop();
      drainOutput();
      HOST_UART.txReady = false;
      std::cout << "\n[TX_STEP] " << HOST_UART.writeCount - before << '\n';
    }
    else if (chunk == "@boot") {
      std::cout << "[SETUP] " << setupTime << ' ' << setupWrites << '\n';
      std::cout << "[BEGIN_LED] " << HOST_UART.ledAtBegin << '\n';
      for (const auto &event : bootLedEvents)
        std::cout << "[BOOT_LED] " << event.first << ' ' << event.second << '\n';
      std::cout << "[INIT_TIME]";
      for (unsigned long stamp : initTimes) std::cout << ' ' << stamp;
      std::cout << '\n';
    }
    else if (chunk == "@hardware") {
      for (MockSerial *port : {&Serial, &Serial5})
        std::cout << "[BEGIN] " << port->name << ' ' << port->beginCount
                  << ' ' << port->baud << '\n';
      std::cout << "[PULL] " << pullCount << ' ' << pullPort << ' '
                << pullMask << ' ' << pullMode << '\n';
      std::cout << "[INIT]";
      for (const std::string &event : initEvents) std::cout << ' ' << event;
      std::cout << '\n';
    }
    else if (chunk.compare(0, 10, "@inactive ") == 0) {
      inactivePort(HOST_UART).input += chunk.substr(10) + '\n';
    }
    else {
      // Deliver every byte in a separate loop to exercise partial frames.
      if (chunk.compare(0, 5, "@raw ") == 0) chunk = chunk.substr(5);
      else chunk += '\n';
      for (char c : chunk) { HOST_UART.input += c; loop(); drainOutput(); }
    }
    pump();
  }
}
'''


class FirmwareTests(unittest.TestCase):
    sketch_name = 'BMduino_UART_Test'
    uart = 'Serial'
    firmware_id = 'BM-UART-DIAG-1.2'
    status_prefix = ' Serial D0/RX D1/TX uptime_ms='
    init_times = '[INIT_TIME] 1400\n'
    automatic_led_states = [1, 0]

    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        path = Path(cls.temp.name)
        (path / 'Arduino.h').write_text(HEADER)
        (path / 'main.cpp').write_text(HARNESS)
        cls.binary = str(path / 'firmware')
        subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                        '-DHOST_UART=' + cls.uart,
                        '-DHOST_SKETCH="' + cls.sketch_name + '.ino"',
                        '-I', str(path), '-I', str(ROOT / cls.sketch_name),
                        str(path / 'main.cpp'), '-o', cls.binary], check=True)

    def run_firmware(self, data, *, tx_blocked=False):
        env = dict(os.environ)
        env.pop('HOST_TX_BLOCKED', None)
        if tx_blocked:
            env['HOST_TX_BLOCKED'] = '1'
        return subprocess.run([self.binary], input=data, text=True,
                              capture_output=True, check=True, timeout=5, env=env).stdout

    def test_python_protocol(self):
        for size in (1, 64, 256):
            packet = dict(protocol='uart-test-v1', type='ping', session='a0' * 16,
                          seq=123, payload='ff' * size)
            output = self.run_firmware(json.dumps(packet, separators=(',', ':')) + '\n')
            response = json.loads(output.splitlines()[-1])
            self.assertEqual(response, dict(packet, type='pong'))

    def test_text_and_crlf(self):
        output = self.run_firmware('test123\r\n/ping\n/status\n')
        self.assertIn('BMduino RX: test123\n', output)
        self.assertIn('PONG BM53A367A', output)
        self.assertIn('lines=3', output)

    def test_overflow_and_nul_recovery(self):
        output = self.run_firmware('X' * 900 + '\n/ping\nabc\0def\n/ping\n')
        self.assertEqual(output.count('ERROR invalid or oversized line'), 2)
        self.assertEqual(output.count('PONG BM53A367A'), 2)

    def test_heartbeat(self):
        output = self.run_firmware('/start\n@tick\n/stop\n@tick\n')
        # Initial status + one periodic status; /stop suppresses the next tick.
        self.assertEqual(output.count(self.status_prefix), 2)

    def test_boot_version_and_default_status(self):
        output = self.run_firmware('@tick\n@tick\n')
        self.assertIn('READY | ' + self.firmware_id, output)
        self.assertEqual(output.count('rx_bytes=0 lines=0 pong=0 auto=0 last_rx=--'), 3)

    def test_byte_counter_and_pong(self):
        output = self.run_firmware('/ping\n@tick\n/status\n')
        self.assertIn('rx_bytes=6 lines=1 pong=1 auto=0 last_rx=0A', output)
        self.assertIn('rx_bytes=14 lines=2 pong=1 auto=0 last_rx=0A', output)

    def test_partial_line_near_status_deadline(self):
        output = self.run_firmware('@advance 1900\n@raw /pi\n@advance 200\nng\n@advance 20\n')
        self.assertIn('PONG BM53A367A', output)
        statuses = [x for x in output.splitlines() if 'rx_bytes=' in x]
        self.assertEqual(len(statuses), 2)
        self.assertIn('rx_bytes=6 lines=1 pong=1', statuses[-1])
        self.assertLess(output.index('PONG BM53A367A'), output.rindex('rx_bytes='))

    def test_abandoned_line_reports_bytes_and_recovers(self):
        output = self.run_firmware('@raw abc\n@tick\n/ping\n')
        self.assertIn('ERROR incomplete line timeout', output)
        self.assertIn('rx_bytes=3 lines=0 pong=0 auto=0 last_rx=63', output)
        self.assertIn('PONG BM53A367A', output)

    def test_startup_led_then_running_led(self):
        output = self.run_firmware('@boot\n@led\n@advance 500\n@led\n@advance 500\n@led\n')
        self.assertIn('[SETUP] 2500 0\n', output)
        self.assertIn('[BEGIN_LED] 1\n', output)
        self.assertIn(self.init_times, output)
        boot_events = [tuple(map(int, line.split()[1:])) for line in output.splitlines()
                       if line.startswith('[BOOT_LED]')]
        # Three flashes before UART begin; the subsequent two prove begin returned.
        self.assertEqual(boot_events[:6], [(0, 1), (150, 0), (300, 1),
                                         (450, 0), (600, 1), (750, 0)])
        self.assertEqual(boot_events[6], (1400, 1))
        self.assertEqual(boot_events[-3:], [(1550, 0), (1700, 1), (1850, 0)])
        states = [int(x.split()[-1]) for x in output.splitlines() if x.startswith('[LED]')]
        self.assertEqual(states, [1, 0, 1])

    def test_automatic_mode_quiet_uart_and_active_led(self):
        for size in (1, 64, 256):
            packet = dict(protocol='uart-test-v1', type='ping', session='a0' * 16,
                          seq=1, payload='ff' * size)
            data = json.dumps(packet, separators=(',', ':')) + '\n@tick\n@led\n@advance 500\n@led\n'
            output = self.run_firmware(data)
            self.assertEqual(output.count('rx_bytes='), 1)  # only initial status
            responses = [json.loads(x) for x in output.splitlines() if x.startswith('{')]
            self.assertEqual(responses, [dict(packet, type='pong')])
            states = [int(x.split()[-1]) for x in output.splitlines() if x.startswith('[LED]')]
            self.assertEqual(states, self.automatic_led_states)

    def test_start_restores_status_after_automatic_mode(self):
        packet = dict(protocol='uart-test-v1', type='ping', session='a0' * 16,
                      seq=1, payload='ff')
        output = self.run_firmware(json.dumps(packet, separators=(',', ':')) + '\n/start\n@tick\n')
        self.assertEqual(output.count('rx_bytes='), 2)
        self.assertIn('auto=1', output)

    def test_bad_protocol(self):
        output = self.run_firmware('{"protocol":"uart-test-v1"}\n/ping\n')
        self.assertIn('ERROR invalid test frame', output)
        self.assertIn('PONG BM53A367A', output)


    def test_blocked_uart_at_boot_does_not_stop_led_or_rx(self):
        output = self.run_firmware(
            '@boot\n@led\n@advance 500\n@led\n/ping\n'
            '@advance 500\n@led\n@tx_resume\n/status\n', tx_blocked=True)
        self.assertIn('[SETUP] 2500 0\n', output)
        states = [int(x.split()[-1]) for x in output.splitlines() if x.startswith('[LED]')]
        self.assertEqual(states, [1, 0, 1])
        self.assertEqual(output.count('READY | ' + self.firmware_id), 1)
        self.assertEqual(output.count('PONG BM53A367A'), 1)
        self.assertIn('rx_bytes=14 lines=2 pong=1 auto=0 last_rx=0A', output)

    def test_blocked_uart_accepts_partial_line_and_resumes_in_order(self):
        output = self.run_firmware(
            '@tx_block\n@raw /pi\n@advance 500\n@led\n'
            'ng\n@advance 500\n@led\n@tx_resume\n/status\n')
        states = [int(x.split()[-1]) for x in output.splitlines() if x.startswith('[LED]')]
        self.assertEqual(states, [0, 1])
        self.assertEqual(output.count('PONG BM53A367A'), 1)
        self.assertIn('rx_bytes=14 lines=2 pong=1 auto=0 last_rx=0A', output)
        self.assertLess(output.index('PONG BM53A367A'), output.rindex('rx_bytes='))

    def test_full_output_queue_does_not_hang_and_later_ping_recovers(self):
        output = self.run_firmware(
            '@tx_block\n' + '@tick\n' * 15 +
            '@led\n@advance 500\n@led\n@tx_resume\n/ping\n/status\n')
        states = [int(x.split()[-1]) for x in output.splitlines() if x.startswith('[LED]')]
        self.assertEqual(len(states), 2)
        self.assertNotEqual(states[0], states[1])
        self.assertEqual(output.count('PONG BM53A367A'), 1)
        self.assertIn('rx_bytes=14 lines=2 pong=1 auto=0 last_rx=0A', output)
        self.assertRegex(output, r'tx_overflows=[1-9][0-9]*')

    def test_transmit_service_bounds_each_loop(self):
        output = self.run_firmware('@tx_step\n', tx_blocked=True)
        self.assertIn('[TX_STEP] 16\n', output)

    def test_uart_started_with_expected_pin_configuration(self):
        output = self.run_firmware('@hardware\n')
        self.assertIn('[BEGIN] Serial 1 115200\n', output)
        self.assertIn('[BEGIN] Serial5 0 0\n', output)
        self.assertIn('[PULL] 0 -1 0 -1\n', output)
        self.assertIn('[INIT] Serial.begin\n', output)

    def test_inactive_uart_input_cannot_trigger_reply(self):
        output = self.run_firmware('@inactive /ping\n@tick\n/ping\n@tick\n')
        self.assertEqual(output.count('PONG BM53A367A'), 1)
        self.assertIn('rx_bytes=0 lines=0 pong=0', output)
        self.assertIn('rx_bytes=6 lines=1 pong=1', output)


class Serial5FirmwareTests(FirmwareTests):
    sketch_name = 'BMduino_UART_Orin_S5'
    uart = 'Serial5'
    firmware_id = 'BM-UART-DIAG-1.3-S5'
    status_prefix = ' Serial5 D3/RX D2/TX rx_pull=none uptime_ms='
    init_times = '[INIT_TIME] 1400 1400\n'

    def test_uart_started_with_expected_pin_configuration(self):
        output = self.run_firmware('@hardware\n')
        self.assertIn('[BEGIN] Serial 0 0\n', output)
        self.assertIn('[BEGIN] Serial5 1 115200\n', output)
        self.assertIn('[PULL] 1 103 8 0\n', output)
        self.assertIn('[INIT] Serial5.begin pull\n', output)


if __name__ == '__main__':
    unittest.main()
