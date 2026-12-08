"""Full-sketch host simulation (GPIO/I2C mocks), plus Jetson/firmware integration."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from vehicle import Vehicle, command, frame, status

ROOT = Path(__file__).resolve().parent
SKETCH = ROOT/'firmware/car2_dual_motor_v2_1_0_uart/car2_dual_motor_v2_1_0_uart.ino'
ARDUINO = r'''
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>
#include <string>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cassert>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 3
#define RISING 4
#define A0 14
#define A1 15
#define NUM_INT 16
static uint32_t clockMs=1000;
static int pins[32]={};
static int writes[32]={};
static bool i2cGood=true;
uint32_t millis(){return clockMs;}
void delay(unsigned long){}
// The removed switches must not be configured, sampled, driven, or interrupted.
void unusedSwitch(int p){assert(p!=10 && p!=A1);}
void pinMode(int p,int){unusedSwitch(p);}
void digitalWrite(int p,int v){unusedSwitch(p);writes[p]=v;}
int digitalRead(int p){unusedSwitch(p);return pins[p];}
int digitalPinToInterrupt(int p){return p;}
void attachInterrupt(int p,void(*)(),int){unusedSwitch(p);}
void noInterrupts(){}
void interrupts(){}
void analogWriteResolution(int){}
void analogWrite(int p,int v){unusedSwitch(p);writes[p]=v;}
long map(long x,long a,long b,long c,long d){return (x-a)*(d-c)/(b-a)+c;}
struct MockSerial {
 std::deque<uint8_t> rx; std::vector<uint8_t> tx; bool blocked=false;
 void begin(unsigned long baud){assert(baud==115200);}
 int available(){return int(rx.size());}
 int availableForWrite(){return blocked?0:64;}
 int read(){int c=rx.front();rx.pop_front();return c;}
 size_t write(uint8_t b){assert(!blocked);tx.push_back(b);return 1;}
 size_t write(const uint8_t *p,size_t n){assert(!blocked);tx.insert(tx.end(),p,p+n);return n;}
};
static MockSerial Serial;
static MockSerial Serial3;
'''
BLE = '''#pragma once
#define BAUD_115200 115200
#define APPEND_NAME 0
#define FEATURE_DIR 0
#define AUTO_SEND_SATUS 128
#define ENABLE true
struct BM7701_00_1 {
 BM7701_00_1(MockSerial*){}
 void begin(unsigned long){}
 bool setAddress(uint8_t*){return true;}
 bool setName(uint8_t,uint8_t*){return true;}
 bool setAdvIntv(int,int,int){return true;}
 bool setAdvData(int,uint8_t,uint8_t*){return true;}
 bool setScanData(uint8_t,uint8_t*){return true;}
 bool setTXpower(int){return true;}
 bool setCrystalOffset(int){return true;}
 bool setFeature(int,int){return true;}
 bool setAdvCtrl(bool){return true;}
};
'''
WIRE = '''#pragma once
struct MockWire { void begin(){} void setWireTimeout(unsigned long,bool){} };
static MockWire Wire1;
'''
PCA = '''#pragma once
#include "Wire.h"
struct Adafruit_PWMServoDriver {
 Adafruit_PWMServoDriver(int,MockWire&){}
 bool begin(){return i2cGood;}
 int setPWM(int,int,int){return i2cGood?0:1;}
 void setPWMFreq(int){} void setOscillatorFrequency(unsigned long){}
};
'''
HARNESS = r'''
#include "Arduino.h"
#include SKETCH_FILE
void pump(){for(int n=0;n<40;++n)loop();}
int main(){
 for(int &p:pins)p=HIGH;
 pins[10]=std::getenv("TEST_ESTOP")?std::atoi(std::getenv("TEST_ESTOP")):LOW;
 pins[A1]=std::getenv("TEST_START")?std::atoi(std::getenv("TEST_START")):LOW;
 setup();pump();Serial.tx.clear();
 std::string line;
 while(std::getline(std::cin,line)){
  std::istringstream in(line);std::string op;in>>op;
  if(op=="RX") {std::string hex;in>>hex;for(size_t i=0;i<hex.size();i+=2)Serial.rx.push_back(uint8_t(std::stoul(hex.substr(i,2),nullptr,16)));}
  else if(op=="BRX") {std::string hex;in>>hex;for(size_t i=0;i<hex.size();i+=2)Serial3.rx.push_back(uint8_t(std::stoul(hex.substr(i,2),nullptr,16)));}
  else if(op=="TICK"){uint32_t n;in>>n;clockMs+=n;}
  else if(op=="START"){int value;in>>value;pins[A1]=value;}
  else if(op=="ESTOP"){int value;in>>value;pins[10]=value;}
  else if(op=="BLOCK"){int value;in>>value;Serial.blocked=value;}
  else if(op=="BBLOCK"){int value;in>>value;Serial3.blocked=value;}
  else if(op=="FAULT"){i2cGood=false;lastAngle=-1;}
  pump();
  std::cout<<"TX ";for(uint8_t c:Serial.tx)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(c);std::cout<<std::dec<<"\n";Serial.tx.clear();
  std::cout<<"BTX ";for(uint8_t c:Serial3.tx)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(c);std::cout<<std::dec<<"\n";Serial3.tx.clear();
  std::cout<<"STATE "<<unsigned(control.state)<<" "<<unsigned(control.reason)<<" "<<control.speed<<" "<<control.turn<<" "<<control.dir<<" "<<writes[8]<<" "<<writes[9]<<" "<<uartSession.seq<<"\nDONE\n"<<std::flush;
 }
}
'''


class Engine:
    def __init__(self, binary, start=0, estop=0):
        self.p = subprocess.Popen([str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True, bufsize=1,
                                  env=dict(os.environ, TEST_START=str(start), TEST_ESTOP=str(estop)))
        self.buffer = bytearray()
        self.ble_buffer = bytearray()
        self.time = 1.
        self.state = None
        self.extra = []
        self.closed = False
        self.out_waiting = 0
        self.exchange('TICK 0')

    def exchange(self, text):
        self.p.stdin.write(text+'\n')
        self.p.stdin.flush()
        while True:
            line = self.p.stdout.readline().strip()
            if not line and self.p.poll() is not None:
                raise RuntimeError(self.p.stderr.read())
            if line == 'DONE':
                return
            if line.startswith('TX '):
                self.buffer.extend(bytes.fromhex(line[3:]))
            elif line.startswith('BTX '):
                self.ble_buffer.extend(bytes.fromhex(line[4:]))
            elif line.startswith('STATE '):
                self.state = list(map(int, line.split()[1:]))
            elif line and line != 'TX':
                self.extra.append(line)

    def advance(self, ms):
        self.time += ms/1000
        self.exchange(f'TICK {ms}')

    def button(self):
        self.exchange('START 1')
        self.advance(35)
        self.exchange('START 0')
        self.advance(35)

    def ble_event(self, payload):
        self.exchange('BRX ' + (bytes([0x78, len(payload)]) + bytes(payload)).hex())

    def ble_link(self, connected):
        self.ble_event([0, 0, 0, int(connected)])

    def ble_command(self, kind='M', throttle=128, steering=128):
        self.ble_event([0, 0xF2, 0xFF, ord(kind), throttle, steering])

    @property
    def in_waiting(self):
        return len(self.buffer)

    def read(self, count):
        data = bytes(self.buffer[:count]); del self.buffer[:count]
        return data

    def reset_input_buffer(self):
        self.buffer.clear()

    def write(self, data):
        self.exchange('RX '+data.hex())
        return len(data)

    def close(self):
        # A simulated serial close doesn't power off the controller.
        self.closed = True

    def finish(self):
        self.p.stdin.close()
        self.p.wait(timeout=3)
        self.p.stdout.close(); self.p.stderr.close()


class FirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        root = Path(cls.temp.name)
        for name, data in [('Arduino.h', ARDUINO), ('Wire.h', WIRE), ('BM7701-00-1.h', BLE),
                           ('Adafruit_PWMServoDriver.h', PCA), ('main.cpp', HARNESS)]:
            (root/name).write_text(data)
        cls.binary = root/'car2'
        subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                        '-DARDUINO_BM53A367A', '-DSKETCH_FILE="'+str(SKETCH)+'"',
                        '-I', str(root), str(root/'main.cpp'), '-o', str(cls.binary)], check=True)

    def setUp(self):
        self.car = Engine(self.binary)
        self.addCleanup(self.car.finish)
        self.sid, self.seq = 1234567, 0

    def send(self, throttle=128, steer=128, seq=None):
        if seq is None:
            self.seq = (self.seq+1) & 65535
            seq = self.seq
        self.car.write(command('M', self.sid, seq, throttle, steer))

    def ready(self):
        self.sid += 1
        self.seq = 0
        self.car.write(command('H', self.sid))
        self.send()
        for _ in range(8):
            self.car.advance(50); self.send()
        self.assertEqual(self.car.state[0], 2)

    def test_identity_crc_and_boot_lock(self):
        self.car.write(b'?')
        self.assertIn(b'CAR2-UART,1,2.3.0-DUAL\n', self.car.buffer)
        # CCITT-FALSE standard reference vector.
        self.assertEqual(frame('123456789'), b'@123456789*29B1\n')
        self.assertEqual(self.car.state[:3], [0, 0, 0])
        self.car.button()
        self.car.exchange('ESTOP 1')
        self.assertEqual(self.car.state[:3], [0, 0, 0])
        self.car.write(command('H', self.sid))
        self.send(200, 200)
        self.assertEqual(self.car.state[0], 1)
        self.assertEqual(self.car.state[2], 0)

    def test_neutral_arm_motion_ramp_and_immediate_stop(self):
        self.ready(); self.send(170, 170); self.car.advance(20)
        self.assertEqual(self.car.state[2:5], [10, 42, 1])
        self.car.advance(20)
        self.assertEqual(self.car.state[2], 20)
        self.send(); self.car.advance(20)
        self.assertEqual(self.car.state[2], 17)  # Neutral ramps; hard stop does not.
        self.car.write(b'!')
        self.assertEqual(self.car.state[:3], [0, 3, 0])
        self.assertEqual(self.car.state[5:7], [1, 1])
        self.send(200, 200); self.car.advance(20)
        self.assertEqual(self.car.state[2], 0)
        # Heartbeats, the old handshake and physical switches cannot rearm a stop.
        self.car.write(command('H', self.sid))
        self.car.button()
        for _ in range(8):
            self.car.advance(50); self.send()
        self.assertEqual(self.car.state[:3], [0, 3, 0])
        self.ready()
        self.assertEqual(self.car.state[2], 0)

    def test_non_neutral_does_not_arm(self):
        self.car.write(command('H', self.sid)); self.send()
        for _ in range(10):
            self.car.advance(50); self.send(200)
        self.assertEqual(self.car.state[:3], [1, 1, 0])

    def test_duplicate_query_corruption_cannot_feed_watchdog(self):
        for mode in ('duplicate', 'query', 'crc', 'wrong_session'):
            with self.subTest(mode=mode):
                self.ready(); self.send(200); self.car.advance(20)
                seq = self.seq
                for _ in range(7):
                    self.car.advance(50)
                    packet = command('M', self.sid, seq, 200)
                    if mode == 'query': packet = command('Q', self.sid)
                    if mode == 'crc': packet = packet[:-5]+b'0000\n'
                    if mode == 'wrong_session': packet = command('M', self.sid+1, seq+1, 200)
                    self.car.write(packet)
                self.assertEqual(self.car.state[:3], [0, 5, 0])
                self.send(200)
                self.assertEqual(self.car.state[0], 0)

    def test_session_change_and_sequence_wrap(self):
        self.ready(); self.send(200); self.car.advance(20)
        self.car.write(command('H', self.sid+1))
        self.assertEqual(self.car.state[:3], [1, 1, 0])
        self.sid += 1
        for seq in (32767, 65534, 65535, 0, 1):
            self.send(seq=seq)
            self.assertEqual(self.car.state[-1], seq)
        self.send(seq=65535)
        self.assertEqual(self.car.state[-1], 1)

    def test_partial_noise_oversized_range_and_tx_block(self):
        self.car.write(b'@' + b'x'*200 + b'\n')
        self.car.write(frame(f'C2,1,M,{self.sid},999,999,128'))
        self.car.write(command('H', self.sid))
        packet = command('M', self.sid, 1)
        self.car.write(packet[:12]); self.car.advance(51); self.car.write(packet[12:])
        self.assertEqual(self.car.state[-1], 0)
        for byte in packet:
            self.car.write(bytes([byte]))
        self.assertEqual(self.car.state[-1], 1)
        self.seq = 1
        self.ready(); self.car.exchange('BLOCK 1'); self.send(200); self.car.advance(20)
        self.assertGreater(self.car.state[2], 0)
        self.car.write(b'!')
        self.assertEqual(self.car.state[5:7], [1, 1])
        self.assertEqual(self.car.state[:3], [0, 3, 0])
        self.car.exchange('BLOCK 0'); self.car.write(b'?')
        self.assertIn(b'CAR2-UART,1,2.3.0-DUAL\n', self.car.buffer)

    def test_switch_levels_and_bounce_are_ignored_in_all_control_states(self):
        for start in (0, 1):
            for estop in (0, 1):
                with self.subTest(start=start, estop=estop):
                    car = Engine(self.binary, start=start, estop=estop)
                    try:
                        self.assertEqual(car.state[:3], [0, 0, 0])
                        car.write(command('H', self.sid))
                        for seq in range(1, 9):
                            car.advance(50)
                            car.exchange(f'START {seq % 2}')
                            car.exchange(f'ESTOP {(seq // 2) % 2}')
                            car.write(command('M', self.sid, seq))
                            self.assertEqual(car.state[2], 0)
                        self.assertEqual(car.state[0], 2)
                        car.write(command('M', self.sid, 9, 170, 170))
                        car.advance(20)
                        moving = list(car.state)
                        self.assertGreater(moving[2], 0)
                        for _ in range(4):
                            for level in (0, 1):
                                car.exchange(f'START {level}')
                                car.exchange(f'ESTOP {level}')
                                self.assertEqual(car.state, moving)
                        car.buffer.clear()
                        car.write(b'?')
                        reports = [status(line) for line in car.buffer.splitlines()]
                        self.assertTrue(any(r for r in reports if r is not None))
                        self.assertTrue(all(not r['flags'] & 2 for r in reports if r is not None))
                        car.write(command('S', self.sid))
                        for level in (0, 1):
                            car.exchange(f'START {level}')
                            car.exchange(f'ESTOP {level}')
                            self.assertEqual(car.state[:3], [0, 3, 0])
                    finally:
                        car.finish()

    def test_hardware_fault_cannot_be_rearmed_by_session_or_switches(self):
        self.ready(); self.car.exchange('FAULT')
        self.assertEqual(self.car.state[:3], [0, 8, 0])
        self.car.button(); self.car.exchange('ESTOP 1'); self.send()
        self.assertEqual(self.car.state[0], 0)
        self.car.write(command('H', self.sid+1))
        self.assertEqual(self.car.state[:3], [0, 8, 0])
        self.assertEqual(self.car.state[5:7], [1, 1])

    def test_old_firmware_identity_cannot_establish_host_session(self):
        self.car.exchange('BLOCK 1')
        host = Vehicle(lambda: {'source_mode': 'camera'},
                       serial_factory=lambda *a, **kw: self.car,
                       clock=lambda: self.car.time)
        host.connect()
        self.car.buffer.extend(b'CAR2-UART,1,2.1.0-UART\n')
        host.step()
        self.assertFalse(host.identified)
        self.assertEqual(host.link, 'probing')
        self.assertEqual(self.car.state[:3], [0, 0, 0])

    def test_long_loop_stall(self):
        self.ready(); self.send(200); self.car.advance(20)
        self.car.advance(201)
        self.assertEqual(self.car.state[:3], [0, 7, 0])

    def ble_ready(self):
        self.car.ble_link(True)
        self.car.ble_command('H', 0, 0)
        for _ in range(8):
            self.car.advance(50)
            self.car.ble_command()
        self.assertEqual(self.car.state[0], 2)
        self.assertEqual(self.car.state[2], 0)

    def test_ble_neutral_start_motion_stop_reconnect_and_v3_status(self):
        self.ble_ready()
        self.car.ble_command('M', 170, 170)
        self.car.advance(20)
        self.assertEqual(self.car.state[2:5], [10, 42, 1])
        self.car.button(); self.car.exchange('ESTOP 1')
        self.assertEqual(self.car.state[0], 2)
        self.assertGreater(self.car.state[2], 0)
        self.car.ble_buffer.clear()
        self.car.ble_command('Q', 0, 0)
        packet = self.car.ble_buffer
        self.assertEqual(len(packet), 21)
        self.assertEqual(packet[:7], bytes([0x77, 19, 0x20, 0xF1, 0xFF, 0x54, 3]))
        self.assertEqual(packet[7:10], bytes([2, 1, 13]))
        self.car.exchange('BBLOCK 1')
        self.car.ble_command('S', 0, 0)
        self.assertEqual(self.car.state[:3], [0, 3, 0])
        self.assertEqual(self.car.state[5:7], [1, 1])
        self.car.ble_link(True)  # repeated module report cannot unlock
        self.car.ble_command('H', 0, 0)  # nor a duplicate handshake
        for _ in range(8):
            self.car.advance(50); self.car.ble_command()
        self.assertEqual(self.car.state[0], 0)
        self.car.ble_link(False)
        self.car.exchange('BBLOCK 0')
        self.ble_ready()
        self.car.ble_link(False)
        self.assertEqual(self.car.state[:3], [0, 4, 0])

    def test_ble_cannot_steal_uart_or_feed_its_watchdog(self):
        self.ready(); self.send(170); self.car.advance(20)
        moving = list(self.car.state)
        self.car.ble_link(True)
        self.car.ble_command('H', 0, 0)
        self.car.ble_command('M', 30, 30)
        self.assertEqual(self.car.state, moving)
        self.car.ble_link(False)
        self.assertEqual(self.car.state, moving)
        self.car.ble_link(True)
        for _ in range(7):
            self.car.advance(50); self.car.ble_command()
        self.assertEqual(self.car.state[:3], [0, 5, 0])
        # Timeout releases stale ownership but requires a new BLE connection edge.
        self.car.ble_command()
        self.assertEqual(self.car.state[0], 0)
        self.car.ble_link(False)
        self.ble_ready()

    def test_uart_cannot_steal_ble_and_explicit_release_allows_handoff(self):
        self.ble_ready()
        self.car.ble_command('M', 170, 128); self.car.advance(20)
        moving = list(self.car.state)
        self.car.write(command('H', self.sid))
        self.send(20)
        self.assertEqual(self.car.state, moving)
        self.car.ble_link(False)
        self.ready()
        self.car.write(command('D', self.sid+1))  # unrelated session cannot release
        self.assertEqual(self.car.state[0], 2)
        self.car.write(command('D', self.sid))
        self.assertEqual(self.car.state[:3], [0, 4, 0])
        self.ble_ready()
        self.car.write(command('S', self.sid))
        self.assertEqual(self.car.state[:3], [0, 3, 0])

    def test_ble_non_neutral_noise_timeout_and_fault(self):
        self.car.ble_link(True)
        # Service discovery may take seconds; arming starts at the App handshake.
        self.car.advance(1000)
        self.car.ble_command()
        self.assertEqual(self.car.state[0], 0)
        self.car.ble_command('H', 0, 0)
        for _ in range(8):
            self.car.advance(50); self.car.ble_command('M', 200, 128)
        self.assertEqual(self.car.state[:3], [1, 1, 0])
        self.car.ble_link(False)
        self.ble_ready()
        self.car.ble_command('M', 170, 128); self.car.advance(20)
        for _ in range(7):
            self.car.advance(50)
            self.car.ble_command('Q', 0, 0)
            self.car.ble_event([1, 0xF2, 0xFF, ord('M'), 128, 128])  # error status
        self.assertEqual(self.car.state[:3], [0, 5, 0])
        self.car.ble_link(False)
        self.ble_ready()
        self.car.exchange('FAULT')
        self.car.ble_link(False)
        self.car.ble_link(True)
        self.car.ble_command('H', 0, 0)
        self.assertEqual(self.car.state[:3], [0, 8, 0])

    def make_vehicle(self):
        self.vision = dict(source_mode='camera', camera_state='running', state='both',
                           frame_age_ms=10, confidence=80, correction=-20., seq=1,
                           captured_at=self.car.time, settings={'deadband': 3})
        self.host = Vehicle(lambda: dict(self.vision), serial_factory=lambda *a, **kw: self.car,
                            clock=lambda: self.car.time)
        self.host.connect()
        for _ in range(20): self.tick()
        self.assertEqual(self.host.link, 'connected')
        for _ in range(14): self.tick()
        self.assertTrue(self.host.snapshot()['can_start'])
        self.assertFalse(self.host.active)
        self.assertEqual(self.car.state[2], 0)

    def tick(self):
        self.car.advance(50)
        self.vision['seq'] += 1
        self.vision['captured_at'] = self.car.time
        self.host.step()

    def test_actual_host_to_firmware_closed_loop_and_lane_loss(self):
        self.make_vehicle()
        self.host.start_auto('test-owner-123456789')
        for _ in range(5): self.tick()
        self.assertGreater(self.car.state[2], 0)
        self.assertLess(self.car.state[3], 0)
        self.vision['correction'] = 20
        for _ in range(4): self.tick()
        self.assertGreater(self.car.state[3], 0)
        self.vision['state'] = 'partial'; self.tick()
        self.assertFalse(self.host.active)
        self.assertEqual(self.car.state[:3], [0, 3, 0])
        self.vision['state'] = 'both'
        for _ in range(15): self.tick()
        self.assertFalse(self.host.snapshot()['can_start'])

    def test_browser_lease_stale_vision_and_image_lockout(self):
        self.make_vehicle(); self.host.start_auto('test-owner-123456789')
        for _ in range(31):
            self.host.heartbeat('wrong-browser-123456')
            self.tick()
        self.assertFalse(self.host.active)
        self.assertEqual(self.car.state[2], 0)
        self.host.disconnect()
        self.host.connect()
        for _ in range(34): self.tick()
        self.assertFalse(self.host.active)
        self.assertEqual(self.car.state[2], 0)
        self.host.start_auto('test-owner-123456789')
        self.vision['frame_age_ms'] = 301; self.tick()
        self.assertFalse(self.host.active)
        self.assertEqual(self.car.state[2], 0)
        self.host.disconnect(); self.vision['source_mode'] = 'image'
        with self.assertRaises(ValueError): self.host.connect()

    def test_status_damage_and_uart_loss(self):
        self.assertIsNone(status(b'@S2,1,1,1,2,1,5,1,40,65,0,0*0000\n'))
        self.make_vehicle(); self.host.start_auto('test-owner-123456789')
        for _ in range(3): self.tick()
        self.car.exchange('BLOCK 1')
        with self.assertRaisesRegex(IOError, '逾時'):
            for _ in range(10): self.tick()
        self.host.stop('test transport failure')
        self.assertEqual(self.car.state[2], 0)

    def test_invalid_settings_rejected(self):
        v = Vehicle(lambda: {})
        for data in ({'pwm': 255}, {'gain': float('nan')}, {'pwm': True}, {'unknown': 1}):
            with self.assertRaises(ValueError): v.configure(data)


if __name__ == '__main__':
    unittest.main()
