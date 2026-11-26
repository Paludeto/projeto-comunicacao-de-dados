/**
 * @file Arduino.h
 * @brief Minimal host-side Arduino mock with virtual clock and optical LED-to-LDR channel model.
 *
 * Used strictly by tests/test_optical_link.cpp to compile and run transmitter/transmitter.ino
 * and receiver/receiver.ino natively on the host without modifying sketch source code.
 */
#ifndef HOST_ARDUINO_MOCK_H
#define HOST_ARDUINO_MOCK_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <string>
#include <vector>
#include <queue>
#include <sstream>
#include <iomanip>

#define HIGH   1
#define LOW    0
#define INPUT  0
#define OUTPUT 1
#define A0     14
#define DEC    10
#define HEX    16

#define F(str_literal) (str_literal)

namespace mock_hw {

struct LedEvent {
  uint64_t timeUs;
  int level;
};

struct ChannelConfig {
  int    ambientAdc    = 100;   // Dark/idle LDR ADC reading
  int    brightAdc     = 820;   // LED-ON steady-state LDR ADC reading
  double tauRiseMs     = 4.0;   // LDR rise time constant (fast)
  double tauFallMs     = 14.0;  // LDR fall time constant (slower, realistic CdS LDR)
  int    noiseAmp      = 6;     // Peak pseudo-random ADC noise (+/-)
  double clockSkewPpm  = 0.0;   // Optional RX clock mismatch in ppm
};

struct SimState {
  uint64_t              nowUs        = 0;
  bool                  recordingTx  = false;
  std::vector<LedEvent> waveform;
  ChannelConfig         channel;
  uint32_t              rngState     = 0x12345678u;
  uint64_t              maxVirtualUs = 60000000ULL; // 60s safety guard against infinite loops

  // Precomputed sampled LDR response parameters
  double                ldrCurrent   = 100.0;
  uint64_t              lastEvalUs   = 0;
  size_t                waveIdx      = 0;
  int                   ledNow       = 0;

  void resetForTx() {
    nowUs       = 0;
    recordingTx = true;
    waveform.clear();
    waveform.push_back({0, LOW});
  }

  void resetForRx(uint64_t rxStartOffsetUs = 0) {
    nowUs       = rxStartOffsetUs;
    recordingTx = false;
    ldrCurrent  = (double)channel.ambientAdc;
    lastEvalUs  = 0;
    waveIdx     = 0;
    ledNow      = 0;
  }

  int nextNoise() {
    if (channel.noiseAmp <= 0) return 0;
    rngState = rngState * 1664525u + 1013904223u;
    int span = 2 * channel.noiseAmp + 1;
    return (int)(rngState % (uint32_t)span) - channel.noiseAmp;
  }

  // Advance physical LDR first-order RC filter up to targetTxUs
  int sampleLdrAt(uint64_t rxUs) {
    // Map RX clock time to TX time using clock skew
    double txTimeD = (double)rxUs * (1.0 + channel.clockSkewPpm * 1e-6);
    uint64_t targetUs = (txTimeD > 0.0) ? (uint64_t)txTimeD : 0ULL;

    auto stepFilter = [&](uint64_t dtUs, int ledLevel) {
      if (dtUs == 0) return;
      double target = (ledLevel == HIGH) ? (double)channel.brightAdc : (double)channel.ambientAdc;
      double tauUs  = ((target > ldrCurrent) ? channel.tauRiseMs : channel.tauFallMs) * 1000.0;
      if (tauUs <= 1.0) {
        ldrCurrent = target;
      } else {
        double alpha = 1.0 - exp(-(double)dtUs / tauUs);
        ldrCurrent += (target - ldrCurrent) * alpha;
      }
    };

    while (waveIdx + 1 < waveform.size() && waveform[waveIdx + 1].timeUs <= targetUs) {
      uint64_t nextT = waveform[waveIdx + 1].timeUs;
      if (nextT > lastEvalUs) {
        stepFilter(nextT - lastEvalUs, ledNow);
        lastEvalUs = nextT;
      }
      waveIdx++;
      ledNow = waveform[waveIdx].level;
    }

    if (targetUs > lastEvalUs) {
      stepFilter(targetUs - lastEvalUs, ledNow);
      lastEvalUs = targetUs;
    }

    int adc = (int)lround(ldrCurrent) + nextNoise();
    if (adc < 0) adc = 0;
    if (adc > 1023) adc = 1023;
    return adc;
  }
};

inline SimState &sim() {
  static SimState instance;
  return instance;
}

class MockSerial {
public:
  std::queue<char> rxQueue;
  std::string      txOutput;

  void reset() {
    while (!rxQueue.empty()) rxQueue.pop();
    txOutput.clear();
  }

  void feedInput(const std::string &s) {
    for (char c : s) {
      rxQueue.push(c);
    }
  }

  void begin(unsigned long) {}

  int available() {
    return (int)rxQueue.size();
  }

  int peek() {
    if (rxQueue.empty()) return -1;
    return (unsigned char)rxQueue.front();
  }

  int read() {
    if (rxQueue.empty()) return -1;
    char c = rxQueue.front();
    rxQueue.pop();
    return (unsigned char)c;
  }

  void print(const char *s) {
    if (s) txOutput += s;
  }
  void print(char c) {
    txOutput.push_back(c);
  }
  void print(int v, int base = DEC) {
    printLong((long)v, base);
  }
  void print(unsigned int v, int base = DEC) {
    printULong((unsigned long)v, base);
  }
  void print(long v, int base = DEC) {
    printLong(v, base);
  }
  void print(unsigned long v, int base = DEC) {
    printULong(v, base);
  }
  void print(uint8_t v, int base = DEC) {
    printULong((unsigned long)v, base);
  }
  void print(size_t v, int base = DEC) {
    printULong((unsigned long)v, base);
  }

  void println() {
    txOutput.push_back('\n');
  }
  template <typename T>
  void println(T v) {
    print(v);
    println();
  }
  template <typename T>
  void println(T v, int base) {
    print(v, base);
    println();
  }

private:
  void printLong(long v, int base) {
    std::ostringstream oss;
    if (base == HEX) {
      oss << std::uppercase << std::hex << (unsigned long)v;
    } else {
      oss << v;
    }
    txOutput += oss.str();
  }

  void printULong(unsigned long v, int base) {
    std::ostringstream oss;
    if (base == HEX) {
      oss << std::uppercase << std::hex << v;
    } else {
      oss << v;
    }
    txOutput += oss.str();
  }
};

} // namespace mock_hw

inline mock_hw::MockSerial Serial;

inline void pinMode(int, int) {}

inline void digitalWrite(int, int val) {
  auto &s = mock_hw::sim();
  if (s.recordingTx) {
    if (s.waveform.empty() || s.waveform.back().level != val) {
      s.waveform.push_back({s.nowUs, val});
    }
  }
}

inline int analogRead(int) {
  auto &s = mock_hw::sim();
  // Realistic ATmega328P ADC conversion latency (~112 microseconds)
  s.nowUs += 112ULL;
  return s.sampleLdrAt(s.nowUs);
}

inline unsigned long micros() {
  auto &s = mock_hw::sim();
  // Small tick advance so tight busy-wait loops progress in virtual time
  s.nowUs += 20ULL;
  return (unsigned long)s.nowUs;
}

inline unsigned long millis() {
  return (unsigned long)(mock_hw::sim().nowUs / 1000ULL);
}

inline void delay(unsigned long ms) {
  mock_hw::sim().nowUs += (uint64_t)ms * 1000ULL;
}

#endif // HOST_ARDUINO_MOCK_H
