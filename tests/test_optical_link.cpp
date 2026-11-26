/**
 * @file test_optical_link.cpp
 * @brief End-to-end host verification suite for transmitter/transmitter.ino and receiver/receiver.ino.
 *
 * Compiles both actual Arduino sketches directly and simulates a realistic optical LED-to-LDR
 * channel (asymmetric LDR rise/fall time constants, 112 us ADC conversion time, ambient light
 * variation, ADC noise, clock skew, and bit errors).
 */

#include <Arduino.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <iostream>
#include <string>
#include <vector>

// Compile the real transmitter sketch in its own namespace
namespace tx_sketch {
#include "../transmitter/transmitter.ino"
}

// Compile the real receiver sketch in its own namespace
namespace rx_sketch {
#include "../receiver/receiver.ino"
}

static int g_passed = 0;
static int g_failed = 0;

#define CHECK(cond, msg)                                                       \
  do {                                                                         \
    if (cond) {                                                                \
      g_passed++;                                                              \
    } else {                                                                   \
      g_failed++;                                                              \
      std::cerr << "[FAIL] " << msg << " (line " << __LINE__ << ")\n";         \
    }                                                                          \
  } while (0)

/**
 * @brief Runs a complete TX -> Optical Channel -> RX transaction.
 */
struct LinkResult {
  std::string txLog;
  std::string rxLog;
  std::string rxPayload;
  bool        crcOk;
  unsigned int quantizedBitMs;
  uint16_t    manchesterViolations;
};

static LinkResult runOpticalLink(char modeChar,
                                 unsigned int bitMs,
                                 const std::string &message,
                                 const mock_hw::ChannelConfig &cfg,
                                 bool injectError = false,
                                 bool autoThreshold = true,
                                 int manualThreshold = 400) {
  LinkResult res{};

  // --- 1. Run Transmitter ---
  mock_hw::sim().channel = cfg;
  mock_hw::sim().resetForTx();
  Serial.reset();

  tx_sketch::bitDurationMs  = bitMs;
  tx_sketch::injectBitError = injectError;
  tx_sketch::menuDisplayed  = true;
  tx_sketch::setup();

  // Feed mode choice + message line
  std::string txInput;
  txInput.push_back(modeChar);
  txInput.push_back('\n');
  txInput += message;
  txInput.push_back('\n');
  Serial.feedInput(txInput);

  // Execute one TX menu cycle
  tx_sketch::loop();
  res.txLog = Serial.txOutput;

  // --- 2. Run Receiver over the recorded optical waveform ---
  mock_hw::sim().resetForRx(0);
  Serial.reset();

  rx_sketch::useAutoThreshold = autoThreshold;
  rx_sketch::ldrThreshold     = manualThreshold;
  rx_sketch::ldrHysteresis    = 25;
  rx_sketch::bitDurationMs    = 100; // Deliberately different from 50/200 to prove auto-sync
  rx_sketch::menuDisplayed    = true;
  rx_sketch::setup();

  std::string rxInput;
  rxInput.push_back(modeChar);
  rxInput.push_back('\n');
  Serial.feedInput(rxInput);

  rx_sketch::loop();
  res.rxLog                = Serial.txOutput;
  res.quantizedBitMs       = rx_sketch::bitDurationMs;
  res.manchesterViolations = rx_sketch::manchesterViolations;

  // Extract decoded payload (excluding "|CC")
  if (rx_sketch::receivedLen >= 4) {
    res.rxPayload.assign((const char *)rx_sketch::receivedBytes,
                         (size_t)(rx_sketch::receivedLen - 3));
  }

  res.crcOk = (res.rxLog.find("[OK] CRC valid") != std::string::npos) ||
              (res.rxLog.find("[FIXED] Single-bit error corrected") != std::string::npos);

  return res;
}

static void testCrc8Vectors() {
  // Standard CRC-8/SMBUS (poly 0x07, init 0x00): "123456789" -> 0xF4
  const char *checkStr = "123456789";
  uint8_t txCrc = tx_sketch::crc8((const uint8_t *)checkStr, 9);
  uint8_t rxCrc = rx_sketch::crc8((const uint8_t *)checkStr, 9);
  CHECK(txCrc == 0xF4, "TX CRC-8 standard vector '123456789' == 0xF4");
  CHECK(rxCrc == 0xF4, "RX CRC-8 standard vector '123456789' == 0xF4");
}

static void testAllEncodingsAndRates() {
  mock_hw::ChannelConfig realistic;
  realistic.ambientAdc   = 110;
  realistic.brightAdc    = 830;
  realistic.tauRiseMs    = 4.0;
  realistic.tauFallMs    = 15.0;
  realistic.noiseAmp     = 8;
  realistic.clockSkewPpm = 5000.0; // +/-0.5% worst-case Arduino ceramic resonator skew!

  const char modes[3] = {'1', '2', '3'}; // 1=NRZ-I, 2=NRZ-L, 3=Manchester
  const unsigned int rates[3] = {50, 100, 200};

  // Edge-case messages: leading digits (00xxxxxx), punctuation, normal text, ending on HIGH in NRZ-I
  const std::vector<std::string> messages = {
      "Hello World!",
      "0123456789",         // Starts with '0' (0x30 = 00110000 -> previously broken by v >>= 1!)
      "!@#$%^&*()-_=+",     // Starts with '!' (0x21 = 00100001 -> previously broken!)
      "A",                  // Single-byte payload
      "The quick brown fox jumps over the lazy dog 0123456789 !@#$" // 59 bytes (max-length stress test)
  };

  for (char mode : modes) {
    for (unsigned int rate : rates) {
      for (const auto &msg : messages) {
        auto r = runOpticalLink(mode, rate, msg, realistic);
        std::string label = std::string("mode=") + mode + " rate=" + std::to_string(rate) +
                            " len=" + std::to_string(msg.size()) + " msg='" + msg.substr(0, 12) + "'";
        CHECK(r.quantizedBitMs == rate, label + " auto-sync bitDuration");
        CHECK(r.crcOk, label + " CRC OK");
        CHECK(r.rxPayload == msg, label + " payload exact match (got '" + r.rxPayload + "')");
        if (mode == '3') {
          CHECK(r.manchesterViolations == 0, label + " zero Manchester violations");
        }
      }
    }
  }
}

static void testBrightAmbientAutoThreshold() {
  // Bright desk scenario where ambient (520) > old hardcoded THRESHOLD (400)!
  mock_hw::ChannelConfig brightRoom;
  brightRoom.ambientAdc = 520;
  brightRoom.brightAdc  = 940;
  brightRoom.tauRiseMs  = 3.0;
  brightRoom.tauFallMs  = 12.0;
  brightRoom.noiseAmp   = 10;

  for (char mode : {'1', '2', '3'}) {
    auto r = runOpticalLink(mode, 50, "Bright Room 2026", brightRoom, false, true);
    CHECK(r.crcOk && r.rxPayload == "Bright Room 2026",
          std::string("Bright ambient auto-threshold mode=") + mode);
  }
}

static void testSingleBitErrorCorrection() {
  mock_hw::ChannelConfig clean;
  clean.ambientAdc = 100;
  clean.brightAdc  = 850;
  clean.tauRiseMs  = 3.0;
  clean.tauFallMs  = 10.0;
  clean.noiseAmp   = 4;

  // Short payload (<= 15 bytes): single-bit error MUST be uniquely corrected!
  for (char mode : {'1', '2', '3'}) {
    auto r = runOpticalLink(mode, 50, "DataComm CRC8!", clean, true);
    CHECK(r.rxLog.find("[FIXED] Single-bit error corrected") != std::string::npos,
          std::string("Single-bit error corrected mode=") + mode);
    CHECK(r.rxPayload == "DataComm CRC8!",
          std::string("Corrected payload matches original mode=") + mode);
  }

  // Long payload (> 15 bytes): CRC mismatch detected, MUST refuse ambiguous correction
  auto longErr = runOpticalLink('2', 50, "Payload longer than 15 bytes cannot auto-correct", clean, true);
  CHECK(!longErr.crcOk, "Long payload (>15B) with 1-bit error rejected safely");
  CHECK(longErr.rxLog.find("exceeds 15-byte unique-syndrome bound") != std::string::npos,
        "Long payload explains 15-byte syndrome bound");
}

static void testMultiBitErrorDetection() {
  // Build a valid frame, corrupt 2 bits manually, verify RX rejects as uncorrectable
  const char *payload = "TestMsg";
  uint8_t crc = rx_sketch::crc8((const uint8_t *)payload, 7);
  char frame[32];
  snprintf(frame, sizeof(frame), "%s|%02X", payload, crc);

  memset(rx_sketch::receivedBytes, 0, sizeof(rx_sketch::receivedBytes));
  memcpy(rx_sketch::receivedBytes, frame, strlen(frame));
  rx_sketch::receivedLen = (uint8_t)strlen(frame);

  // Flip 2 bits in different bytes
  rx_sketch::receivedBytes[0] ^= 0x01;
  rx_sketch::receivedBytes[3] ^= 0x04;

  Serial.reset();
  bool ok = rx_sketch::verifyAndCorrectCRC();
  CHECK(!ok, "2-bit error detected and rejected");
  CHECK(Serial.txOutput.find("uncorrectable") != std::string::npos ||
        Serial.txOutput.find("CRC mismatch") != std::string::npos,
        "2-bit error reports CRC mismatch");
}

static void testPipeDelimiterRejection() {
  mock_hw::sim().resetForTx();
  Serial.reset();

  // First send invalid message with '|', then send valid message
  Serial.feedInput("bad|message\ngood message\n");
  bool ok = tx_sketch::receiveAndFrameMessage();
  CHECK(ok, "TX eventually accepts valid message after rejecting '|'");
  CHECK(Serial.txOutput.find("reserved as frame delimiter") != std::string::npos,
        "TX rejects '|' delimiter with clear error");
  CHECK(strcmp(tx_sketch::rawMsg, "good message") == 0,
        "TX frames second valid message cleanly");
}

int main() {
  testCrc8Vectors();
  testAllEncodingsAndRates();
  testBrightAmbientAutoThreshold();
  testSingleBitErrorCorrection();
  testMultiBitErrorDetection();
  testPipeDelimiterRejection();

  std::cout << "========================================\n";
  std::cout << "Tests passed: " << g_passed << ", failed: " << g_failed << "\n";
  std::cout << "========================================\n";
  return (g_failed == 0) ? 0 : 1;
}
