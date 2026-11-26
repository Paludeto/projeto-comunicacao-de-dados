/**
 * @file receiver.ino
 * @brief Optical digital receiver supporting NRZ-L, NRZ-I, and Manchester decoding with
 *        auto-sync, adaptive LDR threshold + hysteresis, CRC-8 verification, and single-bit correction.
 *
 * @details
 * Implements the receiving side of an optical communication link using an LDR voltage divider on
 * pin LDR_PIN (default: A0) and serial output at 9600 baud.
 *
 * Key Features:
 *  - Automatic & manual LDR threshold calibration with Schmitt-trigger hysteresis to prevent
 *    edge chatter on slow LDR transitions.
 *  - Rising-edge-to-rising-edge period averaging over the 8-pulse sync preamble: cancels out
 *    asymmetric LDR rise/fall response times and accurately quantizes bitDurationMs to {50, 100, 200} ms.
 *  - Start-of-Frame rising-edge alignment with absolute micros() sample scheduling (eliminates
 *    cumulative analogRead/delay drift across full 64-byte frames and removes the old v >>= 1 hack).
 *  - Decodes NRZ-I, NRZ-L, and Manchester (tracking Manchester line-code violations).
 *  - Verifies CRC-8 (G(x) = x^8 + x^2 + x + 1 -> 0x07) and performs unambiguous single-bit
 *    syndrome error correction for payloads up to 15 bytes (127-bit period of G(x)).
 *  - Supports timeout and keypress abort ('q' or any key) so wait loops never lock up the board.
 *
 * Hardware Wiring (Arduino Uno - bright light = higher ADC reading):
 *   5V --- [LDR] ---+--- [10 kOhm resistor] --- GND
 *                   |
 *                  A0
 */

#include <Arduino.h>
#include <stdint.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Configuration Constants
// ---------------------------------------------------------------------------

#define LDR_PIN                A0     ///< Analog pin connected to the LDR voltage divider.
#define SERIAL_BAUD            9600   ///< Serial Monitor baud rate.

#define MSG_SIZE               64     ///< Maximum frame buffer size (bytes).
#define DEFAULT_BIT_MS         50     ///< Fallback bit/slot duration in ms.
#define DEFAULT_THRESHOLD      400    ///< Fallback ADC threshold (0-1023).
#define DEFAULT_HYSTERESIS     25     ///< Default Schmitt-trigger half-band in ADC counts.
#define MIN_SIGNAL_DELTA       60     ///< Minimum ADC jump above ambient to trigger auto-sync.

#define SYNC_WAIT_TIMEOUT_MS   30000UL ///< Max wait for incoming transmission before returning to menu.
#define SYNC_TARGET_PERIODS    4       ///< Full periods (rising->rising) averaged during preamble.
#define CRC8_MAX_CORRECT_BYTES 15      ///< Max payload bytes for unique 1-bit correction (period = 127 bits).

// ---------------------------------------------------------------------------
// Module State
// ---------------------------------------------------------------------------

static uint8_t      receivedBytes[MSG_SIZE];
static uint8_t      receivedLen          = 0;
static uint16_t     manchesterViolations = 0;

static unsigned int bitDurationMs        = DEFAULT_BIT_MS;
static int          ldrThreshold         = DEFAULT_THRESHOLD;
static int          ldrHysteresis        = DEFAULT_HYSTERESIS;
static bool         useAutoThreshold     = true;
static int          currentLogicLevel    = 0;

static bool         menuDisplayed        = false;

// ---------------------------------------------------------------------------
// CRC-8 & Hex Helpers
// ---------------------------------------------------------------------------

/**
 * @brief Computes CRC-8 (polynomial 0x07, init 0x00) over a byte buffer.
 */
uint8_t crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0x07);
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

/**
 * @brief Converts an ASCII hex digit to its numeric nibble (0-15), or 0xFF if invalid.
 */
static uint8_t hexVal(char c) {
  if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
  if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
  if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
  return 0xFF;
}

static void printHexByte(uint8_t val) {
  Serial.print(F("0x"));
  if (val < 0x10) Serial.print('0');
  Serial.print(val, HEX);
}

static void flushLineEnding() {
  delay(20);
  while (Serial.available() > 0) {
    int c = Serial.peek();
    if (c == '\r' || c == '\n') {
      Serial.read();
    } else {
      break;
    }
  }
}

/**
 * @brief Returns true if the user sent a character over Serial to cancel a blocking wait.
 */
static bool checkUserAbort() {
  if (Serial.available() > 0) {
    Serial.read();
    flushLineEnding();
    Serial.println(F("[INFO] Operation cancelled by user."));
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// LDR Sampling with Schmitt-Trigger Hysteresis
// ---------------------------------------------------------------------------

/**
 * @brief Reads the LDR analog value and applies Schmitt-trigger hysteresis.
 *
 * @return Digital logic level (0 or 1).
 */
static int readLevel() {
  int val = analogRead(LDR_PIN);
  int highThresh = ldrThreshold + ldrHysteresis;
  int lowThresh  = ldrThreshold - ldrHysteresis;

  if (currentLogicLevel == 0 && val >= highThresh) {
    currentLogicLevel = 1;
  } else if (currentLogicLevel == 1 && val <= lowThresh) {
    currentLogicLevel = 0;
  }
  return currentLogicLevel;
}

/**
 * @brief Updates threshold and hysteresis from measured dark (low) and bright (high) ADC levels.
 */
static void applyThresholdBounds(int lowAdc, int highAdc) {
  int span = highAdc - lowAdc;
  if (span < 20) {
    return;
  }
  ldrThreshold = (lowAdc + highAdc) / 2;
  int hyst = span / 8;
  if (hyst < 10) hyst = 10;
  if (hyst > 50) hyst = 50;
  ldrHysteresis = hyst;
}

/**
 * @brief Takes an averaged ADC reading from the LDR.
 */
static int readAverageAdc(uint8_t samples) {
  long sum = 0;
  for (uint8_t i = 0; i < samples; i++) {
    sum += analogRead(LDR_PIN);
    delay(2);
  }
  return (int)(sum / samples);
}

/**
 * @brief Busy-waits until micros() reaches targetUs (handles 32-bit wrap-around safely).
 */
static inline void waitUntilUs(unsigned long targetUs) {
  while ((long)(micros() - targetUs) < 0) {
    // Busy-wait for exact sample time
  }
}

/**
 * @brief Advances to the next bit/half-bit sample time with optional rising-edge DPLL resync.
 *
 * @details
 * Both the Start-of-Frame marker and any subsequent LOW->HIGH transition are rising edges,
 * so the LDR's turn-on delay cancels out identically. When prevLevel == 0, watching for a
 * rising edge around the expected slot boundary (targetUs - slotUs / 2) lets the receiver
 * track Arduino ceramic resonator clock drift (+/-0.5%) across long frames.
 */
static void waitNextSampleWithResync(unsigned long &targetUs, unsigned long slotUs, int prevLevel) {
  if (prevLevel != 0) {
    waitUntilUs(targetUs);
    return;
  }

  unsigned long expectedEdgeUs = targetUs - (slotUs / 2UL);
  unsigned long windowStartUs  = targetUs - ((slotUs * 5UL) / 6UL);
  unsigned long windowEndUs    = targetUs - (slotUs / 6UL);
  long          maxNudgeUs     = (long)(slotUs / 4UL);
  bool          locked         = false;

  while ((long)(micros() - targetUs) < 0) {
    if (!locked) {
      unsigned long nowUs = micros();
      if ((long)(nowUs - windowStartUs) >= 0 && (long)(nowUs - windowEndUs) <= 0) {
        if (readLevel() == 1) {
          long phaseErr = (long)(nowUs - expectedEdgeUs);
          long nudge    = phaseErr / 2L;
          if (nudge >  maxNudgeUs) nudge =  maxNudgeUs;
          if (nudge < -maxNudgeUs) nudge = -maxNudgeUs;
          targetUs = (unsigned long)((long)targetUs + nudge);
          locked = true;
        }
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Synchronization & Start-of-Frame Detection
// ---------------------------------------------------------------------------

/**
 * @brief Quantizes a raw bit duration estimate (ms) to the protocol's standard rates {50, 100, 200} ms.
 */
static unsigned int quantizeBitDuration(unsigned int rawMs) {
  if (rawMs < 75) {
    return 50;
  } else if (rawMs < 150) {
    return 100;
  } else {
    return 200;
  }
}

/**
 * @brief Synchronizes threshold (when in auto mode), measures bitDurationMs, and waits for post-sync GAP.
 *
 * @details
 *  1. If auto-threshold is enabled, measures idle ambient light, waits for the first rising pulse,
 *     tracks peak brightness during pulse 1, and locks threshold = (ambient + peak) / 2.
 *  2. Measures up to SYNC_TARGET_PERIODS full periods (rising edge to rising edge).
 *     Measuring full periods (HIGH + LOW) cancels asymmetric LDR rise/fall response times.
 *  3. Quantizes bitDurationMs to {50, 100, 200} ms.
 *  4. Waits for the continuous LOW post-sync GAP (>= 2.5 * bitDurationMs).
 *
 * @return true on successful synchronization; false on timeout or user cancel.
 */
static bool syncBitDuration() {
  flushLineEnding();
  Serial.println(F("Waiting for sync preamble (send any key to cancel)..."));

  unsigned long startWaitMs = millis();

  // Step 1: Detect first pulse (and auto-calibrate threshold if enabled)
  if (useAutoThreshold) {
    int ambient = readAverageAdc(16);
    int triggerLevel = ambient + MIN_SIGNAL_DELTA;
    if (triggerLevel > 1000) triggerLevel = 1000;

    Serial.print(F("Auto-threshold active (ambient ADC = "));
    Serial.print(ambient);
    Serial.println(F("). Listening..."));

    // Wait for first light pulse above ambient
    int peakAdc = ambient;
    while (true) {
      if (checkUserAbort()) return false;
      if (millis() - startWaitMs > SYNC_WAIT_TIMEOUT_MS) {
        Serial.println(F("[TIMEOUT] No sync preamble detected."));
        return false;
      }
      int v = analogRead(LDR_PIN);
      if (v >= triggerLevel) {
        peakAdc = v;
        break;
      }
    }

    // Track peak of pulse 1 until it falls back down toward ambient
    unsigned long pulseStartMs = millis();
    while (true) {
      if (checkUserAbort()) return false;
      if (millis() - pulseStartMs > 1000UL) {
        Serial.println(F("[ERROR] Sync pulse stayed HIGH too long."));
        return false;
      }
      int v = analogRead(LDR_PIN);
      if (v > peakAdc) {
        peakAdc = v;
      }
      int fallTrigger = ambient + (peakAdc - ambient) / 3;
      if (v <= fallTrigger) {
        break;
      }
    }

    applyThresholdBounds(ambient, peakAdc);
    currentLogicLevel = 0;

    Serial.print(F("Locked threshold = "));
    Serial.print(ldrThreshold);
    Serial.print(F(" (hyst +/-"));
    Serial.print(ldrHysteresis);
    Serial.print(F(", low="));
    Serial.print(ambient);
    Serial.print(F(", high="));
    Serial.print(peakAdc);
    Serial.println(F(")"));
  } else {
    currentLogicLevel = (analogRead(LDR_PIN) >= ldrThreshold) ? 1 : 0;

    // Wait for a rising edge to ensure we are synced to the preamble
    while (readLevel() == 1) {
      if (checkUserAbort()) return false;
      if (millis() - startWaitMs > SYNC_WAIT_TIMEOUT_MS) {
        Serial.println(F("[TIMEOUT] Line stuck HIGH while waiting for sync."));
        return false;
      }
    }
    while (readLevel() == 0) {
      if (checkUserAbort()) return false;
      if (millis() - startWaitMs > SYNC_WAIT_TIMEOUT_MS) {
        Serial.println(F("[TIMEOUT] No sync preamble detected."));
        return false;
      }
    }
    // Finish pulse 1 (wait for falling edge)
    while (readLevel() == 1) {
      if (checkUserAbort()) return false;
    }
  }

  // Step 2: Measure full periods (rising edge to rising edge) across pulses 2..6
  unsigned long firstRiseUs = 0;
  unsigned long lastRiseUs  = 0;
  uint8_t periodsMeasured   = 0;

  // Wait for first rising edge of measurement window (pulse 2)
  unsigned long edgeTimeoutStart = millis();
  while (readLevel() == 0) {
    if (checkUserAbort()) return false;
    if (millis() - edgeTimeoutStart > 1000UL) {
      Serial.println(F("[ERROR] Lost sync preamble before timing measurement."));
      return false;
    }
  }
  firstRiseUs = micros();
  lastRiseUs  = firstRiseUs;

  for (uint8_t p = 0; p < SYNC_TARGET_PERIODS; p++) {
    // Wait for HIGH -> LOW
    edgeTimeoutStart = millis();
    while (readLevel() == 1) {
      if (checkUserAbort()) return false;
      if (millis() - edgeTimeoutStart > 1000UL) break;
    }

    // Wait for LOW -> HIGH (next rising edge); if LOW lasts > 450 ms, GAP arrived early
    edgeTimeoutStart = millis();
    bool gapEarly = false;
    while (readLevel() == 0) {
      if (checkUserAbort()) return false;
      if (millis() - edgeTimeoutStart > 450UL) {
        gapEarly = true;
        break;
      }
    }
    if (gapEarly) {
      break;
    }

    lastRiseUs = micros();
    periodsMeasured++;
  }

  if (periodsMeasured == 0) {
    Serial.println(F("[WARN] Could not measure full sync periods; using fallback bit duration."));
    bitDurationMs = DEFAULT_BIT_MS;
  } else {
    unsigned long totalUs = lastRiseUs - firstRiseUs;
    // Each full period is 2 * bitDuration (1 HIGH + 1 LOW)
    unsigned long avgBitUs = totalUs / (2UL * periodsMeasured);
    unsigned int rawMs = (unsigned int)((avgBitUs + 500UL) / 1000UL);
    bitDurationMs = quantizeBitDuration(rawMs);

    Serial.print(F("Measured "));
    Serial.print(periodsMeasured);
    Serial.print(F(" full periods -> raw = "));
    Serial.print(rawMs);
    Serial.print(F(" ms, quantized = "));
    Serial.print(bitDurationMs);
    Serial.println(F(" ms"));
  }

  // Step 3: Wait for continuous LOW post-sync GAP (>= 2.5 * bitDurationMs)
  Serial.println(F("Waiting for post-sync GAP..."));
  unsigned long gapRequiredUs = ((unsigned long)bitDurationMs * 2500UL);
  unsigned long lowStartUs    = 0;
  bool          inLow         = false;
  unsigned long gapWaitStart  = millis();

  while (true) {
    if (checkUserAbort()) return false;
    if (millis() - gapWaitStart > 5000UL) {
      Serial.println(F("[TIMEOUT] Post-sync GAP not detected."));
      return false;
    }

    int lvl = readLevel();
    unsigned long nowUs = micros();

    if (lvl == 0) {
      if (!inLow) {
        lowStartUs = nowUs;
        inLow = true;
      } else if ((unsigned long)(nowUs - lowStartUs) >= gapRequiredUs) {
        Serial.println(F("GAP detected. Ready for Start-of-Frame marker."));
        return true;
      }
    } else {
      inLow = false;
    }
  }
}

/**
 * @brief Waits for the Start-of-Frame rising edge (LOW -> HIGH) after the post-sync GAP.
 *
 * @param[out] startEdgeUs Exact microsecond timestamp of the Start-of-Frame rising edge.
 * @return true if detected; false on timeout or user cancel.
 */
static bool waitForStartMarker(unsigned long &startEdgeUs) {
  Serial.println(F("Waiting for Start-of-Frame marker..."));
  unsigned long waitStartMs = millis();

  while (readLevel() == 0) {
    if (checkUserAbort()) return false;
    if (millis() - waitStartMs > 5000UL) {
      Serial.println(F("[TIMEOUT] Start-of-Frame marker not detected."));
      return false;
    }
  }

  startEdgeUs = micros();
  Serial.println(F("Start-of-Frame detected. Receiving payload..."));
  return true;
}

// ---------------------------------------------------------------------------
// Line Decoders (Zero-Drift Absolute Microsecond Scheduling)
// ---------------------------------------------------------------------------

/**
 * @brief Receives a frame encoded in NRZ-L (1 -> HIGH, 0 -> LOW).
 *
 * Payload starts at startEdgeUs + 2 * bitUs (after 1*T HIGH + 1*T LOW start marker).
 * First sample occurs at the center of bit 0: startEdgeUs + 2.5 * bitUs.
 */
static void receiveNRZL(unsigned long startEdgeUs) {
  memset(receivedBytes, 0, sizeof(receivedBytes));
  receivedLen = 0;
  manchesterViolations = 0;

  unsigned long bitUs = (unsigned long)bitDurationMs * 1000UL;
  unsigned long sampleUs = startEdgeUs + (2UL * bitUs) + (bitUs / 2UL);
  int prevLevel = 0;

  for (uint8_t i = 0; i < MSG_SIZE; i++) {
    uint8_t v = 0;

    for (int8_t b = 7; b >= 0; b--) {
      waitNextSampleWithResync(sampleUs, bitUs, prevLevel);
      int level = readLevel();
      prevLevel = level;
      v |= (uint8_t)(level << b);
      sampleUs += bitUs;
    }

    receivedBytes[i] = v;
    if (v == 0x00) {
      break; // Clean end-of-frame terminator
    }
    receivedLen++;
  }
}

/**
 * @brief Receives a frame encoded in NRZ-I (transition -> 1, steady -> 0).
 */
static void receiveNRZI(unsigned long startEdgeUs) {
  memset(receivedBytes, 0, sizeof(receivedBytes));
  receivedLen = 0;
  manchesterViolations = 0;

  unsigned long bitUs = (unsigned long)bitDurationMs * 1000UL;
  unsigned long sampleUs = startEdgeUs + (2UL * bitUs) + (bitUs / 2UL);

  // Line is guaranteed LOW at the end of the Start-of-Frame marker
  int lastLevel = 0;

  for (uint8_t i = 0; i < MSG_SIZE; i++) {
    uint8_t v = 0;

    for (int8_t b = 7; b >= 0; b--) {
      waitNextSampleWithResync(sampleUs, bitUs, lastLevel);
      int now = readLevel();
      uint8_t bit = (now != lastLevel) ? 1U : 0U;
      v |= (uint8_t)(bit << b);
      lastLevel = now;
      sampleUs += bitUs;
    }

    receivedBytes[i] = v;
    if (v == 0x00) {
      break; // Clean end-of-frame terminator
    }
    receivedLen++;
  }
}

/**
 * @brief Receives a frame encoded in Manchester (LOW-HIGH -> 1, HIGH-LOW -> 0).
 *
 * Detects end-of-frame when an entire byte consists of idle (0,0) half-bit pairs,
 * while tracking mid-frame (0,0) or (1,1) pairs as Manchester coding violations.
 */
static void receiveManchester(unsigned long startEdgeUs) {
  memset(receivedBytes, 0, sizeof(receivedBytes));
  receivedLen = 0;
  manchesterViolations = 0;

  unsigned long halfBitUs = (unsigned long)bitDurationMs * 1000UL;
  unsigned long sampleUs = startEdgeUs + (2UL * halfBitUs) + (halfBitUs / 2UL);
  int prevLevel = 0;

  for (uint8_t i = 0; i < MSG_SIZE; i++) {
    uint8_t v = 0;
    uint8_t idlePairs = 0;
    uint8_t byteViolations = 0;

    for (int8_t b = 7; b >= 0; b--) {
      waitNextSampleWithResync(sampleUs, halfBitUs, prevLevel);
      int first = readLevel();
      prevLevel = first;
      sampleUs += halfBitUs;

      waitNextSampleWithResync(sampleUs, halfBitUs, prevLevel);
      int second = readLevel();
      prevLevel = second;
      sampleUs += halfBitUs;

      uint8_t bit = 0;
      if (first == 0 && second == 1) {
        bit = 1;
      } else if (first == 1 && second == 0) {
        bit = 0;
      } else if (first == 0 && second == 0) {
        idlePairs++;
        byteViolations++;
      } else {
        // (1, 1) violation
        byteViolations++;
      }

      v |= (uint8_t)(bit << b);
    }

    // 8 consecutive (0,0) pairs indicates idle line -> clean end of transmission
    if (idlePairs == 8) {
      receivedBytes[i] = 0x00;
      break;
    }

    manchesterViolations += byteViolations;
    receivedBytes[i] = v;
    if (v == 0x00) {
      break;
    }
    receivedLen++;
  }
}

// ---------------------------------------------------------------------------
// Output, CRC-8 Verification & Single-Bit Error Correction
// ---------------------------------------------------------------------------

/**
 * @brief Prints the raw received bytes in decimal ASCII and text form.
 */
static void printReceivedRaw() {
  Serial.print(F("Raw ASCII ("));
  Serial.print(receivedLen);
  Serial.print(F(" bytes): "));
  for (uint8_t i = 0; i < receivedLen; i++) {
    Serial.print((int)receivedBytes[i]);
    Serial.print(' ');
  }
  Serial.println();

  Serial.print(F("Raw Frame : \""));
  for (uint8_t i = 0; i < receivedLen; i++) {
    char c = (char)receivedBytes[i];
    if (c >= 32 && c <= 126) {
      Serial.print(c);
    } else {
      Serial.print('?');
    }
  }
  Serial.println(F("\""));

  if (manchesterViolations > 0) {
    Serial.print(F("[WARN] Manchester line-code violations detected: "));
    Serial.println(manchesterViolations);
  }
}

/**
 * @brief Verifies CRC-8 of "<payload>|<CC>" and attempts unambiguous single-bit error correction.
 *
 * @details
 * Generator polynomial G(x) = x^8 + x^2 + x + 1 = (x + 1)(x^7 + x^6 + x^5 + x^4 + x^3 + x^2 + 1)
 * has period 127 bits. Therefore, any single-bit error inside a payload of up to 15 bytes (120 bits)
 * produces a unique syndrome and can be corrected unambiguously.
 *
 * @return true if frame is valid (or successfully corrected); false otherwise.
 */
static bool verifyAndCorrectCRC() {
  uint8_t n = receivedLen;

  if (n < 4) {
    Serial.println(F("[ERROR] Frame too short to contain payload and |CRC."));
    return false;
  }

  char sep = (char)receivedBytes[n - 3];
  char h1  = (char)receivedBytes[n - 2];
  char h2  = (char)receivedBytes[n - 1];

  if (sep != '|') {
    Serial.println(F("[ERROR] Invalid frame format (missing '|' delimiter before CRC)."));
    return false;
  }

  uint8_t hi = hexVal(h1);
  uint8_t lo = hexVal(h2);
  if (hi == 0xFF || lo == 0xFF) {
    Serial.println(F("[ERROR] Corrupted CRC hex field."));
    return false;
  }

  uint8_t payloadLen = (uint8_t)(n - 3);
  uint8_t rxCrc      = (uint8_t)((hi << 4) | lo);
  uint8_t calcCrc    = crc8(receivedBytes, payloadLen);

  Serial.print(F("CRC RX    : "));
  printHexByte(rxCrc);
  Serial.println();

  Serial.print(F("CRC CALC  : "));
  printHexByte(calcCrc);
  Serial.println();

  if (rxCrc == calcCrc) {
    Serial.println(F("[OK] CRC valid. No correction needed."));
    Serial.print(F("Payload   : \""));
    for (uint8_t i = 0; i < payloadLen; i++) {
      Serial.print((char)receivedBytes[i]);
    }
    Serial.println(F("\""));
    return true;
  }

  // CRC mismatch -> attempt single-bit syndrome error correction
  Serial.println(F("[ERROR] CRC mismatch! Attempting single-bit error correction..."));

  if (payloadLen > CRC8_MAX_CORRECT_BYTES) {
    Serial.print(F("[WARN] Payload length ("));
    Serial.print(payloadLen);
    Serial.println(F(" bytes) exceeds 15-byte unique-syndrome bound for CRC-8 (0x07). Cannot safely auto-correct."));
    return false;
  }

  uint8_t matchCount = 0;
  uint8_t fixByte    = 0;
  uint8_t fixBit     = 0;

  for (uint8_t i = 0; i < payloadLen; i++) {
    for (uint8_t b = 0; b < 8; b++) {
      receivedBytes[i] ^= (uint8_t)(1U << b);
      if (crc8(receivedBytes, payloadLen) == rxCrc) {
        matchCount++;
        fixByte = i;
        fixBit  = b;
      }
      receivedBytes[i] ^= (uint8_t)(1U << b); // Restore before continuing scan
    }
  }

  if (matchCount == 1) {
    uint8_t original = receivedBytes[fixByte];
    receivedBytes[fixByte] ^= (uint8_t)(1U << fixBit);

    Serial.print(F("[FIXED] Single-bit error corrected at byte "));
    Serial.print(fixByte);
    Serial.print(F(", bit "));
    Serial.print(fixBit);
    Serial.print(F(" ("));
    printHexByte(original);
    Serial.print(F(" -> "));
    printHexByte(receivedBytes[fixByte]);
    Serial.println(F(")"));

    Serial.print(F("Corrected : \""));
    for (uint8_t i = 0; i < payloadLen; i++) {
      Serial.print((char)receivedBytes[i]);
    }
    Serial.println(F("\""));
    return true;
  }

  if (matchCount > 1) {
    Serial.println(F("[ERROR] Ambiguous single-bit syndrome; frame rejected."));
  } else {
    Serial.println(F("[ERROR] Multi-bit or CRC-field error detected; uncorrectable."));
  }
  return false;
}

// ---------------------------------------------------------------------------
// Calibration & Diagnostics Menu Options
// ---------------------------------------------------------------------------

/**
 * @brief Interactive two-point LDR calibration (dark ambient vs. LED ON).
 */
static void calibrateLDRManual() {
  flushLineEnding();
  Serial.println(F("--- Manual LDR Calibration ---"));
  Serial.println(F("Step 1: Turn transmitter LED OFF, then send any key..."));
  while (Serial.available() == 0) {}
  Serial.read();
  flushLineEnding();
  int darkAdc = readAverageAdc(24);
  Serial.print(F("Ambient (LOW) ADC = "));
  Serial.println(darkAdc);

  Serial.println(F("Step 2: Turn transmitter LED ON (TX option 6), then send any key..."));
  while (Serial.available() == 0) {}
  Serial.read();
  flushLineEnding();
  int brightAdc = readAverageAdc(24);
  Serial.print(F("LED ON (HIGH) ADC = "));
  Serial.println(brightAdc);

  if (brightAdc - darkAdc < MIN_SIGNAL_DELTA) {
    Serial.println(F("[ERROR] Signal contrast too low (< 60 ADC counts). Check wiring/alignment."));
    return;
  }

  applyThresholdBounds(darkAdc, brightAdc);
  useAutoThreshold = false;
  currentLogicLevel = 0;

  Serial.print(F("[OK] Manual threshold locked to "));
  Serial.print(ldrThreshold);
  Serial.print(F(" (hysteresis +/-"));
  Serial.print(ldrHysteresis);
  Serial.println(F(")."));
}

/**
 * @brief Prints live LDR analog and digital readings to help physically align the LED and LDR.
 */
static void monitorLDR() {
  flushLineEnding();
  Serial.println(F("Live LDR monitor (send any key to stop)..."));
  while (Serial.available() == 0) {
    int raw = analogRead(LDR_PIN);
    int lvl = readLevel();
    Serial.print(F("ADC="));
    Serial.print(raw);
    Serial.print(F(" | Level="));
    Serial.print(lvl);
    Serial.print(F(" | Threshold="));
    Serial.println(ldrThreshold);
    delay(250);
  }
  Serial.read();
  flushLineEnding();
  Serial.println(F("Monitor stopped."));
}

// ---------------------------------------------------------------------------
// Arduino Entry Points
// ---------------------------------------------------------------------------

static void printMenu() {
  Serial.println();
  Serial.println(F("=========================================="));
  Serial.println(F("         OPTICAL LINK - RECEIVER          "));
  Serial.println(F("=========================================="));
  Serial.print(F(" Threshold: "));
  if (useAutoThreshold) {
    Serial.print(F("AUTO (last="));
    Serial.print(ldrThreshold);
    Serial.print(F(")"));
  } else {
    Serial.print(F("MANUAL ("));
    Serial.print(ldrThreshold);
    Serial.print(F(" +/-"));
    Serial.print(ldrHysteresis);
    Serial.print(F(")"));
  }
  Serial.println();
  Serial.println(F("------------------------------------------"));
  Serial.println(F(" 1. Receive with NRZ-I"));
  Serial.println(F(" 2. Receive with NRZ-L"));
  Serial.println(F(" 3. Receive with Manchester"));
  Serial.println(F(" 4. Calibrate LDR threshold manually"));
  Serial.println(F(" 5. Switch to AUTO threshold mode"));
  Serial.println(F(" 6. Live LDR alignment monitor"));
  Serial.println(F("=========================================="));
  Serial.println(F("Select an option:"));
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(LDR_PIN, INPUT);
}

void loop() {
  if (!menuDisplayed) {
    printMenu();
    menuDisplayed = true;
  }

  if (Serial.available() > 0) {
    char op = (char)Serial.read();
    if (op == '\r' || op == '\n') {
      return;
    }

    unsigned long startEdgeUs = 0;

    switch (op) {
      case '1':
        if (syncBitDuration() && waitForStartMarker(startEdgeUs)) {
          receiveNRZI(startEdgeUs);
          printReceivedRaw();
          verifyAndCorrectCRC();
        }
        menuDisplayed = false;
        break;

      case '2':
        if (syncBitDuration() && waitForStartMarker(startEdgeUs)) {
          receiveNRZL(startEdgeUs);
          printReceivedRaw();
          verifyAndCorrectCRC();
        }
        menuDisplayed = false;
        break;

      case '3':
        if (syncBitDuration() && waitForStartMarker(startEdgeUs)) {
          receiveManchester(startEdgeUs);
          printReceivedRaw();
          verifyAndCorrectCRC();
        }
        menuDisplayed = false;
        break;

      case '4':
        calibrateLDRManual();
        menuDisplayed = false;
        break;

      case '5':
        useAutoThreshold = true;
        Serial.println(F("Auto-threshold mode ENABLED."));
        menuDisplayed = false;
        break;

      case '6':
        monitorLDR();
        menuDisplayed = false;
        break;

      default:
        Serial.println(F("[WARN] Invalid option."));
        menuDisplayed = false;
        break;
    }
  }
}
