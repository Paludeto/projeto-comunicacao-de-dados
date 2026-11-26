/**
 * @file transmitter.ino
 * @brief Optical digital transmitter supporting NRZ-L, NRZ-I, and Manchester line coding with CRC-8 framing.
 *
 * @details
 * Implements the transmitting side of a simple optical communication link between two Arduino boards
 * using an LED on pin LED_PIN (default: A0) and serial control at 9600 baud.
 *
 * Protocol Overview:
 *  1. Framing & Error Detection:
 *     - Messages are framed in ASCII as "<payload>|<CC>", where <CC> is the 2-digit uppercase
 *       hexadecimal CRC-8 over <payload> using polynomial G(x) = x^8 + x^2 + x + 1 (0x07), init 0x00.
 *  2. Synchronization Preamble:
 *     - Idle LOW guard (3 * T)
 *     - 8 alternating HIGH/LOW pulses of duration T each (period 2 * T) so the receiver can
 *       auto-calibrate its LDR threshold and measure the exact bit duration (50 / 100 / 200 ms)
 *       using rising-edge-to-rising-edge timing (cancelling LDR rise/fall asymmetry).
 *     - Post-sync continuous LOW gap (4 * T total after the 8th HIGH pulse).
 *  3. Start-of-Frame Marker:
 *     - 1-bit HIGH pulse followed by 1-bit LOW guard (2 * T total).
 *     - Ensures an unambiguous rising edge before byte 0 bit 7 regardless of the first payload byte
 *       (fixes alignment for leading-zero ASCII bytes such as digits, spaces, and punctuation).
 *  4. Line Coding (MSB-first per byte):
 *     - NRZ-I: Bit '1' toggles the line level; bit '0' maintains the current level.
 *              Ends with an explicit 0x00 terminator byte (constant level for 8*T + 1*T guard)
 *              before returning LED to LOW.
 *     - NRZ-L: Bit '1' -> HIGH, bit '0' -> LOW. Ends with an explicit 0x00 terminator byte.
 *     - Manchester (IEEE 802.3 / G.E. Thomas convention used here):
 *              Bit '1' -> LOW then HIGH (rising mid-bit transition, 2 * T per bit).
 *              Bit '0' -> HIGH then LOW (falling mid-bit transition, 2 * T per bit).
 *              Ends with idle LOW (line-code silence).
 *
 * Hardware Wiring (Arduino Uno):
 *   A0 --- [220 Ohm resistor] --- LED (+) --- LED (-) --- GND
 */

#include <Arduino.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

// ---------------------------------------------------------------------------
// Configuration Constants
// ---------------------------------------------------------------------------

#define LED_PIN              A0   ///< Output pin driving the transmitter LED (active HIGH).
#define SERIAL_BAUD          9600 ///< Serial Monitor baud rate.

#define MSG_SIZE             64   ///< Maximum framed buffer size including null terminator.
#define MAX_PAYLOAD_LEN      (MSG_SIZE - 4) ///< Max payload chars (reserves "|CC\0").

#define DEFAULT_BIT_MS       50   ///< Default bit (NRZ) / half-bit (Manchester) duration in ms.
#define SYNC_PULSE_COUNT     8    ///< Number of HIGH/LOW pulse pairs in the sync preamble.

// ---------------------------------------------------------------------------
// Module State (fixed buffers to avoid AVR heap fragmentation)
// ---------------------------------------------------------------------------

static char          rawMsg[MAX_PAYLOAD_LEN + 1];
static char          framedMsg[MSG_SIZE];
static uint8_t       txBuffer[MSG_SIZE];
static uint8_t       txLen            = 0;

static unsigned int  bitDurationMs    = DEFAULT_BIT_MS;
static bool          injectBitError   = false; ///< Optional demo mode: flips 1 bit in payload.
static bool          menuDisplayed    = false;

// ---------------------------------------------------------------------------
// CRC-8 (Polynomial: x^8 + x^2 + x + 1 -> 0x07, Init: 0x00)
// ---------------------------------------------------------------------------

/**
 * @brief Computes CRC-8 over a byte buffer using generator polynomial 0x07.
 *
 * @param data Pointer to the input bytes.
 * @param len  Number of bytes to process.
 * @return 8-bit CRC remainder.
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

// ---------------------------------------------------------------------------
// Precision Timing Helper
// ---------------------------------------------------------------------------

/**
 * @brief Advances an absolute microsecond deadline by stepUs and busy-waits without drift.
 *
 * Uses signed difference so 32-bit micros() wrap-around (~70 min) is handled safely.
 */
static inline void waitNextSlot(unsigned long &nextEdgeUs, unsigned long stepUs) {
  nextEdgeUs += stepUs;
  while ((long)(micros() - nextEdgeUs) < 0) {
    // Busy-wait for exact edge timing
  }
}

// ---------------------------------------------------------------------------
// Serial Input Helpers
// ---------------------------------------------------------------------------

/**
 * @brief Consumes only trailing CR/LF line-ending bytes left over from the previous serial read.
 */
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
 * @brief Reads a trimmed line of text from Serial into a fixed buffer.
 *
 * @param buf    Destination buffer.
 * @param maxLen Maximum characters to store (excluding null terminator).
 * @return Length of the trimmed string (0 if empty).
 */
static size_t readSerialLine(char *buf, size_t maxLen) {
  size_t idx = 0;
  bool truncated = false;

  while (true) {
    if (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        break;
      }
      if (idx < maxLen) {
        buf[idx++] = c;
      } else {
        truncated = true;
      }
    }
  }

  buf[idx] = '\0';

  // Trim leading whitespace
  size_t start = 0;
  while (buf[start] == ' ' || buf[start] == '\t') {
    start++;
  }
  if (start > 0) {
    memmove(buf, buf + start, idx - start + 1);
    idx -= start;
  }

  // Trim trailing whitespace
  while (idx > 0 && (buf[idx - 1] == ' ' || buf[idx - 1] == '\t')) {
    buf[--idx] = '\0';
  }

  if (truncated) {
    Serial.print(F("[WARN] Message exceeded "));
    Serial.print(maxLen);
    Serial.println(F(" characters and was truncated."));
  }

  return idx;
}

// ---------------------------------------------------------------------------
// Message Input & Framing
// ---------------------------------------------------------------------------

/**
 * @brief Prompts the user for a payload, validates it, computes CRC-8, and builds "<payload>|<CC>".
 *
 * @return true if a valid message was framed; false if cancelled.
 */
static bool receiveAndFrameMessage() {
  flushLineEnding();

  while (true) {
    Serial.println(F("Enter message to transmit (do not use '|', max 60 chars):"));

    size_t len = readSerialLine(rawMsg, MAX_PAYLOAD_LEN);
    if (len == 0) {
      Serial.println(F("[WARN] Empty message ignored. Please enter at least 1 character."));
      continue;
    }

    if (strchr(rawMsg, '|') != NULL) {
      Serial.println(F("[ERROR] Character '|' is reserved as frame delimiter. Please try again."));
      continue;
    }

    uint8_t crc = crc8((const uint8_t *)rawMsg, len);

    snprintf(framedMsg, sizeof(framedMsg), "%s|%02X", rawMsg, crc);
    txLen = (uint8_t)strlen(framedMsg);

    memset(txBuffer, 0, sizeof(txBuffer));
    memcpy(txBuffer, framedMsg, txLen);

    Serial.print(F("Payload      : \""));
    Serial.print(rawMsg);
    Serial.println(F("\""));

    Serial.print(F("Framed ASCII : \""));
    Serial.print(framedMsg);
    Serial.println(F("\""));

    Serial.print(F("CRC-8 (0x07) : 0x"));
    if (crc < 0x10) Serial.print('0');
    Serial.println(crc, HEX);

    // Optional single-bit error injection for testing CRC detection/correction
    if (injectBitError && len > 0) {
      // Flip LSB of the first payload byte AFTER CRC computation
      txBuffer[0] ^= 0x01;
      Serial.print(F("[TEST] Injected 1-bit error in byte 0, bit 0 (0x"));
      if ((uint8_t)framedMsg[0] < 0x10) Serial.print('0');
      Serial.print((uint8_t)framedMsg[0], HEX);
      Serial.print(F(" -> 0x"));
      if (txBuffer[0] < 0x10) Serial.print('0');
      Serial.print(txBuffer[0], HEX);
      Serial.println(F(")"));
    }

    Serial.print(F("ASCII bytes  : "));
    for (uint8_t i = 0; i < txLen; i++) {
      Serial.print(txBuffer[i]);
      Serial.print(' ');
    }
    Serial.println();
    return true;
  }
}

// ---------------------------------------------------------------------------
// Physical Layer: Sync Preamble, Start Marker & Line Encoders
// ---------------------------------------------------------------------------

/**
 * @brief Sends the synchronization preamble, LOW gap, and Start-of-Frame marker.
 *
 * Timeline:
 *  - Guard LOW        : 3 * T
 *  - Sync pulses      : 8 x (HIGH for T, LOW for T) -> last pulse's LOW merges into the gap
 *  - Extra GAP LOW    : 3 * T (total continuous LOW after 8th HIGH = 4 * T)
 *  - Start Marker     : HIGH for 1 * T, LOW for 1 * T
 *
 * Upon return, nextEdgeUs points to the exact start of payload bit 0, and LED is LOW.
 */
static void sendSyncAndStart(unsigned long &nextEdgeUs, unsigned long bitUs) {
  Serial.print(F("Sending sync preamble ("));
  Serial.print(bitDurationMs);
  Serial.println(F(" ms/slot)..."));

  digitalWrite(LED_PIN, LOW);
  nextEdgeUs = micros();

  // Initial idle guard (3 * T)
  waitNextSlot(nextEdgeUs, 3UL * bitUs);

  // 8 alternating HIGH/LOW pulses
  for (uint8_t i = 0; i < SYNC_PULSE_COUNT; i++) {
    digitalWrite(LED_PIN, HIGH);
    waitNextSlot(nextEdgeUs, bitUs);

    digitalWrite(LED_PIN, LOW);
    waitNextSlot(nextEdgeUs, bitUs);
  }

  // Remaining GAP LOW (1*T already elapsed above + 3*T here = 4*T continuous LOW)
  waitNextSlot(nextEdgeUs, 3UL * bitUs);

  // Start-of-Frame Marker: 1*T HIGH followed by 1*T LOW
  digitalWrite(LED_PIN, HIGH);
  waitNextSlot(nextEdgeUs, bitUs);

  digitalWrite(LED_PIN, LOW);
  waitNextSlot(nextEdgeUs, bitUs);
}

/**
 * @brief Transmits txBuffer encoded in NRZ-L (1 -> HIGH, 0 -> LOW) plus a 0x00 terminator byte.
 */
static void sendNRZL() {
  unsigned long bitUs = (unsigned long)bitDurationMs * 1000UL;
  unsigned long nextEdgeUs = 0;

  Serial.println(F("Transmitting via NRZ-L..."));
  sendSyncAndStart(nextEdgeUs, bitUs);

  // Transmit payload bytes plus explicit 0x00 terminator byte
  for (uint8_t i = 0; i <= txLen; i++) {
    uint8_t val = (i < txLen) ? txBuffer[i] : 0x00;

    for (int8_t b = 7; b >= 0; b--) {
      uint8_t bit = (val >> b) & 1U;
      digitalWrite(LED_PIN, bit ? HIGH : LOW);
      waitNextSlot(nextEdgeUs, bitUs);
    }
  }

  digitalWrite(LED_PIN, LOW);
  Serial.println(F("NRZ-L transmission complete."));
}

/**
 * @brief Transmits txBuffer encoded in NRZ-I (1 -> toggle level, 0 -> hold level) plus 0x00 terminator.
 */
static void sendNRZI() {
  unsigned long bitUs = (unsigned long)bitDurationMs * 1000UL;
  unsigned long nextEdgeUs = 0;

  Serial.println(F("Transmitting via NRZ-I..."));
  sendSyncAndStart(nextEdgeUs, bitUs);

  // Line is guaranteed LOW at the end of the Start-of-Frame marker
  int currentLevel = LOW;

  // Transmit payload bytes plus explicit 0x00 terminator byte (8 zero bits = constant level)
  for (uint8_t i = 0; i <= txLen; i++) {
    uint8_t val = (i < txLen) ? txBuffer[i] : 0x00;

    for (int8_t b = 7; b >= 0; b--) {
      uint8_t bit = (val >> b) & 1U;
      if (bit == 1) {
        currentLevel = (currentLevel == LOW) ? HIGH : LOW;
      }
      digitalWrite(LED_PIN, currentLevel);
      waitNextSlot(nextEdgeUs, bitUs);
    }
  }

  // Extra 1*T hold before releasing LED to LOW so RX finishes sampling the terminator cleanly
  waitNextSlot(nextEdgeUs, bitUs);

  digitalWrite(LED_PIN, LOW);
  Serial.println(F("NRZ-I transmission complete."));
}

/**
 * @brief Transmits txBuffer encoded in Manchester (1 -> LOW-HIGH, 0 -> HIGH-LOW) followed by idle LOW.
 */
static void sendManchester() {
  unsigned long halfBitUs = (unsigned long)bitDurationMs * 1000UL;
  unsigned long nextEdgeUs = 0;

  Serial.println(F("Transmitting via Manchester..."));
  sendSyncAndStart(nextEdgeUs, halfBitUs);

  for (uint8_t i = 0; i < txLen; i++) {
    uint8_t val = txBuffer[i];

    for (int8_t b = 7; b >= 0; b--) {
      uint8_t bit = (val >> b) & 1U;

      if (bit == 1) {
        // Bit '1': LOW -> HIGH (rising mid-bit transition)
        digitalWrite(LED_PIN, LOW);
        waitNextSlot(nextEdgeUs, halfBitUs);
        digitalWrite(LED_PIN, HIGH);
        waitNextSlot(nextEdgeUs, halfBitUs);
      } else {
        // Bit '0': HIGH -> LOW (falling mid-bit transition)
        digitalWrite(LED_PIN, HIGH);
        waitNextSlot(nextEdgeUs, halfBitUs);
        digitalWrite(LED_PIN, LOW);
        waitNextSlot(nextEdgeUs, halfBitUs);
      }
    }
  }

  // Idle LOW signals End-of-Frame (16+ half-bits of silence = all (0,0) pairs)
  digitalWrite(LED_PIN, LOW);
  Serial.println(F("Manchester transmission complete."));
}

// ---------------------------------------------------------------------------
// Configuration & Calibration Helpers
// ---------------------------------------------------------------------------

/**
 * @brief Allows changing the bit/half-bit duration among {50, 100, 200} ms.
 */
static void configureBitDuration() {
  flushLineEnding();
  Serial.println(F("Select bit/slot duration:"));
  Serial.println(F("  1. 50 ms  (Fast)"));
  Serial.println(F("  2. 100 ms (Medium)"));
  Serial.println(F("  3. 200 ms (Slow / high-noise environments)"));

  while (Serial.available() == 0) {
    // Wait for selection
  }
  char c = (char)Serial.read();
  flushLineEnding();

  switch (c) {
    case '1': bitDurationMs = 50;  break;
    case '2': bitDurationMs = 100; break;
    case '3': bitDurationMs = 200; break;
    default:
      Serial.println(F("[WARN] Invalid choice; keeping current bit duration."));
      return;
  }

  Serial.print(F("Bit duration set to "));
  Serial.print(bitDurationMs);
  Serial.println(F(" ms."));
}

/**
 * @brief Keeps the transmitter LED steady ON until any serial key is pressed (for RX LDR calibration).
 */
static void ledCalibrationBeacon() {
  flushLineEnding();
  digitalWrite(LED_PIN, HIGH);
  Serial.println(F("LED is ON for receiver LDR calibration. Send any character to turn OFF..."));

  while (Serial.available() == 0) {
    // Hold LED ON
  }
  Serial.read();
  flushLineEnding();
  digitalWrite(LED_PIN, LOW);
  Serial.println(F("LED turned OFF."));
}

// ---------------------------------------------------------------------------
// Arduino Entry Points
// ---------------------------------------------------------------------------

static void printMenu() {
  Serial.println();
  Serial.println(F("=========================================="));
  Serial.println(F("       OPTICAL LINK - TRANSMITTER         "));
  Serial.println(F("=========================================="));
  Serial.print(F(" Bit duration: "));
  Serial.print(bitDurationMs);
  Serial.print(F(" ms | Error injection: "));
  Serial.println(injectBitError ? F("ON") : F("OFF"));
  Serial.println(F("------------------------------------------"));
  Serial.println(F(" 1. Transmit with NRZ-I"));
  Serial.println(F(" 2. Transmit with NRZ-L"));
  Serial.println(F(" 3. Transmit with Manchester"));
  Serial.println(F(" 4. Set bit duration (50 / 100 / 200 ms)"));
  Serial.println(F(" 5. Toggle 1-bit error injection (CRC test)"));
  Serial.println(F(" 6. LED ON beacon (for RX LDR calibration)"));
  Serial.println(F("=========================================="));
  Serial.println(F("Select an option:"));
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(SERIAL_BAUD);
}

void loop() {
  if (!menuDisplayed) {
    printMenu();
    menuDisplayed = true;
  }

  if (Serial.available() > 0) {
    char option = (char)Serial.read();
    if (option == '\r' || option == '\n') {
      return;
    }

    switch (option) {
      case '1':
        if (receiveAndFrameMessage()) {
          sendNRZI();
        }
        menuDisplayed = false;
        break;

      case '2':
        if (receiveAndFrameMessage()) {
          sendNRZL();
        }
        menuDisplayed = false;
        break;

      case '3':
        if (receiveAndFrameMessage()) {
          sendManchester();
        }
        menuDisplayed = false;
        break;

      case '4':
        configureBitDuration();
        menuDisplayed = false;
        break;

      case '5':
        injectBitError = !injectBitError;
        Serial.print(F("1-bit error injection is now "));
        Serial.println(injectBitError ? F("ENABLED.") : F("DISABLED."));
        menuDisplayed = false;
        break;

      case '6':
        ledCalibrationBeacon();
        menuDisplayed = false;
        break;

      default:
        Serial.println(F("[WARN] Invalid option."));
        menuDisplayed = false;
        break;
    }
  }
}
