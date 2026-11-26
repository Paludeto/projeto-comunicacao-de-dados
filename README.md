<div align="center">

# Arduino Optical Link

**Point-to-point optical digital communication system between two Arduino boards using an LED and an LDR.**

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Arduino%20Uno-00979D.svg?logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![Line Coding](https://img.shields.io/badge/Encoding-NRZ--L%20%7C%20NRZ--I%20%7C%20Manchester-orange.svg)](#line-coding-schemes)
[![Error Control](https://img.shields.io/badge/Error%20Control-CRC--8%20(0x07)-brightgreen.svg)](#framing--crc-8-error-control)

**English** · [Português (BR)](README.pt-BR.md)

</div>

---

## Overview

**Arduino Optical Link** implements a complete, educational physical and data-link layer over visible light using low-cost hobbyist components (a standard LED as transmitter and a CdS LDR photoresistor as receiver).

Built originally as a final project for a **Data Communications** course, the firmware demonstrates core telecommunication concepts in practice:

- **Three classic line coding schemes:** `NRZ-I`, `NRZ-L`, and `Manchester`
- **Self-calibrating optical receiver:** automatic ambient-light LDR threshold calibration with **Schmitt-trigger hysteresis** (plus manual 2-point calibration and live alignment monitor)
- **Asymmetry-cancelling clock sync:** averages full periods (rising edge to rising edge) over an 8-pulse preamble to cancel asymmetric LDR rise/fall response times and automatically quantize bit duration to `50`, `100`, or `200 ms`
- **Rising-edge DPLL phase tracking:** continuously tracks clock drift (tolerant to ±0.5% Arduino ceramic resonator skew) across full 60-character frames
- **ASCII framing & CRC-8 (`0x07`):** error detection on every frame plus **unambiguous single-bit syndrome error correction** for payloads up to 15 bytes, paired with a built-in TX error-injection mode for live demonstrations
- **Host-side optical channel test suite:** compiles both real `.ino` sketches directly with `g++` and validates 168 end-to-end test assertions over a simulated RC-filtered LDR channel

---

## System Architecture

```text
┌───────────────────┐       Visible Light        ┌───────────────────┐
│   TX  (Arduino)   │  ═══════ LED ═══════>      │   RX  (Arduino)   │
│  transmitter.ino  │          (LDR)             │   receiver.ino    │
└───────────────────┘                            └───────────────────┘

TX Pipeline:
  Serial Input ─► Validation ─► CRC-8 Framing ─► Sync Preamble & Start Marker ─► Line Encoder ─► LED (A0)

RX Pipeline:
  LDR (A0) ─► Schmitt Trigger ─► Auto-Threshold & Period Sync ─► DPLL Line Decoder ─► CRC-8 Verify & 1-Bit Fix ─► Serial Output
```

---

## Physical-Layer Frame Timeline

Every transmission follows a deterministic timing structure using microsecond-accurate slot scheduling (`T` = `50`, `100`, or `200 ms`):

```text
Level
HIGH |      ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐         ┌─┐   ┌─────────────┐
     |      │ │ │ │ │ │ │ │ │ │ │ │ │ │ │ │         │ │   │  Line-Coded │
LOW  |──────┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─────────┘ └───┤ Payload|CRC ├─────
     |<3T >|<────── 8 Sync Pulses ──────>|<── 4T ──>|T│ T │ (MSB first) │ EOT
      Guard     (Period = 2T each)          GAP      Start
                                                    Marker
```

1. **Idle Guard (`3T` LOW):** ensures a clean baseline for ambient light sampling.
2. **Sync Preamble (`8 × 2T`):** 8 alternating `HIGH`/`LOW` pulses. Pulse 1 auto-calibrates the receiver's LDR threshold (`(ambient + peak) / 2`) and hysteresis; subsequent pulses allow rising-edge-to-rising-edge period averaging so asymmetric LDR rise/fall times cancel out identically.
3. **Post-Sync GAP (`4T` continuous LOW):** signals the end of the preamble.
4. **Start-of-Frame Marker (`1T` HIGH + `1T` LOW):** guarantees a sharp rising edge before byte 0 bit 7 regardless of payload content (supporting all ASCII characters including digits, spaces, and punctuation).
5. **Line-Coded Payload & CRC (`<payload>|<CC>`):** transmitted MSB-first per byte with rising-edge DPLL resynchronization on the receiver.
6. **End-of-Frame (EOT):** explicit `0x00` terminator byte in NRZ-L and NRZ-I (holding NRZ-I's final level steady for `8T + 1T` before releasing the LED to LOW), or continuous idle LOW in Manchester.

---

## Line Coding Schemes

| Scheme | Bit `1` | Bit `0` | Slot Duration | End-of-Frame | Characteristics |
| :--- | :--- | :--- | :---: | :--- | :--- |
| **NRZ-I** | Level transition (`0→1` or `1→0`) | No transition (hold level) | `1T` per bit | Explicit `0x00` byte | Differential coding; immune to polarity inversion |
| **NRZ-L** | `HIGH` (LED ON) | `LOW` (LED OFF) | `1T` per bit | Explicit `0x00` byte | Simplest level mapping; direct bit representation |
| **Manchester** | `LOW → HIGH` (rising mid-bit) | `HIGH → LOW` (falling mid-bit) | `2T` per bit (`T` per half-bit) | Idle `LOW` line | Guaranteed mid-bit transition; flags line-code violations |

---

## Framing & CRC-8 Error Control

Frames are encoded in printable ASCII for straightforward serial debugging:

```text
<payload>|<CC>
```

- **Max payload length:** `60` characters (`MSG_SIZE = 64`, reserving `|`, 2 hex digits, and `\0`). The delimiter `|` is disallowed inside the payload and rejected on input.
- **Generator polynomial:** $G(x) = x^8 + x^2 + x + 1$ (`0x07`), initial value `0x00`, computed over `<payload>` (CRC-8/SMBUS — standard check vector `"123456789"` → `0xF4`).
- **Single-bit error correction:** because $G(x) = (x + 1)(x^7 + x^6 + x^5 + x^4 + x^3 + x^2 + 1)$ has a mathematical period of **127 bits**, every single-bit error within a payload of up to **15 bytes (120 bits)** produces a unique non-zero 8-bit syndrome. When `CRC RX ≠ CRC CALC`:
  - If `payloadLen ≤ 15` and a single bit flip uniquely restores `crc8(payload) == rxCrc`, the receiver **automatically corrects the bit** and reports its exact byte and bit index.
  - If `payloadLen > 15` (ambiguous syndrome period) or multiple bits are corrupted, the receiver **rejects the frame safely** without guessing.

---

## Hardware & Wiring

### Bill of Materials

- 2× Arduino Uno (or compatible ATmega328P boards)
- 1× High-brightness LED (any visible color; red or white works well)
- 1× `220 Ω` resistor (current limiting for the LED)
- 1× LDR (CdS photoresistor)
- 1× `10 kΩ` resistor (voltage divider for the LDR)
- Breadboards and jumper wires

### Circuit Diagrams

**Transmitter (`transmitter/transmitter.ino`)**

```text
Arduino TX
  A0 ────[ 220 Ω ]────|>|──── GND
                      LED
```

**Receiver (`receiver/receiver.ino`)**

```text
Arduino RX
  5V ────[  LDR  ]────┬──── A0
                      │
                   [ 10 kΩ ]
                      │
                     GND
```

> **Tip:** Point the LED directly toward the LDR a few centimeters apart (an opaque paper tube around the pair greatly improves contrast under bright room lighting). This voltage divider increases the ADC voltage on `A0` as light intensity increases.

---

## Getting Started

### 1. Upload the Sketches

1. Open `transmitter/transmitter.ino` in the **Arduino IDE** and upload it to the **TX Arduino**.
2. Open `receiver/receiver.ino` in the **Arduino IDE** and upload it to the **RX Arduino**.
3. Open a **Serial Monitor** for each board at **`9600` baud** (line ending: **Newline** or **Both NL & CR**).

### 2. Serial Menus

**Transmitter Menu:**
```text
==========================================
       OPTICAL LINK - TRANSMITTER
==========================================
 Bit duration: 50 ms | Error injection: OFF
------------------------------------------
 1. Transmit with NRZ-I
 2. Transmit with NRZ-L
 3. Transmit with Manchester
 4. Set bit duration (50 / 100 / 200 ms)
 5. Toggle 1-bit error injection (CRC test)
 6. LED ON beacon (for RX LDR calibration)
==========================================
```

**Receiver Menu:**
```text
==========================================
         OPTICAL LINK - RECEIVER
==========================================
 Threshold: AUTO (last=400)
------------------------------------------
 1. Receive with NRZ-I
 2. Receive with NRZ-L
 3. Receive with Manchester
 4. Calibrate LDR threshold manually
 5. Switch to AUTO threshold mode
 6. Live LDR alignment monitor
==========================================
```

### 3. Quick Transmission Walkthrough

1. *(Optional)* Align the LED and LDR using TX option `6` (**LED ON beacon**) and RX option `6` (**Live LDR monitor**).
2. On the **Receiver**, choose encoding `1`, `2`, or `3` — it enters listening mode (send any key to cancel at any time).
3. On the **Transmitter**, choose the matching encoding `1`, `2`, or `3`, type your message, and press **Enter**.
4. Watch the receiver lock onto the preamble, auto-detect the bit rate (`50`/`100`/`200 ms`), decode the payload, and verify CRC-8.
5. *(Optional)* Enable TX option `5` (**1-bit error injection**) and transmit a short message (≤ 15 chars) to watch the receiver detect the CRC mismatch and automatically recover the original message!

---

## Running the Host Test Suite

You can compile and run the full end-to-end simulation test suite locally with `g++` (C++17) without any Arduino hardware connected:

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Itests tests/test_optical_link.cpp -o tests/test_optical_link
./tests/test_optical_link
```

The test harness compiles the actual `transmitter/transmitter.ino` and `receiver/receiver.ino` sketches and verifies **168 assertions**, covering:
- Standard CRC-8/SMBUS test vector (`"123456789"` → `0xF4`)
- All 3 encodings (`NRZ-I`, `NRZ-L`, `Manchester`) × all 3 rates (`50`, `100`, `200 ms`)
- Edge-case payloads (single byte, leading digits/punctuation, 59-byte max-length stress test)
- Realistic physical impairments: asymmetric CdS LDR RC filter (`τ_rise = 4 ms`, `τ_fall = 15 ms`), `112 µs` ATmega328P ADC latency, ADC noise, bright ambient lighting, and `±0.5%` (`5000 ppm`) ceramic resonator clock skew
- Single-bit error correction (≤ 15 bytes), safe rejection of ambiguous (> 15 bytes) and multi-bit errors, and `|` delimiter validation

---

## Project Structure

```text
arduino-optical-link/
├── transmitter/
│   └── transmitter.ino       # Arduino transmitter firmware
├── receiver/
│   └── receiver.ino          # Arduino receiver firmware
├── tests/
│   ├── Arduino.h             # Host-side Arduino & optical channel simulator
│   └── test_optical_link.cpp # End-to-end verification suite (168 checks)
├── README.md                 # Documentation (English - default)
├── README.pt-BR.md           # Documentation (Portuguese - BR)
├── .gitignore
└── LICENSE                   # GNU General Public License v3.0
```

---

## Team

- **Gabriel Paludeto** (Project Manager)
- **Gabriel Oliveira de Jesus**
- **Guilherme Giuliangeli Monteiro**
- **Julia Romanetto dos Santos**
- **Pedro Henrique Vogt Verolla**

---

## License

This project is licensed under the **GNU General Public License v3.0** — see [LICENSE](LICENSE) for details.
