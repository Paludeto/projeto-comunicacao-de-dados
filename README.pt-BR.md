<div align="center">

# Arduino Optical Link

**Sistema de comunicação digital óptica ponto a ponto entre dois Arduinos utilizando um LED e um LDR.**

[![Licença: GPL v3](https://img.shields.io/badge/Licen%C3%A7a-GPLv3-blue.svg)](LICENSE)
[![Plataforma](https://img.shields.io/badge/Plataforma-Arduino%20Uno-00979D.svg?logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![Codificação](https://img.shields.io/badge/Codifica%C3%A7%C3%A3o-NRZ--L%20%7C%20NRZ--I%20%7C%20Manchester-orange.svg)](#esquemas-de-codifica%C3%A7%C3%A3o-de-linha)
[![Controle de Erro](https://img.shields.io/badge/Controle%20de%20Erro-CRC--8%20(0x07)-brightgreen.svg)](#enquadramento-e-controle-de-erro-crc-8)

[English](README.md) · **Português (BR)**

</div>

---

## Visão Geral

O **Arduino Optical Link** implementa uma camada física e de enlace educacional completa sobre luz visível utilizando componentes de baixo custo (um LED comum como transmissor e um fotorresistor LDR CdS como receptor).

Desenvolvido originalmente como projeto final da disciplina de **Comunicação de Dados**, o firmware demonstra conceitos fundamentais de telecomunicações na prática:

- **Três esquemas clássicos de codificação de linha:** `NRZ-I`, `NRZ-L` e `Manchester`
- **Receptor óptico autocalibrável:** ajuste automático de limiar do LDR conforme a luz ambiente com **histerese (Schmitt Trigger)** (além de calibração manual em 2 pontos e monitor ao vivo para alinhamento)
- **Sincronismo resistente à assimetria do LDR:** calcula a média de períodos completos (borda de subida a borda de subida) no preâmbulo de 8 pulsos, cancelando tempos desiguais de subida/descida do LDR e quantizando automaticamente a duração do bit para `50`, `100` ou `200 ms`
- **Rastreamento de fase (DPLL em borda de subida):** acompanha continuamente desvios de clock (tolerante a até ±0,5% de erro dos ressonadores cerâmicos do Arduino) em quadros completos de até 60 caracteres
- **Enquadramento ASCII e CRC-8 (`0x07`):** detecção de erros em todos os quadros e **correção inequívoca de erro de 1 bit por síndrome** para payloads de até 15 bytes, com modo integrado de injeção de erro no transmissor para demonstrações ao vivo
- **Suíte automatizada de testes no host:** compila os próprios sketches `.ino` diretamente com `g++` e valida 168 verificações ponta a ponta sobre um canal óptico simulado com filtro RC de LDR

---

## Arquitetura do Sistema

```text
┌───────────────────┐        Luz Visível         ┌───────────────────┐
│   TX  (Arduino)   │  ═══════ LED ═══════>      │   RX  (Arduino)   │
│  transmitter.ino  │          (LDR)             │   receiver.ino    │
└───────────────────┘                            └───────────────────┘

Fluxo TX:
  Entrada Serial ─► Validação ─► Enquadramento CRC-8 ─► Preâmbulo & Marcador ─► Codificador de Linha ─► LED (A0)

Fluxo RX:
  LDR (A0) ─► Schmitt Trigger ─► Auto-Limiar & Sincronismo ─► Decodificador DPLL ─► CRC-8 & Correção 1-Bit ─► Saída Serial
```

---

## Linha do Tempo da Camada Física

Toda transmissão segue uma temporização determinística com agendamento absoluto em microssegundos (`T` = `50`, `100` ou `200 ms`):

```text
Nível
HIGH |      ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐         ┌─┐   ┌──────────────┐
     |      │ │ │ │ │ │ │ │ │ │ │ │ │ │ │ │         │ │   │  Codificado  │
LOW  |──────┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─┘ └─────────┘ └───┤ Payload|CRC  ├────
     |<3T >|<────── 8 Pulsos de Sync ────>|<── 4T ──>|T│ T │ (MSB first)  │EOT
     Guarda     (Período = 2T cada)          GAP      Início
                                                     de Quadro
```

1. **Guarda Inicial (`3T` em LOW):** garante linha ociosa para medição da luz ambiente.
2. **Preâmbulo de Sincronismo (`8 × 2T`):** 8 pulsos alternados `HIGH`/`LOW`. O 1º pulso calibra automaticamente o limiar do LDR (`(ambiente + pico) / 2`) e a histerese; os pulsos seguintes medem períodos completos de borda de subida a borda de subida, cancelando a assimetria de resposta do LDR.
3. **GAP Pós-Sincronismo (`4T` contínuos em LOW):** sinaliza o encerramento do preâmbulo.
4. **Marcador de Início de Quadro (`1T` HIGH + `1T` LOW):** garante uma borda de subida nítida antes do bit 7 do primeiro byte, funcionando com qualquer caractere ASCII (incluindo dígitos, espaços e pontuação).
5. **Payload e CRC Codificados (`<payload>|<CC>`):** transmitidos do bit mais significativo (MSB) ao menos significativo (LSB), com ressincronização DPLL por borda de subida no receptor.
6. **Fim de Quadro (EOT):** byte terminador explícito `0x00` em NRZ-L e NRZ-I (mantendo o último nível de NRZ-I constante por `8T + 1T` antes de apagar o LED) ou silêncio contínuo em LOW no Manchester.

---

## Esquemas de Codificação de Linha

| Esquema | Bit `1` | Bit `0` | Duração por Bit | Fim de Quadro | Características |
| :--- | :--- | :--- | :---: | :--- | :--- |
| **NRZ-I** | Transição de nível (`0→1` ou `1→0`) | Sem transição (mantém nível) | `1T` por bit | Byte explícito `0x00` | Codificação diferencial; imune à inversão de polaridade |
| **NRZ-L** | `HIGH` (LED aceso) | `LOW` (LED apagado) | `1T` por bit | Byte explícito `0x00` | Mapeamento direto de nível lógico |
| **Manchester** | `LOW → HIGH` (subida no meio) | `HIGH → LOW` (descida no meio) | `2T` por bit (`T` por meio-bit) | Linha ociosa `LOW` | Transição garantida em cada bit; reporta violações de código |

---

## Enquadramento e Controle de Erro (CRC-8)

Os quadros trafegam em ASCII legível para facilitar a depuração no Monitor Serial:

```text
<payload>|<CC>
```

- **Tamanho máximo do payload:** `60` caracteres (`MSG_SIZE = 64`, reservando `|`, 2 dígitos hex e `\0`). O separador `|` não é permitido no payload e é rejeitado na entrada.
- **Polinômio gerador:** $G(x) = x^8 + x^2 + x + 1$ (`0x07`), valor inicial `0x00`, calculado sobre `<payload>` (CRC-8/SMBUS — vetor padrão `"123456789"` → `0xF4`).
- **Correção de erro de 1 bit:** como $G(x) = (x + 1)(x^7 + x^6 + x^5 + x^4 + x^3 + x^2 + 1)$ possui período matemático de **127 bits**, qualquer erro de 1 bit em payloads de até **15 bytes (120 bits)** gera uma síndrome de 8 bits única. Quando `CRC RX ≠ CRC CALC`:
  - Se `payloadLen ≤ 15` e a inversão de um único bit restaurar unicamente `crc8(payload) == rxCrc`, o receptor **corrige o bit automaticamente** e informa o byte e o bit corrigidos.
  - Se `payloadLen > 15` (síndrome ambígua) ou houver múltiplos bits corrompidos, o receptor **rejeita o quadro com segurança**, sem adivinhar.

---

## Hardware e Montagem

### Lista de Componentes

- 2× Arduino Uno (ou placas compatíveis com ATmega328P)
- 1× LED de alto brilho (qualquer cor visível; vermelho ou branco funcionam muito bem)
- 1× Resistor de `220 Ω` (limitador de corrente do LED)
- 1× LDR (fotorresistor CdS)
- 1× Resistor de `10 kΩ` (divisor de tensão do LDR)
- Protoboards e jumpers

### Diagramas de Ligação

**Transmissor (`transmitter/transmitter.ino`)**

```text
Arduino TX
  A0 ────[ 220 Ω ]────|>|──── GND
                      LED
```

**Receptor (`receiver/receiver.ino`)**

```text
Arduino RX
  5V ────[  LDR  ]────┬──── A0
                      │
                   [ 10 kΩ ]
                      │
                     GND
```

> **Dica:** Alinhe o LED diretamente em frente ao LDR a poucos centímetros de distância (um pequeno tubo de papel escuro ao redor do par aumenta bastante o contraste sob luz ambiente forte). Nesse divisor de tensão, maior luminosidade resulta em maior leitura analógica em `A0`.

---

## Como Usar

### 1. Envie os Sketches

1. Abra `transmitter/transmitter.ino` na **Arduino IDE** e faça upload no **Arduino TX**.
2. Abra `receiver/receiver.ino` na **Arduino IDE** e faça upload no **Arduino RX**.
3. Abra um **Monitor Serial** para cada placa em **`9600` baud** (fim de linha: **Nova-linha** ou **Ambos, NL e CR**).

### 2. Menus Seriais

**Menu do Transmissor:**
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

**Menu do Receptor:**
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

### 3. Passo a Passo Rápido

1. *(Opcional)* Alinhe o LED e o LDR usando a opção `6` no TX (**LED ON beacon**) e a opção `6` no RX (**Live LDR monitor**).
2. No **Receptor**, escolha a codificação `1`, `2` ou `3` — ele entrará em modo de escuta (envie qualquer tecla para cancelar a qualquer momento).
3. No **Transmissor**, escolha a mesma codificação `1`, `2` ou `3`, digite a mensagem e pressione **Enter**.
4. Acompanhe o receptor calibrar o limiar, detectar automaticamente a taxa (`50`/`100`/`200 ms`), decodificar o payload e validar o CRC-8.
5. *(Opcional)* Ative a opção `5` no TX (**1-bit error injection**) e envie uma mensagem curta (≤ 15 caracteres) para ver o receptor detectar a falha de CRC e recuperar a mensagem original automaticamente!

---

## Executando a Suíte de Testes (Host)

Você pode compilar e rodar a suíte completa de simulação ponta a ponta localmente com `g++` (C++17), sem precisar de hardware conectado:

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Itests tests/test_optical_link.cpp -o tests/test_optical_link
./tests/test_optical_link
```

Os testes compilam diretamente os sketches reais `transmitter/transmitter.ino` e `receiver/receiver.ino` e validam **168 asserções**, cobrindo:
- Vetor padrão CRC-8/SMBUS (`"123456789"` → `0xF4`)
- Todas as 3 codificações (`NRZ-I`, `NRZ-L`, `Manchester`) × todas as 3 taxas (`50`, `100`, `200 ms`)
- Casos extremos (1 byte, dígitos/pontuação no início, estresse no limite máximo de 59 bytes)
- Imperfeições físicas realistas: filtro RC assimétrico de LDR CdS (`τ_subida = 4 ms`, `τ_descida = 15 ms`), latência de `112 µs` do ADC do ATmega328P, ruído no ADC, ambiente muito iluminado e desvio de clock de `±0,5%` (`5000 ppm`)
- Correção de erro de 1 bit (≤ 15 bytes), rejeição segura de erros ambíguos (> 15 bytes) e multi-bit, e bloqueio do delimitador `|`

---

## Estrutura do Projeto

```text
arduino-optical-link/
├── transmitter/
│   └── transmitter.ino       # Firmware do Arduino transmissor
├── receiver/
│   └── receiver.ino          # Firmware do Arduino receptor
├── tests/
│   ├── Arduino.h             # Mock Arduino e simulador de canal óptico
│   └── test_optical_link.cpp # Suíte de testes ponta a ponta (168 verificações)
├── README.md                 # Documentação (Inglês - idioma padrão)
├── README.pt-BR.md           # Documentação (Português - BR)
├── .gitignore
└── LICENSE                   # GNU General Public License v3.0
```

---

## Equipe

- **Gabriel Paludeto** (Gerente de Projeto)
- **Gabriel Oliveira de Jesus**
- **Guilherme Giuliangeli Monteiro**
- **Julia Romanetto dos Santos**
- **Pedro Henrique Vogt Verolla**

---

## Licença

Este projeto está licenciado sob a **GNU General Public License v3.0** — veja o arquivo [LICENSE](LICENSE) para mais detalhes.
