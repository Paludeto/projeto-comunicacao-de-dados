/**
 * @file
 * @brief Receptor óptico para NRZ-L, NRZ-I e Manchester com ajuste de bit e verificação de CRC-8.
 * @details
 * Este módulo implementa o lado receptor de um enlace óptico simples utilizando um LDR
 * como sensor. O sinal recebido, proveniente de um LED modulando informação digital,
 * pode estar codificado em um dentre três esquemas de linha clássicos:
 *
 *  - NRZ-L (Non-Return to Zero – Level): o nível lógico da tensão/luz representa
 *    diretamente os bits '0' e '1'.
 *  - NRZ-I (Non-Return to Zero – Inverted): transições de nível representam bits '1'
 *    e a ausência de transição representa bits '0'.
 *  - Manchester: cada bit é representado por duas metades de período com uma transição
 *    obrigatória no meio (LOW→HIGH ou HIGH→LOW), incorporando clock ao próprio sinal.
 */

#define MSG_SIZE     64      ///< Tamanho máximo do buffer recebido (dados + "|CRC").
#define BIT_DURATION 100     ///< Duração nominal de um nível de bit (ms), usada como fallback.
#define LDR_PIN      A0      ///< Pino do LDR usado como entrada analógica.
#define THRESHOLD    400     ///< Limiar: acima disso é considerado nível lógico 1.

#include <string.h>

/// Buffer de bytes recebidos após decodificação de linha.
uint8_t received_bytes[MSG_SIZE];
/// Número de bytes efetivamente recebidos.
int     received_len   = 0;
/// Controle para exibição de menu via serial.
bool    hasMenu        = false;

/// Duração de bit estimada a partir do frame de sincronismo (em ms).
unsigned int bitDurationMs = BIT_DURATION;

// -------------------------------------------------------------------
// CRC
// -------------------------------------------------------------------

/**
 * @brief Calcula CRC-8 (polinômio 0x07) sobre um vetor de bytes.
 *
 * @param data Ponteiro para os dados.
 * @param len  Número de bytes considerados.
 * @return Valor do CRC-8.
 */
uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0x00;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1);
    }
  }
  return crc;
}

/**
 * @brief Converte um caractere hexadecimal em valor numérico.
 *
 * @param c Caractere ('0'–'9', 'A'–'F', 'a'–'f').
 * @return Valor de 0 a 15 ou 0xFF se inválido.
 */
uint8_t hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0xFF;
}

// -------------------------------------------------------------------
// IO
// -------------------------------------------------------------------

/**
 * @brief Lê o nível lógico a partir do LDR.
 *
 * @return 1 se analogRead > THRESHOLD, caso contrário 0.
 */
int readLevel() {
  return (analogRead(LDR_PIN) > THRESHOLD) ? 1 : 0;
}

/**
 * @brief Estima bitDurationMs a partir do frame de sincronismo.
 *
 * @details
 * Mede a duração de um nível (HIGH ou LOW) entre duas bordas do preâmbulo,
 * converte para ms e quantiza para {50, 100, 200} ms. Em seguida espera um
 * intervalo contínuo de LOW (GAP) ≥ 2 * bitDurationMs para caracterizar o fim
 * do frame de sincronismo e indicar prontidão para leitura do payload.
 */
void syncBitDuration() {
  Serial.println("Medindo duração do bit a partir do frame de sincronismo...");

  int last = readLevel();
  unsigned long t1 = 0, t2 = 0;

  // Espera primeira borda do frame
  while (readLevel() == last) {
    // busy-wait
  }
  last = readLevel();
  t1 = micros();

  // Espera a próxima borda (fim do pulso atual)
  while (readLevel() == last) {
    // busy-wait
  }
  t2 = micros();

  unsigned long dt = t2 - t1;   // duração de um nível (HIGH ou LOW) em us
  if (dt == 0) dt = (unsigned long)BIT_DURATION * 1000UL;

  // converte para ms com arredondamento
  float dt_ms_f = dt / 1000.0f;
  unsigned int ms_est = (unsigned int)(dt_ms_f + 0.5f);

  if (ms_est < 75) {
    bitDurationMs = 50;
  } else if (ms_est < 150) {
    bitDurationMs = 100;
  } else {
    bitDurationMs = 200;
  }

  Serial.print("Estimado bruto = ");
  Serial.print(ms_est);
  Serial.print(" ms, bitDurationMs quantizado = ");
  Serial.print(bitDurationMs);
  Serial.println(" ms");

  // Agora espera o GAP de LOW contínuo no final do frame de sync
  Serial.println("Aguardando GAP pós-sincronismo...");
  unsigned long lowStart = 0;

  while (true) {
    int lvl = readLevel();
    unsigned long nowMs = millis();

    if (lvl == 0) {
      if (lowStart == 0) {
        lowStart = nowMs;
      } else {
        if (nowMs - lowStart >= 2 * bitDurationMs) {
          Serial.println("GAP detectado, pronto para payload.");
          break;
        }
      }
    } else {
      lowStart = 0;
    }
  }
}

/**
 * @brief Aguarda a próxima borda para alinhar com o início do payload.
 *
 * @details
 * Detecta uma transição após o GAP e espera meio período de bit, posicionando
 * o ponto de amostragem aproximadamente no centro do primeiro bit útil.
 */
void waitForStart() {
  Serial.println("Aguardando início do payload...");
  int last = readLevel();

  while (true) {
    int now = readLevel();
    if (now != last) {
      delay(bitDurationMs / 2);
      Serial.println("Início detectado.");
      return;
    }
    last = now;
  }
}

// -------------------------------------------------------------------
// NRZ-L
// -------------------------------------------------------------------

/**
 * @brief Recebe bytes codificados em NRZ-L.
 *
 * @details
 * Em NRZ-L o nível representa diretamente o bit. Lê 8 amostras por byte,
 * espaçadas por bitDurationMs, reconstrói o byte e aplica v >>= 1 para
 * compensar alinhamento definido no transmissor. Para ao encontrar byte 0.
 */
void receiveNRZL() {
  Serial.println("NRZ-L...");
  received_len = 0;

  for (int i = 0; i < MSG_SIZE; i++) {
    uint8_t v = 0;

    for (int b = 7; b >= 0; b--) {
      int level = readLevel();
      v |= (level << b);
      delay(bitDurationMs);
    }

    // alinhamento original
    v >>= 1;
    received_bytes[i] = v;
    received_len++;

    if (v == 0) break;
  }
}

// -------------------------------------------------------------------
// NRZ-I
// -------------------------------------------------------------------

/**
 * @brief Recebe bytes codificados em NRZ-I.
 *
 * @details
 * Em NRZ-I, transição indica bit '1' e ausência de transição indica '0'.
 * O receptor compara o nível atual com o último nível (lastLevel) e
 * reconstroi o byte bit a bit, aplicando também v >>= 1 no final.
 */
void receiveNRZI() {
  Serial.println("NRZ-I...");
  received_len = 0;

  int lastLevel = 0;

  for (int i = 0; i < MSG_SIZE; i++) {
    uint8_t v = 0;

    for (int b = 7; b >= 0; b--) {
      int now = readLevel();
      int bit = (now != lastLevel) ? 1 : 0;
      v |= (bit << b);
      lastLevel = now;
      delay(bitDurationMs);
    }

    v >>= 1;
    received_bytes[i] = v;
    received_len++;

    if (v == 0) break;
  }
}

// -------------------------------------------------------------------
// Manchester
// -------------------------------------------------------------------

/**
 * @brief Recebe bytes codificados em Manchester.
 *
 * @details
 * Cada bit é representado por duas metades de período:
 *  - LOW→HIGH → bit '1'
 *  - HIGH→LOW → bit '0'
 * Leituras inconsistentes fora desses padrões são mapeadas para 0.
 */
void receiveManchester() {
  Serial.println("Manchester...");
  received_len = 0;

  for (int i = 0; i < MSG_SIZE; i++) {
    uint8_t v = 0;

    for (int b = 7; b >= 0; b--) {
      int first  = readLevel();
      delay(bitDurationMs);      // metade do bit
      int second = readLevel();

      int bit;
      if (first == 0 && second == 1)      bit = 1;
      else if (first == 1 && second == 0) bit = 0;
      else                                bit = 0; // padrão inválido

      v |= (bit << b);
      delay(bitDurationMs);      // outra metade
    }

    received_bytes[i] = v;
    received_len++;
    if (v == 0) break;
  }
}

// -------------------------------------------------------------------
// Output
// -------------------------------------------------------------------

/**
 * @brief Imprime a mensagem recebida em formato ASCII e texto.
 */
void printReceivedMessage() {
  Serial.print("ASCII: ");
  for (int i = 0; i < received_len; i++) {
    Serial.print((int)received_bytes[i]);
    Serial.print(' ');
  }
  Serial.println();

  Serial.print("Texto: ");
  for (int i = 0; i < received_len; i++) {
    if (received_bytes[i] == 0) break;
    Serial.print((char)received_bytes[i]);
  }
  Serial.println();
}

// -------------------------------------------------------------------
// Verificação de CRC
// -------------------------------------------------------------------

/**
 * @brief Verifica o CRC do frame recebido no formato payload + "|CC".
 *
 * @details
 * Assume que os dois últimos bytes não-nulos são dígitos hexadecimais do CRC
 * e o byte anterior é o separador '|'. Recalcula o CRC sobre o payload
 * (até antes de '|') e compara rx (recebido) com calc (calculado).
 */
void checkCRC() {
  int n = 0;
  while (n < MSG_SIZE && received_bytes[n] != 0) n++;

  if (n < 3) {
    Serial.println("Sem CRC.");
    return;
  }

  char p  = received_bytes[n - 3];
  char h1 = received_bytes[n - 2];
  char h2 = received_bytes[n - 1];

  if (p != '|') {
    Serial.println("Formato inválido.");
    return;
  }

  uint8_t hi = hexVal(h1);
  uint8_t lo = hexVal(h2);

  if (hi == 0xFF || lo == 0xFF) {
    Serial.println("CRC inválido.");
    return;
  }

  uint8_t rx   = (hi << 4) | lo;
  uint8_t calc = crc8(received_bytes, n - 3);

  Serial.print("CRC RX: 0x");
  Serial.println(rx, HEX);
  Serial.print("CRC CALC: 0x");
  Serial.println(calc, HEX);

  if (rx == calc) {
    Serial.println("CRC OK. Nenhuma correção necessária.");
    return;
  }
}

// -------------------------------------------------------------------
/**
 * @brief Inicializa a interface serial e o pino do LDR.
 */
void setup() {
  Serial.begin(9600);
  pinMode(LDR_PIN, INPUT);
}

// -------------------------------------------------------------------
/**
 * @brief Loop principal: seleciona o esquema de linha, recebe e verifica CRC.
 */
void loop() {
  if (!hasMenu) {
    Serial.println("Selecione modo:");
    Serial.println("1. NRZ-I");
    Serial.println("2. NRZ-L");
    Serial.println("3. Manchester");
    hasMenu = true;
  }

  if (Serial.available() > 0) {
    char op = Serial.read();
    if (op == '\r' || op == '\n') return;

    switch (op) {
      case '1':
        syncBitDuration();
        waitForStart();
        receiveNRZI();
        printReceivedMessage();
        checkCRC();
        hasMenu = false;
        break;

      case '2':
        syncBitDuration();
        waitForStart();
        receiveNRZL();
        printReceivedMessage();
        checkCRC();
        hasMenu = false;
        break;

      case '3':
        syncBitDuration();
        waitForStart();
        receiveManchester();
        printReceivedMessage();
        checkCRC();
        hasMenu = false;
        break;

      default:
        Serial.println("Opção inválida.");
        hasMenu = false;
        break;
    }
  }
}
