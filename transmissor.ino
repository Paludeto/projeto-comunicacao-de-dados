/**
 * @file
 * @brief Transmissor óptico com codificação NRZ-L, NRZ-I e Manchester e detecção de erro via CRC-8.
 *
 * @details
 * Este firmware implementa:
 *  - Leitura de uma mensagem textual via porta serial.
 *  - Enquadramento com campo de verificação de erro na forma "mensagem|CC",
 *    em que "CC" é o CRC-8 em hexadecimal (2 dígitos, 8 bits).
 *  - Cálculo do CRC-8 usando o polinômio gerador x^8 + x^2 + x + 1 (0x07) em GF(2),
 *    modelo clássico de detecção de erros em enlaces seriais.
 *  - Codificação da mensagem em três esquemas de linha:
 *      • NRZ-L (Non-Return to Zero – Level): o nível lógico representa diretamente o bit.
 *      • NRZ-I (Non-Return to Zero – Inverted): transição indica bit '1'; ausência de transição indica '0'.
 *      • Manchester (codificação bifásica): cada bit é representado por uma transição no meio do intervalo de bit.
 *  - Envio de um frame de sincronismo (preâmbulo) composto por um trem de pulsos
 *    para permitir que o receptor estime a duração do bit e ajuste o limiar de detecção.
 *
 * A transmissão é feita com um LED conectado ao pino LED_PIN e a comunicação
 * de controle/entrada de texto é realizada via interface serial (USB/Serial do Arduino).
 */

#define MSG_SIZE     64   ///< Tamanho máximo do buffer de payload + "|CRC" (em bytes).
#define LED_PIN      A0   ///< Pino analógico utilizado como saída digital para o LED transmissor.
#define BIT_DURATION 50   ///< Duração de um "meio-bit" em Manchester e de um bit completo em NRZ (ms).

/// Buffer com a mensagem original digitada pelo usuário (sem CRC).
String  raw_msg      = "";
/// Buffer com a mensagem enquadrada no formato "mensagem|CRC".
String  framed_msg   = "";
/// Vetor que armazena a mensagem enquadrada em forma de bytes ASCII para transmissão.
uint8_t encoded_msg[MSG_SIZE];
/// Opção de codificação escolhida pelo usuário no menu (NRZ-I, NRZ-L ou Manchester).
char    option       = '0';
/// Flag para controlar se o menu já foi exibido no loop principal.
bool    hasMenu      = false;
/// Comprimento efetivo da mensagem a ser transmitida (em bytes).
int     msg_len      = 0;

/**
 * @brief Calcula o CRC-8 de um vetor de bytes.
 *
 * @details
 * Implementa o algoritmo de CRC-8 usando o polinômio gerador:
 *
 *   G(x) = x⁸ + x² + x + 1  →  0x07
 *
 * O cálculo é feito em aritmética de campo finito GF(2), onde:
 *  - Soma é implementada como operação XOR.
 *  - Multiplicação por x corresponde a deslocamento à esquerda.
 *
 * O algoritmo varre cada byte do payload, incorporando-o ao registrador de
 * 8 bits (crc) e realizando, para cada bit, a divisão polinomial: caso o bit
 * mais significativo esteja em '1', é feita a operação de realimentação
 * crc = (crc << 1) ^ 0x07; caso contrário, apenas desloca.
 *
 * @param data Ponteiro para o vetor de dados (payload) sobre o qual o CRC será calculado.
 * @param len  Número de bytes válidos no vetor data.
 * @return Valor do CRC-8 calculado (8 bits).
 */
uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0x00;

  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];  // Entrada do byte no registrador de CRC (XOR com o acumulador)

    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x80) {
        // Se o bit mais significativo é 1, desloca e aplica o polinômio (realimentação)
        crc = (crc << 1) ^ 0x07;
      } else {
        // Caso contrário, apenas desloca (multiplica por x em GF(2))
        crc <<= 1;
      }
    }
  }
  return crc;
}

/**
 * @brief Calcula o CRC-8 de um objeto String.
 *
 * @details
 * Conversão direta da lógica de crc8() para trabalhar com o tipo String do Arduino.
 * Cada caractere (char) é interpretado como um byte do payload. A ideia teórica é
 * a mesma: realizar a divisão polinomial em GF(2) sobre a sequência de bytes da
 * mensagem.
 *
 * @param s Referência constante para a String contendo o payload.
 * @return Valor do CRC-8 calculado (8 bits).
 */
uint8_t crc8_string(const String &s) {
  uint8_t crc = 0x00;

  for (uint8_t i = 0; i < s.length(); i++) {
    crc ^= (uint8_t)s[i];

    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x80) {
        crc = (crc << 1) ^ 0x07;
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

/**
 * @brief Inicializa hardware do transmissor.
 *
 * @details
 * Configura o pino do LED como saída digital e garante nível baixo inicial
 * (linha ociosa). Também inicializa a interface serial, que será usada para:
 *  - Entrada de mensagem (payload).
 *  - Seleção do esquema de codificação.
 *  - Exibição de mensagens de depuração e confirmação.
 */
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(9600);
}

/**
 * @brief Lê a mensagem do usuário via serial e monta o frame com CRC.
 *
 * @details
 * Fluxo de operação:
 *  1. Solicita ao usuário uma mensagem textual, sem o caractere separador '|'.
 *  2. Aguarda até que uma linha seja recebida (terminada em '\n').
 *  3. Limita o tamanho da mensagem para evitar estouro do buffer, reservando
 *     espaço para o separador '|' e dois dígitos hexadecimais do CRC.
 *  4. Calcula o CRC-8 sobre a string recebida.
 *  5. Converte o CRC em uma representação ASCII hexadecimal de 2 dígitos.
 *  6. Enquadra a mensagem no formato:
 *        framed_msg = "<payload>|<CC>"
 *     onde <CC> é o CRC em hexadecimal.
 *
 * Do ponto de vista de protocolo, este enquadramento separa o campo de dados
 * do campo de verificação de erro, permitindo ao receptor recalcular o CRC
 * sobre o payload e comparar com o valor recebido, detectando erros de transmissão.
 */
void receiveMessage() {
  raw_msg    = "";
  framed_msg = "";

  Serial.println("Digite a sua mensagem (não use '|'):");

  // Leitura bloqueante até receber pelo menos uma linha não vazia
  while (raw_msg.length() == 0) {
    if (Serial.available() > 0) {
      raw_msg = Serial.readStringUntil('\n');
      raw_msg.trim(); // Remove espaços e quebras de linha nas extremidades
    }
  }

  // Garante que haja espaço para '|', 2 dígitos HEX e o terminador '\0'
  if (raw_msg.length() > MSG_SIZE - 4) {
    raw_msg = raw_msg.substring(0, MSG_SIZE - 4);
  }

  Serial.print("Mensagem recebida: \"");
  Serial.print(raw_msg);
  Serial.println("\"");

  // Cálculo do CRC sobre o payload
  uint8_t crc = crc8_string(raw_msg);

  // Conversão do CRC para string hexadecimal de 2 dígitos
  char crcStr[3];
  sprintf(crcStr, "%02X", crc);

  // Montagem do frame: payload + separador + CRC em HEX
  framed_msg = raw_msg + "|" + String(crcStr);

  Serial.print("Mensagem enquadrada: \"");
  Serial.print(framed_msg);
  Serial.println("\"");

  Serial.print("CRC (hex): 0x");
  Serial.println(crcStr);
}

/**
 * @brief Codifica a mensagem enquadrada em um vetor de bytes ASCII para transmissão.
 *
 * @details
 * Cada caractere do frame "mensagem|CRC" é convertido em seu código ASCII
 * correspondente e armazenado em encoded_msg. Este vetor será percorrido
 * bit a bit pelas rotinas de linha (NRZ-L, NRZ-I, Manchester) para gerar
 * o sinal elétrico/óptico.
 *
 * Ao final, o vetor é preenchido com zeros a partir de msg_len, servindo
 * como marcador de fim de dados (val == 0 indica término).
 */
void encodeMessage() {
  Serial.println("Codificando a mensagem (payload + |CRC) no formato ASCII...");

  msg_len = framed_msg.length();
  if (msg_len > MSG_SIZE - 1) msg_len = MSG_SIZE - 1;

  // Conversão de cada caractere para seu respectivo byte ASCII
  for (int i = 0; i < msg_len; i++) {
    encoded_msg[i] = (uint8_t)framed_msg[i];
    Serial.print(encoded_msg[i]);
    Serial.print(' ');
  }

  Serial.println();

  // Terminador lógico do vetor de dados
  encoded_msg[msg_len] = 0;

  // Zera o restante do buffer para evitar lixo
  for (int i = msg_len + 1; i < MSG_SIZE; i++) {
    encoded_msg[i] = 0;
  }
}

/**
 * @brief Envia um frame de sincronismo (preâmbulo) pelo LED.
 *
 * @details
 * O frame de sincronismo é formado por um trem de pulsos de período fixo:
 *  - A linha é mantida em nível baixo por um intervalo inicial (folga).
 *  - Em seguida, são gerados N pulsos HIGH/LOW com duração BIT_DURATION cada.
 *  - Após o trem de pulsos, é mantido um intervalo em LOW antes do payload.
 *
 * Do ponto de vista da teoria de comunicação:
 *  - Este preâmbulo permite ao receptor medir a duração média de um bit,
 *    compensar variações de clock e ajustar temporização de amostragem.
 *  - Também pode ser usado para calibrar o limiar de decisão do detector
 *    (por exemplo, em um LDR com fotodiodo/fototransistor).
 */
void sendSyncFrame() {
  Serial.println("Enviando frame de sincronismo...");

  // Garante nível baixo antes do preâmbulo
  digitalWrite(LED_PIN, LOW);
  delay(3 * BIT_DURATION);

  // Trem de pulsos de período 2 * BIT_DURATION (HIGH + LOW)
  for (int i = 0; i < 8; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(BIT_DURATION);
    digitalWrite(LED_PIN, LOW);
    delay(BIT_DURATION);
  }

  // Folga em LOW antes do início do payload
  digitalWrite(LED_PIN, LOW);
  delay(3 * BIT_DURATION);

  Serial.println("Fim do sincronismo.");
}

/**
 * @brief Transmite a mensagem codificada em NRZ-L.
 *
 * @details
 * Em NRZ-L (Non-Return to Zero – Level):
 *  - O bit '1' é representado por um nível de tensão (por exemplo, HIGH).
 *  - O bit '0' é representado por outro nível (por exemplo, LOW).
 *  - Não há retorno a um nível neutro entre bits.
 *
 * Aqui, para cada byte do vetor encoded_msg:
 *  - Percorre-se os bits do mais significativo (MSB) ao menos significativo (LSB).
 *  - Para cada bit, o LED é colocado em HIGH se bit == 1, ou LOW se bit == 0.
 *  - Cada bit é mantido por BIT_DURATION milissegundos.
 *
 * Antes do payload, é enviado um frame de sincronismo que auxilia o receptor
 * a se alinhar temporalmente com o início do fluxo de bits.
 */
void sendNRZL() {
  Serial.println("Transmitindo em NRZ-L no LED...");

  // Envia preâmbulo de sincronismo
  sendSyncFrame();

  // Pequena folga em LOW antes do primeiro bit do payload
  digitalWrite(LED_PIN, LOW);
  delay(BIT_DURATION);

  for (int i = 0; i < MSG_SIZE; i++) {
    uint8_t val = encoded_msg[i];
    if (val == 0) break; // Fim lógico dos dados

    for (int b = 7; b >= 0; b--) {
      uint8_t bit = (val >> b) & 1;

      // Em NRZ-L, o nível reflete diretamente o valor do bit
      digitalWrite(LED_PIN, bit ? HIGH : LOW);
      delay(BIT_DURATION);
    }
  }

  digitalWrite(LED_PIN, LOW);
  Serial.println("Fim da transmissão NRZ-L.");
}

/**
 * @brief Transmite a mensagem codificada em NRZ-I.
 *
 * @details
 * Em NRZ-I (Non-Return to Zero – Inverted):
 *  - O bit '1' é representado por uma transição de nível (LOW→HIGH ou HIGH→LOW).
 *  - O bit '0' é representado pela ausência de transição (nível é mantido).
 *
 * Este esquema é útil para combater a ausência de bordas em longas sequências
 * de bits '1' ou '0', pois a presença de transições fornece timing ao receptor.
 *
 * Implementação:
 *  - Mantém-se uma variável currentLevel representando o estado atual da linha.
 *  - Para cada bit:
 *      • Se for '1', inverte-se currentLevel.
 *      • Se for '0', currentLevel é mantido.
 *  - O LED é configurado conforme currentLevel e mantido por BIT_DURATION ms.
 */
void sendNRZI() {
  Serial.println("Transmitindo em NRZ-I no LED...");

  // Envia preâmbulo de sincronismo
  sendSyncFrame();

  int currentLevel = LOW;

  // Garante estado inicial e folga
  digitalWrite(LED_PIN, LOW);
  delay(BIT_DURATION);

  for (int i = 0; i < MSG_SIZE; i++) {
    uint8_t val = encoded_msg[i];
    if (val == 0) break; // Fim lógico dos dados

    for (int b = 7; b >= 0; b--) {
      uint8_t bit = (val >> b) & 1;

      // Em NRZ-I, bit '1' provoca transição de nível; bit '0' mantém o nível
      if (bit == 1) {
        currentLevel = (currentLevel == LOW) ? HIGH : LOW;
      }

      digitalWrite(LED_PIN, currentLevel);
      delay(BIT_DURATION);
    }
  }

  digitalWrite(LED_PIN, LOW);
  Serial.println("Fim da transmissão NRZ-I.");
}

/**
 * @brief Transmite a mensagem codificada em Manchester.
 *
 * @details
 * Na codificação Manchester (também conhecida como codificação bifásica):
 *  - Cada bit é representado por uma transição no meio do intervalo de bit.
 *  - Uma convenção comum (adotada aqui) é:
 *      • Bit '1' → sequência LOW–HIGH (transição de subida no meio do bit).
 *      • Bit '0' → sequência HIGH–LOW (transição de descida no meio do bit).
 *
 * Consequências teóricas:
 *  - O sinal possui componente de clock embutida, facilitando a recuperação
 *    de temporização no receptor.
 *  - A densidade de transições é maior, ocupando maior largura de banda em
 *    comparação com esquemas NRZ.
 *
 * Implementação:
 *  - Para cada bit, são geradas duas metades de tempo (cada uma com duração
 *    BIT_DURATION ms), formando assim o período completo do bit.
 *  - O padrão de níveis em cada metade depende do valor do bit.
 */
void sendManchester() {
  Serial.println("Transmitindo em Manchester no LED...");

  // Envia preâmbulo de sincronismo
  sendSyncFrame();

  // Folga inicial
  digitalWrite(LED_PIN, LOW);
  delay(BIT_DURATION);

  for (int i = 0; i < MSG_SIZE; i++) {
    uint8_t val = encoded_msg[i];
    if (val == 0) break; // Fim lógico dos dados

    for (int b = 7; b >= 0; b--) {
      uint8_t bit = (val >> b) & 1;

      if (bit == 1) {
        // Convenção: bit '1' → LOW seguido de HIGH (transição de subida)
        digitalWrite(LED_PIN, LOW);
        delay(BIT_DURATION);
        digitalWrite(LED_PIN, HIGH);
        delay(BIT_DURATION);
      } else {
        // Convenção: bit '0' → HIGH seguido de LOW (transição de descida)
        digitalWrite(LED_PIN, HIGH);
        delay(BIT_DURATION);
        digitalWrite(LED_PIN, LOW);
        delay(BIT_DURATION);
      }
    }
  }

  digitalWrite(LED_PIN, LOW);
  Serial.println("Fim da transmissão Manchester.");
}

/**
 * @brief Loop principal: exibe menu, lê opção e dispara a codificação escolhida.
 *
 * @details
 * O loop implementa uma interface simples via serial:
 *  - Exibe um menu com três opções de codificação de linha (NRZ-I, NRZ-L, Manchester).
 *  - Aguarda a seleção do usuário (caractere '1', '2' ou '3').
 *  - Após a seleção:
 *      1. Lê a mensagem do usuário e monta o frame com CRC (receiveMessage()).
 *      2. Codifica o frame em bytes ASCII para transmissão (encodeMessage()).
 *      3. Transmite usando o esquema de linha selecionado.
 *
 * Se a opção for inválida, o menu é exibido novamente.
 */
void loop() {
  if (!hasMenu) {
    Serial.println("Escolha uma opção:");
    Serial.println("1. NRZ-I");
    Serial.println("2. NRZ-L");
    Serial.println("3. Manchester");
    hasMenu = true;
  }

  if (Serial.available() > 0) {
    option = Serial.read();

    // Ignora caracteres de nova linha
    if (option == '\r' || option == '\n') return;

    switch (option) {
      case '1':
        receiveMessage();
        encodeMessage();
        sendNRZI();
        hasMenu = false;
        break;

      case '2':
        receiveMessage();
        encodeMessage();
        sendNRZL();
        hasMenu = false;
        break;

      case '3':
        receiveMessage();
        encodeMessage();
        sendManchester();
        hasMenu = false;
        break;

      default:
        Serial.println("Opção inválida!");
        hasMenu = false;
        break;
    }
  }
}
