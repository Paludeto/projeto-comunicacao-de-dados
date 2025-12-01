# Projeto Final de Comunicação de Dados

## Membros do Projeto

* Gabriel Paludeto (gerente)
* Gabriel Oliveira de Jesus
* Guilherme Giuliangeli Monteiro
* Julia Romanetto dos Santos
* Pedro Henrique Vogt Verolla

## Descrição Geral

Este projeto implementa um sistema completo de comunicação óptica entre dois Arduinos utilizando um LED como transmissor e um LDR como receptor. O objetivo é demonstrar uma camada física simplificada com sincronização temporal, codificação de linha, enquadramento e verificação por CRC-8.

## Funcionalidades Principais

### Codificações de Linha

O transmissor suporta três formatos de modulação digital:

* **NRZ-L**
* **NRZ-I**
* **Manchester**

A escolha é feita pelo menu serial.

### Quadro de Sincronismo

Antes do envio do payload, o transmissor envia um quadro de sincronismo composto por pulsos HIGH/LOW com período fixo. O receptor:

* detecta as bordas do trem de pulsos;
* calcula automaticamente a duração real do bit (bitDurationMs);
* quantiza para valores padronizados (50, 100 ou 200 ms);
* detecta o GAP de silêncio;
* alinha a leitura com o início real do payload.

### Enquadramento e CRC-8

O payload é formatado como:

```
<payload>|<CRC>
```

O CRC é baseado no polinômio:

```
x^8 + x^2 + x + 1  (0x07)
```

Todo o envio é feito em ASCII, facilitando depuração.

### Recepção e Decodificação

O receptor reconstrói cada byte a partir das leituras analógicas do LDR, usando o método de codificação selecionado. Em seguida, separa o payload, extrai o CRC recebido e recalcula o CRC localmente.


## Arquitetura do Sistema

```
┌──────────┐      LED      ┌──────────┐
│  TX      │  ========>    │   RX     │
│ Arduino  │               │ Arduino  │
└──────────┘               └──────────┘

TX:
Entrada → Enquadramento → CRC → Codificação de linha → Sincronismo → Luz

RX:
Luz → Sincronismo → Reconstrução → Decodificação → CRC → Correção
```

## Componentes

* 1 LED
* 1 resistor para o LED
* 1 LDR
* 1 resistor para divisor do LDR
* 2 Arduinos UNO
