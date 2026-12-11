# Dorime Serial Protocol (DORIME-SP)

![](logo.png)

Biblioteca em C para comunicação **half-duplex** entre um dispositivo mestre (*Controller*) e vários escravos (*Targets*), baseada em **máquina de estados** e independente de hardware. Foi pensada para enlaces como **RF 433 MHz**, **RS485** e qualquer outro meio compartilhado em que só um dispositivo fala por vez.

O **modo de recepção é escolhido na inicialização**, pelo campo `enRxMode` (um `enum`), para você usar o que for melhor para a aplicação:

- **`DORIME_RX_MODE_BYTE`** (padrão): a UART entrega cada byte à biblioteca, que procura um cabeçalho válido no fluxo, valida o quadro e **se ressincroniza sozinha** quando encontra ruído, quadros truncados ou corrompidos.
- **`DORIME_RX_MODE_PACKET`**: a biblioteca pede ao port a recepção de **exatamente o tamanho do pacote esperado** em cada etapa e é avisada quando ele chega. Menos interrupções, mas sem ressincronização.

- Versão do protocolo: **2.0** (`DORIME_VERSION_MAJOR = 2`, `DORIME_VERSION_MINOR = 0`). A versão 2.0 acrescentou o campo de **origem** (`Src`) aos pacotes e **não interopera com a 1.0** (ver [§16](#16-migração-a-partir-das-versões-anteriores))
- Linguagem: C99, sem dependência de RTOS
- Arquivos: `dorime-sp.h`, `dorime-sp.c`, `dorime-sp-interface.h` (+ opcionalmente `crc32.h/.c`)
- Teste em PC: `dorime-sp-sim-test.c` (simulação de barramento nos dois modos, ver [§17](#17-validação-realizada))

---

## Sumário

1. [Visão geral](#1-visão-geral)
2. [Quando usar (e quando não usar)](#2-quando-usar-e-quando-não-usar)
3. [Conceitos](#3-conceitos)
4. [Formato dos pacotes](#4-formato-dos-pacotes)
5. [Transações](#5-transações)
6. [Recepção: parser e máquina de estados](#6-recepção-parser-e-máquina-de-estados)
7. [Integração no projeto](#7-integração-no-projeto)
8. [Referência da API](#8-referência-da-api)
9. [O *port*: contrato com o hardware](#9-o-port-contrato-com-o-hardware)
10. [Exemplo completo (STM32 HAL + RS485)](#10-exemplo-completo-stm32-hal--rs485)
11. [Padrões de uso](#11-padrões-de-uso)
12. [Dimensionando os parâmetros de tempo](#12-dimensionando-os-parâmetros-de-tempo)
13. [Pontos de atenção](#13-pontos-de-atenção)
14. [Limitações conhecidas](#14-limitações-conhecidas)
15. [Diagnóstico e depuração](#15-diagnóstico-e-depuração)
16. [Migração a partir das versões anteriores](#16-migração-a-partir-das-versões-anteriores)
17. [Validação realizada](#17-validação-realizada)

---

## 1. Visão geral

A biblioteca transporta **blocos de dados confiáveis** (com endereçamento, verificação de integridade e confirmação) sobre um canal serial simples.

| Recurso | Descrição |
|---|---|
| Endereçamento | 1 Controller (`0x0000`), até 65 534 Targets (`0x0001`–`0xFFFE`) e broadcast (`0xFFFF`) |
| Modo de recepção selecionável | `enRxMode` na inicialização: `DORIME_RX_MODE_BYTE` (fluxo de bytes) ou `DORIME_RX_MODE_PACKET` (pacote de tamanho fixo). Veja [§1.1](#11-escolhendo-o-modo-de-recepção) |
| Recepção byte a byte (modo BYTE) | A UART só empurra bytes para um anel (*ring buffer*); o parser roda no `dorime_handler()` |
| Ressincronização (modo BYTE) | Procura o cabeçalho no fluxo e, se um candidato falhar, descarta **só o primeiro byte** e continua procurando nos bytes já recebidos |
| Validação progressiva (modo BYTE) | Versão, ID, endereços (destino e origem) e tamanho são conferidos **assim que chegam** (13 bytes), antes do CRC final |
| Endereço de origem | Todo pacote leva o endereço de **quem enviou** (`Src`). Os eventos informam essa origem em `params` (`ADDR_MATCH`, `DATA_REC`, `ACK_OK`...), e os ACKs são endereçados a quem enviou |
| Integridade | CRC-32 sobre cabeçalho + dados, marcador de fim (*tail*) e checagem de versão |
| Confirmação | Handshake de duas fases (START/ACK e DATA/ACK) em transmissões unicast |
| Broadcast | Envio sem confirmação, com tempo de guarda entre START e DATA |
| Anti-eco (modo BYTE) | Bytes recebidos durante a própria transmissão (eco do RS485) são descartados |
| Escuta antes de falar (modo BYTE) | `u32BusIdleTime` evita transmitir enquanto há um quadro em andamento ou a linha acabou de ficar ativa |
| Timeouts | Por etapa da transação, com parcela proporcional ao tamanho do dado, e *timeout* entre bytes |
| Multi-instância | Tudo vive em uma struct `dorime_t` |
| Portabilidade | Hardware acessado só por `tx`, `abort`, `dir` (opcional) e um contador de tempo; a recepção entra por `dorime_rx_byte()` (modo BYTE) ou por `rx` + `dorime_rx_event()` (modo PACKET) |
| Memória | O envio **copia** os dados para um buffer interno alocado em `dorime_send_data()` e o libera ao fim, na falha ou no abort; a recepção aloca um buffer por transação (alocador próprio opcional) |

Princípio de funcionamento: **toda mudança de estado ocorre dentro de `dorime_handler()`**. As interrupções apenas depositam bytes no anel (`dorime_rx_byte()`, modo BYTE), sinalizam o fim de uma recepção de tamanho fixo (`dorime_rx_event()`, modo PACKET) ou o fim da transmissão (`dorime_tx_event()`), o que elimina condições de corrida entre ISR e laço principal.

### 1.1 Escolhendo o modo de recepção

O modo é definido em `enRxMode`, **antes** de `dorime_init()`, e vale para toda a vida da instância. Se o campo não for preenchido (struct zerada), o padrão é `DORIME_RX_MODE_BYTE`.

```c
dev.enRxMode = DORIME_RX_MODE_BYTE;      // ou DORIME_RX_MODE_PACKET
```

| | `DORIME_RX_MODE_BYTE` | `DORIME_RX_MODE_PACKET` |
|---|---|---|
| Como o hardware entrega os dados | Cada byte (ISR) ou bloco (DMA) em `dorime_rx_byte()` / `dorime_rx_bytes()` | Exatamente N bytes pedidos por `fxns._rx(buf, len)`; aviso por `dorime_rx_event()` |
| Função de port de RX | Nenhuma | `_rx` obrigatória |
| Interrupções de RX | Uma por byte (ou DMA + idle line) | Uma por pacote (UART IT/DMA de bloco) |
| Ressincronização | **Automática** (parser) | **Não existe**: aborta a recepção e entra em *cooldown* |
| Ruído / byte espúrio | Tolerado | Desalinha a janela; recupera após a falha + *cooldown* |
| Quadro truncado | Descartado por `u32InterByteTimeout` | Só o timeout da etapa percebe |
| Quadros alheios | Lidos até o fim e descartados, **sem "surdez"** | Um START alheio deixa o dispositivo **surdo** por `u32CooldownTimeout` |
| ACK de outra transação | Ignorado | Derruba o envio (`SEND_FAILED`) |
| Eco do RS485 | Descartado pela biblioteca | A RX não está armada durante a TX; limpe o FIFO no `_rx` |
| Escuta antes de falar (`u32BusIdleTime`) | Sim | Não (ignorado) |
| Perda de bytes no *turnaround* | Não (o anel guarda) | Possível: bytes que chegam antes do rearme se perdem |
| RAM extra | Anel (`DORIME_RX_RING_SIZE`) | Praticamente nenhuma (use anel de 4) |

**Quando escolher cada um**

- **BYTE (recomendado como ponto de partida)**: RF 433 MHz, RS485 longo ou ruidoso, várias estações, linha que pode ter ruído em repouso, ou qualquer caso em que a robustez pese mais que a economia de interrupções.
- **PACKET**: enlaces curtos e limpos (ponto a ponto, cabo curto, baud alto) em que você quer o mínimo de interrupções (DMA/IT de bloco), ou quando o hardware/driver só informa "chegaram N bytes".
- Os dois modos usam o **mesmo formato no fio**: dispositivos em modos diferentes conversam normalmente na mesma rede (ex.: Controller em BYTE e Targets em PACKET).

---

## 2. Quando usar (e quando não usar)

### Casos aplicáveis

- **Rede mestre/escravo em RS485** (sensores, atuadores, módulos de I/O) em que o mestre consulta os escravos.
- **Enlace RF 433 MHz transparente** (módulos UART-bridge tipo HC-12, E32 em modo transparente, ou rádios similares), onde há só um canal compartilhado e ruído é esperado.
- **Telemetria e comando** com payloads pequenos/médios (dezenas a poucas centenas de bytes) e necessidade de saber se o dado chegou.
- **Atualização de parâmetros** por broadcast (ex.: modo de calibração, sincronismo de configuração).
- **Dispositivos com pouca RAM**, sem RTOS, que precisam de uma camada de enlace simples e determinística.

### Quando considerar outra solução

| Situação | Motivo |
|---|---|
| Alta vazão (centenas de kbit/s úteis) | O handshake gera 4 quadros por transação; a eficiência cai com payloads pequenos (ver [§12](#12-dimensionando-os-parâmetros-de-tempo)) |
| Vários dispositivos que precisam transmitir espontaneamente a qualquer momento | O protocolo **não faz arbitragem** nem detecção de colisão (só a escuta antes de falar) |
| Rede com roteamento/multi-salto | Não existe roteamento |
| Segurança (autenticação/criptografia) | CRC não é mecanismo de segurança |
| Aplicações críticas de segurança funcional | Exigem camadas adicionais (watchdog de comunicação, CRC mais forte, redundância) |
| Fluxo contínuo de bytes (*streaming*) | O modelo é orientado a blocos com handshake |

---

## 3. Conceitos

### 3.1 Controller e Target

O papel do dispositivo é definido **pelo endereço** configurado em `u16Address`:

| Endereço | Papel | Pode enviar para | Escuta |
|---|---|---|---|
| `0x0000` (`DORIME_ADDR_CONTROLLER`) | **Controller** | Qualquer Target ou broadcast | Pacotes com destino `0x0000` |
| `0x0001`–`0xFFFE` | **Target** | **Somente o Controller** (`0x0000`) | Pacotes com seu endereço e broadcasts |
| `0xFFFF` | Broadcast | — | Endereço inválido para um dispositivo (`dorime_init()` rejeita) |

Um Target nunca fala com outro Target diretamente e nunca faz broadcast. `dorime_send_data()` devolve `DORIME_NOT_ALLOWED` nesses casos.

### 3.2 Half-duplex

Só um dispositivo transmite por vez. Cada dispositivo fica em **recepção por padrão** (estado `IDLE`) e só vira transmissor quando a aplicação chama `dorime_send_data()`. A direção do transceiver (DE/RE do RS485, TX/RX do módulo RF) é comutada pela biblioteca através da função `dir`. No modo BYTE, **a recepção nunca é desligada** (o `abort` do port cancela apenas a transmissão). No modo PACKET, a recepção é armada a cada etapa e o `abort` cancela transmissão **e** recepção.

### 3.3 Transação

Uma **transação** é o ciclo completo de enviar um bloco de dados: START → ACK → DATA → ACK. Só existe uma transação por instância por vez.

### 3.4 Quem chama o quê

| Função | Contexto permitido |
|---|---|
| `dorime_handler()` | Laço principal ou uma única task. Nunca de ISR, nunca em paralelo consigo mesma |
| `dorime_rx_byte()` / `dorime_rx_bytes()` (modo BYTE) | **ISR** ou qualquer contexto (só enfileiram no anel) |
| `dorime_rx_event()` (modo PACKET) | **ISR** (só seta um flag) |
| `dorime_tx_event()` | **ISR** (fim físico da transmissão). Com `DORIME_DIR_IN_ISR = 1`, chama também `dir(RX)` |
| `dorime_abort()` | Qualquer contexto (só seta um flag) |
| `dorime_send_data()` | Task/laço principal; protegida por `lock`/`unlock` se houver concorrência com o handler. **Aloca memória** (não a chame de ISR com um alocador que não seja seguro em ISR) |
| `dorime_cb_event()` (callback) | Chamada **de dentro** do `dorime_handler()` |

---

## 4. Formato dos pacotes

Todos os campos de múltiplos bytes são **little-endian** no fio. Não há structs `packed`: a serialização é feita byte a byte, sem acesso desalinhado.

```
| Header | Version | Pck ID | Dst | Src | Len/Ack | Data      | CRC | Tail |
|   1B   |   2B    |   4B   | 2B  | 2B  |   2B    | Len bytes |  4B |  1B  |
 offset 0     1         3      7     9      11         13       13+Len  17+Len
```

| Campo | Offset | Tamanho | Descrição |
|---|---|---|---|
| Header | 0 | 1 | Tipo do pacote (tabela abaixo). É o byte que o parser procura no fluxo |
| Version | 1 | 2 | `(MAJOR << 8) \| MINOR`. O receptor rejeita MAJOR diferente |
| Pck ID | 3 | 4 | Identificador da transmissão. O ACK devolve o ID do pacote que confirma |
| Dst | 7 | 2 | Endereço do **destinatário** (`0xFFFF` = broadcast) |
| Src | 9 | 2 | Endereço de **quem enviou** o pacote. Nunca é `0xFFFF` nem o endereço do próprio receptor |
| Len / Ack | 11 | 2 | Em START e DATA: tamanho dos dados. Em ACK: código de confirmação |
| Data | 13 | `Len` | Payload (só no pacote DATA) |
| CRC | `13+Len` | 4 | CRC-32 de todos os bytes anteriores (do Header ao último byte de Data) |
| Tail | `17+Len` | 1 | `0xED` |

O overhead fixo é `DORIME_PCK_OVERHEAD = 18` bytes. START e ACK têm exatamente 18 bytes; DATA tem `18 + Len`.

**Endereçamento dos ACKs:** um ACK é endereçado a **quem enviou** o pacote confirmado (`Dst` = `Src` do pacote) e leva como `Src` o endereço de quem confirma. O emissor só aceita um ACK com o ID da transação, endereçado a ele e vindo do destinatário do seu pacote.

### Constantes

| Constante | Valor | Uso |
|---|---|---|
| `DORIME_HEADER_START` | `0xA0` | Anuncia uma transmissão e o tamanho dos dados |
| `DORIME_HEADER_ACK` | `0xA2` | Confirmação |
| `DORIME_HEADER_DATA` | `0xA4` | Pacote com dados |
| `DORIME_HEADER_RESP` | `0xA6` | **Reservado** (não usado) |
| `DORIME_TAIL` | `0xED` | Fim de pacote |
| `DORIME_PACKET_ACK` | `0x0000` | Código "recebido OK" |
| `DORIME_PACKET_NOT_ACK` | `0x0101` | Código "recebido com erro" |

### CRC

- Algoritmo: CRC-32, polinômio `0x04C11DB7`, **MSB-first**, valor inicial `0x00000000`, sem reflexão, sem XOR final. É o mesmo cálculo de `xcrc32(buf, len, 0)` do libiberty.
- Implementação padrão: `xcrc32()` do `crc32.c`. Com `DORIME_USE_INTERNAL_CRC32=1`, usa uma versão interna equivalente (sem arquivos extras).
- A função `dorime_crc32()` é **`weak`**: pode ser substituída por uma versão por tabela ou pelo periférico CRC do microcontrolador. **Os dois lados do enlace precisam produzir o mesmo valor.**

---

## 5. Transações

### 5.1 Unicast (com confirmação)

```mermaid
sequenceDiagram
    participant S as Emissor
    participant R as Receptor
    S->>R: START (ID, destino, Len)
    Note over R: parser valida versão, Len, CRC e tail<br/>confere endereço, aloca buffer
    R->>S: ACK (ID)
    S->>R: DATA (ID, destino, Len, dados)
    Note over R: parser confere ID, destino, Len e CRC
    R->>S: ACK ou NOT_ACK
    Note over R: só agora entrega os dados à aplicação<br/>(DORIME_EVT_DATA_REC)
    Note over S: DORIME_EVT_ACK_OK
```

Pontos importantes:

- Todo pacote leva `Src` (quem enviou) e `Dst` (para quem). O ACK volta endereçado ao emissor, e o `DORIME_EVT_ACK_OK` informa **quem confirmou** (`src`).
- O receptor **só entrega o dado depois que o ACK final saiu** do dispositivo. Se o ACK não pôde ser transmitido, o dado não é entregue e o emissor, sem resposta, dá timeout e pode reenviar.
- Se um DATA chega com o cabeçalho esperado (ID, destino e tamanho corretos) mas falha no CRC, o receptor responde **NOT_ACK** imediatamente e o emissor falha rápido (`DORIME_EVT_SEND_FAILED`), sem esperar o timeout.
- Um ACK de outra transação (ID diferente) ou lixo na linha **não derruba** a transação em andamento: o parser o ignora e continua esperando o ACK correto.
- O **ID** só é incrementado pelo emissor após uma transação bem-sucedida. Um reenvio feito pela aplicação depois de uma falha reutiliza o mesmo ID.
- **Modo BYTE:** quadros destinados a **outro dispositivo** são ignorados em silêncio (nenhum evento, nenhum *cooldown*): o dispositivo simplesmente continua escutando. No modo PACKET, um START alheio leva ao *cooldown* (§6.4).

### 5.2 Broadcast (sem confirmação)

```mermaid
sequenceDiagram
    participant C as Controller
    participant T1 as Target 1
    participant T2 as Target 2
    C->>T1: START (destino 0xFFFF)
    C->>T2: START (destino 0xFFFF)
    Note over C: tempo de guarda (u32BroadcastGuard)
    C->>T1: DATA
    C->>T2: DATA
    Note over C: DORIME_EVT_ACK_OK (= "enviado", não "entregue")
```

- Ninguém responde, para evitar colisões entre vários Targets.
- `DORIME_EVT_ACK_OK` em um broadcast significa apenas que **a transmissão terminou**.
- **Modo BYTE:** como a recepção nunca para e os bytes ficam no anel, os receptores **não perdem** o início do DATA enquanto processam o START; o guard serve para dar folga ao handler. Com handler rápido, `0` costuma bastar. No modo PACKET, os receptores só armam a recepção do DATA depois de processar o START: o guard precisa cobrir essa latência.
- Apenas **Targets** escutam broadcast, e apenas o **Controller** pode originá-lo.

---

## 6. Recepção: parser e máquina de estados

As seções 6.1 a 6.3 descrevem o modo **BYTE**. O que muda no modo **PACKET** está na [seção 6.4](#64-modo-packet).

### 6.1 O parser de quadros

Os bytes recebidos entram em um anel (`DORIME_RX_RING_SIZE`, 64 bytes por padrão). Dentro do `dorime_handler()`, o parser consome o anel e procura **o cabeçalho esperado pelo estado atual**:

| Estado | Cabeçalho procurado | Quadro |
|---|---|---|
| `IDLE` | `START` (0xA0) | 18 bytes |
| `START_WAITING_ACK`, `SEND_WAITING_ACK` | `ACK` (0xA2) | 18 bytes |
| `WAITING_PACKET` | `DATA` (0xA4) | `18 + Len` bytes (`Len` vem do START) |

Fluxo para cada byte:

```mermaid
flowchart TD
    A[byte do anel] --> B{achou o cabeçalho esperado?}
    B -- não --> A
    B -- sim --> C[armazena e acumula bytes]
    C --> D{13 bytes: cabeçalho completo}
    D --> E{versão, ID, destino e tamanho coerentes?}
    E -- não --> R[ressincroniza]
    E -- sim --> F{quadro completo?}
    F -- não --> C
    F -- sim --> G{CRC e tail corretos?}
    G -- sim --> OK[quadro válido: o estado processa]
    G -- não --> H{era um DATA da transação atual?}
    H -- sim --> N[NOT_ACK imediato]
    H -- não --> R
    R --> A
```

**Ressincronização:** quando um candidato falha, só o **primeiro byte** (o falso cabeçalho) é descartado. Os demais bytes já recebidos são reanalisados em busca de outro cabeçalho. Assim:

- um byte espúrio antes de um quadro não o invalida: o parser pula o lixo até achar o cabeçalho real;
- um quadro truncado seguido imediatamente de um quadro bom não perde o bom: o cabeçalho do bom é encontrado dentro dos bytes já acumulados;
- um `0xA0` dentro do payload de um quadro alheio vira, no pior caso, um candidato que falha no CRC e é descartado.

**Timeout entre bytes (`u32InterByteTimeout`):** se um quadro fica parado no meio por mais que esse tempo, é considerado truncado e descartado. Isso evita que um quadro incompleto mantenha o parser "ocupado" e bloqueie a escuta antes de falar.

**Probabilidade de falso positivo:** um candidato só é aceito se passar nos testes de cabeçalho **e** no CRC-32 (e no tail). A chance de lixo aleatório passar é da ordem de 2⁻³² por candidato.

### 6.2 Diagrama de estados

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> ADDR_CHECK: START valido recebido
    IDLE --> START_SEND: send_data pendente e linha livre

    state "Recepção" as RX {
        ADDR_CHECK --> SEND_ACK: unicast para mim
        ADDR_CHECK --> WAITING_PACKET: broadcast
        SEND_ACK --> WAITING_ACK_SENDED
        WAITING_ACK_SENDED --> WAITING_PACKET: tx completo
        WAITING_PACKET --> RECEIVED_PACKET: DATA valido
        WAITING_PACKET --> PACKET_FAILED: DATA com CRC errado
        RECEIVED_PACKET --> SEND_FINAL_ACK: unicast
        PACKET_FAILED --> SEND_FINAL_ACK: envia NOT_ACK
        SEND_FINAL_ACK --> WAITING_FINAL_ACK_SENDED
    }

    state "Envio" as TX {
        START_SEND --> WAITING_START_SENDED
        WAITING_START_SENDED --> START_WAITING_ACK: tx completo
        START_WAITING_ACK --> START_REC_ACK: ACK recebido
        START_WAITING_ACK --> SEND_DATA: broadcast, guarda ok
        START_REC_ACK --> SEND_DATA: ACK valido
        SEND_DATA --> WAITING_DATA_SENDED
        WAITING_DATA_SENDED --> SEND_WAITING_ACK: tx completo
        SEND_WAITING_ACK --> SEND_REC_ACK: ACK recebido
    }

    ADDR_CHECK --> IDLE: nao e para mim, modo BYTE
    ADDR_CHECK --> COOLDOWN: nao e para mim, modo PACKET
    RECEIVED_PACKET --> ABORT: broadcast, entrega dados
    WAITING_FINAL_ACK_SENDED --> ABORT: entrega dados
    SEND_REC_ACK --> ABORT: ACK_OK ou SEND_FAILED
    START_REC_ACK --> ABORT: SEND_FAILED
    WAITING_ACK_SENDED --> TIMEOUT
    WAITING_PACKET --> TIMEOUT
    START_WAITING_ACK --> TIMEOUT
    SEND_WAITING_ACK --> TIMEOUT
    TIMEOUT --> ABORT: modo BYTE
    TIMEOUT --> COOLDOWN: modo PACKET
    COOLDOWN --> ABORT: tempo esgotado
    ABORT --> IDLE
```

### 6.3 Estados

| Estado | O que faz | Próximo estado |
|---|---|---|
| `IDLE` | Mantém o parser procurando um START. Se chegou um START válido → `ADDR_CHECK`. Se há envio pendente e a linha está livre → `START_SEND` | `ADDR_CHECK`, `START_SEND` |
| `ADDR_CHECK` | Confere o endereço. Se não é para este dispositivo, volta a escutar. Se é, aloca o buffer e dispara `DORIME_EVT_ADDR_MATCH` | `SEND_ACK` (unicast), `WAITING_PACKET` (broadcast), `IDLE`, `ABORT` (sem memória) |
| `SEND_ACK` | Monta e transmite o primeiro ACK | `WAITING_ACK_SENDED` |
| `WAITING_ACK_SENDED` | Espera o fim da transmissão do ACK, então passa a procurar o DATA | `WAITING_PACKET`, `TIMEOUT` |
| `WAITING_PACKET` | Parser procurando os `18 + Len` bytes do DATA | `RECEIVED_PACKET`, `PACKET_FAILED`, `TIMEOUT` |
| `RECEIVED_PACKET` | Quadro já validado pelo parser. Broadcast: entrega e encerra. Unicast: prepara o ACK final | `SEND_FINAL_ACK`, `ABORT` |
| `PACKET_FAILED` | Dispara `DORIME_EVT_REC_FAILED` | `SEND_FINAL_ACK` com NOT_ACK (unicast) ou `ABORT` (broadcast) |
| `SEND_FINAL_ACK` | Transmite ACK ou NOT_ACK final | `WAITING_FINAL_ACK_SENDED` |
| `WAITING_FINAL_ACK_SENDED` | Ao fim do tx, entrega o dado (se válido) via `DORIME_EVT_DATA_REC` | `ABORT`, `TIMEOUT` |
| `START_SEND` | Consome o pedido de envio (os dados já foram copiados por `dorime_send_data()`), monta e transmite o START | `WAITING_START_SENDED` |
| `WAITING_START_SENDED` | Ao fim do tx, passa a procurar o ACK (ou inicia a guarda, em broadcast) | `START_WAITING_ACK`, `TIMEOUT` |
| `START_WAITING_ACK` | Aguarda o ACK (ou o fim da guarda, em broadcast) | `START_REC_ACK`, `SEND_DATA`, `TIMEOUT` |
| `START_REC_ACK` | Confere o ACK (código ACK/NOT_ACK) | `SEND_DATA` ou falha → `ABORT` |
| `SEND_DATA` | Preenche cabeçalho e CRC do pacote DATA sobre o buffer interno (o payload já está nele) e o transmite | `WAITING_DATA_SENDED` |
| `WAITING_DATA_SENDED` | Ao fim do tx, passa a procurar o ACK final (broadcast: conclui) | `SEND_WAITING_ACK`, `ABORT`, `TIMEOUT` |
| `SEND_WAITING_ACK` | Aguarda o ACK final | `SEND_REC_ACK`, `TIMEOUT` |
| `SEND_REC_ACK` | Confere o ACK final; `DORIME_EVT_ACK_OK` ou `DORIME_EVT_SEND_FAILED` | `ABORT` |
| `TIMEOUT` | Dispara `DORIME_EVT_TIMEOUT` | `ABORT` (BYTE) ou `COOLDOWN` (PACKET) |
| `COOLDOWN` | **Só no modo PACKET.** Recepção abortada; o dispositivo fica "surdo" por `u32CooldownTimeout` para o meio silenciar | `ABORT` |
| `ABORT` | Cancela uma transmissão pendente, libera o buffer e limpa o estado da transação. **Os bytes já no anel são mantidos** | `IDLE` |

> Cada transição consome **uma chamada** de `dorime_handler()`. No modo BYTE, como a recepção é bufferizada, essa latência **não perde bytes**: eles esperam no anel (desde que ele não estoure, ver §13.4).

### 6.4 Modo PACKET

No modo `DORIME_RX_MODE_PACKET` não há anel nem parser de fluxo. Em cada etapa a biblioteca chama `fxns._rx(buf, len)` pedindo **exatamente o tamanho do quadro esperado** e espera `dorime_rx_event()`:

| Estado | Pedido ao port (`_rx`) |
|---|---|
| `IDLE` | 18 bytes (um START) |
| Esperando ACK (`START_WAITING_ACK`, `SEND_WAITING_ACK`) | 18 bytes (um ACK) |
| `WAITING_PACKET` | `18 + Len` bytes (o DATA; `Len` vem do START) |

Quando o port avisa que os bytes chegaram, o quadro é validado **por inteiro** (versão, ID, destino, tamanho, CRC e tail). A máquina de estados, os eventos e o formato dos pacotes são os mesmos do modo BYTE. As diferenças:

| Situação | Comportamento no modo PACKET |
|---|---|
| START alheio (não é para este dispositivo) | → `COOLDOWN`: a recepção é abortada e o dispositivo fica quieto por `u32CooldownTimeout`, para o resto da transação alheia passar sem ser confundido com START |
| Janela do `IDLE` com algo que não é um START válido | `DORIME_EVT_REC_FAILED` + `COOLDOWN` (o enquadramento é duvidoso; o *cooldown* realinha) |
| DATA recebido inválido (CRC, ID, destino ou tamanho) | `PACKET_FAILED` → **NOT_ACK** imediato |
| ACK inválido ou de outro ID na janela de ACK | `DORIME_EVT_SEND_FAILED` (não há como procurar o ACK certo adiante) |
| Timeout de qualquer etapa | `DORIME_EVT_TIMEOUT` → `COOLDOWN` → `ABORT` → `IDLE` |
| Falha ao armar a recepção (`_rx` devolve ≠ 0) | Receptor: `DORIME_EVT_REC_FAILED`; emissor: `DORIME_EVT_SEND_FAILED` |
| `dorime_send_data()` com a máquina em `IDLE` | Cancela a recepção pendente e transmite (não dá para saber se há um quadro parcial) |
| `u32InterByteTimeout`, `u32BusIdleTime` | **Ignorados** (a biblioteca não vê os bytes isolados) |

O *cooldown* é o que recupera o alinhamento: ele chama `abort` (que descarta a recepção pendente e esvazia o FIFO do hardware) e espera o meio ficar em silêncio. Por isso `u32CooldownTimeout` deve ser **maior que o restante da maior transação alheia** (ver §12.2).

---

## 7. Integração no projeto

### 7.1 Arquivos

| Arquivo | Função |
|---|---|
| `dorime-sp.h` | API pública, estruturas, eventos e constantes |
| `dorime-sp.c` | Implementação do parser e da máquina de estados |
| `dorime-sp-interface.h` | Tipos dos ponteiros de função do *port* e documentação do contrato |
| `crc32.h` / `crc32.c` | CRC-32 (`xcrc32`). Dispensáveis com `DORIME_USE_INTERNAL_CRC32=1` |

### 7.2 Requisitos

- Compilador C99 (usa `stdint.h`, `stdbool.h`, comentários `//`).
- `malloc`/`free` ou um alocador próprio (ver §13.6).
- Atributo `weak` (GCC, Clang, ARMCC e IAR são reconhecidos por `DORIME_WEAK`).

### 7.3 Macros de compilação

| Macro | Padrão | Efeito |
|---|---|---|
| `DORIME_USE_INTERNAL_CRC32` | `0` | `1` usa o CRC-32 interno e dispensa `crc32.c` |
| `DORIME_RX_RING_SIZE` | `64` | Tamanho (bytes) do anel de recepção **de cada instância**. Entre 4 e 65 535. Usado só no modo BYTE; use `4` se todas as instâncias usam o modo PACKET |
| `DORIME_DIR_IN_ISR` | `1` | `1`: `dorime_tx_event()` chama `dir(RX)` dentro da ISR (menor latência de *turnaround*; `dir` precisa ser seguro em ISR). `0`: a troca é feita pelo handler |

### 7.4 Cuidados de build

- Se o `crc32.c` for incluído, ele deve estar nos *Source Locations* do projeto e fora de *Exclude from Build*.
- O `crc32.c` do libiberty é **GPL v2+ com exceção de linkagem**. Linkar o binário em firmware é permitido, mas distribuir o código-fonte junto da sua biblioteca mantém aquele arquivo sob GPL. Com `DORIME_USE_INTERNAL_CRC32=1` você evita carregar esse arquivo.

---

## 8. Referência da API

### 8.1 Estrutura `dorime_t`

A struct deve ser **zerada** antes de configurar (uma variável global/estática já nasce zerada). Funções opcionais não usadas precisam ficar `NULL`.

#### Configuração (preencher antes de `dorime_init()`)

| Campo | Obrig. | Descrição |
|---|---|---|
| `u16Address` | sim | `0x0000` = Controller; `0x0001`–`0xFFFE` = Target. `0xFFFF` é inválido |
| `enRxMode` | não | Modo de recepção: `DORIME_RX_MODE_BYTE` (padrão, valor 0) ou `DORIME_RX_MODE_PACKET`. Ver [§1.1](#11-escolhendo-o-modo-de-recepção) |
| `u32MsPerCount` | sim | Milissegundos por contagem de `_tickCont` (≥ 1) |
| `u32Timeout` | sim | Timeout, em ms, de **cada etapa** da transação |
| `u32ByteTimeout` | não | Ms adicionais **por byte de dados**, somados ao timeout das etapas de DATA. `0` = sem acréscimo |
| `u32InterByteTimeout` | não | **Modo BYTE.** Maior silêncio, em ms, tolerado **dentro** de um quadro. `0` = usa `u32Timeout` |
| `u32BusIdleTime` | não | **Modo BYTE.** Ms de silêncio exigidos antes de transmitir (escuta antes de falar). `0` = desligado |
| `u32CooldownTimeout` | não | **Modo PACKET.** Ms que o dispositivo fica quieto após uma falha ou um START alheio. `0` = usa `u32Timeout` |
| `u32BroadcastGuard` | não | Ms entre START e DATA em broadcast |
| `u16MaxDataLen` | sim | Maior payload aceito/enviado. Máximo: `DORIME_MAX_DATA_LEN_LIMIT` (65 517) |

#### Funções do port (`fxns`)

| Campo | Obrig. | Tipo | Função |
|---|---|---|---|
| `_tx` | sim | `dorime_tx_f` | Inicia transmissão não bloqueante |
| `_rx` | só no modo PACKET | `dorime_rx_f` | Inicia a recepção de **exatamente** `len` bytes (não bloqueante). Ignorada no modo BYTE |
| `_abort` | sim | `dorime_abort_f` | Modo BYTE: cancela uma **transmissão** pendente (não pode desligar a recepção). Modo PACKET: cancela transmissão **e** recepção pendentes |
| `_tickCont` | sim | `dorime_getcnt_f` | Contador livre de 32 bits |
| `_dir` | não | `dorime_dir_f` | Comuta o transceiver (TX/RX/SLEEP) |
| `_lock` / `_unlock` | não | — | Exclusão mútua entre `dorime_send_data()` e o handler |
| `_memAlloc` / `_memFree` | não | — | Alocador próprio. **Ou os dois, ou nenhum** (padrão: `malloc`/`free`) |

Macros auxiliares: `DORIME_FXN_SET_TX(&dev, fn)`, `..._ABORT`, `..._DIR`, `..._LOCK`, `..._UNLOCK`, `..._TCKCNT`, `..._MALLOC`, `..._FREE`.

#### Diagnóstico (`stats`, somente leitura)

| Campo | Significado |
|---|---|
| `u32RxOverflow` | Bytes perdidos porque o anel estava cheio |
| `u32CrcErrors` | Quadros (candidatos, no modo BYTE) que falharam no CRC/tail |
| `u32Resyncs` | Vezes em que o parser precisou se ressincronizar (só modo BYTE) |

#### Campos `_internal` e `packet`

São de uso interno. Podem ser **lidos** no depurador (ex.: `dev._internal.enState`), mas não devem ser alterados.

### 8.2 Funções

#### `dorime_err_e dorime_init(dorime_t *control)`

Valida a configuração, zera o estado interno e deixa a máquina em `IDLE`.

| Retorno | Causa |
|---|---|
| `DORIME_OK` | Inicializado |
| `DORIME_INVALID_HANDLE` | `control == NULL` |
| `DORIME_INVALID_PARAMETERS` | Falta `_tx`, `_abort` ou `_tickCont`; `enRxMode` inválido; modo PACKET sem `_rx`; `u32MsPerCount`, `u32Timeout` ou `u16MaxDataLen` iguais a 0; `u16MaxDataLen` acima do limite; endereço `0xFFFF`; só um dos dois (`_memAlloc`/`_memFree`) informado |

#### `dorime_err_e dorime_handler(dorime_t *control)`

Executa **um passo** da máquina de estados (no modo BYTE, também consome o anel de recepção). Deve ser chamada continuamente (laço principal ou task). Devolve `DORIME_INVALID_HANDLE` ou `DORIME_NOT_INITIALIZED` em caso de uso incorreto; caso contrário, `DORIME_OK`.

#### `dorime_err_e dorime_rx_byte(dorime_t *control, uint8_t byte)`

**Modo BYTE.** Entrega **um byte recebido** à biblioteca. Segura em ISR: só grava no anel.

| Retorno | Causa |
|---|---|
| `DORIME_OK` | Byte aceito, **ou** descartado por ser eco da própria transmissão |
| `DORIME_FAILED` | Anel cheio: o byte foi perdido (`stats.u32RxOverflow` é incrementado) |
| `DORIME_NOT_ALLOWED` | A instância está no modo PACKET |
| `DORIME_INVALID_HANDLE` / `DORIME_NOT_INITIALIZED` | Uso incorreto |

#### `dorime_err_e dorime_rx_bytes(dorime_t *control, const uint8_t *data, uint16_t len)`

**Modo BYTE.** Entrega vários bytes de uma vez (DMA, FIFO). Devolve `DORIME_FAILED` se algum byte foi perdido por estouro do anel e `DORIME_NOT_ALLOWED` se a instância está no modo PACKET.

#### `dorime_err_e dorime_rx_event(dorime_t *control)`

**Modo PACKET.** Sinaliza que a recepção pedida por `fxns._rx` **completou** (os `len` bytes chegaram). Segura em ISR: só seta um flag. Eventos que não correspondem a uma recepção pedida pela biblioteca são ignorados. Devolve `DORIME_NOT_ALLOWED` se a instância está no modo BYTE.

#### `dorime_err_e dorime_tx_event(dorime_t *control)`

Sinaliza que a transmissão pedida **terminou fisicamente** (ISR de TC). A partir daí os bytes recebidos deixam de ser tratados como eco. Com `DORIME_DIR_IN_ISR = 1`, também volta o transceiver para RX. Eventos que não correspondem a uma transmissão em curso são ignorados.

#### `dorime_err_e dorime_send_data(dorime_t *control, uint16_t destAddr, const uint8_t *data, uint16_t len)`

Agenda o envio de `len` bytes para `destAddr`. Os dados são **copiados** para um buffer interno alocado nesta chamada (`18 + len` bytes, com `fxns._memAlloc`; `malloc` por padrão). O envio efetivo ocorre dentro do handler, quando a máquina está em `IDLE` e a linha livre.

| Retorno | Causa |
|---|---|
| `DORIME_OK` | Pedido aceito |
| `DORIME_INVALID_PARAMETERS` | `data == NULL`, `len == 0` ou `len > u16MaxDataLen` |
| `DORIME_NOT_ALLOWED` | Target tentando falar com alguém que não seja o Controller; destino igual ao próprio endereço; **ou já existe um envio em andamento** (nesse caso nada é alocado) |
| `DORIME_NO_MEMORY` | O buffer interno não pôde ser alocado. Nada é enfileirado e nenhum evento é gerado |

> Como os dados são copiados, `data` **pode ser reutilizado, alterado ou ser uma variável local** assim que a função retornar. O buffer interno é liberado quando o envio termina: `DORIME_EVT_ACK_OK`, `DORIME_EVT_SEND_FAILED`, `DORIME_EVT_TIMEOUT` ou `dorime_abort()`.

> A função **aloca memória**: não a chame de uma ISR, a menos que o alocador seja seguro em ISR. O alocador também precisa ser seguro entre o contexto de quem chama (aloca) e o do handler (libera) (§13.6).

> Depois de um envio terminar (com sucesso ou falha), `dorime_send_data()` continua devolvendo `DORIME_NOT_ALLOWED` **até a máquina voltar a `IDLE`** (uma ou duas chamadas do handler depois). Faça retentativas em laço (ver [§11.3](#113-retentativa)).

> Modo BYTE: se houver uma recepção em andamento, o envio **espera** ela terminar (não a cancela). Modo PACKET: o envio **cancela** a recepção pendente do `IDLE` e transmite.

#### `dorime_err_e dorime_abort(dorime_t *control)`

Pede o cancelamento de tudo: transação em curso, envio pendente (cujo buffer interno é liberado) e (modo BYTE) bytes já no anel. O trabalho é feito pelo handler. **Nenhum evento é gerado** para o envio cancelado.

#### `uint32_t dorime_crc32(uint8_t *arr, uint32_t len)` *(weak)*

CRC-32 usado em todos os pacotes. Pode ser substituída.

#### `void dorime_cb_event(dorime_t *control, dorime_event_e event, void *params)` *(weak)*

Callback de eventos. A implementação padrão não faz nada; defina a sua para reagir. É chamada **de dentro do handler**: não bloqueie.

### 8.3 Eventos

| Evento | `params` | Quando ocorre | Quem recebe |
|---|---|---|---|
| `DORIME_EVT_ADDR_MATCH` | `dorime_evparams_addr_match_t*` (`src`, `addr`) | START válido endereçado a este dispositivo (ou broadcast) | Receptor |
| `DORIME_EVT_DATA_REC` | `dorime_evparams_data_t*` (`data`, `len`, `src`, `dst`) | Dado recebido e validado (e ACK já enviado, em unicast) | Receptor |
| `DORIME_EVT_REC_FAILED` | `dorime_evparams_fail_t*` (`src`, `dst`), ou `NULL` | DATA da transação com CRC inválido; falta de memória; falha de tx do ACK. `NULL` só quando o remetente é desconhecido (modo PACKET: janela do `IDLE` sem START válido) | Receptor |
| `DORIME_EVT_ACK_OK` | `dorime_evparams_ack_t*` (`src`) | Envio concluído. Em broadcast, significa "transmitido" | Emissor |
| `DORIME_EVT_SEND_FAILED` | `dorime_evparams_fail_t*` (`src`, `dst`) | Envio falhou: NOT_ACK, erro de tx do port, falta de memória | Emissor |
| `DORIME_EVT_TIMEOUT` | `dorime_evparams_fail_t*` (`src`, `dst`) | Alguma etapa estourou `u32Timeout` (inclui etapas de recepção) | Ambos |
| `DORIME_EVT_RESP_REC` | — | **Reservado** (não é gerado) | — |

#### Quem enviou: os campos de endereço dos eventos

Todo evento que tem um interlocutor informa o **endereço dele** em `params`:

| Estrutura | Campos | Significado |
|---|---|---|
| `dorime_evparams_addr_match_t` | `src` | Quem está enviando (o START que casou) |
| | `addr` | Destino do START: o endereço deste dispositivo, ou `DORIME_ADDR_BROADCAST` |
| `dorime_evparams_data_t` | `data`, `len` | O payload (copie-o) |
| | `src` | **Quem enviou o dado** |
| | `dst` | Destino: o endereço deste dispositivo, ou `DORIME_ADDR_BROADCAST` (permite saber se foi broadcast) |
| `dorime_evparams_ack_t` | `src` | **Quem confirmou** o envio (o destinatário). Em broadcast, `DORIME_ADDR_BROADCAST`, porque ninguém confirma |
| `dorime_evparams_fail_t` | `src` | Remetente da mensagem a que o evento se refere |
| | `dst` | Destino dessa mensagem |

Em `SEND_FAILED` e `TIMEOUT` de um **envio**, `src` é o endereço deste dispositivo e `dst` é o destinatário que não respondeu. Em `REC_FAILED` e `TIMEOUT` de uma **recepção**, `src` é quem estava enviando. Assim, `params->src == dev.u16Address` distingue um timeout do **seu envio** de um timeout de **recepção**.

Os `params` só são válidos **durante o callback**.

> **Modo BYTE:** lixo na linha, quadros truncados e quadros alheios **não geram evento**: o parser os trata como ruído (veja `stats` para contá-los). No modo PACKET, uma janela do `IDLE` que não contém um START válido gera `DORIME_EVT_REC_FAILED`.

> Em `DORIME_EVT_DATA_REC`, o ponteiro `data` aponta para o buffer interno, que é **liberado logo após o callback**. A aplicação **deve copiar** os dados.

### 8.4 Códigos de erro (`dorime_err_e`)

`DORIME_OK`, `DORIME_FAILED`, `DORIME_NOT_ALLOWED`, `DORIME_NOT_INITIALIZED`, `DORIME_INVALID_PARAMETERS`, `DORIME_INVALID_HANDLE`, `DORIME_NO_MEMORY`, `DORIME_UNKNOWN`.

---

## 9. O *port*: contrato com o hardware

A biblioteca só conversa com o hardware pelas funções abaixo. O contrato muda um pouco conforme o `enRxMode`.

### 9.1 Funções comuns aos dois modos

| Função | Contrato |
|---|---|
| `uint8_t tx(uint8_t *data, uint16_t len)` | **Não bloqueante.** Inicia a transmissão de `len` bytes e retorna `0` se aceitou. Quando **todos** os bytes saíram, chamar `dorime_tx_event()` |
| `void abort(void)` | Obrigatória. Modo BYTE: cancela uma **transmissão** pendente (**não** pode interromper a recepção). Modo PACKET: cancela transmissão **e** recepção pendentes e esvazia o FIFO de recepção |
| `uint8_t dir(dorime_interface_dir_e dir)` | Opcional. `TX`: habilita o driver (DE=1). `RX`: habilita recepção. `SLEEP`: reservado. Retorna `0` se OK. Com `DORIME_DIR_IN_ISR = 1` é chamada também da ISR de TC |
| `uint32_t getCnt(void)` | Contador livre de 32 bits (ex.: `HAL_GetTick`). O *overflow* é tratado |
| `void lock(void)` / `void unlock(void)` | Opcionais. Protegem o acesso concorrente entre `dorime_send_data()` e o handler |
| `void* alloc(size_t)` / `void free(void*)` | Opcionais, em par |

### 9.2 Recepção no modo BYTE (`DORIME_RX_MODE_BYTE`)

Sem função de port. O port alimenta a biblioteca chamando `dorime_rx_byte()` para cada byte recebido (interrupção de RX) ou `dorime_rx_bytes()` (DMA/FIFO). A recepção deve ficar **sempre habilitada**.

Checklist:

- [ ] Cada byte recebido vai para `dorime_rx_byte()` (ou o bloco para `dorime_rx_bytes()`); a recepção **nunca** é parada.
- [ ] `abort` cancela só a transmissão (ex.: `HAL_UART_AbortTransmit`, **não** `HAL_UART_Abort`).
- [ ] Erros de UART (overrun, framing, noise) **não interrompem** a recepção: limpe a flag e mantenha o RX armado. A biblioteca trata o byte ruim pelo CRC.
- [ ] Se a recepção por DMA/FIFO entrega bytes com atraso (ver §13.1), descarte o eco do RS485 no próprio port.

### 9.3 Recepção no modo PACKET (`DORIME_RX_MODE_PACKET`)

| Função | Contrato |
|---|---|
| `uint8_t rx(uint8_t *data, uint16_t len)` | Obrigatória. **Não bloqueante.** Inicia a recepção de **exatamente** `len` bytes em `data` e retorna `0` se aceitou. Quando completar, chamar `dorime_rx_event()`. Deve descartar bytes velhos e flags de erro pendentes antes de armar |

Checklist:

- [ ] `rx` arma a recepção de `len` bytes, retorna `0` só se armou, e limpa resíduos (FIFO, overrun) antes.
- [ ] `dorime_rx_event()` só é chamada quando os `len` bytes foram recebidos.
- [ ] `abort` cancela a **transmissão e a recepção** e esvazia o FIFO (ex.: `HAL_UART_Abort`).
- [ ] Erros de UART que encerram a recepção em curso chamam `dorime_abort()` (sem isso o `IDLE` ficaria surdo, pois a recepção armada nunca completaria).
- [ ] A recepção é armada pela biblioteca a cada etapa: o port **não** deve armá-la por conta própria.

### 9.4 Checklist final (ambos os modos)

- [ ] `tx` retorna `0` somente se a transmissão foi realmente iniciada.
- [ ] `dorime_tx_event()` é chamada no **fim físico** da transmissão. No RS485, use a interrupção de **Transmission Complete (TC)**, nunca "TX register empty".
- [ ] `dir`, se usado com `DORIME_DIR_IN_ISR = 1`, é seguro em ISR (apenas escrita de GPIO).
- [ ] `getCnt` não para.

---

## 10. Exemplo completo (STM32 HAL + RS485)

Exemplo para um STM32G4 com `USART1` e transceiver RS485 com pino DE/RE controlado por GPIO. Adapte nomes de pinos e periféricos. Os trechos de HAL **não foram compilados nem testados em hardware**: confira nomes e comportamento na sua versão do HAL.

### 10.1 Modo BYTE: port com interrupção por byte (`dorime_port.c`)

```c
#include "main.h"
#include "dorime-sp.h"

extern UART_HandleTypeDef huart1;

dorime_t dorime_dev;          // global: já nasce zerada
static uint8_t rx_byte;       // destino da recepção de 1 byte

static uint8_t port_tx(uint8_t *data, uint16_t len){
	return (HAL_UART_Transmit_IT(&huart1, data, len) == HAL_OK) ? 0 : 1;
}

static void port_abort(void){
	HAL_UART_AbortTransmit(&huart1);   // só a TX: a RX continua ativa
}

// Com DORIME_DIR_IN_ISR = 1 esta função roda também na ISR de TC
static uint8_t port_dir(dorime_interface_dir_e dir){
	HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin,
			(dir == DORIME_INTERFACE_DIRECTION_TX) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	return 0;
}

static uint32_t port_ms(void){
	return HAL_GetTick();
}

/* Callbacks do HAL -> biblioteca */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	if (huart == &huart1){
		dorime_rx_byte(&dorime_dev, rx_byte);
		HAL_UART_Receive_IT(&huart1, &rx_byte, 1);     // próximo byte
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	if (huart == &huart1) dorime_tx_event(&dorime_dev);   // dispara no TC
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
	// overrun/framing/noise: o byte ruim se perde, a biblioteca resolve pelo CRC.
	// Basta manter a recepção armada.
	if (huart == &huart1){
		__HAL_UART_CLEAR_OREFLAG(&huart1);
		HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
	}
}

void dorime_port_init(uint16_t address){
	dorime_dev.u16Address           = address;   // 0x0000 = Controller
	dorime_dev.enRxMode             = DORIME_RX_MODE_BYTE;   // padrão, explícito aqui
	dorime_dev.u32MsPerCount        = 1;
	dorime_dev.u32Timeout           = 50;
	dorime_dev.u32ByteTimeout       = 2;
	dorime_dev.u32InterByteTimeout  = 10;
	dorime_dev.u32BusIdleTime       = 5;         // 0 desliga a escuta antes de falar
	dorime_dev.u32BroadcastGuard    = 2;
	dorime_dev.u16MaxDataLen        = 64;

	DORIME_FXN_SET_TX(&dorime_dev, port_tx);
	DORIME_FXN_SET_ABORT(&dorime_dev, port_abort);
	DORIME_FXN_SET_DIR(&dorime_dev, port_dir);
	DORIME_FXN_SET_TCKCNT(&dorime_dev, port_ms);

	if (dorime_init(&dorime_dev) != DORIME_OK){
		Error_Handler();
	}
	HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   // liga a recepção (permanente)
}
```

### 10.2 Modo BYTE: alternativa com DMA circular + IDLE line

Para baud altos (ou muitos bytes por segundo), receba por DMA circular e entregue os bytes novos em bloco:

```c
static uint8_t  dma_buf[128];
static uint16_t dma_last;

static void port_rx_start(void){
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, sizeof(dma_buf));  // DMA em modo circular
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t pos){
	if (huart != &huart1) return;
	if (pos == dma_last) return;

	if (pos > dma_last){
		dorime_rx_bytes(&dorime_dev, &dma_buf[dma_last], pos - dma_last);
	}
	else{   // deu a volta no buffer
		dorime_rx_bytes(&dorime_dev, &dma_buf[dma_last], sizeof(dma_buf) - dma_last);
		if (pos) dorime_rx_bytes(&dorime_dev, dma_buf, pos);
	}
	dma_last = pos;
}
```

Com DMA os bytes chegam à biblioteca **depois** de recebidos. Se o transceiver devolve o eco da sua própria transmissão, esses bytes seriam entregues depois do TC, quando a biblioteca já não os filtra. Descarte-os no `dir(RX)`, avançando o ponteiro do DMA:

```c
static uint8_t port_dir(dorime_interface_dir_e dir){
	HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin,
			(dir == DORIME_INTERFACE_DIRECTION_TX) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	if (dir == DORIME_INTERFACE_DIRECTION_RX){
		// posição atual do DMA: tudo o que veio antes (eco) é descartado
		dma_last = sizeof(dma_buf) - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
	}
	return 0;
}
```

Se o hardware desliga o receptor durante a transmissão (RE# ligado ao DE), não há eco e isso é desnecessário.

### 10.3 Modo PACKET: port com recepção de tamanho fixo

Mesmo hardware, agora com `enRxMode = DORIME_RX_MODE_PACKET`. A biblioteca arma a recepção a cada etapa; o port só precisa executar o que ela pede:

```c
static uint8_t port_tx(uint8_t *data, uint16_t len){
	return (HAL_UART_Transmit_IT(&huart1, data, len) == HAL_OK) ? 0 : 1;
}

static uint8_t port_rx(uint8_t *data, uint16_t len){
	// descarta resíduos (eco, ruído) antes de armar
	__HAL_UART_CLEAR_OREFLAG(&huart1);
	__HAL_UART_FLUSH_DRREGISTER(&huart1);
	return (HAL_UART_Receive_IT(&huart1, data, len) == HAL_OK) ? 0 : 1;
}

static void port_abort(void){
	HAL_UART_Abort(&huart1);                 // aqui cancela TX **e** RX
	__HAL_UART_CLEAR_OREFLAG(&huart1);
	__HAL_UART_FLUSH_DRREGISTER(&huart1);
}

/* port_dir() e port_ms() iguais aos do modo BYTE */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	if (huart == &huart1) dorime_rx_event(&dorime_dev);   // os `len` bytes chegaram
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	if (huart == &huart1) dorime_tx_event(&dorime_dev);   // dispara no TC
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
	// o erro encerrou a recepção em curso: a biblioteca esperaria para sempre
	if (huart == &huart1) dorime_abort(&dorime_dev);
}

void dorime_port_init(uint16_t address){
	dorime_dev.u16Address           = address;
	dorime_dev.enRxMode             = DORIME_RX_MODE_PACKET;
	dorime_dev.u32MsPerCount        = 1;
	dorime_dev.u32Timeout           = 50;
	dorime_dev.u32ByteTimeout       = 2;
	dorime_dev.u32CooldownTimeout   = 100;    // > resto da maior transação alheia
	dorime_dev.u32BroadcastGuard    = 5;
	dorime_dev.u16MaxDataLen        = 64;

	DORIME_FXN_SET_TX(&dorime_dev, port_tx);
	DORIME_FXN_SET_RX(&dorime_dev, port_rx);  // obrigatória neste modo
	DORIME_FXN_SET_ABORT(&dorime_dev, port_abort);
	DORIME_FXN_SET_DIR(&dorime_dev, port_dir);
	DORIME_FXN_SET_TCKCNT(&dorime_dev, port_ms);

	if (dorime_init(&dorime_dev) != DORIME_OK){
		Error_Handler();
	}
	// Não arme a recepção aqui: o IDLE faz isso na primeira chamada do handler
}
```

Com DMA de bloco, `port_rx` inicia `HAL_UART_Receive_DMA(&huart1, data, len)` e `HAL_UART_RxCpltCallback` continua chamando `dorime_rx_event()`. O restante (callback de eventos, laço principal, envio) é idêntico ao do modo BYTE.

### 10.4 Callback de eventos

```c
static uint8_t  app_rx_buf[64];
static uint16_t app_rx_len;
static uint16_t app_rx_src;
static volatile bool app_rx_broadcast;
static volatile bool app_rx_ready;

void dorime_cb_event(dorime_t *control, dorime_event_e event, void *params){
	(void)control;

	switch (event){
	case DORIME_EVT_ADDR_MATCH: {
		dorime_evparams_addr_match_t *m = (dorime_evparams_addr_match_t*)params;
		// m->src = quem vai falar com este dispositivo (ex.: marcar "enlace vivo")
		(void)m;
		break;
	}
	case DORIME_EVT_DATA_REC: {
		dorime_evparams_data_t *d = (dorime_evparams_data_t*)params;
		// COPIAR: o buffer é liberado logo após o callback
		memcpy(app_rx_buf, d->data, d->len);
		app_rx_len = d->len;
		app_rx_src = d->src;                         // QUEM enviou
		app_rx_broadcast = (d->dst == DORIME_ADDR_BROADCAST);
		app_rx_ready = true;
		break;
	}
	case DORIME_EVT_ACK_OK: {
		dorime_evparams_ack_t *a = (dorime_evparams_ack_t*)params;
		// a->src = quem confirmou o envio (em broadcast: DORIME_ADDR_BROADCAST)
		(void)a;
		break;
	}
	case DORIME_EVT_SEND_FAILED:
	case DORIME_EVT_TIMEOUT: {
		dorime_evparams_fail_t *f = (dorime_evparams_fail_t*)params;
		// f->src == control->u16Address: falhou o NOSSO envio para f->dst
		// caso contrário: uma recepção de f->src expirou
		(void)f;
		// sinalizar à aplicação para retentar
		break;
	}
	case DORIME_EVT_REC_FAILED:        // params pode ser NULL (remetente desconhecido)
	default:
		break;
	}
}
```

### 10.5 Laço principal

```c
int main(void){
	HAL_Init();
	/* ... clocks, GPIO, UART ... */
	dorime_port_init(0x0001);          // este nó é o Target 1

	while (1){
		dorime_handler(&dorime_dev);   // chamar o mais rápido possível

		if (app_rx_ready){
			app_rx_ready = false;
			/* processa app_rx_buf / app_rx_len */
		}
	}
}
```

### 10.6 Enviando dados

```c
static const uint8_t msg[] = "temperatura=25.3";

// Target -> Controller
dorime_err_e e = dorime_send_data(&dorime_dev, DORIME_ADDR_CONTROLLER, msg, sizeof(msg));

// Controller -> Target 3
dorime_send_data(&dorime_dev, 0x0003, msg, sizeof(msg));

// Controller -> todos
dorime_send_data(&dorime_dev, DORIME_ADDR_BROADCAST, msg, sizeof(msg));
```

> `dorime_send_data()` **copia** os dados: `msg` pode ser uma variável local ou ser reutilizada logo após a chamada. (O `static` aqui é só para o exemplo.)

### 10.7 Duas instâncias (RF + RS485)

Cada interface tem sua `dorime_t`, seu anel e suas funções de port. Os callbacks de UART roteiam cada byte para a instância certa, e o callback de eventos distingue a origem pelo primeiro parâmetro:

```c
void dorime_cb_event(dorime_t *control, dorime_event_e event, void *params){
	if (control == &dorime_rs485) { /* ... */ }
	else if (control == &dorime_rf) { /* ... */ }
}
```

### 10.8 Exemplo completo de Target

O arquivo `dorime-target-exemplo.c` traz uma aplicação de Target completa (STM32 + RS485): protocolo de comandos, resposta ao Controller com atraso, retentativas, broadcast sem resposta, filtro por `params->src` e estado seguro por perda do enlace.

---

## 11. Padrões de uso

### 11.1 Consulta periódica (*polling*) pelo Controller

O Controller pergunta, um por vez, a cada Target, e o Target responde. Como o meio é compartilhado, **o Controller serializa a conversa**: nunca consulta o próximo antes de concluir a resposta do anterior.

```
Controller                          Target N
   | -- send_data(N, "REQ") ---------> |     (transação 1: START/ACK/DATA/ACK)
   |                                   |  DORIME_EVT_DATA_REC -> app prepara resposta
   | <------------ send_data(0, "RSP") |     (transação 2, iniciada pelo Target)
   |  DORIME_EVT_DATA_REC              |
   |  -> próximo Target                |
```

Notas:

- O Controller identifica **qual Target respondeu** pela origem do pacote (`params->src` em `DORIME_EVT_DATA_REC`): a carga útil da resposta não precisa repetir o endereço do Target.
- O Target pode chamar `dorime_send_data()` **dentro** do callback `DORIME_EVT_DATA_REC`: o pedido fica pendente e é iniciado assim que a máquina volta a `IDLE`. Como os dados são copiados na chamada, o buffer da resposta não precisa ser persistente. (Esse caso é coberto pelo teste T11.)
- **Modo BYTE:** como a recepção é bufferizada, o Controller **não perde** o início da resposta mesmo que o Target responda antes de ele voltar a `IDLE`. Ainda assim, um pequeno atraso na resposta e `u32BusIdleTime > 0` deixam o enlace mais previsível em RF.
- **Modo PACKET:** os bytes que chegam antes de o Controller rearmar a recepção **se perdem**. Atrase a resposta do Target em alguns ms (agendando o envio no laço principal) e chame o handler com alta frequência.
- O Controller deve ter um **timeout de aplicação** para a resposta e então seguir para o próximo Target.

### 11.2 Comando em broadcast

O Controller envia um comando a todos sem esperar confirmação. Se for necessário saber quem recebeu, siga com consultas unicast individuais (ou projete o comando para ser idempotente e repita-o).

### 11.3 Retentativa

`dorime_send_data()` retorna `DORIME_NOT_ALLOWED` enquanto a máquina não voltou a `IDLE`. Um padrão simples:

```c
static bool     retry_pending;
static uint8_t  retry_count;
static uint16_t retry_dest;

void dorime_cb_event(dorime_t *c, dorime_event_e ev, void *p){
	if (ev == DORIME_EVT_SEND_FAILED || ev == DORIME_EVT_TIMEOUT){
		if (retry_count < 3){ retry_count++; retry_pending = true; }
	}
	else if (ev == DORIME_EVT_ACK_OK){
		retry_pending = false; retry_count = 0;
	}
}

/* no laço principal */
if (retry_pending){
	if (dorime_send_data(&dev, retry_dest, tx_buf, tx_len) == DORIME_OK){
		retry_pending = false;     // aceito; aguarda novo resultado
	}                               // NOT_ALLOWED: tenta na próxima volta
}
```

Como o ID só avança após sucesso, a retentativa reusa o mesmo ID, e o receptor pode, se quiser, identificar duplicatas na aplicação (ver §14.3).

### 11.4 Uso com RTOS

- Rode `dorime_handler()` em **uma única task** com período curto (1 ms) ou, melhor, acorde-a por *task notification* a partir das ISRs que chamam `dorime_rx_byte()`/`dorime_tx_event()`.
- Dimensione `DORIME_RX_RING_SIZE` para o **pior atraso** da task (preempção por tarefas de maior prioridade), ver §13.4.
- Se `dorime_send_data()` for chamada de outra task, forneça `lock`/`unlock` (mutex ou seção crítica).
- Use `DORIME_FXN_SET_MALLOC`/`FREE` com o alocador do RTOS (ex.: `pvPortMalloc`/`vPortFree`).

---

## 12. Dimensionando os parâmetros de tempo

### 12.1 Tempo no fio

Para UART 8N1, cada byte ocupa 10 bits:

```
t_byte(ms) = 10 * 1000 / baud
```

| Baud | t_byte | Quadro de 18 B | Transação unicast com 32 B de dados* |
|---|---|---|---|
| 1 200 | 8,33 ms | 150 ms | ~870 ms |
| 9 600 | 1,04 ms | 18,8 ms | ~108 ms |
| 115 200 | 0,087 ms | 1,6 ms | ~9,0 ms |

\* Uma transação unicast trafega `18 (START) + 18 (ACK) + 18+Len (DATA) + 18 (ACK) = 72 + Len` bytes, mais as latências de handler e de comutação de direção. Com 32 B úteis, são 104 B no fio: **eficiência de ~31%**. Quanto maior o payload, melhor a relação.

### 12.2 Regras práticas

- **`u32Timeout`** precisa cobrir: o tempo de transmitir um quadro de 18 B + a latência do handler (local e remoto) + o tempo que o outro lado leva para responder + margem. Ponto de partida: `2 × (18 × t_byte) + 10 ms`.
- **`u32ByteTimeout`**: ≥ `t_byte`, com folga (ex.: `1,5 × t_byte`, arredondado para cima em ms). Em enlaces com latência de módulo (rádio com buffer interno), aumente.
- **`u32InterByteTimeout`** (modo BYTE): maior pausa **legítima** entre dois bytes de um mesmo quadro. Deve ser maior que `t_byte` e que o jitter do enlace (módulos RF que agrupam bytes podem inserir pausas de vários ms). Valores baixos descartam quadros bons; valores altos retardam a liberação da linha após um quadro truncado.
- **`u32BusIdleTime`** (modo BYTE): silêncio mínimo antes de transmitir. Um valor de 2 a 4 × `t_byte` é um ponto de partida; deve ser **maior que a pausa entre quadros** de uma transação alheia (turnaround) para realmente proteger. Em RF, inclua a latência do módulo.
- **`u32BroadcastGuard`**: folga entre START e DATA em broadcast. Modo BYTE: como os bytes ficam no anel, basta cobrir a latência do handler dos receptores (poucos ms; `0` costuma funcionar). Modo PACKET: os receptores só armam a recepção do DATA depois de processar o START, então o guard **precisa** cobrir essa latência (alguns ms ou mais).
- **`u32CooldownTimeout`** (modo PACKET): deve ser **maior que o restante da maior transação alheia**, ou seja, `(72 + Len) × t_byte` mais as latências, contado a partir do START. Se for menor, o dispositivo rearma a recepção no meio de quadros alheios e os confunde com START (gerando `DORIME_EVT_REC_FAILED` e novos *cooldowns*). Se for exagerado, ele fica surdo por mais tempo: o Controller deve espaçar as transações (§13.13).
- Os parâmetros precisam ser **coerentes entre os dispositivos**, sobretudo `u16MaxDataLen`: um START com `Len` maior que o limite do receptor é tratado como ruído e ignorado, e o emissor só vê o timeout.

---

## 13. Pontos de atenção

### 13.1 Direção do transceiver, TC e eco (RS485)

- Libere o driver (DE) só depois que o **último bit saiu**. Chame `dorime_tx_event()` a partir do **TC**, não do TXE.
- Com `DORIME_DIR_IN_ISR = 1` (padrão), a troca TX→RX acontece **na própria ISR de TC**, o que minimiza o *turnaround*. Nesse caso `dir` precisa ser segura em ISR (escrita de GPIO). Se `dir` faz algo pesado (ex.: configurar um rádio por SPI), use `DORIME_DIR_IN_ISR=0` e aceite a latência do handler.
- **Eco (modo BYTE):** enquanto transmite, a biblioteca descarta os bytes que chegam em `dorime_rx_byte()`. O descarte termina no `dorime_tx_event()`. Isso funciona quando a UART entrega cada byte em tempo real (interrupção por byte). Com **DMA/FIFO**, os bytes chegam depois: descarte o eco no port (exemplo em §10.2) ou ligue o RE# do transceiver ao DE para ele não ouvir a própria transmissão.
- Terminação e polarização (*bias*) do barramento reduzem bytes espúrios quando a linha está ociosa. Mesmo assim, o parser tolera esse ruído.

### 13.2 Enlaces RF 433 MHz

- Prefira módulos **transparentes** (que entregam os bytes da UART sem reenquadrar). Módulos que fragmentam em pacotes internos (ex.: 58 bytes por pacote aéreo) podem inserir pausas no meio do quadro: aumente `u32InterByteTimeout` e `u32ByteTimeout`.
- Módulos têm **tempo de comutação TX↔RX** e de estabilização do receptor. Contabilize isso no `u32Timeout` e em `u32BusIdleTime`, ou aguarde dentro de `port_dir()`.
- A taxa aérea costuma ser baixa (1,2 kbps a 9,6 kbps): use a tabela da §12.1.
- Há risco de **perda e corrupção de bytes**: o parser, o CRC-32 e os NOT_ACK/timeouts tratam isso, mas a aplicação deve ter política de retentativa (§11.3).
- Verifique o ciclo de trabalho (*duty cycle*) permitido pela regulamentação local para a faixa em uso.

### 13.3 Contexto de execução e *race conditions*

- Só o `dorime_handler()` altera o estado. Não chame o handler de ISR nem em duas tasks.
- `dorime_rx_byte()` e `dorime_rx_bytes()` (modo BYTE) são produtores do anel e devem ser chamadas por **um único contexto** por instância (a ISR de RX, ou o callback do DMA). Não misture dois produtores concorrentes.
- `dorime_tx_event()` só seta flags (e chama `dir`, se `DORIME_DIR_IN_ISR = 1`).
- O `lock`/`unlock` só é necessário se `dorime_send_data()` rodar em outro contexto que o handler. Em RTOS, use mutex; se `dorime_send_data()` puder ser chamada de ISR, o lock deve desabilitar interrupções.

### 13.4 Tamanho do anel e estouro (modo BYTE)

O anel precisa guardar os bytes que chegam **enquanto o handler não roda**:

```
DORIME_RX_RING_SIZE  >=  (bytes por ms) * (pior período do handler, em ms) + margem
```

Exemplo: 115200 baud ≈ 11,5 bytes/ms. Com handler a cada 1 ms, 16 a 32 bytes bastam; se uma tarefa de maior prioridade pode segurar a CPU por 5 ms, use 64 ou mais.

Se o anel encher, os bytes novos são **perdidos** (`dorime_rx_byte()` devolve `DORIME_FAILED` e `stats.u32RxOverflow` conta). O quadro afetado falha no CRC e é tratado como ruído (timeout/NOT_ACK + retentativa). O anel **não** precisa conter um quadro inteiro, porque o parser consome os bytes continuamente.

Com DMA, o buffer do DMA faz o papel de FIFO, e o anel só recebe os blocos já entregues ao `dorime_rx_bytes()` (que devolve `DORIME_FAILED` se o bloco não couber).

### 13.5 Ruído, quadros alheios e ressincronização (modo BYTE)

- **Quadros alheios** (destinados a outro dispositivo) são lidos até o fim (CRC conferido) e descartados, **sem evento e sem período de "surdez"**. O dispositivo segue escutando.
- Durante uma transação alheia, um dispositivo com `dorime_send_data()` pendente **pode** tentar transmitir. Use `u32BusIdleTime` para reduzir isso (escuta antes de falar), e projete a aplicação para o Target só transmitir quando consultado.
- Um quadro truncado só libera o parser após `u32InterByteTimeout` ou quando chega o quadro seguinte (que é encontrado dentro dos bytes já acumulados).
- A aplicação pode monitorar `stats.u32CrcErrors` e `stats.u32Resyncs` como indicadores de qualidade do enlace.

### 13.6 Memória

- **Envio:** o buffer (`18 + Len` bytes) é alocado em `dorime_send_data()`, onde os dados são **copiados**. Ele já é o quadro DATA: cabeçalho e CRC são preenchidos quando o envio começa. É liberado quando o envio termina (`DORIME_EVT_ACK_OK`), falha (`DORIME_EVT_SEND_FAILED`, `DORIME_EVT_TIMEOUT`) ou é abortado (`dorime_abort()`). Enquanto o envio está pendente ou em curso, o buffer fica alocado.
- **Recepção:** o buffer (`18 + Len` bytes) é alocado em `ADDR_CHECK`, a cada transação recebida, e liberado em `ABORT`.
- **Pior caso de heap:** até dois buffers ao mesmo tempo (um de recepção e um de envio pendente), cada um de até `18 + u16MaxDataLen` bytes.
- **Falta de memória:** no envio, `dorime_send_data()` devolve `DORIME_NO_MEMORY` (nada é enfileirado, sem evento); na recepção, `DORIME_EVT_REC_FAILED`. Não há travamento.
- **Contextos do alocador:** `dorime_send_data()` aloca (no contexto de quem chama) e o handler libera. O alocador precisa ser seguro entre esses contextos: `pvPortMalloc`/`vPortFree` do FreeRTOS são; com a newlib, o `malloc` exige `__malloc_lock`/`__malloc_unlock` implementados. Em laço principal sem RTOS (um só contexto) não há problema.
- Em sistemas sem heap, ou com restrições de fragmentação, forneça um alocador próprio (pool de blocos fixos de `18 + u16MaxDataLen` bytes, por exemplo) via `DORIME_FXN_SET_MALLOC`/`FREE`.
- Uso fixo: `sizeof(dorime_t)` fica em torno de **300 bytes** em ARM de 32 bits com `DORIME_RX_RING_SIZE = 64` (inclui o anel de 64 B e o buffer de 18 B para START/ACK). Cada `DORIME_RX_RING_SIZE` adicional soma 1 byte por instância.
- Como o `Len` do START determina o tamanho do `malloc` da recepção, `u16MaxDataLen` é a defesa contra START malformados que pediriam um buffer enorme. **Defina-o com o menor valor que atenda à aplicação.**

### 13.7 Tempo de vida dos dados

| Dado | Validade |
|---|---|
| `data` passado a `dorime_send_data()` | **Só até a função retornar** (os dados são copiados): pode ser local, reutilizado ou alterado em seguida |
| `params->data` em `DORIME_EVT_DATA_REC` (e todos os `params`) | **Só durante o callback**. Copie |
| Dados de resposta enviados de dentro do callback | Copiados na chamada: podem vir de qualquer lugar válido naquele instante (pilha, `params->data`...) |

### 13.8 `dorime_send_data()` e o estado da máquina

- Depois de `DORIME_EVT_ACK_OK`/`SEND_FAILED`/`TIMEOUT`, ainda não é possível enviar de novo: a máquina precisa passar por `ABORT` → `IDLE` (uma ou duas chamadas do handler). Use laço de retentativa (§11.3), não assuma `DORIME_OK` imediato.
- Modo BYTE: um pedido de envio durante uma recepção em andamento fica **pendente** e é iniciado quando a máquina voltar a `IDLE` **e** a linha estiver livre. Ele não cancela a recepção.
- Modo PACKET: com a máquina em `IDLE`, o pedido **cancela** a recepção pendente e transmite. Uma recepção em outro estado (ex.: aguardando DATA) termina antes.

### 13.9 `dorime_abort()` e o port

- **Modo BYTE:** o `abort` do port deve cancelar só a transmissão. Se ele parar também a recepção (ex.: `HAL_UART_Abort` em vez de `HAL_UART_AbortTransmit`), o dispositivo ficará surdo, pois ninguém rearma a recepção por byte.
- **Modo PACKET:** o `abort` do port deve cancelar transmissão **e** recepção (a biblioteca rearma a recepção sozinha).
- `dorime_abort()` descarta também um envio pendente **sem gerar evento**, libera o buffer interno dele e, no modo BYTE, esvazia o anel.

### 13.10 Compatibilidade do CRC e da versão

- Todos os nós precisam usar o **mesmo CRC** (`xcrc32` e a versão interna são equivalentes; uma implementação reflexa "CRC-32 padrão" **não** é).
- Pacotes com `MAJOR` diferente são rejeitados (ignorados como ruído). Uma mudança incompatível de formato exige incrementar `DORIME_VERSION_MAJOR`. Foi o que aconteceu ao acrescentar o campo `Src`: **a versão 2.0 não conversa com a 1.0**, então atualize todos os nós da rede.

### 13.11 Segurança

- O CRC detecta corrupção acidental, **não** adulteração intencional.
- Não há autenticação nem criptografia, e o endereço de destino pode ser forjado por qualquer nó na linha. Se isso importa, adicione assinatura/criptografia (ex.: HMAC, AES-CCM) no payload, na camada de aplicação.

### 13.12 Endianness e alinhamento

O formato no fio é fixo em little-endian, independente da arquitetura. Não há acesso a campos desalinhados (o que causaria *HardFault* em Cortex-M0/M0+), pois a (de)serialização é feita byte a byte.

### 13.13 Particularidades do modo PACKET

- **Alinhamento:** a janela de recepção tem tamanho fixo. Um byte espúrio, ou parte de um quadro alheio, desloca a janela e os quadros seguintes chegam desalinhados. A biblioteca só recupera o alinhamento **abortando a recepção e esperando o meio silenciar** (*cooldown*). Em enlaces ruidosos isso significa perda de transações; use o modo BYTE nesses casos.
- **Dispositivo "surdo":** depois de um START alheio ou de uma falha, o dispositivo fica `u32CooldownTimeout` ms sem escutar. Um START dirigido a ele nesse intervalo é perdido e o emissor só vê timeout. No Controller, **espace as transações** a Targets diferentes (≥ o *cooldown* dos Targets) ou aceite retentativas.
- **Eventos espúrios:** se o *cooldown* for curto demais, o dispositivo rearma no meio de uma transação alheia e gera `DORIME_EVT_REC_FAILED` (§12.2). A aplicação não deve tratar `REC_FAILED` do `IDLE` como erro grave nesse modo.
- **Turnaround:** os bytes que chegam entre uma recepção completa e o rearme **se perdem**. Mantenha o handler rápido, use `u32BroadcastGuard` e atrase respostas (§11.1).
- **Limpeza do FIFO:** o `_rx` deve descartar resíduos (eco do RS485, overrun) antes de armar, e o `abort` deve esvaziar o FIFO.
- **Erros de UART:** um erro que encerra a recepção em curso precisa chamar `dorime_abort()`, senão o `IDLE` espera para sempre (sem timeout).
- **Parâmetros ignorados:** `u32InterByteTimeout` e `u32BusIdleTime` não têm efeito, e `DORIME_RX_RING_SIZE` não é usado (pode ficar em 4).
- **Redes mistas:** dispositivos em modos diferentes se entendem, pois o formato no fio é o mesmo. Cada um aplica as regras do seu próprio modo.

---

## 14. Limitações conhecidas

### 14.1 O endereço de origem não é autenticado

O campo `Src` diz **quem afirma ter enviado** o pacote; a biblioteca só confere que ele é coerente (não é `0xFFFF`, não é o próprio endereço do receptor, e o ACK vem do destinatário do envio). Qualquer nó na linha pode forjar um `Src`. A biblioteca também **não impõe a topologia** nos pacotes que recebe: um Target pode receber um pacote cujo `Src` é outro Target. Se a aplicação só aceita comandos do Controller, **confira `params->src`** no `DORIME_EVT_DATA_REC` (como faz `dorime-target-exemplo.c`). Para autenticar de verdade, use assinatura/criptografia no payload (§13.11).

### 14.2 Quadro corrompido que não parece o esperado

No modo BYTE, a recepção é robusta a ruído, mas só gera NOT_ACK quando o DATA chega com o **cabeçalho correto** (ID, destino e tamanho) e falha no CRC. Se a corrupção atingir o próprio cabeçalho, o quadro vira ruído e o emissor só percebe por timeout. Um START com `Len` inválido ou acima de `u16MaxDataLen` também é tratado como ruído.

### 14.3 Sem detecção de duplicatas no receptor

Se o ACK final se perder, o emissor (com timeout) pode reenviar com o **mesmo ID**, e o receptor entregará o dado **de novo**. A detecção de duplicatas não foi implementada na biblioteca porque, após um reset do Controller (ID volta a 0), ela descartaria pacotes legítimos. Se necessário, trate na aplicação (ex.: número de sequência no payload).

### 14.4 Sem arbitragem de barramento

Se dois dispositivos iniciarem uma transmissão ao mesmo tempo, ocorre colisão. A escuta antes de falar (`u32BusIdleTime`) só **reduz** a chance: não há detecção de colisão nem *backoff*. **Projete o protocolo de aplicação como mestre/escravo** (o Target só transmite quando consultado) ou implemente *time slots*.

### 14.5 Outros

- Uma transação por instância por vez.
- Quadros alheios são lidos até o fim antes de serem descartados.
- `DORIME_HEADER_RESP` e `DORIME_EVT_RESP_REC` estão reservados e não são usados.
- Resolução de tempo de 1 ms (`u32MsPerCount` é inteiro).
- Comprimento máximo de dados: 65 517 bytes (as funções de tx usam `uint16_t`).

### 14.6 Limitações específicas do modo PACKET

Sem ressincronização (a recuperação é por *cooldown*), perda de bytes no rearme entre etapas, ACK inválido derruba o envio, dispositivo surdo após START alheio e ausência de escuta antes de falar. Detalhes e mitigações na §13.13.

---

## 15. Diagnóstico e depuração

| Sintoma | Causas prováveis |
|---|---|
| `undefined reference to 'xcrc32'` / "Unknown destination type (ARM/Thumb)" | `crc32.c` fora do build (pasta `aux` no Windows, *Exclude from Build*, fora dos *Source Locations*). Solução: renomear a pasta ou usar `DORIME_USE_INTERNAL_CRC32=1` |
| `dorime_init()` devolve `INVALID_PARAMETERS` | Falta `_tx`, `_abort` ou `_tickCont`; timeouts ou `u16MaxDataLen` zerados; endereço `0xFFFF`; só um dos dois (`_memAlloc`/`_memFree`) definido |
| Dispositivo nunca recebe nada | **Modo BYTE:** `dorime_rx_byte()` não está sendo chamada (RX por interrupção não armada); `abort` do port parou a recepção. **Modo PACKET:** `_rx` não arma a recepção ou `dorime_rx_event()` não é chamada; erro de UART sem `dorime_abort()`. Ambos: baudrate/paridade divergentes |
| `dorime_init()` devolve `INVALID_PARAMETERS` com `enRxMode = DORIME_RX_MODE_PACKET` | Falta `DORIME_FXN_SET_RX()` |
| `dorime_rx_byte()` / `dorime_rx_event()` devolvem `DORIME_NOT_ALLOWED` | Função do outro modo: BYTE usa `dorime_rx_byte()`, PACKET usa `dorime_rx_event()` |
| `DORIME_EVT_REC_FAILED` no `IDLE` (modo PACKET) | Janela desalinhada por ruído ou quadro alheio; `u32CooldownTimeout` curto demais |
| Sempre `DORIME_EVT_TIMEOUT` no emissor | Receptor com endereço diferente; baudrate divergente; `dir` mal comutado; `u32Timeout` pequeno para o baudrate; limite `u16MaxDataLen` do receptor menor que o `Len` |
| `stats.u32CrcErrors` crescendo | Ruído/terminação; último byte cortado (fim de TX mal sinalizado no RS485); CRC diferente entre nós |
| `stats.u32RxOverflow` crescendo | Anel pequeno ou handler lento: aumente `DORIME_RX_RING_SIZE` ou chame o handler com mais frequência |
| Último byte do pacote corrompido (RS485) | `dorime_tx_event()` chamada no TXE em vez de TC; DE liberado cedo |
| Dados "fantasmas" depois de transmitir (RS485 com DMA) | Eco entregue após o TC: descartar no port (§10.2) |
| `dorime_send_data()` sempre devolve `NOT_ALLOWED` | Handler não está sendo chamado; envio anterior ainda não terminou; destino inválido para um Target |
| Envio nunca começa (sem erro) | Linha nunca livre: `u32BusIdleTime` maior que as pausas do tráfego, ruído contínuo ou quadro truncado sem `u32InterByteTimeout` adequado |
| Dado chega truncado/estranho na aplicação | Cópia fora do callback (ponteiro já liberado); buffer da aplicação menor que `len` |

Dicas:

- Registre os eventos do callback (ex.: por *log* serial em outra UART) para ver o fluxo.
- No depurador, inspecione `dev._internal.enState`, `bTxBusy`, `rx.u16Got` e `stats`.
- Use um analisador lógico ou conversor RS485↔USB para conferir os quadros no fio: eles são totalmente determinísticos (§4).
- Teste primeiro em **loopback** (dois nós na bancada, cabo curto, baudrate baixo), depois acrescente ruído e distância.

---

## 16. Migração a partir das versões anteriores

### Código original (antes da revisão) e primeira revisão (recepção por pacote inteiro)

Mudanças de API que quebram a compatibilidade:

| Antes | Agora |
|---|---|
| `dorime_send_data(ctrl, data, len)` | `dorime_send_data(ctrl, destAddr, data, len)` |
| `fxns._rx` (receber N bytes) | Continua existindo, mas **só no modo `DORIME_RX_MODE_PACKET`**. No modo BYTE (padrão), entregue cada byte em `dorime_rx_byte()` / `dorime_rx_bytes()` |
| `dorime_rx_event()` | Só no modo PACKET. No modo BYTE, use `dorime_rx_byte()` |
| `fxns._abort` cancelava tx e rx | Modo BYTE: cancela **só a TX**. Modo PACKET: cancela TX e RX (como antes) |
| Tipos `serialTx`, `serialRx`, `dirSelection`, `getCnt`, `serialAbortAll`, `lock`, `unlock`, `memAlloc`, `memFree` | `dorime_tx_f`, `dorime_dir_f`, `dorime_getcnt_f`, `dorime_abort_f`, `dorime_lock_f`, `dorime_unlock_f`, `dorime_alloc_f`, `dorime_free_f` (`serialRx` deixou de existir) |
| `dorime_tick()` (o usuário somava ticks) | Removida: o tempo vem de `fxns._tickCont` e `u32MsPerCount` |
| `DORIME_REDUCED_RAM` (union de pacotes) | Removido: pacotes são serializados em buffers; sem structs `packed` |
| Structs `dorime_pck_*_t` | Removidas (formato definido por offsets `DORIME_PCK_OFF_*`) |
| Estado `DOR_STATE_COOLDOWN` e `u32CooldownTimeout` | Mantidos, usados **só no modo PACKET**. O modo BYTE dispensa o período de "surdez" graças à ressincronização do parser |
| Erro de UART exigia `dorime_abort()` | Modo BYTE: não é mais necessário, mantenha a recepção armada. Modo PACKET: continua necessário |
| Estados `DOR_STATE_SEND_ACK_FINISHED`, `DOR_STATE_SEND_START_FINISHED` | Removidos; novos: `SEND_FINAL_ACK`, `WAITING_FINAL_ACK_SENDED`, `WAITING_DATA_SENDED` |
| `DORIME_EVT_REC_FAILED` em qualquer START inválido | Só para DATA da transação com CRC inválido, falta de memória e falha de tx do ACK |
| Eventos: `ADDR_MATCH`, `DATA_REC`, `RESP_REC`, `REC_FAILED`, `ACK_OK` | Acrescentados `DORIME_EVT_SEND_FAILED` e `DORIME_EVT_TIMEOUT` (ao final do enum) |
| Formato do pacote 1.0 (sem origem) | **2.0**: acrescenta `Src` (2 bytes). Overhead de 16 para 18 bytes; offsets `DORIME_PCK_OFF_DST`/`SRC`/`LEN`/`DATA`; `DORIME_VERSION_MAJOR = 2`. **Não interopera com a 1.0** |
| `DORIME_PCK_OFF_ADDR` | Renomeado para `DORIME_PCK_OFF_DST` |
| ACK do Controller endereçado a `0xFFFF` | ACK endereçado a quem enviou o pacote confirmado |
| `dorime_evparams_data_t` (`len`, `data`) | Acrescentados `src` e `dst` |
| `dorime_evparams_addr_match_t` (`addr`) | Acrescentado `src` |
| `ACK_OK`, `SEND_FAILED`, `TIMEOUT` com `params = NULL` | Passam a ter `params` (`dorime_evparams_ack_t`, `dorime_evparams_fail_t`). `REC_FAILED` também, exceto quando o remetente é desconhecido (`NULL`). Código que testava `params == NULL` deve ser revisto |
| Novos tipos | `dorime_evparams_ack_t`, `dorime_evparams_fail_t` |
| `dorime_send_data()` guardava só o ponteiro (`data` tinha de permanecer válido até o evento final) | **Copia** os dados para um buffer alocado na chamada, liberado ao fim, na falha ou no abort. `data` pode ser reutilizado ao retornar |
| Falta de memória no envio gerava `DORIME_EVT_SEND_FAILED` | `dorime_send_data()` devolve o novo `DORIME_NO_MEMORY` na própria chamada (sem evento) |
| `dorime_send_data()` chamada durante uma recepção sobrescrevia o tamanho esperado do DATA recebido | Corrigido: o envio usa campos próprios (`u16TxLen`, `pu8TxBuf`) |
| Campos de configuração | Novos: `enRxMode`, `u32ByteTimeout`, `u32InterByteTimeout`, `u32BusIdleTime`, `u32CooldownTimeout`, `u32BroadcastGuard`, `u16MaxDataLen`. Macros: `DORIME_RX_RING_SIZE`, `DORIME_DIR_IN_ISR` |
| Enum `dorime_rx_mode_e` | Novo: `DORIME_RX_MODE_BYTE` (0, padrão) e `DORIME_RX_MODE_PACKET`. Quem já usava a recepção por pacote deve definir `enRxMode = DORIME_RX_MODE_PACKET` |
| `u16Address` comparado a `DORIME_TYPE_CONTROLLER` (tipo invertido) | Controller é `u16Address == 0x0000` |

Também foi corrigido o conjunto de erros que impedia a compilação e o funcionamento do código original (macros com `>` em vez de `->`, funções duplicadas ou inexistentes, `inline` sem `static`, ausência da transição `IDLE → ADDR_CHECK`, lado de envio incompleto, CRC do START nunca calculado, leitura de campos multibyte com um único byte etc.).

O formato dos pacotes parte do layout descrito no cabeçalho do projeto original (Header, Version, ID, Addr, Len, Data, CRC-32, Tail), com o CRC cobrindo do Header ao fim dos dados. A versão 2.0 acrescenta o campo `Src` (Header, Version, ID, Dst, Src, Len, Data, CRC-32, Tail).

---

## 17. Validação realizada

A máquina de estados e os dois modos de recepção foram validados em PC (arquivo `dorime-sp-sim-test.c`), com compilação `-Wall -Wextra` (e `-std=c99 -Wpedantic` para a biblioteca) sem *warnings*, execução com AddressSanitizer/UBSan sem erros nem vazamentos, e uma simulação de barramento half-duplex **byte a byte** com um Controller e dois Targets. A simulação entrega um byte por passo; no modo PACKET, os bytes só são aceitos se uma recepção estiver armada (como numa UART real), e os que chegam sem recepção armada se perdem.

O mesmo conjunto de testes roda nos dois modos, com expectativas diferentes onde o comportamento difere:

| # | Cenário | Modo BYTE | Modo PACKET |
|---|---|---|---|
| T0 | `dorime_init()` com `enRxMode` | Aceita sem `_rx` | PACKET sem `_rx` e enum inválido são recusados |
| T0b | Entrada do outro modo | `dorime_rx_event()` → `NOT_ALLOWED` | `dorime_rx_byte()`/`rx_bytes()` → `NOT_ALLOWED` |
| T1 | Controller → Target (unicast) | Entregue; outro Target silencioso | Idem (com *cooldown* maior que a transação alheia) |
| T2 | Target → Controller | Entregue; Target → Target recusado | Idem |
| T3 | Broadcast do Controller | Todos recebem; `ACK_OK` | Idem (com `u32BroadcastGuard` suficiente) |
| T4 | Byte corrompido no DATA | NOT_ACK: `SEND_FAILED` + `REC_FAILED` | Idem |
| T5 | Destino inexistente | `TIMEOUT`; envio seguinte funciona | Idem |
| T6 | `dorime_abort()` no meio da transação | Recupera | Recupera |
| T7 | 20 rajadas de lixo antes de cada transação | Entregues **de primeira** | Entregues, em média com 1 a 2 tentativas (recuperação por *cooldown*) |
| T8 | START truncado, com e sem pausa | Ressincroniza, de primeira | Recupera na tentativa seguinte |
| T9a | ACK de outro ID injetado | Ignorado; ACK real aceito | `SEND_FAILED` imediato; reenvio funciona |
| T9b | ACK com o ID certo, mas vindo de outro Target (`src` errado) | Ignorado; ACK real aceito | `SEND_FAILED` imediato; reenvio funciona |
| T10 | Eco da própria transmissão | Descartado | (não se aplica) |
| T11 | Target responde de dentro do callback | Resposta entregue | Resposta entregue na simulação (em hardware depende do *turnaround*) |
| T12 | Payload de 200 B cheio de bytes parecidos com cabeçalhos | Intacto | Intacto |
| T13 | Estouro do anel | Contado e recupera | (não se aplica) |
| T14 | `u32BusIdleTime` | Funciona | (ignorado) |
| T15 | 300 transações sob interferência aleatória | Sem travar nem corromper memória; transferência limpa funciona no final | Idem |
| T16 | START com `src = 0xFFFF` ou `src` igual ao endereço do receptor | Rejeitado como ruído, sem `ADDR_MATCH` | Idem |
| T17 | `dorime_send_data()` chamada com uma recepção em andamento | As duas transações completam; nada se perde | Idem |
| T18 | Origem dos dados destruída logo após `dorime_send_data()` | O receptor recebe o dado original (cópia interna); buffer liberado após o ACK | Idem |
| T19 | Falha de alocação | `DORIME_NO_MEMORY`, nada enfileirado, o envio seguinte funciona | Idem |
| T20 | Chamada com envio em curso; abort com envio pendente | A segunda chamada não aloca; o abort libera o buffer, sem evento | Idem |

O simulador usa um **alocador com contador**: nos cenários T1, T4, T5, T6 e T17 a T20, e no fim da execução, todos os buffers foram liberados (nenhum vazamento), inclusive nos caminhos de falha, timeout e abort. O T17 também reproduz um defeito corrigido nesta versão: a versão anterior falhava nele.

Os testes T1 a T5 e T11 também **conferem os endereços nos eventos**: `ADDR_MATCH` e `DATA_REC` trazem o `src` de quem enviou (Controller → Target: `0x0000`; Target → Controller: o endereço do Target); `DATA_REC.dst` é `0xFFFF` em broadcast; `ACK_OK.src` é quem confirmou (e `0xFFFF` em broadcast); `SEND_FAILED`, `REC_FAILED` e `TIMEOUT` trazem `src`/`dst` da mensagem. O exemplo `dorime-target-exemplo.c` foi validado separadamente contra um HAL simulado (comandos, broadcast sem resposta, filtro por `src`, retentativas e estado seguro).

Variantes também executadas com sucesso: `DORIME_DIR_IN_ISR=0` com CRC interno (nos dois modos) e `DORIME_RX_RING_SIZE=4` no modo PACKET.

Para rodar:

```
gcc -std=gnu99 -DDORIME_USE_INTERNAL_CRC32=1 -I. dorime-sp-sim-test.c dorime-sp.c -o sim
./sim byte
./sim packet
```

**Não** foram validados: comportamento com UART/RS485/RF reais, temporização em hardware, ruído de linha real, RTOS e uso de memória em alvo. O T15 verifica robustez (sem travamento, sem corrupção de memória e recuperação), não uma taxa de sucesso sob interferência. Recomenda-se uma bateria de testes em bancada antes de produção.

---

## Resumo rápido

1. Zere a `dorime_t`, escolha o modo em `enRxMode` (`DORIME_RX_MODE_BYTE` ou `DORIME_RX_MODE_PACKET`), preencha endereço, timeouts, `u16MaxDataLen` e as funções do port; chame `dorime_init()`.
2. **Modo BYTE:** entregue **cada byte recebido** a `dorime_rx_byte()` (ou blocos a `dorime_rx_bytes()`), mantenha a recepção sempre armada e faça o `abort` cancelar só a TX. **Modo PACKET:** forneça `_rx(buf, len)`, chame `dorime_rx_event()` quando os bytes chegarem e faça o `abort` cancelar TX e RX.
3. Chame `dorime_tx_event()` na ISR de **TC** (nos dois modos).
4. Chame `dorime_handler()` continuamente.
5. Implemente `dorime_cb_event()`; **copie** os dados em `DORIME_EVT_DATA_REC` e use `params->src` para saber quem enviou.
6. Envie com `dorime_send_data(dev, destino, dados, len)` (os dados são copiados: o buffer pode ser reutilizado ao retornar) e trate `ACK_OK`, `SEND_FAILED` e `TIMEOUT`, com retentativa em laço.
7. Dimensione os tempos pelo baudrate e pela latência do handler (§12): `u32Timeout` e `u32ByteTimeout` nos dois modos; `DORIME_RX_RING_SIZE` e `u32InterByteTimeout` no modo BYTE (§13.4); `u32CooldownTimeout` no modo PACKET (§13.13). Mantenha o mesmo CRC e `u16MaxDataLen` em todos os nós.
