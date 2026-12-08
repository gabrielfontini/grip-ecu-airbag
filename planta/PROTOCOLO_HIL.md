# Protocolo HIL pela VCP

Transporte: LPUART1/VCP, 230400 bit/s, 8N1 (115200 até o M1; ver `docs/mudancas.md`). Todos os inteiros e `float32`
IEEE-754 são little-endian. O tamanho máximo de payload é 64 bytes.

## Quadro

| Offset | Campo | Tamanho |
|---:|---|---:|
| 0 | SOF | 2 bytes: `A5 5A` |
| 2 | versão | 1 byte, valor 1 |
| 3 | tipo | 1 byte |
| 4 | tamanho do payload | 1 byte |
| 5 | sequência | 1 byte |
| 6 | payload | 0 a 64 bytes |
| variável | CRC-16/CCITT-FALSE | 2 bytes little-endian |

O CRC usa polinômio 0x1021, inicialização 0xFFFF, sem reflexão e sem XOR
final. Ele cobre `versão`, `tipo`, `tamanho`, `sequência` e o payload; não
cobre o SOF.

## Mensagens

### 0x01 — estado da planta, PC para ECU

Formato Python `struct`: `<5fII`, 28 bytes.

1. velocidade do veículo [m/s]
2. velocidade da roda motriz [m/s]
3. demanda do motorista [%]
4. torque atual do motor [%]
5. coeficiente de atrito (menor μ entre as rodas)
6. flags da planta: bit 0 evento esporádico de baixo μ, bit 1 falha física
   (pneu > 140 °C), bit 2 planta sem TSC1 há mais de 100 ms
7. sequência da planta

A planta envia essa mensagem a cada 10 ms. No firmware padrão, velocidades e
torques de controle chegam pelo CAN/J1939; a mensagem HIL fornece atrito,
flags e heartbeat independente, evitando que o canal HIL substitua o objeto
de avaliação do driver CAN.

**Plano B sem CAN** (`make firmware-hil`, ou seja, `ECU_WHEEL_SOURCE_HIL=1`):
a tHilRx copia velocidades, demanda e torque desta mensagem para o estado do
veículo (sob `state_mutex`) e a tCanTx deixa de transmitir; a planta usa a
0x81 como comando (`--actuator hil`). Estimador, controle, timer, event group
e mailboxes não mudam.

### 0x02 — comando do airbag, PC para ECU (extra)

Formato `<BBhh`, 6 bytes: tipo (1 = pulso de teste, 2 = rearme), duração [ms,
1–60], pico em X e em Y [0,01 g]. O pulso (meia onda) é somado às amostras do
acelerômetro **dentro da ECU** e passa pelo mesmo algoritmo, pela mesma trava de
velocidade e pelas mesmas saídas. O rearme só é aceito com o carro abaixo de 1 m/s.

### 0x81 — comando do atuador, ECU para PC

Formato `<2fIII`, 20 bytes: limite de torque [%], slip, flags do sistema,
sequência do controle e `input_sequence`, a sequência do dado de planta que o
controle usou. No plano B ela é a sequência da 0x01, e a planta mede a ida e
volta de cada quadro (PC → ECU → PC). É enviado a cada 10 ms. Firmware
anterior ao M2 mandava 16 bytes, sem o último campo; a planta aceita os dois.

### 0x82 — diagnóstico, ECU para PC

Formato `<9I2H9H3H`, 64 bytes:

- uptime, flags, heap livre, menor heap livre observado;
- frames CAN RX, perdas CAN RX, frames CAN TX, timeouts CAN TX;
- maior latência botão-resposta em microssegundos;
- WCET do controle e estimador em microssegundos;
- high-water mark em palavras para as nove tarefas, na ordem declarada em
  `ecu_diag.h`;
- mensagens HIL perdidas, bytes RX descartados e timeouts de TX UART.

### Cadência das mensagens 0x82–0x86

A tDiagnostics roda a cada 200 ms e envia **uma** mensagem por ativação, em
rodízio (0x82, 0x83, 0x84, 0x85, 0x86 e, desde o M3, 0x89). Cada uma sai a cada
1,2 s, e a tHilTx nunca tem mais de um quadro de diagnóstico (≤ 72 B) à frente
da 0x81 de 10 ms. No M1 as três saíam juntas e a RTA dava R = 24,4 ms > D = 10 ms
para a tHilTx.

### 0x83 — temporização, ECU para PC

Formato `<9H9H4I4B2I`, 64 bytes (tarefas na ordem de `ecu_diag.h`):

- `wcet_us[9]`: maior tempo início→fim de cada ativação (DWT, inclui preempção);
- `release_jitter_us[9]`: maior desvio do intervalo entre ativações em relação ao período (TIM2);
- latência fim a fim máxima e última [µs]: ISR do HRW/EBC2 → fim do controle;
- eventos de bus-off e recuperações;
- TEC, REC, último código de erro do FDCAN (PSR.LEC) e flags (bit 0 error-passive, bit 1 bus-off);
- ativações do controle e prazos de 5 ms perdidos.

### 0x84 — run-time stats, ECU para PC

Formato `<I9H4H`, 30 bytes: janela [µs], CPU por tarefa em ‰
(mesma ordem), Idle, `Tmr Svc`, outras e número de tarefas do kernel. Vem de
`uxTaskGetSystemState` com o contador TIM2 de 1 MHz.

### 0x85 — tempos de execução e de resposta, ECU para PC (M2)

Formato `<9H9H9H3H`, 60 bytes:

- `exec_max[9]`, `exec_avg[9]` em 0,1 µs: **C** de cada ativação, tempo de CPU
  da própria tarefa (DWT; os hooks `traceTASK_SWITCHED_IN/OUT` param o relógio
  enquanto ela está preemptada por outra tarefa);
- `response_max_us[9]`: **R**, da liberação ao fim (TIM2). Periódicas: a partir
  do tick que as liberou (hook de tick); tCanRx: timestamp da ISR FDCAN;
  tSafety: timestamp da ISR do B1; demais esporádicas: início da ativação;
- maior trecho com o scheduler suspenso (0,1 µs), bordas do B1 vistas pela ISR
  e acionamentos aceitos depois do debounce.

### 0x86 — contadores e bloqueio, ECU para PC (M2)

Formato `<9I9H9BB`, 64 bytes: ativações por tarefa (nº de amostras), maior
seção crítica no `state_mutex` por tarefa (0,1 µs), maior espera para obtê-lo
por tarefa (µs, satura em 255) e timeouts do mutex.

### 0x89 — ISRs e parser HIL da ECU, ECU para PC (M3)

Formato `<5H5IHI2H2B`, 42 bytes:

- `isr_max[5]` em 0,1 µs e `isr_count[5]`: maior duração e número de entradas
  de FDCAN1_IT0 (RX FIFO0 + TX completo), FDCAN1_IT1 (erro/bus-off),
  EXTI15_10 (B1), LPUART1 (1 byte RX ou TX) e TIM6 (timebase da HAL). DWT da
  entrada à saída do `IRQHandler`, com o despacho da HAL; uma ISR preemptada
  por outra de prioridade NVIC maior conta também o tempo da outra;
- maior número de bytes que a tHilRx esvaziou numa ativação;
- contadores do parser da ECU: quadros válidos, erros de CRC e de cabeçalho
  (versão ou comprimento inválidos) — evidência do E6;
- flags do build: bit 0 otimizado (`make OPT=-O2`), bit 1 `make TEST=overrun`
  (E9), bit 2 `WHEEL_SRC=hil`.

0x87 e 0x88 são do extra do airbag (abaixo). A EXTI9_5 e a I2C3 do GY-521 são
medidas como as outras ISRs, mas vão na 0x88 para a 0x89 manter o layout do M3.

Os valores máximos são acumulados desde o reset da placa.

Frames inválidos, versão desconhecida, comprimento
maior que 64 ou CRC incorreto são descartados pelo parser ressíncrono.

### 0x87 — estado do airbag, ECU para PC (extra)

Formato `<6B3h2H2h7HI`, 38 bytes, a 5 Hz e na hora em que um airbag dispara:
estado do sensor (0 ausente, 1 ok, 2 sem INT), WHO_AM_I, flags (bit 0 armado,
1 disparado, 2 pulso de teste, 3 em evento), máscara de airbags (bit 0 motorista,
1 passageiro, 2 lateral/cortina esq., 3 lateral/cortina dir., 4 pré-tensionador),
direções (bit 0 frontal, 1 traseira, 2 esq., 3 dir.), reservado, aceleração bruta
X/Y/Z [mg], pico desde a última 0x87 e pico do último evento [0,01 g], ΔV X e Y
[mm/s], tempo do início do evento até a decisão [ms], latência ISR do INT → saídas
[µs], eventos rejeitados, eventos com airbag desarmado, disparos, erros I2C,
resets da FIFO e total de amostras.

### 0x88 — medições da tCrash, ECU para PC (extra)

Formato `<I10HI`, 28 bytes: ativações, início→fim máx. [µs], C máx. e médio [0,1 µs],
R máx. [µs], pilha livre [palavras], CPU [‰], maior posse [0,1 µs] e maior espera
[µs] do `state_mutex`, C exclusivo máx. da ISR do INT (EXTI9_5) e da I2C3
[0,1 µs] e número de pulsos do INT. Fica fora de 0x82–0x86 porque essas já ocupam 64 bytes.
