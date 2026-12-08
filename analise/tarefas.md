# Modelo de tarefas

Escalonamento preemptivo por prioridade fixa, time slicing desligado.
Periódicas usam `vTaskDelayUntil`; as dirigidas a evento bloqueiam em fila
ou notificação.

**Bloqueio (M3).** Até o M2 as run-time stats da tDiagnostics usavam
`uxTaskGetSystemState`, que suspende o escalonador enquanto percorre as listas
(0,6–0,9 ms medidos em -O0); esse trecho entrava no B de todas as tarefas. No
M3 elas usam `vTaskGetInfo` por tarefa, sem suspender nada, e o B passa a ser
só a maior seção crítica do `state_mutex` de uma tarefa de prioridade menor.

## Tabela de tarefas e atribuição Deadline Monotonic

| Prio | Tarefa | Tipo | T / Tmin | D | Consequência de perder o prazo | Classe |
|---:|---|---|---:|---:|---|---|
| 11 | `tCanRx` | esporádica (fila CAN) | 2,5 ms¹ | 2,5 ms | fila CAN enche, dados de roda envelhecem | firm |
| 10 | `tSafety` | esporádica (B1, erro CAN) + timeout 20 ms | 20 ms² | 5 ms | inibição manual/bus-off aplicados tarde: torque indevido | hard |
| 9 | `tCrash` (extra) | esporádica (INT do GY-521, 1 notificação a cada 5 amostras) | 5 ms | 5 ms | airbag atrasado ou não aberto | hard |
| 8 | `tEstimator` | periódica | 5 ms | 5 ms | controle usa velocidade defasada | firm |
| 7 | `tTractionCtrl` | periódica | 5 ms | 5 ms | slip cresce sem correção → patinação, pneu superaquece | hard |
| 6 | `tCanTx` | periódica (gatekeeper CAN) | 10 ms | 10 ms | TSC1 atrasado; > 100 ms a planta perde o limite | hard |
| 5 | `tHilRx` | periódica (esvazia o anel de RX da UART)³ | 10 ms | 10 ms | heartbeat/atrito da planta atrasados | soft |
| 4 | `tHilCtrl` | periódica | 10 ms | 10 ms | supervisão HIL atrasada | soft |
| 3 | `tHilTx` | esporádica (fila HIL) | 10 ms | 10 ms | telemetria atrasada/descartada (contada) | soft |
| 2 | `Tmr Svc` | timer do FreeRTOS (xTimerReset a cada 5 ms na intervenção) | 5 ms | 20 ms⁵ | retenção de 150 ms termina alguns ms depois (lado seguro) | soft |
| 1 | `tDiagnostics` | periódica | 100 ms⁴ | 100 ms | diagnóstico atrasado | soft |

¹ HRW + EEC1 a 20 ms e EBC2 a 100 ms dão 110 frames/s; Tmin adotado de 2,5 ms
cobre rajadas de até 8 frames em 20 ms.
² Período do timeout de supervisão; o prazo de 5 ms vale para a reação ao
evento (B1 ou bus-off), que é o requisito esporádico de prazo curto.
³ M3 (feedback do M2): até o M2 a tHilRx bloqueava no stream buffer com nível
de disparo de 1 byte e acordava a cada byte (~3 400 ativações/s no E8 do M2),
enquanto a RTA usava T = 10 ms. Agora ela é periódica com `vTaskDelayUntil`
(10 ms, mesmo tick da tHilCtrl e prioridade maior, então o quadro da planta já
está na `hil_plant_queue` quando a tHilCtrl roda) e esvazia o stream a cada
ativação, até 512 B. O T da RTA passa a ser exato e o C cobre todos os bytes
acumulados em 10 ms (≤ 231 B com a linha saturada, ~36 B no uso normal).
Como ninguém precisa ser acordado por byte, o stream buffer foi trocado por um
anel sem trava de 512 B (um produtor, a ISR; um consumidor, a tHilRx), e a ISR
não chama o kernel. Os 512 B cobrem o maior intervalo entre duas leituras, T + R ≤ 20 ms
(461 B a 230 400 bit/s). Custo: um quadro da planta espera até 10 ms para ser
lido. É aceitável porque a tarefa é soft e, no caminho CAN, as rodas chegam
pelo CAN; no plano B (`WHEEL_SRC=hil`) isso entra na latência fim a fim.
⁴ M2: era 1000 ms com as três mensagens de diagnóstico juntas; agora envia uma
mensagem por ativação, para limitar o tempo de linha à frente da 0x81 na
tHilTx. M3: o rodízio tem 6 mensagens (0x82–0x86 e 0x89, C das ISRs), cada uma
a cada 1,2 s.
Extra (airbag): 100 ms, alternando a 0x87 (5 Hz) com 0x82–0x86, 0x88 e 0x89
(cada uma a cada 1,4 s). Continua no máximo uma mensagem por ativação.
⁵ M2 (feedback do M1): o M1 usava D = 5 ms com prioridade 2, abaixo de tarefas
com D = 10 ms, o que contradiz o DM. O único efeito de atrasar o Tmr Svc é
o callback do `tmSlipHold` limpar `SLIP_HOLD` mais tarde, ou seja, a retenção de
150 ms dura um pouco mais e o limite de torque fica ativo por mais tempo — o
lado seguro. Por isso ele é soft com D = 20 ms (≤ 13 % da retenção); como
20 ms > 10 ms, a prioridade 2 passa a seguir o DM. Como R ≤ T (5 ms), a
análise clássica com D > T continua válida.

**Extra (airbag):** a `tCrash` empata em D = 5 ms. Fica abaixo da `tSafety`
(reação curta, ~25 µs) e acima do estimador e do controle: depois de uma batida
o torque vai a 0 % de qualquer forma. A suspensão na leitura I2C (S) não ocupa
CPU. Os blocos de 5 ms vêm da FIFO do sensor (1 kHz): com T = D = 1 ms, só o
bloqueio medido no M2 (B ≈ 0,87 ms) consumiria quase todo o prazo.

**Deadline Monotonic:** a ordem segue D crescente: 2,5 ms → 5 ms → 10 ms →
200 ms. Desempates com mesmo D:

- `tSafety` > `tEstimator` > `tTractionCtrl` (D = 5 ms): segurança acima do
  controle (falha de segurança é a consequência mais grave) e o estimador antes
  do controle para respeitar a precedência estimador → controle no mesmo tick.
- `tCanTx` > tarefas HIL (D = 10 ms): o TSC1 é hard; a telemetria HIL é soft.
- As tarefas HIL entram na análise de escalonabilidade, como pede o enunciado,
  mas não contam para o mínimo de quatro tarefas de aplicação.

`tBootstrap`, criada pelo CubeMX, inicializa UART/FDCAN depois que o
scheduler está rodando e se autodestrói; não é tarefa nominal.

## Objetos de sincronização e comunicação

| Objeto | Tipo | Quem usa | Por que esse objeto |
|---|---|---|---|
| `state_mutex` | mutex (herança de prioridade) | tCanRx, tEstimator, tTractionCtrl, tSafety, tHilCtrl | estado do veículo compartilhado; seções só copiam estruturas |
| `can_rx_queue` | fila 32 × `EcuCanFrame` | ISR FDCAN → tCanRx | desacopla ISR curta da decodificação J1939 |
| `control_mailbox`, `hil_control_mailbox` | fila de 1 com `xQueueOverwrite` | tTractionCtrl → tCanTx / tHilCtrl | consumidor só precisa do comando mais recente |
| anel de RX do HIL (M3; era `hil_rx_stream`) | buffer circular SPSC 512 B, sem trava | ISR LPUART1 → tHilRx (esvaziado a cada 10 ms) | consumidor periódico não precisa ser acordado: a ISR só grava o byte e avança o índice; 512 B cobrem T + R ≤ 20 ms a 230 400 bit/s; bytes perdidos contados |
| `hil_plant_queue`, `hil_tx_queue` | filas 4 e 8 | tHilRx → tHilCtrl; várias → tHilTx | descarta o mais antigo e conta a perda |
| `ecu.events` | event group | todas | estado do sistema lido por várias tarefas sem fila (TC ativo, dados vencidos, bus-off, inibição) |
| notificações de tarefa | `xTaskNotifyFromISR` / `vTaskNotifyGiveFromISR` | B1 e erro FDCAN → tSafety; TX completo → tCanTx/tHilTx | mais leve que semáforo binário quando há um único receptor conhecido |
| `crash_command_queue` (extra) | fila 2 | tHilRx → tCrash | pulso de teste e rearme (0x02) |
| semáforo I2C (extra) | binário | ISR I2C3 → tCrash | separado da notificação do INT, que pode chegar durante a leitura |
| `tmSlipHold` | timer one-shot 150 ms | tTractionCtrl reinicia; callback limpa `ECU_EVT_SLIP_HOLD` | retenção mínima da intervenção sem tarefa extra |

Transmissões nunca acontecem com o mutex tomado. FDCAN e UART esperam a
conclusão por notificação com timeout, sem espera ocupada.

## ISRs

Desde o M3 cada handler é medido pelo DWT da entrada à saída
(`EcuDiag_IsrExit`, mensagem 0x89); os valores medidos entram na RTA no lugar
das estimativas do M1 (tabela em `ensaios/<E8>/medicoes.md`).

| ISR | Prioridade NVIC | Trabalho na ISR | Trabalho adiado |
|---|---:|---|---|
| EXTI15_10 (B1) | 5 | timestamp TIM2 + notificação | tSafety: debounce, inibição, latência |
| FDCAN1_IT0 (RX) | 6 | esvazia o FIFO de hardware (3), timestamp, fila, PA8 alto | tCanRx |
| EXTI9_5 (INT do GY-521, extra) | 6 | conta amostras; a cada 5, timestamp + notificação | tCrash: lê a FIFO e decide |
| I2C3 EV/ER (extra) | 7 | 1 byte; STOP → semáforo binário | tCrash |
| FDCAN1_IT1 (estado de erro) | 7 | lê PSR, marca bus-off, notificação | tSafety: religa após 100 ms |
| LPUART1 | 7 | registradores: 1 byte → anel de RX; próximo byte no TDR; TC → notificação | tHilRx / tHilTx |
| TIM6 | 15 | tick da HAL | — |

As interrupções de erro de protocolo por frame (PEA/PED) ficam desligadas:
sem outro nó para dar ACK elas disparariam a cada retransmissão (~250 µs).
TEC/REC e o último código de erro são lidos sob demanda.
