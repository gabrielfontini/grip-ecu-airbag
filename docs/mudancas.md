# Registro de mudanças

Mudanças de requisito, de arquitetura ou de hardware em relação ao marco
anterior, com o motivo e a evidência. Cada item aponta o commit ou o arquivo
em que a mudança aparece.

## M2 → M3

Respostas à devolutiva do M2 (nota 95). Nenhuma mudança de escopo: os
Must/Should/Could do contrato continuam os mesmos.

### 1. tHilRx periódica (feedback: T = 10 ms na RTA × ~3 400 ativações/s)

- **Problema:** a tHilRx bloqueava no `hil_rx_stream` com nível de disparo de
  1 byte, então acordava a cada byte que a ISR da LPUART1 entregava (1 025 904
  ativações em 300 s no E8 do M2). A RTA usava T = 10 ms (um quadro da planta a
  cada 10 ms), o que subestimava a interferência sobre a tHilCtrl, a tHilTx, o
  Tmr Svc e a tDiagnostics.
- **Opções:** (a) manter o firmware e modelar T = 1 byte (43,4 µs) com o C por
  byte: U da tHilRx > 100 % com o C máximo, inviável; (b) acordar por quadro
  com a interrupção de linha ociosa: continua dependendo de uma hipótese sobre
  o PC; (c) tarefa periódica que esvazia o buffer.
- **Decisão:** (c). `HilRxTask` usa `vTaskDelayUntil(10 ms)` e lê o stream
  com timeout 0 até esvaziar (no máximo 512 B por job). T fica exato; o C cobre
  todos os bytes acumulados em 10 ms; a CPU da tarefa cai. O stream de 512 B
  já cobria o maior intervalo entre leituras (T + R ≤ 20 ms → 461 B).
- **Custo:** um quadro da planta pode esperar até 10 ms para ser lido. A
  tarefa é soft e, no caminho CAN, as rodas chegam pelo CAN.
- **Onde:** `HilRxTask` em `traction_ecu.c`; nota 3 de `analise/tarefas.md`;
  `modelo/svg/06_stm_tHilRx.svg`.

### 2. C das ISRs medido (feedback: medir o C da ISR)

- Cada handler (FDCAN1_IT0, FDCAN1_IT1, EXTI15_10, LPUART1, TIM6) é medido
  pelo DWT da entrada à saída (`EcuDiag_IsrExit`), e o resultado vai na nova
  mensagem HIL **0x89**. A RTA usa esses valores × 1,2 no lugar das
  estimativas do M1.
- 0x87/0x88 ficam reservadas para o extra do airbag (branch `extra-airbag`). A
  tDiagnostics passa a ter 6 mensagens em rodízio (cada uma a cada 1,2 s).
- A mesma 0x89 traz os contadores do parser HIL da ECU (quadros válidos,
  erros de CRC e de cabeçalho), evidência do E6, e as flags do build
  (-O2, `TEST=overrun`, `WHEEL_SRC=hil`).

### 2b. ISR da UART do HIL pelos registradores e B sem o escalonador suspenso

Medir as ISRs mostrou dois custos que o modelo do M2 escondia:

- **LPUART1 a cada byte:** pelo caminho da HAL (`HAL_UART_IRQHandler` →
  callback → `xStreamBufferSendFromISR` → rearme do `HAL_UART_Receive_IT`) a ISR
  levava até ~27 µs em -O0. Com a linha saturada (uma IRQ a cada 43,4 µs), a RTA
  não fechava. O driver HIL passou a tratar RXNE/TXE/TC direto nos registradores,
  e o RX vai para um **anel SPSC de 512 B sem trava** no lugar do stream buffer,
  porque a tHilRx periódica não precisa ser acordada. Resultado: ~5 µs.
- **Aninhamento:** o C de uma ISR passou a ser o tempo exclusivo, descontando as
  ISRs medidas que a interrompem (`EcuDiag_IsrEnter/IsrExit`). Sem isso, a FDCAN
  dentro da LPUART era contada duas vezes.
- **B:** as run-time stats usavam `uxTaskGetSystemState`, que suspende o
  escalonador por 0,6–0,9 ms; esse trecho entrava no B de todas as tarefas.
  Agora usam `vTaskGetInfo` por tarefa, sem suspender, e o B é só a maior seção
  do `state_mutex` (~50 µs).
- **TX da LPUART na RTA:** modelado pelo tráfego que a própria ECU gera (uma
  0x81 a cada 10 ms e um diagnóstico a cada 200 ms). O RX continua com a linha
  saturada, porque o PC é externo.

### 3. Osciloscópio: Hantek 6074BE com estatística (feedback: conferência por PB10/PB5/PA8)

O osciloscópio disponível é um Hantek 6074BE USB, com biblioteca Python
própria. `tools/osc_medir.py` captura PB10, PB5 e PA8 por milhares de quadros
e grava `osciloscopio.json` (n, máximo, média e p99 de cada largura, jitter do
período de 5 ms de PB5) e `osc_tracos.svg`.

### 4. E8 com a carga completa (feedback: cangen e B1 ausentes no E8)

O `cangen` do M2 usava o ID 0x18FFAA00, que o filtro do FDCAN rejeita no
hardware: os 500 quadros/s estavam no barramento (`candump.log`), mas a ECU
não os via. No M3 o `cangen` usa o PGN do EBC2 com origem 0xFE e dados "não
disponível" (0xFF…): passa pelo filtro, gera ISR, ocupa a fila e a tCanRx, e é
descartado no decodificador sem mexer no estado. O executor lança o `cangen`
sozinho (`--cangen`), e o B1 é apertado durante o E8.

### 5. Ensaios de falha E3–E6 e E9

O executor ganhou `--mute-can-every` (E3, a planta para HRW/EEC1/EBC2 e mede o
tempo até o TSC1 com limite 0 %) e `--garbage-every` (E6, lixo, CRC errado e
cabeçalho inválido na VCP). E4 é o curto CANH–CANL manual, E5 a rajada no
máximo do adaptador, e E9 usa `make firmware-overrun` (a tTractionCtrl prende a
CPU por 120 ms a cada 2 s).

### 6. Itens sem explicação no E8 do M2

- **5 superaquecimentos:** o evento de baixo μ do cenário impõe ≥ 32 % de slip às
  rodas motrizes por 1,8 s a cada 5 s, independentemente do torque, e o
  aquecimento é ∝ atrito × velocidade de escorregamento. Acima de ~150 km/h
  isso supera o resfriamento. Nos 2 s antes de cada evento não houve timeout
  da ECU, e a maior idade do comando foi 8,4 ms (`medicoes.md` traz a tabela).
- **1 erro de CRC:** é do parser do PC (direção ECU → PC). A planta abre a VCP
  com a ECU já transmitindo e o primeiro quadro chega cortado; todos os
  ensaios têm exatamente um (CRC ou comprimento). Desde o M3 o instante de cada
  erro vai para o `ecu.jsonl` (`pc_parse_error`).
- **Idade do comando 17,3 × 10,7 ms:** o `age_ms` do `summary.json` era a idade
  **no instante** em que o resumo foi gravado, na thread principal e até 10 ms
  depois da última leitura do CAN; não era um máximo. O 10,7 ms é o máximo
  amostrado no CSV, logo após cada leitura. O resumo agora traz
  `age_at_end_ms` e `age_max_ms`.

### 7. Planilha RTA oficial

`analise/planilha_oficial.py` lança os mesmos C, T, D e B na planilha do
professor (`docs/Projeto_SE2_Planilha_RTA.xlsx`), recalcula no LibreOffice e
grava a captura em PDF. Ela tem 15 linhas e não tem S nem J: as ISRs vão
agrupadas em 5 linhas, e o S das gatekeepers entra no B da própria tarefa.

### 8. C3CAN: TWAI nos GPIO7 (TX) e GPIO10 (RX)

- **Problema (29/11):** o barramento não funcionava. A ECU transmitia sem ACK
  (TEC = 128), e o C3CAN não recebia nada. O SLCAN respondia `F00` mesmo
  depois de 30 transmissões sem ACK, então o TWAI nunca chegou a transmitir.
- **Diagnóstico:** com o osciloscópio, níveis do barramento corretos
  (dominante CANH 3,70 V / CANL 1,37 V; recessivo 2,42 V) e sinal limpo a
  500 kbit/s (bit de 2,0 µs) no pino do RX do ESP. Com o pino D do VP251 do ESP
  ligado ao GND, a NUCLEO passou a ver o barramento (REC 122), então o driver
  do transceiver estava bom. O firmware do C3CAN conferia byte a byte com o
  binário. Sobrou o ESP32-C3: GPIO4/GPIO6 danificados (o GPIO6 recebeu o RX de
  5 V do MCP2551 antes do M2).
- **Correção:** firmware do C3CAN recompilado com TX no GPIO7 e RX no GPIO10;
  o teste de fumaça passou 4/4.

### 9. Rastreabilidade e modelo

`docs/rastreabilidade.md` refeita no formato do apêndice A do modelo de
relatório (requisito → modelo → código → ensaio → medição), sem pendências.
Diagramas regenerados com o código final (transceivers, VCP a 230 400, tHilRx,
osciloscópio).

## Extra após o M2: acelerômetro e airbags

- **O quê:** GY-521 (MPU-6050) em I2C3, tarefa `tCrash`, cinco saídas de airbag
  (LEDs) e animação no painel. O professor sugeriu o acelerômetro.
- **Situação:** **extra**, fora do contrato do M0; R1–R11 e RT1–RT5 não dependem
  dele e nenhum requisito Must/Should mudou.
- **Impacto no que já existia:** tCanRx e tSafety sobem um nível (11 e 10) para
  abrir a prioridade 9; tDiagnostics passa de 200 para 100 ms, ainda com uma
  mensagem por ativação; disparo de airbag entra no fail-safe (`ECU_EVT_CRASH`).
- **Pendente:** medir C, R, S e pilha da tCrash na placa e refazer a RTA
  (`analise/medicoes.py` já inclui a tarefa quando o ensaio tem a 0x88).

## M1 → M2

### 1. VCP do HIL de 115 200 para 230 400 bit/s (feedback do M1: tHilTx)

- **Problema:** na RTA do M1, a tHilTx tinha R = 24,4 ms contra D = 10 ms. A
  mensagem 0x81 (comando, 10 ms) podia ficar na linha atrás das mensagens de
  diagnóstico, e a autossuspensão S era o tempo de linha delas a 115 200 bit/s.
- **Opções do professor:** D = 15 ms ou VCP a 230 400 bit/s.
- **Decisão:** VCP a **230 400 bit/s**, mantendo D = 10 ms. O D de 10 ms vem do
  período do comando (o mesmo do TSC1), e aumentá-lo só esconderia o problema.
  Junto com o rodízio das mensagens de diagnóstico (item 2), S cai de
  8,7 ms para **4,3 ms** e o R analítico fica abaixo de D (tabela no M2).
- **Onde:** `HIL_UART_BAUD` em `firmware/traction_ecu/Core/Inc/hil_uart_driver.h`.
  `HilUart_Start()` reabre a LPUART1 no novo baud, porque o `BSP_COM_Init()`
  gerado pelo CubeMX continua em 115 200 e seria sobrescrito ao regenerar o
  código. Na planta, o baud padrão de `SerialHilAdapter` passa para 230 400.
- **Consequências:**
  - O `hil_rx_stream` passou de 256 para 512 B: são 23 040 B/s, e 20 ms sem
    leitura dão 461 B.
  - As ISRs da LPUART1 passam a ter T = 43,4 µs por byte na RTA, com a linha
    saturada (caso pessimista).
- **Commit:** `VCP do HIL a 230400 bit/s (feedback M1: tHilTx R > D)`.

### 2. Diagnóstico em rodízio: tDiagnostics de 1 s para 200 ms

No M1, as mensagens 0x82, 0x83 e 0x84 saíam juntas a cada 1 s. Agora a
tDiagnostics roda a cada 200 ms e envia **uma** mensagem por ativação. São
cinco mensagens em rodízio (0x82 a 0x86), e cada uma continua saindo a 1 Hz. Com
isso, a 0x81 espera no máximo uma mensagem de diagnóstico na linha, e não três.

### 3. Mensagens HIL novas 0x85 e 0x86

Para o M2, o firmware mede na própria placa:
- o **C** de cada job sem a preempção por outras tarefas, com o DWT e os hooks
  `traceTASK_SWITCHED_IN/OUT`;
- o **R** desde a liberação real, com o instante do tick que liberou a tarefa
  (hook de tick), a ISR do FDCAN ou a ISR do B1;
- o tempo de espera e o tempo de posse do `state_mutex`, que dão o **B**;
- o maior trecho com o scheduler suspenso.

Esses dados saem nas mensagens 0x85 (execução) e 0x86 (contadores), descritas
em `planta/PROTOCOLO_HIL.md`.

### 4. Tmr Svc: soft com D = 20 ms (feedback do M1)

O M1 tinha D = 5 ms com prioridade 2, abaixo de tarefas com D = 10 ms, o que
contradiz o Deadline Monotonic. O único efeito de atrasar o Tmr Svc é o callback
do `tmSlipHold` limpar `SLIP_HOLD` mais tarde. A retenção de 150 ms dura um
pouco mais e o limite de torque fica ativo por mais tempo, que é o lado
seguro. Por isso o Tmr Svc é **soft com D = 20 ms** (no máximo 13 % da
retenção). Como 20 ms > 10 ms, a prioridade 2 passa a respeitar o DM. Detalhes
em `analise/tarefas.md` (nota 5).

### 5. Transceivers: SN65HVD251 nos dois nós (feedback do M0 e do M1)

- **Antes:** a proposta listava o SN65HVD230 (3,3 V) na NUCLEO, e o C3CAN usava
  um MCP2551 (5 V) ligado ao ESP32-C3 por uma rede de resistores nunca
  conferida. O README misturava os dois, que é a ambiguidade apontada no
  M0 e no M1.
- **Diagnóstico na bancada (24/11),** feito com o firmware `can_smoke_test`, a
  NUCLEO parada pelo SWD com o PA12 forçado em nível baixo (barramento preso em
  dominante) e o multímetro:
  1. No lado da NUCLEO, o SN65HVD230 recebia (a NUCLEO lia os quadros do
     C3CAN), mas com D = 0 V o barramento ficava em CANH = CANL = 1,08 V, ou
     seja, diferencial nulo. O driver de CANH do chip não tinha saída.
  2. No lado do ESP32-C3, o RX não enxergava o barramento: com o barramento
     preso em dominante, o controlador TWAI continuava sem erro (`F00`).
- **Depois:**
  - **SN65HVD251 (VP251) a 5 V nos dois nós.** A entrada D recebe os 3,3 V
    direto (nível TTL). A saída R passa por um divisor 1 kΩ/2 kΩ (3,33 V)
    antes do pino de RX.
  - No C3CAN, o RX do TWAI foi do GPIO5 para o **GPIO6**. O GPIO5 tinha ficado
    exposto ao MCP2551 de 5 V.
  - O teste de fumaça passou: heartbeat 0x123 e 0x18FF5021 com ACK, eco ID+1
    em std e ext, TEC = REC = 0.
- **Onde:** diagrama do README, seção "Ligação com o C3CAN".

### 6. Adaptador CAN do PC: USBtin → C3CAN (feedback do M0)

A proposta previa um USBtin. O adaptador usado é o **C3CAN**, um projeto
próprio separado: ESP32-C3 com USB nativo, TWAI e protocolo SLCAN/LAWICEL,
visto pelo Linux como SocketCAN por meio do `slcand`. Ele entra apenas como
ferramenta de bancada; o firmware dele não conta para os requisitos.
`tools/c3can_up.sh` sobe o `can0` a 500 kbit/s. Esse script também para o
serviço udev `esp-tin@`, que abre o adaptador a 250 kbit/s.

### 7. Analisador lógico → osciloscópio + DWT/TIM2 na placa (feedback do M0)

A proposta deixava o analisador lógico "a confirmar", e ele não está
disponível. As medições do M2 usam:
- o **contador DWT** (ciclos a 170 MHz) e o **TIM2 a 1 MHz** na própria placa,
  com os resultados enviados pela VCP (item 3);
- o **osciloscópio** nos pinos de trace PB10, PB5 e PA8, como conferência
  externa (roteiro em `ensaios/README.md`).

### 8. Origem dos C (feedback do M0 e do M1)

- A utilização de cerca de 18 % da proposta e os C do M1 eram **orçados**:
  estimativa por inspeção do código em -O0, com folga.
- No M2, todos os C da RTA são **medidos** pelo DWT. Para cada tarefa
  registramos o número de amostras, o máximo e a média, em um ensaio de
  carga combinada. Usamos o máximo × 1,2 de margem.
- O B também é medido: maior posse do `state_mutex` por uma tarefa de
  prioridade menor, somada ao maior trecho com o scheduler suspenso.
- O firmware segue compilado em **-O0** (Makefile e Debug do CubeIDE), então
  os C medidos são pessimistas em relação a um build otimizado.

### 9. Equivalência da planilha RTA com a planilha oficial (feedback do M1)

A Planilha RTA oficial da disciplina não está no meu ambiente. Mantive
`analise/rta.py` e a planilha `.fods` gerada por ele. A equivalência é
verificada em `tests/test_rta.py`:
- o script reproduz exemplos de livro com R conhecido;
- as fórmulas da planilha `.fods`, recalculadas pelo LibreOffice, dão os
  mesmos R que o script.

Com a planilha oficial em mãos, basta lançar nela os mesmos C, T, D e B da aba
de entrada e comparar a coluna R.

## M0 → M1

- As taxas do piso técnico (R2) foram alinhadas à tabela de requisitos: 2,5,
  5, 10 e 20 ms, com o diagnóstico como tarefa soft.
- RT5: "sem dados > 50 ms" é o critério de dado vencido. O D = 20 ms é o
  período do timeout da tSafety que supervisiona esse critério. Assim, o
  limite vai a 0 % em até 50 + 20 ms, mais 10 ms do TSC1. Isso foi explicado
  no M1 (seções 3 e 7).
