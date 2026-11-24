# Registro de mudanças

Mudanças de requisito, de arquitetura ou de hardware em relação ao marco
anterior, com o motivo e a evidência. Cada item aponta o commit ou o arquivo
em que a mudança aparece.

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
