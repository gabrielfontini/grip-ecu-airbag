# ECU de controle de tração + airbag — NUCLEO-G431RB + FreeRTOS

Repositório do Reels **"Dois computadores no seu carro reagem mais rápido do que
você pisca"**. Uma placa só (NUCLEO-G431RB, STM32G431 com FreeRTOS) roda os dois:

- **Controle de tração.** Um carro simulado no PC manda as velocidades das rodas
  pela **rede CAN real** (J1939, 500 kbit/s). Quando uma roda patina, a ECU
  limita o torque do motor (mensagem TSC1). O controle roda **a cada 5 ms**.
- **Airbag** (extra, fora da entrega da disciplina). Um acelerômetro **GY-521**
  (MPU-6050) lido **1 000 vezes por segundo** decide se foi batida ou buraco e de
  que lado. Cada LED é um airbag. Na batida frontal, motorista e passageiro
  disparam e o torque vai a 0 %.

| O que aparece no vídeo | Onde está |
|---|---|
| Firmware da ECU (tração + airbag) | `firmware/traction_ecu/` — detector em `Core/Src/crash_detect.c`, GY-521 em `Core/Src/mpu6050_driver.c` |
| Carro simulado e painel (Vortex TCS Lab) | `planta/` — `python3 run_dashboard.py` abre em `http://127.0.0.1:8765`; sem hardware, roda com uma ECU virtual |
| `candump` com o tráfego no barramento | `can-utils` no Linux, com o C3CAN em `can0` (`./tools/c3can_up.sh`) |
| Adaptador CAN com ESP32-C3 (C3CAN) | repositório próprio: https://github.com/gabrielfontini/c3can |
| Campo "decisão / ISR→saída" do painel | `6 ms / 937 µs` no vídeo: do início do impacto até a decisão do detector, e da interrupção do sensor até a saída do LED |
| Cases impressas em 3D | ainda não publicadas; entram em `cases/` |

A ECU de tração é o projeto de **Sistemas Embarcados 2** (Engenharia Eletrônica,
UTFPR Campo Mourão). A entrega oficial é o estado da tag `final` (também
presente aqui); os commits depois dela adicionam o airbag.

## A ECU de tração (entrega do M3)

A ECU usa FreeRTOS (CMSIS-RTOS v2 gerado pelo CubeMX, API nativa nas tarefas).
A planta veicular é virtual, escrita em Python, e roda no PC. Ela publica as
velocidades das rodas e o estado do motor pelo barramento CAN real (J1939,
500 kbit/s), usando o adaptador **C3CAN** (ESP32-C3, SLCAN/SocketCAN). A ECU
responde com o limite de torque **TSC1**. Pela VCP do ST-LINK (LPUART1,
230 400 bit/s) passa só a supervisão HIL, com os dados medidos na placa: C de
cada tarefa e ISR, R, jitter, pilhas, heap e CPU.

| Entrega | Onde |
|---|---|
| Relatório final (modelo de artigo do professor) | `docs/M3_Relatorio_Final.pdf`, gerado por `make m3` |
| Vídeo do M3 (demonstração, 4 min 30 s) | https://www.youtube.com/watch?v=EkHBO0_eMU0 |
| Ensaios E0–E9 com dados brutos | `ensaios/2026-11-29_*` (roteiro em `ensaios/README.md`) |
| RTA medida, inclusive na planilha oficial | `ensaios/2026-11-29_e8_carga/rta_m3.fods`, `planilha_rta_oficial.xlsx/.pdf` |
| Rastreabilidade requisito → modelo → código → ensaio → medição | `docs/rastreabilidade.md` |
| Mudanças M0 → M1 → M2 → M3 (problemas, decisões, evidências) | `docs/mudancas.md` |

### Resultado principal (E8: 300 s de carga combinada, build -O0)

Ensaio `ensaios/2026-11-29_e8_carga`: cenário split μ, placa de baixo μ a
cada 5 s, 500 quadros CAN/s extras que passam pelo filtro e B1 apertado 10
vezes.

- **0 prazos perdidos** na tTractionCtrl (60 200 jobs); a planta recebeu
  30 002 TSC1, **0 atrasados** (> 15 ms), maior intervalo 14,6 ms.
- **R medido ≤ R analítico ≤ D** em todas as tarefas. A RTA usa
  C = 1,2 × C máx. medido pelo DWT, B = maior seção crítica do `state_mutex`
  (56,5 µs), interferência das 5 ISRs e autossuspensão S das gatekeepers.
  Utilização com margem e ISRs: 31 %.
- B1 → tSafety em no máximo **40 µs** (D = 5 ms); 0 perdas na fila CAN;
  heap livre mínimo 5 000 B de 16 384; todas as pilhas abaixo de 56 % de uso.
- Conferência externa no osciloscópio (Hantek 6074BE, E8 de 150 s em
  `ensaios/2026-11-29_e8_osciloscopio`): job do controle em PB5
  com 124 µs, contra 126 µs pelo DWT. O jitter do período de 5 ms deu 84 µs
  nos dois.

| Ensaio | O que provoca | Resultado |
|---|---|---|
| E0 | camada física (osciloscópio em CANH/CANL) | dominante 2,34 V diferencial, bit de 2,0 µs |
| E1 / E2 | sem slip / degrau de baixo μ | TC entra com ≥ 12 %, sai com ≤ 8 %, retenção ≥ 150 ms |
| E3 | planta para HRW/EEC1/EBC2 por 0,5 s | TSC1 com limite 0 % em 58–66 ms (critério ≤ 80 ms) |
| E4 | curto CANH–CANL (bus-off) | 3 bus-off, 3 recuperações, torque 0 % durante a falha |
| E5 | rajada de 1 000 quadros/s | 0 perdas na fila CAN |
| E6 | lixo, CRC errado e cabeçalho inválido na VCP | parser ressincroniza (29 CRC + 29 cabeçalho rejeitados) |
| E8 | carga combinada (acima), também em -O2 | 0 prazos perdidos; RTA fecha |
| E9 | prazo perdido de propósito (`make firmware-overrun`) | 26 prazos perdidos, TSC1 > 100 ms, pneu superaquece |

## Estrutura do repositório

| Pasta | Conteúdo |
|---|---|
| `firmware/traction_ecu/` | projeto STM32CubeIDE completo da ECU (inclui o `.ioc`) |
| `firmware/can_smoke_test/` | cópia do projeto que só testa o hardware CAN (heartbeat a cada 5 s + eco) |
| `planta/` | planta virtual Python, painel web, executor de ensaios, protocolo HIL e parâmetros com fontes |
| `modelo/` | diagramas SysML/UML (`modelo/svg/`, gerados por `modelo/diagramas.py`) |
| `analise/` | tarefas, RTA (`rta.py`), medições (`medicoes.py`), planilha oficial, filas e memória |
| `ensaios/` | uma pasta por ensaio: CSV da planta, mensagens da ECU, `candump`, osciloscópio, medições |
| `docs/` | relatórios M1, M2 e M3, proposta M0, rastreabilidade, mudanças, modelos do professor |
| `tests/` | testes de host (controlador, J1939, protocolo HIL) e equivalência da RTA |
| `tools/` | scripts do PC: subir o C3CAN, teste de fumaça CAN, medição no osciloscópio |

`simulador/` é o painel React antigo, substituído por `planta/` (ver
`simulador/README.md`).

## Arquitetura do firmware

```text
planta Python ─SocketCAN─► C3CAN ─CAN 500k/J1939─► FDCAN1 ISR ─► fila CAN (32)
   ▲                                                   │
   │                                     tCanRx: HRW (EBC2 só como reserva), EEC1
   │                                                   ▼  state_mutex
   │                         tEstimator 5 ms ─► tTractionCtrl 5 ms ─► mailbox
   │                                                   │
   └───────────── TSC1 10 ms ◄── tCanTx (gatekeeper) ◄─┘

planta ◄─VCP/LPUART1 230400─► tHilRx 10 ms / tHilCtrl 10 ms / tHilTx (CRC-16, 0x01, 0x81–0x86, 0x89)
B1/PC13 EXTI ─► xTaskNotifyFromISR ─► tSafety (inibição manual, bus-off, dado vencido)
```

| Prio | Tarefa | Ativação | T / D [ms] | Função |
|---:|---|---|---|---|
| 10 | tCanRx | fila CAN (ISR FDCAN) | 2,5 / 2,5 | decodifica J1939 e atualiza o estado |
| 9 | tSafety | notificação (B1, erro CAN) ou 20 ms | 20 / 5 | inibição manual, bus-off, dado vencido |
| 8 | tEstimator | `vTaskDelayUntil` | 5 / 5 | filtra as velocidades |
| 7 | tTractionCtrl | `vTaskDelayUntil` | 5 / 5 | slip e limite de torque |
| 6 | tCanTx | `vTaskDelayUntil` | 10 / 10 | gatekeeper do FDCAN: TSC1 e estado 0xFF20 |
| 5 | tHilRx | `vTaskDelayUntil` | 10 / 10 | esvazia o anel de RX da UART |
| 4 | tHilCtrl | `vTaskDelayUntil` | 10 / 10 | atrito/flags da planta e comando 0x81 |
| 3 | tHilTx | fila HIL | 10 / 10 | gatekeeper da UART |
| 2 | Tmr Svc | timer `tmSlipHold` | 5 / 20 | fim da retenção de 150 ms |
| 1 | tDiagnostics | `vTaskDelayUntil` | 200 / 200 | uma mensagem de diagnóstico por job |

Prioridades por Deadline Monotonic, com os desempates justificados em
`analise/tarefas.md`. Objetos usados: `state_mutex` (herança de prioridade),
fila CAN de 32, mailboxes `xQueueOverwrite`, filas HIL, event group,
notificações de tarefa, timer one-shot e anel SPSC de 512 B na UART.

- RX: HRW (PGN 65134, 20 ms) é a fonte principal; EBC2 (PGN 65215, 100 ms)
  só alimenta o controle se o HRW estiver vencido (seus campos relativos
  saturam em ±7,8 km/h); EEC1 (PGN 61444, 20 ms) traz demanda e torque.
- TX: TSC1 (PGN 0, destino 0x00, origem 0x21) a cada 10 ms; PGN proprietário
  0xFF20 com estado resumido a cada 100 ms.
- Controle: entra com slip ≥ 12 %, sai com ≤ 8 %, retenção mínima de 150 ms
  por timer one-shot. Dado de roda vencido (> 50 ms), bus-off ou inibição
  manual → limite de torque 0 %.
- Bus-off: a ECU fica fora do barramento por 100 ms e então religa o FDCAN;
  o torque fica em 0 % até voltar a error-active.
- Subconjunto J1939 de bancada: sem address claim nem transport protocol.

## Hardware e pinagem

| Função | Pino NUCLEO | Observação |
|---|---:|---|
| FDCAN1 RX | PA11 (CN10-14) | saída R do transceiver, pelo divisor 1k/2k |
| FDCAN1 TX | PA12 (CN10-12) | entrada D do transceiver |
| VCP RX/TX | PA2/PA3 | LPUART1 ligada ao ST-LINK VCP |
| Botão B1 | PC13 | evento esporádico real (EXTI → notificação) |
| LED LD2 | PA5 | apagado = normal, piscando = intervenção, aceso = falha |
| TRACE_ISR | PB10 (D6) | duração da ISR de RX do FDCAN |
| TRACE_CTRL | PB5 (D4) | job da tTractionCtrl (largura) e período de 5 ms |
| TRACE_E2E | PA8 (D7) | chegada do HRW na ISR → fim do controle |

### Extra: acelerômetro GY-521 e airbags

Fora do contrato do M0 (ver `docs/mudancas.md`). Sem o módulo, a ECU funciona
igual e o painel mostra "GY-521 ausente".

| GY-521 | NUCLEO | | Airbag (LED, ver ligação abaixo) | NUCLEO |
|---|---|---|---|---|
| VCC | 3V3 (CN7-16) | | motorista | PC0 (CN7-38) |
| GND | GND (CN7-20) | | passageiro | PC1 (CN7-36) |
| SCL | PC8 (CN10-2) | | lateral/cortina esquerda | PC2 (CN7-35) |
| SDA | PC9 (CN10-1) | | lateral/cortina direita | PC3 (CN7-37) |
| INT | PC6 (CN10-4) | | pré-tensionador | PB0 (CN7-34) |
| AD0 | GND ou aberto | | | |

- Módulo plano, **X apontando para a frente** do carro e Y para a esquerda.
- **Não use PB8/PB9** (I2C "Arduino"): PB8 é o BOOT0 e o pull-up do módulo faria a
  placa entrar no bootloader ao ligar.
- Os airbags são LEDs (330 Ω–1 kΩ); nenhuma carga pirotécnica. Na bancada eles
  estão ligados **3V3 → resistor → LED → pino**, então o pino fica em 3,3 V em
  repouso e vai a 0 V quando o airbag dispara (`AIRBAG_ACTIVE_LOW=1`, o padrão em
  `Core/Src/traction_ecu.c`). Para o esquema pino → resistor → LED → GND,
  compile com `AIRBAG_ACTIVE_LOW=0`.
- O GY-521 da bancada é um clone com offsets de zero-g grandes; a calibração de
  6 posições paradas fica em `MPU_OFFSET_*_G` (`Core/Inc/mpu6050_driver.h`). Com
  outro módulo, refaça a calibração. Parado fora da faixa por 0,5 s, a linha de
  base do detector se refaz sozinha (`CRASH_RESEED_MS`).
- Dispara com pico ≥ 3 g **e** ΔV ≥ 0,35 m/s, acima de 10 km/h (limiares de bancada
  em `Core/Inc/crash_detect.h`). Frontal → motorista + passageiro; lateral → lado
  atingido; traseira → pré-tensionador; oblíqua → as duas. Depois, torque 0 % até
  o rearme com o carro parado (ou reset).
- A I2C3, o EXTI6 e as saídas são configurados no driver
  (`Core/Src/mpu6050_driver.c`), não no `.ioc`.

### Ligação com o C3CAN

Os dois nós usam o mesmo transceiver, o **SN65HVD251 (VP251)**, alimentado em
**5 V**. A entrada D aceita os 3,3 V do MCU direto (nível TTL, VIH ≥ 2 V). A
saída R vai a 5 V e passa por um divisor 1 kΩ/2 kΩ (5 V × 2/3 = 3,33 V) antes
do pino de RX, porque nem o ESP32-C3 nem a NUCLEO devem receber 5 V.

```text
 NUCLEO-G431RB         SN65HVD251 (5 V)                               SN65HVD251 (5 V)      C3CAN (ESP32-C3)
 PA12 FDCAN1_TX ─────► 1 D                                            D 1 ◄───── GPIO7 TWAI_TX
 PA11 FDCAN1_RX ◄─┬─1k─ 4 R      7 CANH ────── par trançado ────── CANH 7      R 4 ─1k─┬─► GPIO10 TWAI_RX
                  2k              6 CANL ──────────────────────────── CANL 6              2k
                  ┴ GND           8 Rs ─ GND                     GND ─ Rs 8               ┴ GND
 5V (CN6) ─────────── 3 VCC + 100 nF            120 Ω       120 Ω            VCC 3 ─── 5V da placa do ESP
 GND ──────────────── 2 GND ─────────────────── GND comum ──────────────── GND 2 ─── GND      USB ─► PC
```

- C3CAN: TX no **GPIO7** e RX no **GPIO10** desde 29/11. Os GPIO4/GPIO6 do
  ESP32-C3 pararam de funcionar (ver `docs/mudancas.md`, M2 → M3 item 8).
- Terminação de 120 Ω nas **duas** pontas: com tudo desligado, CANH–CANL ≈ 60 Ω.
- Rs (pino 8) no GND = modo de alta velocidade.
- GND comum entre a NUCLEO, os transceivers e o C3CAN.
- 500 kbit/s nos dois lados (`-s6` no C3CAN, `./tools/c3can_up.sh`).
- O C3CAN e a VCP da NUCLEO aparecem como `/dev/ttyACM*`; use os nomes de
  `/dev/serial/by-id/` (`*Espressif*` = C3CAN, `*STMicroelectronics*` = NUCLEO).
- Histórico: a proposta citava SN65HVD230 (3,3 V) na NUCLEO e o C3CAN usava um
  MCP2551. Na bancada do M2, o driver de CANH do SN65HVD230 estava sem saída, e
  o MCP2551 a 5 V ligado direto ao ESP32-C3 era um risco ao GPIO. Os dois lados
  passaram para o SN65HVD251 com o divisor acima.

## Configuração do CubeMX

- HSE 24 MHz; PLL M=6, N=85, R=2 → SYSCLK/HCLK/APB a 170 MHz.
- Timebase da HAL em TIM6; o SysTick fica com o FreeRTOS.
- FreeRTOS CMSIS_V2, preemptivo, tick de 1 kHz, time slicing desligado.
- `heap_4` com 16 KiB; hooks de malloc e de estouro de pilha (método 2); hook
  de tick e hooks de trace `traceTASK_SWITCHED_IN/OUT` para as medições.
- FDCAN1 clássico a 500 kbit/s: kernel PCLK1 170 MHz, prescaler 10,
  TSEG1 27, TSEG2 6, SJW 4 (34 tq, ponto de amostragem 82,4 %).
- Prioridades NVIC: EXTI B1 5; FDCAN1 IT0 (RX) 6; FDCAN1 IT1 (erros) 7;
  LPUART1 7; TIM6 15. Todas ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (5).
- LPUART1: o CubeMX abre a 115 200, e `HilUart_Start()` reabre a **230 400 8N1**
  (`HIL_UART_BAUD`). O driver atende RXNE/TXE/TC direto nos registradores.
  O `can_smoke_test` fica em 115 200.
- TIM2 livre a 1 MHz: timestamps, jitter e run-time stats. DWT->CYCCNT
  (170 MHz) mede o C das tarefas e das ISRs.

## Como reproduzir

Pré-requisitos: `arm-none-eabi-gcc` e `STM32_Programmer_CLI` no `PATH`
(STM32CubeIDE ou STM32CubeCLT), Python 3.10+, `can-utils` e o C3CAN.

### 1. Validar o circuito CAN (teste de fumaça)

```bash
make smoke-test flash-smoke          # ou importe firmware/can_smoke_test no CubeIDE
./tools/c3can_up.sh                  # cria can0 a 500 kbit/s a partir do C3CAN
python3 tools/can_smoke_check.py     # heartbeat, eco std/ext, ACK: deve dar 4/4 OK
```

Manualmente: `candump -tz can0` mostra `123` e `18FF5021` a cada 5 s;
`cansend can0 321#DEADBEEF` volta como `322#DEADBEEF`. Detalhes em
`firmware/can_smoke_test/README.md`.

### 2. ECU + planta com o painel

```bash
make firmware flash
./tools/c3can_up.sh
cd planta
python3 run_dashboard.py --can-interface can0 \
    --serial-port /dev/serial/by-id/usb-STMicroelectronics_*-if02
```

O painel abre em `http://127.0.0.1:8765` (sem Node nem internet). Sem
hardware, `python3 run_dashboard.py` roda com uma ECU virtual que usa os
mesmos limiares (12 % / 8 %). Veja `planta/README.md`.

**Plano B sem barramento CAN:** `make firmware-hil flash-hil` grava a variante
em que as velocidades chegam no quadro 0x01 pela VCP e o comando volta na
0x81. Rode a planta com `--actuator hil --serial-port …`, sem `--can-interface`.

### 3. Ensaios, medições e relatório

```bash
cd planta
python3 run_ensaio.py --name e8_carga --scenario split_mu --slip-every 5 --duration 300 \
    --cangen "-g 2 -e -I 18FEBFFE -L 8 -D FFFFFFFFFFFFFFFF" --cangen-from 30 \
    --can-interface can0 --serial-port auto --reset-ecu
cd ..
python3 analise/medicoes.py ensaios/<data>_e8_carga        # tabelas + RTA medida
python3 analise/planilha_oficial.py ensaios/<data>_e8_carga # planilha RTA oficial
make m3                                                     # docs/M3_Relatorio_Final.pdf
```

Os comandos de todos os ensaios (E1–E9, -O2, osciloscópio) estão em
`ensaios/README.md`. `make m3` precisa de `pip install -r docs/m3/requirements.txt`
(python-docx, cairosvg, openpyxl) e do LibreOffice para o PDF.

### Alvos do Makefile

```bash
make firmware          # firmware/traction_ecu/build/traction_ecu.elf (-O0)
make flash             # grava via STM32_Programmer_CLI (ST-LINK)
make firmware-O2       # mesmo código em -O2 (comparação de C)
make firmware-overrun  # E9: prazo perdido proposital (nunca usar nos outros ensaios)
make firmware-hil      # plano B: rodas pela VCP
make smoke-test        # firmware/can_smoke_test
make test              # testes C de host + testes da planta + equivalência da RTA
make rta               # RTA analítica do M1 (analise/rta.py)
make m1 / m2 / m3      # PDFs de cada marco
```

Os Makefiles de linha de comando (`firmware/stm32g431.mk`) não dependem da
pasta `Debug/` do CubeIDE e funcionam a partir de um clone limpo. No CubeIDE:
*File → Import → Existing Projects into Workspace* e selecione
`firmware/traction_ecu` (e, se quiser, `firmware/can_smoke_test`).

## Histórico dos marcos

| Marco | Tag | O que entregou |
|---|---|---|
| M0 | — | proposta (`docs/propostagf.pdf`) |
| M1 | `m1` | modelo SysML/UML, RTA preliminar com C orçado, plano de verificação (`docs/M1_Modelagem_e_Analise.pdf`) |
| M2 | `m2` | cadeia CAN fim a fim no barramento real, objetos do núcleo, C/R/B medidos na placa (`docs/M2_Integracao_e_Medicoes.pdf`, vídeo https://youtu.be/QzAn1EuN1Sk) |
| M3 | `final` | respostas ao M2, ISRs medidas, ensaios de falha E3–E6/E9, osciloscópio, planilha oficial, relatório e vídeo finais |

O que mudou em cada passo, e por quê, está em `docs/mudancas.md`.

## Código de terceiros

- STM32CubeG4 HAL, CMSIS e BSP NUCLEO — STMicroelectronics, licença BSD-3/Apache-2.0
  (arquivos `LICENSE` em `Drivers/`).
- FreeRTOS V10.3.1 + CMSIS-RTOS v2 — Amazon/ARM, licença MIT/Apache-2.0
  (`Middlewares/Third_Party/FreeRTOS`).
- Firmware do C3CAN — projeto próprio separado (ESP-IDF), usado só como
  ferramenta de bancada.

O firmware é uma ECU acadêmica para planta virtual/HIL e não foi validado em
veículo real. O airbag acende LEDs: não use este código para acionar airbag de
verdade.

## Licença

O código deste repositório (firmware próprio, planta, painel, análise e
ferramentas) está sob a licença MIT (`LICENSE`). O código de terceiros acima
mantém as licenças originais.
