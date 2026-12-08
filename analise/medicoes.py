#!/usr/bin/env python3
"""Medições do M2 a partir de um ensaio gravado por planta/run_ensaio.py.

    python3 analise/medicoes.py ensaios/2026-11-22_split_mu [--margem 1.2]

Lê  ecu.jsonl (mensagens 0x82–0x86 e 0x89 da ECU), plant.csv, summary.json,
    meta.json e, se existir, osciloscopio.json (medidas manuais da bancada).
Gera, dentro da pasta do ensaio:
    medicoes.json        todos os números (usado por docs/m2/build.py)
    medicoes.md          tabelas legíveis
    grafico_malha.svg    velocidade, slip e limite de torque no tempo
    rta_m2.fods          RTA refeita com o C e o B medidos (+ margem); rta_m3.fods
                         nos ensaios com o firmware do M3 (mensagem 0x89)

Definições (firmware/traction_ecu/Core/Src/ecu_diag.c):
  C   tempo de CPU da própria tarefa por ativação (DWT a 170 MHz; os hooks
      de troca de contexto param o relógio enquanto ela está preemptada por
      outra tarefa; ISRs que caem dentro da ativação continuam contando)
  R   liberação → fim (TIM2, 1 µs). Periódicas: instante do tick que as
      liberou; tCanRx: timestamp da ISR FDCAN; tSafety: timestamp da ISR B1
  J   maior desvio do intervalo entre ativações em relação a T (TIM2)
  B   maior tempo segurando o state_mutex por tarefa (DWT) e maior trecho
      com o scheduler suspenso (uxTaskGetSystemState)
Os máximos são acumulados desde o reset da placa; resete antes do ensaio.
"""
from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import re
import sys
from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "analise"))
import rta  # noqa: E402

TASKS = ("tCanRx", "tEstimator", "tTractionCtrl", "tCanTx", "tSafety",
         "tDiagnostics", "tHilRx", "tHilCtrl", "tHilTx")
PRIO = {"tCanRx": 10, "tSafety": 9, "tEstimator": 8, "tTractionCtrl": 7,
        "tCanTx": 6, "tHilRx": 5, "tHilCtrl": 4, "tHilTx": 3, "Tmr Svc": 2,
        "tDiagnostics": 1}
# Extra (airbag): ensaios com a mensagem 0x88 têm a tCrash entre tSafety e
# tEstimator; os do M2 continuam com a tabela acima.
PRIO_CRASH = {**PRIO, "tCanRx": 11, "tSafety": 10, "tCrash": 9}
T_CRASH_US = D_CRASH_US = 5_000
T_DIAG_CRASH_US = 100_000
# S da tCrash: leitura do nível da FIFO (5 bytes) + 5 amostras (33 bytes) a
# 400 kbit/s, 9 bits por byte; o pior caso de 10 amostras dá 63 bytes.
S_CRASH_US = round((5 + 63) * 9 / 0.4)
# ISRs do extra: INT do GY-521 a 1 kHz e I2C3 (1 IRQ por byte + TC/STOP).
CRASH_ISRS = (("EXTI9_5 (INT GY-521)", "6", 1000, 4),
              ("I2C3 EV (42 IRQs por bloco de 5 ms)", "7", 119, 4))
ENTRY_SLIP_PCT = 12.0     # limiar de entrada do controle (F2)
MUTEX_USERS = ("tCanRx", "tSafety", "tEstimator", "tTractionCtrl", "tHilRx", "tHilCtrl")

# Modelo de tarefas do firmware M2 (difere do M1 em tDiagnostics e nas
# mensagens HIL): usado para a RTA com valores medidos.
T_DIAG_M2_US = 200_000
# M2: VCP a 230 400 bit/s (feedback do M1 sobre a tHilTx; docs/mudancas.md)
VCP_BAUD_M2 = 230_400
# M2: Tmr Svc é soft com D = 20 ms (atrasar o callback só estica a retenção
# de 150 ms); com D maior que o das tarefas de 10 ms, a prioridade 2 segue o DM.
D_TMR_SVC_M2_US = 20_000
# M3 (feedback do M2): a tHilRx é periódica (vTaskDelayUntil, 10 ms) e esvazia
# o stream buffer; no M2 ela acordava por byte e o T = 10 ms da RTA não valia.
T_HIL_RX_M3_US = 10_000
# Itens de ISR da RTA (analise/rta.py) × ISR medida pela 0x89 e quantas
# execuções da ISR cabem em um item (B1: rajada de 10 bordas de bounce).
ISR_MEASURED = {"FDCAN1_IT0 RX FIFO0": ("FDCAN1_IT0", 1),
                "FDCAN1 TX completo": ("FDCAN1_IT0", 1),
                "FDCAN1_IT1 erro/bus-off": ("FDCAN1_IT1", 1),
                "EXTI15_10 (B1/PC13)": ("EXTI15_10 (B1)", 10),
                "LPUART1 RX (1 byte)": ("LPUART1", 1),
                "LPUART1 TX (1 byte)": ("LPUART1", 1),
                "LPUART1 TX 0x81": ("LPUART1", 29),          # 28 B + TC
                "LPUART1 TX diagnóstico": ("LPUART1", 73),   # ≤ 72 B + TC
                "TIM6 (timebase da HAL)": ("TIM6", 1)}
FLAG_TYRE_OVERHEAT = 1 << 1
FLAG_ECU_TIMEOUT = 1 << 2
FLAG_LOW_MU = 1 << 0
HIL_OVERHEAD = 8
MSG_BYTES_M2 = {"0x81": 20 + HIL_OVERHEAD, "0x82": 64 + HIL_OVERHEAD,
                "0x83": 64 + HIL_OVERHEAD, "0x84": 30 + HIL_OVERHEAD,
                "0x85": 60 + HIL_OVERHEAD, "0x86": 64 + HIL_OVERHEAD}


# --------------------------------------------------------------------------- #
# Leitura
# --------------------------------------------------------------------------- #
def stack_sizes() -> dict[str, int]:
    """Pilha de cada tarefa (palavras), lida do próprio firmware."""
    src = (ROOT / "firmware/traction_ecu/Core/Src/traction_ecu.c").read_text(encoding="utf-8")
    found = dict(re.findall(r'create_task\(\w+, "(\w+)", (\d+)U', src))
    return {name: int(words) for name, words in found.items()}


def load_run(run: Path) -> dict:
    records: dict[str, list[dict]] = {}
    with (run / "ecu.jsonl").open(encoding="utf-8") as fh:
        for line in fh:
            if line.strip():
                rec = json.loads(line)
                records.setdefault(rec["kind"], []).append(rec)
    with (run / "plant.csv").open(encoding="utf-8") as fh:
        plant = list(csv.DictReader(fh))
    def opt(name: str) -> dict:
        path = run / name
        return json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    return {"records": records, "plant": plant, "summary": opt("summary.json"),
            "meta": opt("meta.json"), "scope": opt("osciloscopio.json")}


# --------------------------------------------------------------------------- #
# Tabelas
# --------------------------------------------------------------------------- #
def task_table(records: dict[str, list[dict]]) -> list[dict]:
    stacks = stack_sizes()
    last = {kind: recs[-1]["data"] for kind, recs in records.items() if recs}
    diag_all = records.get("diagnostics", [])
    runtime_all = records.get("runtime", [])[1:]      # 1ª janela inclui o boot
    rows = []
    for i, name in enumerate(TASKS):
        ex = last.get("exec", {}).get("tasks", [{}] * 9)[i]
        ct = last.get("counters", {}).get("tasks", [{}] * 9)[i]
        tm = last.get("timing", {}).get("tasks", [{}] * 9)[i]
        hwm = [r["data"]["stack_high_water"][i] for r in diag_all]
        cpu = [r["data"]["task_cpu_pct"][name] for r in runtime_all]
        size = stacks.get(name)
        hwm_min = min(hwm) if hwm else None
        rows.append({
            "task": name, "prio": PRIO[name],
            "C_max_us": ex.get("exec_max_us"), "C_avg_us": ex.get("exec_avg_us"),
            "R_max_us": ex.get("response_max_us"),
            "span_max_us": tm.get("wcet_us"), "jitter_us": tm.get("jitter_us"),
            "n": ct.get("activations"),
            "mutex_hold_max_us": ct.get("mutex_hold_max_us"),
            "mutex_wait_max_us": ct.get("mutex_wait_max_us"),
            "stack_words": size, "hwm_words": hwm_min,
            "stack_used_pct": (None if hwm_min is None or not size
                               else round(100.0 * (size - hwm_min) / size, 1)),
            "cpu_avg_pct": round(sum(cpu) / len(cpu), 2) if cpu else None,
            "cpu_max_pct": max(cpu) if cpu else None,
        })
    ct = last.get("crash_task")
    if ct:
        size = stacks.get("tCrash")
        hwm_min = min(r["data"]["stack_high_water"] for r in records["crash_task"])
        cpu = [r["data"]["cpu_pct"] for r in records["crash_task"][1:]]
        for row in rows:
            row["prio"] = PRIO_CRASH[row["task"]]
        rows.append({
            "task": "tCrash", "prio": PRIO_CRASH["tCrash"],
            "C_max_us": ct["exec_max_us"], "C_avg_us": ct["exec_avg_us"],
            "R_max_us": ct["response_max_us"], "span_max_us": ct["wcet_us"],
            "jitter_us": None, "n": ct["activations"],
            "mutex_hold_max_us": ct["mutex_hold_max_us"],
            "mutex_wait_max_us": ct["mutex_wait_max_us"],
            "stack_words": size, "hwm_words": hwm_min,
            "stack_used_pct": (None if not size
                               else round(100.0 * (size - hwm_min) / size, 1)),
            "cpu_avg_pct": round(sum(cpu) / len(cpu), 2) if cpu else None,
            "cpu_max_pct": max(cpu) if cpu else None,
        })
    return rows


def system_table(run: dict) -> dict:
    rec = run["records"]
    last = {kind: recs[-1]["data"] for kind, recs in rec.items() if recs}
    diag, timing = last.get("diagnostics", {}), last.get("timing", {})
    exec_, counters = last.get("exec", {}), last.get("counters", {})
    runtime_all = rec.get("runtime", [])[1:]
    loads = [r["data"]["cpu_load_pct"] for r in runtime_all]
    heaps = [r["data"]["minimum_free_heap_bytes"] for r in rec.get("diagnostics", [])]
    return {
        "samples": {kind: len(recs) for kind, recs in rec.items()},
        "uptime_s": diag.get("uptime_ms", 0) / 1000.0,
        "heap_free_min_bytes": min(heaps) if heaps else None,
        "heap_total_bytes": 16384,
        "cpu_load_avg_pct": round(sum(loads) / len(loads), 2) if loads else None,
        "cpu_load_max_pct": max(loads) if loads else None,
        "e2e_isr_to_control_max_us": timing.get("e2e_latency_us_max"),
        "control_activations": timing.get("control_activations"),
        "control_deadline_misses": timing.get("control_deadline_misses"),
        "button_latency_max_us": diag.get("button_latency_us_max"),
        "button_edges": exec_.get("button_edges"),
        "button_accepted": exec_.get("button_accepted"),
        "scheduler_lock_max_us": exec_.get("scheduler_lock_max_us"),
        "mutex_timeouts": counters.get("mutex_timeouts"),
        "can_rx_frames": diag.get("can_rx_frames"), "can_rx_losses": diag.get("can_rx_losses"),
        "can_tx_frames": diag.get("can_tx_frames"), "can_tx_timeouts": diag.get("can_tx_timeouts"),
        "can_tec": timing.get("can_tec"), "can_rec": timing.get("can_rec"),
        "can_bus_off_events": timing.get("can_bus_off_events"),
        "can_bus_off_recoveries": timing.get("can_bus_off_recoveries"),
        "hil_message_losses": diag.get("hil_message_losses"),
        "hil_uart_dropped_bytes": diag.get("hil_uart_dropped_bytes"),
        "hil_uart_tx_timeouts": diag.get("hil_uart_tx_timeouts"),
        "isr": last.get("isr"),
        "pc_parse_errors": [{"t_s": r["t_s"], **r["data"]}
                            for r in rec.get("pc_parse_error", [])],
        "plant": run["summary"],
    }


def overheat_analysis(plant: list[dict], window_s: float = 2.0) -> list[dict]:
    """Para cada início de superaquecimento (flag da planta), o que aconteceu
    nos `window_s` anteriores: a planta ficou sem TSC1 (flag de timeout)? Qual
    a maior idade do comando? Havia evento de baixo μ? Velocidade e slip."""
    out, prev, hist = [], 0, []
    for row in plant:
        t = float(row["t_s"])
        flags = int(row["plant_flags"])
        hist.append(row)
        while hist and t - float(hist[0]["t_s"]) > window_s:
            hist.pop(0)
        if flags & FLAG_TYRE_OVERHEAT and not prev & FLAG_TYRE_OVERHEAT:
            ages = [float(r["tsc1_age_ms"]) for r in hist if r["tsc1_age_ms"]]
            out.append({
                "t_s": t, "speed_kph": round(float(row["speed_kph"]), 1),
                "tyre_c": round(max(float(row["tyre_rl_c"]), float(row["tyre_rr_c"])), 1),
                "ecu_timeout_before": any(int(r["plant_flags"]) & FLAG_ECU_TIMEOUT for r in hist),
                "cmd_age_max_before_ms": max(ages) if ages else None,
                "low_mu_before": any(int(r["plant_flags"]) & FLAG_LOW_MU for r in hist),
                "tc_active_pct_before": round(100.0 * sum(int(r["tc_active"]) for r in hist)
                                              / max(1, len(hist)), 1),
                "slip_max_before_pct": round(max(max(float(r["slip_rl_pct"]),
                                                     float(r["slip_rr_pct"])) for r in hist), 1),
            })
        prev = flags
    return out


def control_events(plant: list[dict]) -> dict:
    """Intervenções do controle de tração vistas no CSV da planta."""
    events, start, start_slip = [], None, 0.0
    prev = 0
    reactions = []          # slip ≥ 12 % na planta → limite aplicado na planta [ms]
    above_since = None      # início do trecho contínuo com slip ≥ ENTRY_SLIP_PCT
    # A planta começa com limite 0 % até chegar o primeiro TSC1; esse trecho
    # inicial não é uma intervenção do controle.
    first = next((i for i, r in enumerate(plant) if not int(r["tc_active"])), len(plant))
    for row in plant[first:]:
        t = float(row["t_s"])
        active = int(row["tc_active"])
        slip = max(float(row["slip_rl_pct"]), float(row["slip_rr_pct"]))
        if slip >= ENTRY_SLIP_PCT:
            above_since = t if above_since is None else above_since
        else:
            above_since = None
        if active and not prev:
            start, start_slip = t, slip
            if above_since is not None:
                reactions.append(round((t - above_since) * 1000.0, 1))
        elif prev and not active and start is not None:
            events.append({"t_on_s": start, "dur_ms": round((t - start) * 1000.0, 1),
                           "slip_on_pct": round(start_slip, 1), "slip_off_pct": round(slip, 1)})
            start = None
        prev = active
    if start is not None and plant:              # ainda ativo no fim do ensaio
        t_end = float(plant[-1]["t_s"])
        events.append({"t_on_s": start, "dur_ms": round((t_end - start) * 1000.0, 1),
                       "slip_on_pct": round(start_slip, 1), "slip_off_pct": None,
                       "open": True})
    closed = [e for e in events if not e.get("open")]
    ages = [float(r["tsc1_age_ms"]) for r in plant if r["tsc1_age_ms"]]
    reactions.sort()
    return {"count": len(events), "events": events[:50],
            "reaction_ms": {"n": len(reactions),
                            "p50": reactions[len(reactions) // 2] if reactions else None,
                            "max": reactions[-1] if reactions else None,
                            "min": reactions[0] if reactions else None},
            "min_dur_ms": min((e["dur_ms"] for e in closed), default=None),
            "cmd_age_max_ms": max(ages) if ages else None,
            "link": plant[-1]["source"] if plant else None,
            "samples": len(plant)}


# --------------------------------------------------------------------------- #
# RTA com valores medidos
# --------------------------------------------------------------------------- #
def rta_measured(tasks: list[dict], system: dict, margin: float) -> dict:
    by = {t["task"]: t for t in tasks}
    items = copy.deepcopy(rta.ITEMS)
    has_crash = "tCrash" in by
    prio = PRIO_CRASH if has_crash else PRIO
    users = MUTEX_USERS + (("tCrash",) if has_crash else ())
    if has_crash:
        for it in items:
            if it.name in prio:
                it.prio = str(prio[it.name])
        tasks_at = next(i for i, it in enumerate(items) if it.kind != "ISR")
        for name, nvic, period, cost in reversed(CRASH_ISRS):
            items.insert(tasks_at, rta.Item(name, "ISR", nvic, period, None, cost,
                                            basis="extra (airbag); C estimado"))
        at = next(i for i, it in enumerate(items) if it.name == "tEstimator")
        items.insert(at, rta.Item(
            "tCrash", "tarefa", "9", T_CRASH_US, D_CRASH_US, 150, S=S_CRASH_US,
            basis="extra: bloco de 5 amostras do GY-521 (S = leitura I2C da FIFO)",
            resources="notificação, semáforo I2C, state_mutex, ecu.events"))
    sched_lock = system.get("scheduler_lock_max_us") or 0.0
    hil_s = rta.uart_us(max(v for k, v in MSG_BYTES_M2.items() if k != "0x81")
                        + MSG_BYTES_M2["0x81"], VCP_BAUD_M2)
    byte_us = round(rta.uart_us(1, VCP_BAUD_M2), 1)
    for it in items:                       # IRQ por byte da LPUART1 no novo baud
        if it.kind == "ISR" and it.name.startswith("LPUART1"):
            it.T = byte_us
            it.basis = f"{VCP_BAUD_M2 // 10} B/s com a linha saturada (230 400 bit/s)"
    isr = {i["name"]: i for i in (system.get("isr") or {}).get("isrs", [])}
    if isr:
        # M3: o TX da LPUART1 é gerado pela própria ECU (a tHilTx é o único
        # transmissor): uma 0x81 a cada 10 ms e uma mensagem de diagnóstico a
        # cada 200 ms, cada byte uma IRQ + 1 IRQ de TC por mensagem. O RX
        # continua com a linha saturada (o PC é externo: caso seguro).
        at = next(k for k, it in enumerate(items) if it.name == "LPUART1 TX (1 byte)")
        diag_bytes = max(v for k, v in MSG_BYTES_M2.items() if k != "0x81")
        items[at:at + 1] = [
            rta.Item("LPUART1 TX 0x81", "ISR", "7", 10_000, None, MSG_BYTES_M2["0x81"] + 1,
                     basis="0x81 (28 B) + TC: 29 IRQs a cada 10 ms"),
            rta.Item("LPUART1 TX diagnóstico", "ISR", "7", T_DIAG_M2_US, None, diag_bytes + 1,
                     basis=f"1 mensagem de diagnóstico (≤ {diag_bytes} B) + TC a cada 200 ms"),
        ]
    for it in items:                       # M3: C das ISRs medido pelo DWT (0x89)
        name, per_item = ISR_MEASURED.get(it.name, (None, 1))
        m = isr.get(name)
        if it.kind != "ISR" or not m or not m["count"]:
            continue
        it.C = math.ceil(m["max_us"] * per_item * margin * 10) / 10
        it.basis = (f"C medido {m['max_us']} µs (DWT, n={m['count']})"
                    + (f" × {per_item} {'bordas' if 'B1' in it.name else 'IRQs'}"
                       if per_item > 1 else "")
                    + f" × {margin:g}; " + it.basis)
    rows = []
    for it in items:
        if it.kind == "ISR":
            continue
        if it.name == "tDiagnostics":
            it.T = it.D = T_DIAG_CRASH_US if has_crash else T_DIAG_M2_US
            it.basis = ("1 mensagem HIL por ativação (0x87 alternada com 0x82–0x88, 100 ms)"
                        if has_crash else
                        "1 mensagem HIL por ativação (0x82–0x86 em rodízio, 200 ms)")
        if it.name == "Tmr Svc":
            it.D = D_TMR_SVC_M2_US
            it.basis = ("soft: callback atrasado só prolonga a retenção de 150 ms; "
                        "D = 20 ms > 10 ms mantém a prioridade 2 coerente com o DM")
        if it.name == "tHilRx" and system.get("isr"):
            it.T = it.D = T_HIL_RX_M3_US
            it.basis = ("periódica 10 ms (M3): esvazia o stream buffer; no M2 acordava "
                        "por byte")
        if it.name == "tHilTx":
            it.S = round(hil_s)
            it.basis = "S = tempo de linha de 1 mensagem de diagnóstico + a 0x81 a 230 400 bit/s (M2)"
        m = by.get(it.name)
        if m and m["C_max_us"]:
            it.C = math.ceil(m["C_max_us"] * margin)
            it.basis = (f"C medido {m['C_max_us']} µs (DWT, n={m['n']}) × {margin:g}; "
                        + it.basis)
        # B: maior seção crítica de uma tarefa de prioridade menor (herança de
        # prioridade: no máximo uma) + maior trecho com o scheduler suspenso.
        lower = [by[n]["mutex_hold_max_us"] or 0.0 for n in users
                 if n in by and prio[n] < prio[it.name]]
        it.B = round(max(lower, default=0.0) + (sched_lock if it.name != "tDiagnostics" else 0.0), 1)
    rta.rta(items)
    for it in items:
        if it.kind == "ISR":
            continue
        m = by.get(it.name, {})
        rows.append({"task": it.name, "prio": it.prio, "T_us": it.T, "D_us": it.D,
                     "C_us": it.C, "B_us": it.B, "S_us": it.S, "R_analytic_us": it.R,
                     "R_measured_us": m.get("R_max_us"),
                     "ok": it.R <= it.D and (m.get("R_max_us") is None
                                             or m["R_max_us"] <= it.R)})
    u = sum(i.C / i.T for i in items)
    isr_rows = [{"name": i.name, "nvic": i.prio, "T_us": i.T, "C_us": i.C, "basis": i.basis}
                for i in items if i.kind == "ISR"]
    return {"items": items, "rows": rows, "isr_rows": isr_rows, "margin": margin,
            "u_total": u, "u_isr": sum(i.C / i.T for i in items if i.kind == "ISR"),
            "chain": rta.chain(items)}


# --------------------------------------------------------------------------- #
# Gráfico SVG (só biblioteca padrão)
# --------------------------------------------------------------------------- #
def plot_loop(plant: list[dict], path: Path, window: tuple[float, float] | None = None) -> None:
    rows = plant
    if window:
        rows = [r for r in plant if window[0] <= float(r["t_s"]) <= window[1]]
    if len(rows) < 2:
        return
    t = [float(r["t_s"]) for r in rows]
    series_top = [("velocidade do veículo [km/h]", [float(r["speed_kph"]) for r in rows], "#2563eb"),
                  ("roda motriz mais rápida [km/h]",
                   [max(float(r["rl_kph"]), float(r["rr_kph"])) for r in rows], "#ea580c")]
    series_bot = [("slip máx. motriz [%]",
                   [max(float(r["slip_rl_pct"]), float(r["slip_rr_pct"])) for r in rows], "#dc2626"),
                  ("limite de torque da ECU [%]", [float(r["torque_limit_pct"]) for r in rows], "#16a34a"),
                  ("acelerador [%]", [float(r["throttle_pct"]) for r in rows], "#9ca3af")]
    W, H, L, R_, PH = 900, 520, 60, 20, 190
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" '
           f'font-family="DejaVu Sans, Arial, sans-serif" font-size="11">',
           f'<rect width="{W}" height="{H}" fill="#fff"/>']
    t0, t1 = t[0], t[-1]
    tc = [int(r["tc_active"]) for r in rows]

    def panel(y0: int, series: list, ymax: float | None, refs: list[tuple[float, str]]) -> None:
        vals = [v for _, s, _ in series for v in s]
        lo, hi = 0.0, ymax if ymax else max(vals) * 1.05 or 1.0
        X = lambda x: L + (x - t0) / ((t1 - t0) or 1) * (W - L - R_)  # noqa: E731
        Y = lambda y: y0 + PH - (min(max(y, lo), hi) - lo) / (hi - lo) * PH  # noqa: E731
        # faixas com o controle ativo
        start = None
        for i, a in enumerate(tc + [0]):
            if a and start is None:
                start = i
            elif not a and start is not None:
                x0, x1 = X(t[start]), X(t[min(i, len(t) - 1)])
                out.append(f'<rect x="{x0:.1f}" y="{y0}" width="{max(x1 - x0, 1):.1f}" '
                           f'height="{PH}" fill="#fde68a" opacity="0.45"/>')
                start = None
        out.append(f'<rect x="{L}" y="{y0}" width="{W - L - R_}" height="{PH}" fill="none" stroke="#94a3b8"/>')
        for k in range(5):
            yv = lo + (hi - lo) * k / 4
            out.append(f'<text x="{L - 6}" y="{Y(yv) + 4:.1f}" text-anchor="end" fill="#475569">{yv:.0f}</text>')
            out.append(f'<line x1="{L}" x2="{W - R_}" y1="{Y(yv):.1f}" y2="{Y(yv):.1f}" stroke="#e2e8f0"/>')
        for yv, label in refs:
            out.append(f'<line x1="{L}" x2="{W - R_}" y1="{Y(yv):.1f}" y2="{Y(yv):.1f}" '
                       f'stroke="#64748b" stroke-dasharray="4 3"/>')
            out.append(f'<text x="{W - R_ - 4}" y="{Y(yv) - 3:.1f}" text-anchor="end" fill="#64748b">{escape(label)}</text>')
        for idx, (label, s, color) in enumerate(series):
            step = max(1, len(s) // 1500)
            pts = " ".join(f"{X(t[i]):.1f},{Y(s[i]):.1f}" for i in range(0, len(s), step))
            out.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="1.4"/>')
            out.append(f'<rect x="{L + 8 + idx * 230}" y="{y0 + 6}" width="10" height="3" fill="{color}"/>')
            out.append(f'<text x="{L + 22 + idx * 230}" y="{y0 + 11}" fill="#1f2933">{escape(label)}</text>')

    panel(20, series_top, None, [])
    panel(250, series_bot, 105.0, [(12.0, "entra 12 %"), (8.0, "sai 8 %")])
    for k in range(6):
        tv = t0 + (t1 - t0) * k / 5
        x = L + (tv - t0) / ((t1 - t0) or 1) * (W - L - R_)
        out.append(f'<text x="{x:.1f}" y="{250 + PH + 16}" text-anchor="middle" fill="#475569">{tv:.1f} s</text>')
    out.append(f'<text x="{L}" y="{H - 8}" fill="#475569">faixa amarela = controle de tração ativo '
               f'(tc_active no CSV da planta); fonte do comando: {escape(rows[-1]["source"])}</text>')
    out.append("</svg>")
    path.write_text("\n".join(out), encoding="utf-8")


# --------------------------------------------------------------------------- #
# Saída
# --------------------------------------------------------------------------- #
def fmt(v, nd=1) -> str:
    if v is None:
        return "—"
    if isinstance(v, float):
        return f"{v:.{nd}f}".replace(".", ",")
    return str(v)


def markdown(run_dir: Path, res: dict) -> str:
    meta = res["meta"]
    lines = [f"# Medições — {run_dir.name}", "",
             f"Firmware `{meta.get('git', {}).get('describe', '?')}` · ligação "
             f"`{meta.get('link', '?')}` · cenário `{meta.get('args', {}).get('scenario', '?')}` · "
             f"{meta.get('args', {}).get('duration', '?')} s · otimização "
             f"{res['build']}", "",
             "| Tarefa | Prio | n | C máx [µs] | C médio [µs] | R máx [µs] | J [µs] | "
             "seção crítica máx [µs] | pilha usada | CPU média [%] |",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in res["tasks"]:
        stack = (f"{r['stack_words'] - r['hwm_words']}/{r['stack_words']} pal. "
                 f"({fmt(r['stack_used_pct'])} %)" if r["hwm_words"] is not None else "—")
        lines.append(f"| {r['task']} | {r['prio']} | {fmt(r['n'])} | {fmt(r['C_max_us'])} | "
                     f"{fmt(r['C_avg_us'])} | {fmt(r['R_max_us'])} | {fmt(r['jitter_us'])} | "
                     f"{fmt(r['mutex_hold_max_us'])} | {stack} | {fmt(r['cpu_avg_pct'], 2)} |")
    s = res["system"]
    lines += ["", "## Sistema", ""]
    for key, label in (("cpu_load_avg_pct", "CPU total média [%]"),
                       ("cpu_load_max_pct", "CPU total máx. [%]"),
                       ("heap_free_min_bytes", "heap livre mínimo [B] (de 16 384)"),
                       ("e2e_isr_to_control_max_us", "fim a fim ISR → fim do controle, máx [µs]"),
                       ("control_deadline_misses", "prazos de 5 ms perdidos (controle)"),
                       ("scheduler_lock_max_us", "maior trecho com scheduler suspenso [µs]"),
                       ("mutex_timeouts", "timeouts do state_mutex"),
                       ("can_rx_losses", "perdas na fila CAN RX"),
                       ("hil_message_losses", "mensagens HIL descartadas"),
                       ("button_latency_max_us", "B1: ISR → tSafety, máx [µs]")):
        lines.append(f"- {label}: **{fmt(s.get(key))}**")
    isr = s.get("isr")
    if isr:
        lines += ["", "## ISRs (DWT, mensagem 0x89)", "",
                  "| ISR | n | C máx [µs] |", "|---|---:|---:|"]
        lines += [f"| {i['name']} | {i['count']} | {fmt(i['max_us'])} |" for i in isr["isrs"]]
        lines += ["", f"- tHilRx: até {isr['hil_rx_bytes_max']} B por ativação; parser da ECU "
                      f"com {isr['hil_rx_frames_ok']} quadros válidos, "
                      f"{isr['hil_rx_crc_errors']} erros de CRC e "
                      f"{isr['hil_rx_header_errors']} de cabeçalho"]
    cmd = s["plant"].get("ecu_command", {})
    rt = s["plant"].get("hil_round_trip", {})
    lines.append(f"- comandos da ECU vistos pela planta: {fmt(cmd.get('received'))}, "
                 f"atrasados > 15 ms: {fmt(cmd.get('late'))}, maior intervalo "
                 f"{fmt(cmd.get('max_interval_ms'))} ms, timeouts > 100 ms: "
                 f"{fmt(cmd.get('timeouts'))}")
    hil = s["plant"].get("hil", {})
    if hil:
        when = ", ".join(f"{e['t_s']:.2f} s" for e in s.get("pc_parse_errors", [])[:5])
        lines.append(f"- quadros ECU→PC descartados pelo parser do PC: CRC "
                     f"{fmt(hil.get('crc_errors'))}, comprimento {fmt(hil.get('length_errors'))}"
                     + (f" (em {when})" if when else ""))
    for fault in s["plant"].get("faults", []):
        lines.append(f"- falha injetada: {fault}")
    if rt.get("count"):  # only meaningful with the HIL actuator (0x81 echo)
        lines.append(f"- ida e volta HIL por quadro (PC→ECU→PC): n={fmt(rt.get('count'))}, "
                     f"p50={fmt(rt.get('p50_ms'), 2)} ms, p99={fmt(rt.get('p99_ms'), 2)} ms, "
                     f"máx={fmt(rt.get('max_ms'), 2)} ms")
    ev = res["control"]
    lines += ["", "## Malha fechada", "",
              f"{ev['count']} intervenções; menor duração {fmt(ev['min_dur_ms'])} ms "
              f"(retenção mínima 150 ms); maior idade do comando {fmt(ev['cmd_age_max_ms'])} ms "
              "(amostrada a 100 Hz logo após a planta ler o CAN)."]
    if res["overheat"]:
        lines += ["", "## Superaquecimentos do pneu (2 s antes de cada um)", "",
                  "| t [s] | v [km/h] | pneu [°C] | timeout da ECU antes | maior idade do "
                  "comando [ms] | baixo μ antes | TC ativo [%] | slip máx [%] |",
                  "|---:|---:|---:|---|---:|---|---:|---:|"]
        for o in res["overheat"]:
            lines.append(f"| {fmt(o['t_s'], 2)} | {fmt(o['speed_kph'])} | {fmt(o['tyre_c'])} | "
                         f"{'sim' if o['ecu_timeout_before'] else 'não'} | "
                         f"{fmt(o['cmd_age_max_before_ms'])} | "
                         f"{'sim' if o['low_mu_before'] else 'não'} | "
                         f"{fmt(o['tc_active_pct_before'])} | {fmt(o['slip_max_before_pct'])} |")
    rr = res["rta"]
    lines += ["", f"## RTA com C medido × {fmt(rr['margin'], 2)} e B medido", "",
              "| Tarefa | T | D | C | B | S | R analítico | R medido | ok |",
              "|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    for r in rr["rows"]:
        lines.append(f"| {r['task']} | {r['T_us']:.0f} | {r['D_us']:.0f} | {r['C_us']:.0f} | "
                     f"{fmt(r['B_us'])} | {r['S_us']:.0f} | {r['R_analytic_us']:.0f} | "
                     f"{fmt(r['R_measured_us'])} | {'sim' if r['ok'] else 'NÃO'} |")
    lines.append(f"\nUtilização (C com margem, ISRs incluídas): {rr['u_total'] * 100:.1f} %")
    if res["scope"]:
        lines += ["", "## Osciloscópio (osciloscopio.json)", ""]
        lines += [f"- {k}: {v}" for k, v in res["scope"].items()]
    return "\n".join(lines) + "\n"


def analyse(run_dir: Path, margin: float = 1.2) -> dict:
    run = load_run(run_dir)
    tasks = task_table(run["records"])
    system = system_table(run)
    control = control_events(run["plant"])
    rr = rta_measured(tasks, system, margin)
    m3 = bool(system.get("isr"))
    rta.build_fods(run_dir / ("rta_m3.fods" if m3 else "rta_m2.fods"), rr["items"],
                   title=f"RTA {'M3' if m3 else 'M2'} — C medido ({run_dir.name}) × margem "
                         f"{margin:g}; B medido (seção crítica + scheduler suspenso)"
                         + ("; ISRs com C medido (0x89)" if m3 else ""),
                   c_header="C medido × margem [µs]")
    build = (system.get("isr") or {}).get("build", {})
    build_txt = ("-O2 (make OPT=-O2)" if build.get("optimised") else "-O0 (Makefile)")
    if build.get("test_overrun"):
        build_txt += ", TEST=overrun (E9)"
    if build.get("wheel_src_hil"):
        build_txt += ", WHEEL_SRC=hil"
    summary_cmd = run["summary"].get("ecu_command", {})
    if summary_cmd.get("age_max_ms") is not None:
        control["cmd_age_max_ms"] = round(summary_cmd["age_max_ms"], 1)
    first_on = control["events"][0]["t_on_s"] if control["events"] else None
    plot_loop(run["plant"], run_dir / "grafico_malha.svg")
    if first_on is not None:
        plot_loop(run["plant"], run_dir / "grafico_intervencao.svg",
                  (first_on - 1.0, first_on + 2.5))
    res = {"run": run_dir.name, "meta": run["meta"], "tasks": tasks, "system": system,
           "control": control, "scope": run["scope"], "build": build_txt,
           "overheat": overheat_analysis(run["plant"]),
           "rta": {k: v for k, v in rr.items() if k != "items"}}
    (run_dir / "medicoes.json").write_text(json.dumps(res, indent=1, ensure_ascii=False,
                                                      default=str), encoding="utf-8")
    (run_dir / "medicoes.md").write_text(markdown(run_dir, res), encoding="utf-8")
    return res


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--margem", type=float, default=1.2,
                        help="fator sobre o C medido na RTA (padrão 1,2)")
    args = parser.parse_args()
    for run_dir in args.runs:
        analyse(run_dir, args.margem)
        print((run_dir / "medicoes.md").read_text(encoding="utf-8"))


if __name__ == "__main__":
    main()
