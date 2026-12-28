# PROGRESS — Decode the Storm

Dated log of changes, benchmark scores, decisions, and open issues. See [`WORK_PROCESS.md`](WORK_PROCESS.md) for the gates used, and [`M4_M5_PIPELINE_PLAN.md`](M4_M5_PIPELINE_PLAN.md) §0 for the full teammate handoff (constants, methods, open issues, commands).

---

## 2026-12-28 — Handoff status: Step 1 + M4 implemented; M4 gates still open

**Working tree (uncommitted, branch `feat/m4-adaptive-fleet`):**

- `bot.py` — Step 1 (M3 connected + value-per-tick + target bonus + `_seek` lock removed + `M3_MAX_BATCH=1`) and M4 adaptive `select_fleet` implemented; Q12 `_survival_action` added; CPU micro-optimizations.
- New: `tests/benchmark.py` (public + tuning/confirmation harness), `tests/test_m4_drafting.py` (4/4 pass), `tests/test_regressions.py` (terminal regression list `(1017,)` + `_K2KnownCrashController` test), `docs/WORK_PROCESS.md`, `docs/PROGRESS.md`.
- Exploratory `local_tests/` artifacts are gitignored (JSON snapshots + debug scripts; see M4_M5 plan §0.6).

**Current benchmark (`local_tests/bench_current_all.json`, `--suite all --jobs 4`):**

| Suite | Result | Safety | CPU |
|---|---|---:|---|
| Public (4) | round **589.30** (avg 617.88, min 522.63) — 671.26 / 628.36 / 649.27 / 522.63 | 0 crashes / 0 NFZ / 0 invalid | worst 4.30 s, max tick 93 ms |
| Synthetic tuning seeds 1000–1029 (30) | avg **451.95**, min 381.54, max 568.92, round **430.83** | 0 crashes / 0 NFZ / 0 invalid | **worst 10.89 s (seed 1023)**, max tick 163 ms |

- vs starter baseline (`bench_baseline.json`): public round **+71.80** (4/4 win, worst +27.14); synthetic mean **+60.85** (paired stderr 4.96, **30/30 win**, worst +16.69).
- vs Step 1 (`bench_step1.json`, tuning-only snapshot): synthetic mean **+19.93** (paired stderr 3.25, 28 wins / 2 losses, worst −15.42); public round +22.03 (pub_04 −18.88, inside −25 tolerance).
- Current public fleets: 5S/4R/1H $990, 4S/5R/1H $1020, 5S/4R/1H $990, 5S/5R/1H $1100. Current M4 constants in M4_M5 plan §0.3 (`M4_CLASS_WEIGHT S1.0/R1.25/H1.6`, `M4_IMBALANCE_WEIGHT=0.35`, etc.); `MAX_CANDIDATES=4`, `M3_SKIP_LOW_BATTERY_FRACTION=0.25` are current exploratory settings.
- `py -B run.py --check --all`: **PASS** (AST, draft, official timing ≤ 30 s / 2 s, determinism). `tests/test_m4_drafting.py`: **PASS**. `tests/test_regressions.py`: **1 fail** — `_K2KnownCrashController` (`M3_K_SINGLE=2`) on seed 1017: `D02_H` NFZ violation tick 145 (N1) + crash tick 189 near (601.1, 403.2); default K3 seed 1017 clean (~420). `tests/test_forecasts.py`: last full run 10/10 PASS earlier, **needs re-run**. Confirmation seeds 2000–2029: **not run**.

**Open M4 gates / next steps (full detail in M4_M5 plan §0.4):**

1. **CPU gate (blocking):** worst synthetic~10.9 s vs internal 8 s gate; hotspot profile via `local_tests/profile_one.py` (safety ~64%, M3 plan ~29%); official limit passes. Need real optimization (safety flight/mission/best-hub calls, M3 candidate eval) without breaking score/safety gates.
2. **Q12 regression (blocking):** make seed 1017 clean under `_K2KnownCrashController` too; harden `_survival_action`/last-resort path, ensure no NFZ-crossing doomed move; keep default K3 clean; re-run `tests/test_regressions.py`.
3. **Confirmation run** on fresh seeds 2000–2029 for frozen M4 config.
4. **Re-verify and record:** forecast tests, full tuning/public benchmarks, `run.py --check --all`, update this log, commit.
5. **M5 not started** (Q8–Q11 decisions recorded below and in M4_M5 plan §0.5; batching stays disabled until batch-safe executor).

---

## 2026-12-28 — Baseline + M4/M5 plan review (Q1–Q12)

**Baseline (`bot.py` before Step 1, starter `decide()` + balanced fleet):**

- Public round **517.51** (`549.41 / 545.41 / 517.46 / 495.49`), 0 crashes / 0 NFZ / 0 invalid, worst CPU ~3.6 s.
- Synthetic tuning seeds 1000–1029: avg **391.10**, min **299.97**, round **363.76**, 0 crashes / 0 NFZ / 0 invalid, worst CPU ~8.2 s.
- `tests/test_forecasts.py`: 10/10 pass.

**Tests/harness added before controller changes:**

- `tests/benchmark.py` — public + synthetic harness with fixed seeds 1000–1029 (tuning) / 2000–2029 (confirmation), JSON save and paired comparison (mean diff, paired stderr, wins/losses/ties).
- `tests/test_m4_drafting.py` — valid/deterministic/pure draft, capability & budget use, hub spread & recon-scout anchor, odd configs (tiny budget, single hub, many hubs, custom costs, renamed hubs, blackouts/no recon).
- `tests/test_regressions.py` — Q12 regression seed list (needs a reproduced crash seed before M4 is done).

**Decisions accepted (all 12 questions = yes):**

- Q1/Q2: benchmark first; gates in `docs/WORK_PROCESS.md` (0 crashes/NFZ/invalid; tuning mean ≥ +5 and ≥ 2 SE; public round drop ≤ 10; single map drop ≤ 25; CPU ≤ 8 s total / ≤ 500 ms tick; confirm on seeds 2000–2029).
- Q3: M3 exposes ranked per-drone choices + assigned order map; `_act_empty` tries assigned first, then next ranked, then greedy; orders assigned to another drone hidden all tick; `_seek` hard lock removed (bonus-only memory).
- Q4: value-per-tick utility = value numerator / cycle ticks (mission ticks + precharge + 0.5×return ticks + 0.5×recharge ticks); current target gets 1.3× bonus.
- Q5: keep two-tier feasibility (M3 expected storm radius / ~4% reserve; safety danger radius / 10% launch reserve), align only if rejection > 10% (measure).
- Q6/Q7: M4 enumerates feasible `(S,R,H)` mixes using `config["drone_specs"]` costs, scores with general class/Heavy/recon/budget terms, deterministic greedy hub allocation with pad/blackout/spread weighting + recon-anchor SCOUT.
- Q8: recon evaluated after M3 candidates; reserve at most one docked empty drone per zone only if expected hidden value exceeds its best M3 value + detour threshold; re-evaluated every tick, no lock.
- Q9: batching disabled in Step 1 (`M3_MAX_BATCH = 1`); batch-safe executor to be added in M5 before enabling batches.
- Q10: perishables — urgency accounting for decay in loaded delivery order, no loading perishables that require charging after load, decay-aware batch ordering.
- Q11: pads/blackouts limited to pad-aware `_best_hub` tie-break + pre-charge during outage warning when idle/docked, only kept if gates pass; relays out of scope by default.
- Q12: known synthetic crash is a blocking gate: reproduce on a recorded seed, add seed to `tests/test_regressions.py`, fix in safety layer, zero crashes on tuning + confirmation sets.

---

## 2026-12-28 — Step 1: connect M3 to `decide()` + value-per-tick (Q3, Q4, Q5, Q9)

**Changes in `bot.py`:**

- `decide()` now builds forecasts once, calls `_plan_assignments(state, include_loaded_cargo=False, precomputed_hazards=hazards)` every tick, and hands ranked M3 choices to `_act_empty`.
- `_act_empty`: tries M3 preferred orders in ranked order first, then greedy local/remote fallback; total safety-checked orders per drone capped at `MAX_CANDIDATES=6`; an assigned order stays hidden from other drones all tick via `owner` map; `_seek` only stores target memory (no lock).
- `_plan_assignments` adds `ranked_order_choices` (additive to plan) and can skip loaded-cargo evaluation in `decide()` (safety executor owns loaded cargo).
- `_task_utility`: `(core*1.3_if_current_target + useful_work*0.0005 + coverage_bonus - risk_penalty) / cycle_ticks`, where `cycle_ticks = mission_ticks + precharge + 0.5*return_ticks + 0.5*recharge_ticks`; return ticks use nearest hub powered at finish tick.
- `M3_MAX_BATCH = 1` (batches deferred to M5 batch-safe executor).
- Safety/CPU optimizations (behavior-preserving): inlined segment-circle tests in `_simulate_move` / `_pick_waypoint`, forecast-hazard reuse in `_build_plan_env`, straight-line battery lower bound in `_flight`, `battery_fail` reason to skip pointless full-battery retries, cached wind lookup + precomputed order keys in `forecast_drone_plan`, faster `_build_mission_actions`, `_steer`/`_obstacles` reuse tick env.

**Benchmark (public):**

| Scenario | Score | Val | SLA | Eff | Safe | Early | Deliv | Cr/NFZ/Inv | CPU ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| pub_01_valley_ops | 594.44 | 249.6 | 123.7 | 85.3 | 125.0 | 10.81 | 85/145 | 0/0/0 | ~2.8 s |
| pub_02_gale_corridor | 578.15 | 233.7 | 115.0 | 91.6 | 125.0 | 12.82 | 93/155 | 0/0/0 | ~3.6 s |
| pub_03_cold_chain_surge | 599.16 | 249.5 | 123.3 | 87.2 | 125.0 | 14.11 | 95/160 | 0/0/0 | ~3.0 s |
| pub_04_frontier_relay | 541.51 | 210.1 | 104.1 | 93.0 | 125.0 | 9.24 | 65/145 | 0/0/0 | ~5.0 s |
| **Public round** | **567.27** | | | | | | | 0/0/0 | worst ~5.0 s |

- Public round: **517.51 → 567.27** (+49.76), clearly above the 517.51 baseline; zero crashes/NFZ/invalid.
- Synthetic tuning (seeds 1000–1029, first full run before final CPU trim): avg **432.03** vs 391.10 baseline (**+40.93**, paired stderr 5.59, wins 28/30), min 347.03, round 406.53; 0 crashes / 0 NFZ / 0 invalid; worst CPU ~8.8 s under 4 parallel jobs (needs final trim check to ≤8 s).
- Confirmation on seeds 2000–2029 and regression seed hunt still pending.

**Open issues:**

- Q12 crash seed not yet reproduced under the new controller on seeds 1000–1029 (0 crashes); need wider seed scan (and confirm 2000–2029) to reproduce/add a regression seed before M4 can be called done.
- Step 1 worst synthetic CPU (~8.8 s parallel / ~8.0 s single) is at the 8 s gate; continue CPU trimming if it regresses.
- M4 drafting implementation and tests (`tests/test_m4_drafting.py` currently expected to fail) pending.

---

## 2026-12-28 — M4 closed, M5 added

- Fixed the seed 1017 (K2) crash: stranded drones wait for a clean route instead of hovering until empty.
- Added recon scouting, safe two-order batches and end-of-run hovering. Pad-aware hub choice is written but off (no gain).
- Public round **589.30 → 621.28** (`679.70 / 632.93 / 649.94 / 584.88`).
- Tuning avg **451.95 → 458.79** (+6.84, SE 4.49, 16/30 wins). Confirmation avg **462.55 → 466.45** (+3.90, SE 3.91, 21/30 wins).
- 0 crashes / 0 NFZ / 0 invalid on all 64 maps; worst CPU 3.7 s on this Linux machine.
- Tried and rejected: wider candidate limits (`M3_K_SINGLE` 5–6, `MAX_CANDIDATES` 8).
- Open: the synthetic gain is within noise (2 SE gate not met); re-check CPU on the slower machine; relays not implemented.
