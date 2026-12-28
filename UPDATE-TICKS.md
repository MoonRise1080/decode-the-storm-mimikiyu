# UPDATE-TICKS.md — Controller Update Log

Running log for **Decode the Storm** controller work. Append a new entry after every meaningful change (code, strategy, tuning, docs/forecast changes). Keep newest entries at the bottom.

Related: [`docs/PLAN.md`](docs/PLAN.md) · [`FORECASTS.md`](FORECASTS.md) · [`AGENT.md`](AGENT.md)

---

## Current tick-update architecture snapshot

| Layer                               | Cadence                   | Responsibility                                                                                                                                                                                                              |
| ----------------------------------- | ------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Hard safety + action execution      | Every tick                | State ingest, transition/event detection, cheap wind/storm/surge refresh, per-drone state machine (move/load/deliver/unload/charge/dock), battery reserve check, storm/NFZ segment check, valid-action guard, return `list` |
| Global assignment / re-optimization | Every 5–10 ticks + events | Fleet-wide order/role assignment, mission/energy re-scoring, charging/recon/rebalance planning                                                                                                                              |
| Event triggers (immediate)          | On change                 | New/expiring order, delivery/load/charge completion, battery threshold, `CALM→WARNING→SURGE`, NFZ/blackout `WARNING/ACTIVE/OUTAGE`, recon zone active/scanned, wind change, infeasible plan                                 |
| Init / tick 0                       | Once                      | `select_fleet` draft, static geometry caches, initial warnings/recon/hazards parsing                                                                                                                                        |

_(Update this snapshot whenever cadence logic changes.)_

---

## Entry template

```markdown
## YYYY-MM-DD — <short title>

- **Scope:** <files/features changed>
- **Summary:** <what changed and why>
- **Forecast/tick logic:** <any forecast or cadence changes>
- **Benchmark (`py run.py --all`):**

| Scenario                        | Score | Deliver | SLA | Efficiency | Safety | Early | Crashes | NFZ viol. | Invalid |
| :------------------------------ | ----: | ------: | --: | ---------: | -----: | ----: | ------: | --------: | ------: |
| pub_01_valley_ops               |       |         |     |            |        |       |         |           |         |
| pub_02_gale_corridor            |       |         |     |            |        |       |         |           |         |
| pub_03_cold_chain_surge         |       |         |     |            |        |       |         |           |         |
| pub_04_frontier_relay           |       |         |     |            |        |       |         |           |         |
| **Round (0.70 Avg + 0.30 Min)** |       |         |     |            |        |       |         |           |         |

- **Checks (`py run.py --check --all`):** <security / draft / timing / determinism>
- **Decisions / trade-offs:** <...>
- **Open issues / next steps:** <...>
```

---

## 2026-12-28 — Forecast layer implemented in `bot.py` (inside `SkyFleetController`)

- **Scope:** `bot.py` only. Added forecast methods to `SkyFleetController` (starter `select_fleet`/`decide` behavior kept unchanged). Moved `PRIORITY_RANK` into the controller as a class attribute.
- **Summary:** Implemented all `FORECASTS.md` §11 forecast functions:
  - `wind_at` (change-point lookup + persistence)
  - `forecast_storms` (exact storm motion/reflection/velocity flip + surge phase/radius model)
  - `_simulate_move` (exact one-tick MOVE physics, drift, speed multipliers, storm/NFZ segment checks, drain)
  - `forecast_hub_power` (merged `initial_hub_blackouts` + state blackout timeline)
  - `forecast_charge_schedule` (pad assignment, gains, ticks-to-full, wait estimate, outage handling)
  - `forecast_order_value` (deadline/freshness/SLA/early-bonus classification)
  - `forecast_scan_opportunities` (recon zone center + drone sensor radius earliest scan per drone/zone)
  - `forecast_drone_plan` (multi-tick candidate action simulation with battery, load/unload/deliver/charge/idle, scans, invalid/NFZ counts)
- **Forecast/tick logic:** Forecast helpers recompute from live `config`/`state`; surge tracker persists per controller instance across ticks. Not yet wired into `decide()` (baseline behavior unchanged).
- **Validation:** Storm position forecast vs actual engine over 15 ticks max error `~1.4e-12`. Drone plan vs engine MOVE trace max error `~6.8e-4` coord / `~4e-4` battery (observation rounding).
- **Benchmark (`py run.py --all`):**

| Scenario | Score | Deliver | SLA | Efficiency | Safety | Early | Crashes | NFZ viol. | Invalid |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pub_01_valley_ops | 200.95 | 99.0 | 49.8 | 48.5 | 0.0 | +3.7 | 9 | 0 | 0 |
| pub_02_gale_corridor | 176.90 | 89.2 | 43.4 | 40.5 | 0.0 | +3.8 | 8 | 0 | 0 |
| pub_03_cold_chain_surge | 215.88 | 102.5 | 42.6 | 65.8 | 0.0 | +5.0 | 9 | 0 | 0 |
| pub_04_frontier_relay | 100.22 | 52.1 | 22.3 | 25.2 | 0.0 | +0.6 | 10 | 0 | 0 |
| **Round (0.70 Avg + 0.30 Min)** | **151.51** | | | | | | | | |

- **Checks (`py run.py --check --all`):** PASS security, draft, timing, determinism.
- **Decisions / trade-offs:** Kept starter `decide()` untouched for now to isolate forecast layer; all code remains in single `SkyFleetController` class in `bot.py`; uses only allowed imports from `skyfleet.helpers` + `math`.
- **Open issues / next steps:** Wire forecasts into execution/safety (`M1`) and assignment/scoring (`M3`); decide whether `decide()` should call forecast per tick or periodic/event-based; confirm desired return shapes if caller integration needs adjustments.

---
