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
