# M1 — Safety-First Control Skeleton (Implementation Note)

Status: implemented in `bot.py` (inside `SkyFleetController`) · Branch: `feat/safety_first_control_skeleton`

Related docs:
- [`PLAN.md`](PLAN.md) — milestones and cadence
- [`../ASSIGNMENT-&-SCORING.md`](../ASSIGNMENT-&-SCORING.md) — M3 assignment/scoring layer consumed here
- [`../FORECASTS.md`](../FORECASTS.md) — forecast layer reused by M1
- [`ADAPTIVE_FLEET_DRAFTING.md`](ADAPTIVE_FLEET_DRAFTING.md) — next M4 design reference (M1 leaves drafting untouched)

> This note is additive only; existing teammate docs/code outside the M1 executor remain unchanged.

---

## 1. What M1 added

All changes are inside `SkyFleetController` in `bot.py`.

> **Merge note (updated dev):** the updated `dev` branch added its own forecast-driven safety controller and tests (`tests/test_forecasts.py`). To keep teammates' work untouched, the active public `decide(state)` is now **their implementation**. The complete M1 executor is preserved alongside it as `_m1_decide(state)` with all `_m1_*` helpers/constants at the bottom of `SkyFleetController`; no teammate methods were modified. `_m1_decide` stays available as the M1 reference/safety path and is tested separately in `local_tests/`.

### M1 executor (`_m1_decide`) pipeline

- **`_m1_decide(state)`** runs the M1 safety-first pipeline:
  1. Call the every-tick M3 planner `_plan_assignments(state)` fresh from live `state` (guarded by `try/except Exception` with safe fallback).
  2. Convert the assigned per-drone task (`pickup_deliver`, `deliver_cargo`, `charge`, `idle`) into a desired one-tick action via a per-drone state-machine helper (`_m1_task_action`).
  3. Apply reactive safety overrides (`_m1_apply_safety`) before emitting anything.
  4. Pass the final action through a strict validity guard (`_m1_guard_action`) so only actions valid for the current state are returned.
  5. Return a plain `list` of action dicts, one per active drone, in deterministic fleet order.
- **Forecast layer and M3 methods were not modified**, only called by the new M1 executor.
- **`select_fleet` remains starter behavior** (adaptive drafting is M4).

### New M1 methods (all private, inside `SkyFleetController`)

| Method | Responsibility |
| :--- | :--- |
| `_m1_task_action` | Convert fresh M3 task plan into desired action for this tick (`MOVE` toward hub/order, `LOAD`, `DELIVER`, `CHARGE`, dock `IDLE`). |
| `_m1_cargo_action` | Deliver already-carried cargo first, in deterministic urgency order. |
| `_m1_apply_safety` | Highest-precedence override: battery/return reserve, NFZ/storm escape/avoidance, avoid outage charging, fallback to safe return/dock. |
| `_m1_choose_move_target` | One-step MOVE selector that rejects active-NFZ crossings, detours around blocking NFZ/storm circles, and enforces return-energy invariant. |
| `_m1_choose_return_action` | Return-to-hub/dock/charge behavior when battery or hazards require it. |
| `_m1_energy_to_hub` / `_m1_min_hub_energy` / `_m1_pick_return_hub` | Conservative return-energy estimate including wind headroom, storm speed/drain multiplier, active NFZ slowdown/extra drain, and safety buffer. |
| `_m1_simulate_action` | One-tick action simulation for battery drain/crash/NFZ/storm checks using current state (with padded hazard margins for observation rounding). |
| `_m1_guard_action` | Strict valid-action filter/cleaner: coordinates finite/in-range, hub dock radius with epsilon, order availability/hub/status, cargo ownership, payload limits, no duplicate claimed LOAD orders, no outage `CHARGE`. |
| `_m1_safe_fallback_action` / `_m1_last_resort_action` | Always-safe fallback behavior if planning/task conversion/validation fails. |

---

## 2. Safety rules implemented

- **Battery / crash prevention (strict engine rule):**
  - Every MOVE/stationary action is simulated one tick forward with current wind/storms/active NFZs; action is rejected if it would crash or leave battery at/below the minimum floor.
  - A conservative **return-energy invariant** is enforced after each action: leftover battery must cover the estimated cost to reach a hub plus reserve margin.
  - Return estimate includes wind headroom (`0.85 × max_speed`), storm speed penalty (`0.55×`) and battery multiplier (`2.4×`), active-NFZ slowdown (`0.5×`) and extra drain risk, plus a safety buffer.
  - If the invariant fails, the drone aborts the mission and returns to the nearest powered hub (or docks `IDLE` if outage/no powered hub reachable).
  - Docked `IDLE` costs 0 drain; hovering is avoided where possible.
- **No-fly zones:**
  - Current-tick active NFZs are checked on every MOVE segment using the exact segment-circle test with a small geometric pad.
  - Candidate moves crossing an active NFZ are rejected; detour waypoints around the blocking circle are generated deterministically.
  - If already inside an active NFZ, the safety layer prioritizes exiting toward a hub/outside.
  - Stationary `IDLE`/`DELIVER` inside an active NFZ while airborne is overridden with an escape move.
- **Storms:**
  - Storm circles use observed radius + pad for movement checks.
  - Normal MOVE selection avoids storm-hit segments when a safe detour is available.
  - Return/dock moves are allowed to enter a storm-covered hub when necessary (survival prioritized over storm avoidance).
- **Hub blackouts / charging:**
  - `CHARGE` is rejected at hubs currently in `OUTAGE`; safety tries an alternate online hub or docks safely.
  - `LOAD`/`DELIVER`/`UNLOAD`/`CHARGE` require being within dock/delivery radius with a safety epsilon.
- **Invalid-action guard:**
  - `DELIVER` requires the order to be `LOADED` and in this drone's cargo within delivery radius.
  - `LOAD` filters to orders visible, `AVAILABLE`, at the requested hub, not already claimed by another drone this tick, and fitting remaining payload.
  - `MOVE` coords must be finite numbers inside `[0, map_size]`.
  - One action max per active drone; plain `list` return guaranteed.
- **Determinism:**
  - Sorted storm/NFZ/hub iteration, deterministic candidate order/ties, no randomness; `decide()` works purely from live `state`.

---

## 3. Local tests

Test folder: `local_tests/` (already in `.gitignore`).

- `local_tests/test_m1_safety.py`
  - Runs all four public scenarios through the real engine with the M1 controller.
  - Checks: plain-list returns, zero engine errors/invalid actions, zero crashes, zero NFZ violations, score > 0, CPU/wall limits, determinism across repeated runs.
- `local_tests/test_m1_units.py`
  - Guard rejects invalid MOVE coords/breakages, invalid CHARGE/DELIVER/LOAD, far-hub actions, overweight LOAD.
  - Active-NFZ MOVE avoidance unit test at tick 75 of `pub_01`.
  - Forced planner exception (`_plan_assignments` raises) still returns a valid safe action list through `decide()`.

Run:

```powershell
py -B local_tests/test_m1_safety.py
py -B local_tests/test_m1_units.py
```

---

## 4. Benchmark results

### Preserved M1 executor (`_m1_decide`)

| Scenario | Score | Deliveries | Crashes | NFZ | Invalid | CPU (ms) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `pub_01_valley_ops` | 223.20 | 21/145 | 0 | 0 | 0 | 1390.6 |
| `pub_02_gale_corridor` | 269.16 | 31/155 | 0 | 0 | 0 | 1812.5 |
| `pub_03_cold_chain_surge` | 271.87 | 28/160 | 0 | 0 | 0 | 1375.0 |
| `pub_04_frontier_relay` | 222.25 | 9/145 | 0 | 0 | 0 | 2218.8 |
| **Round (0.70 Avg + 0.30 Min)** | **239.31** | Avg 246.62 | Min 222.25 | | | |

Starter baseline was `151.51` round (`200.95 / 176.90 / 215.88 / 100.22`) with 8–10 crashes per map. `_m1_decide` reaches **0 crashes / 0 NFZ / 0 invalid** on all public maps.

### Merged active controller (`decide`, updated dev)

`py -B run.py --all --no-snapshots` / `local_tests/test_m1_safety.py` on merged branch:

| Scenario | Score | Deliveries | Crashes | NFZ | Invalid | CPU (ms) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `pub_01_valley_ops` | 549.41 | 81/145 | 0 | 0 | 0 | ~1453 |
| `pub_02_gale_corridor` | 545.41 | 88/155 | 0 | 0 | 0 | ~2234 |
| `pub_03_cold_chain_surge` | 517.46 | 92/160 | 0 | 0 | 0 | ~1516 |
| `pub_04_frontier_relay` | 495.49 | 54/145 | 0 | 0 | 0 | ~3625 |
| **Round** | **517.51** | | | | | |

`py -B run.py --check --all`: **PASS** for AST security, draft validation, timing, and determinism. Teammate forecast tests: `py -B -m unittest tests.test_forecasts -v` → 10/10 PASS.

---

## 5. Integration notes / next steps

- Merge with updated `dev` keeps teammates' `decide()`, safety layer, forecast fixes, M3 planner, and tests unchanged.
- M1 additions live in their own section at the bottom of `SkyFleetController`; `_m1_decide` and `_m1_*` helpers are additive and isolated from teammate code.
- M1 consumes the existing M3 task contract (`mode`, `order_ids`, `steps`, predicted fields) without changing it.
- Forecast/M3 owners can continue changing internals as long as their public method signatures/contracts stay compatible; M1 only calls:
  - `_plan_assignments(state)`
  - forecast helpers already used inside planner (`forecast_storms`, `forecast_hub_power`, `forecast_drone_plan`, etc.)
- Next planned work:
  - **M4 adaptive fleet drafting** (current `select_fleet` untouched).
  - Improve assignment reach/score (e.g., allow M3 planner to include return/charge stops so fewer missions are aborted by the return invariant).
  - Recon scan routing / relays / blackout schedule tuning (M5).
  - Tune safety reserve / energy factors on jittered + synthetic maps (M6) without weakening zero-crash guarantee.
