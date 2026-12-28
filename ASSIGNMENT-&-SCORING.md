# ASSIGNMENT-&-SCORING.md — M3 Plan: Assignment & Scoring Layer

Project: **Decode the Storm** (`engine 2.1.0`) · Controller: single `bot.py`, everything inside `SkyFleetController`
Related: [`docs/PLAN.md`](docs/PLAN.md) · [`FORECASTS.md`](FORECASTS.md) · [`AGENT.md`](AGENT.md)

> **Terminology:** "Scoring" in M3 means the controller's **internal decision utility / priority heuristic** used to rank candidate assignments. It is **not** the official engine score (`skyfleet/scoring.py`). The engine remains the only official scorer; M3's utility is designed so maximizing it indirectly maximizes the engine score.

---

## 1. Objective & scope

**Goal:** Given live `state`, assign visible orders to drones and produce a per-drone **task plan** that maximizes expected official scenario score while respecting hard feasibility/safety constraints.

**In scope (M3):**
- Internal expected-utility model derived from forecast outputs.
- Hard feasibility gates (payload, deadlines, battery reserve, reachability, hazard constraints).
- Candidate mission generation: single order, existing cargo delivery, payload batching from a hub.
- Mission simulation using `forecast_drone_plan` / `forecast_storms` / `forecast_hub_power`.
- Deterministic fleet-wide assignment/matching with top-K pruning.
- **Every-tick full replanning:** all forecasts, candidate evaluations, scoring, and fleet-wide assignment are recomputed every tick from live `state` (no periodic interval, no event-gated stale plan).
- Plan storage for the current tick, plan-validity checks, and deterministic per-tick outputs.
- Interface/data structure for M1 executor to convert the current tick's task plan into per-tick actions.

**Out of scope for M3 (deferred):**
- Per-tick action execution into `decide()` (M1); M3 supplies plans only.
- Full recon scan routing strategy and relay (`UNLOAD`/`LOAD`) handoffs (M5), though task mode/interface reserves room for `scan`/`relay`.
- Detailed fleet drafting changes (M4).

**Constraints:**
- All code in `bot.py`, inside `SkyFleetController`; no new modules/classes outside; only allowed imports.
- Deterministic: fixed iteration order by IDs, deterministic tie-breakers.
- CPU: total `decide` per scenario `≤ 30s`, average `≤ 125ms/tick`, single tick `≤ 2s`; aim for `_plan_assignments` `< 10–20ms` per tick at worst public map size because it runs **every tick**.
- Never mutate `state`; never assign `state` dict objects directly into plans (copy needed fields).
- `decide()` remains starter logic until M1 integration; M3 methods can be tested in isolation.

---

## 2. Official score components to optimize (why the utility looks the way it does)

Official scenario score (from `RULES_AND_SCORING.md`):
- `delivery_value = 450 * delivered_weighted_fresh / total_possible_weighted`
- `ontime_sla = 250 * ontime_weighted / total_possible_weighted`
- `energy_efficiency = 175 * (eff_raw/(eff_raw+32)) * coverage_factor`
- `fleet_safety = 125 * clamp01(1 - 0.20*crashes - 0.05*nfz_viol - 0.004*invalid)` (`0` if no deliveries)
- `early_bonus = 60 * sum(fresh_val * slack_frac) / total_possible_weighted`

Where `total_possible_weighted` is constant for a scenario (includes hidden orders), so within one scenario assignment decisions can compare the **un-normalized numerator**:

```text
order_core_numerator = 450 * reward_credit + 250 * sla_credit + 60 * early_bonus_value
```

Using `forecast_order_value()` outputs:
- `reward_credit`: on-time `fresh_val`; grace `0.5 * fresh_val`; missed `0`.
- `sla_credit`: on-time `fresh_val`; grace/missed `0`.
- `early_bonus_value`: on-time CRITICAL/URGENT `fresh_val * slack_frac`; else `0`.

Normalize by 450 for a convenient utility scale:

```text
order_utility = reward_credit + (250/450) * sla_credit + (60/450) * early_bonus_value
```

This exactly preserves the relative weights of delivery value, SLA, and early bonus in "450-point numerator units".

Additional terms (approximate, tuned):
- **Efficiency/useful work:** `useful_work = Σ (weight + 2.0) * distance(origin_hub, order_xy)` for delivered orders. Add small positive `w_useful * useful_work` or normalize per battery (efficiency depends on ratio `useful_work / total_battery_used` and `coverage_factor`; total battery is shared across fleet so approximate with penalty on battery drain).
- **Battery/energy cost:** subtract `w_battery * predicted_drain` for the mission (encourages efficient routing, less storm/NFZ exposure, fewer useless trips).
- **Time/opportunity cost:** subtract `w_time * predicted_mission_ticks` (or score per tick) so long low-value missions don't starve high-value ones; deadlines/early bonus already add time urgency.
- **Coverage incentive:** coverage factor hits `1.0` at `0.30 * total_orders` delivered; total includes hidden orders. Add a small per-delivery count bonus or coverage-urgency multiplier when delivered count is below the estimated coverage target (`0.30 * (visible_orders_so_far + known_hidden_count)` approximation; tune). This encourages spreading deliveries to hit coverage rather than only stacking 1–2 giant orders.
- **Risk penalty:** soft penalty for tight battery reserve (`predicted_min_reserve` near minimum), storm exposure, grace-window delivery, predicted arrival near deadline/expiry. Hard gates reject unsafe plans entirely.
- **Freshness:** already inside `reward_credit` via `forecast_order_value`; also penalize long `load_tick -> deliver_tick` for perishables during batching decisions.

Suggested initial weights (tune in M6):
```text
core_weight        = 1.0
useful_work_weight = tiny (e.g., normalize by 1000 or use battery-cost proxy first)
battery_weight     = moderate (prevent wasteful missions)
time_weight        = small
coverage_bonus     = small per delivered order while under coverage target
risk_penalty       = moderate
```

All weights live as class attributes/constants inside `SkyFleetController` for easy tuning.

---

## 3. Data model & interfaces

### 3.1 Per-drone task plan (output of M3, consumed by M1)

Use plain dicts (allowed, copyable, deterministic):

```python
{
    "drone_id": "D01_S",
    "mode": "pickup_deliver",          # idle | deliver_cargo | pickup_deliver | charge | scan | relay
    "order_ids": ["O004", "O007"],
    "steps": [
        {"action": "goto_hub", "hub_id": "H1", "x": 180.0, "y": 500.0, "radius": 25.0},
        {"action": "load", "hub_id": "H1", "order_ids": ["O004", "O007"]},
        {"action": "goto_order", "order_id": "O004", "x": 610.0, "y": 420.0, "radius": 20.0},
        {"action": "deliver", "order_id": "O004"},
        {"action": "goto_order", "order_id": "O007", "x": 500.0, "y": 300.0, "radius": 20.0},
        {"action": "deliver", "order_id": "O007"},
    ],
    "expected_utility": 123.0,
    "predicted_deliver_ticks": {"O004": 22, "O007": 31},
    "predicted_load_ticks": {"O004": 8, "O007": 8},
    "predicted_battery_drain": 35.2,
    "predicted_min_reserve": 6.4,
    "predicted_finish_tick": 31,
    "created_tick": 5,
    "plan_version": 3,
    "risk_flags": [],
}
```

For a drone already carrying cargo:
- `mode = "deliver_cargo"`; steps start with `goto_order`/`deliver` for its carried orders (sorted by urgency/freshness/priority), then optionally continue with a pickup plan if spare payload and feasible.

Batch semantics:
- `LOAD` accepts multiple `order_ids` at same hub if total weight fits `max_payload`.
- Steps may include a `charge` step inserted before/after if battery requires; M1 executes accordingly.

### 3.2 Assignment result container

```python
{
    "tick": 15,
    "plan_version": 4,
    "tasks": {drone_id: task_plan},        # every active drone has a task (at least idle/dock/charge)
    "unassigned_orders": ["O019", ...],   # feasible orders not assigned this cycle
    "assigned_orders": {"O004": "D01_S", ...},
    "candidate_stats": {"generated": 120, "feasible": 74, "evaluated": 40},
}
```

Stored in controller instance as `self._assignment` (dict/obj) with `self._assignment_version` and `self._assignment_tick`; it is overwritten with a fresh plan every tick from live `state`.
M3 methods must not make `decide()` use this yet; M1 integration later will read `self._assignment` each tick.

### 3.3 Proposed M3 methods (all inside `SkyFleetController`)

| Method | Responsibility |
|---|---|
| `_task_utility(self, task_eval, order_evals, state)` | Compute `order_utility` + efficiency/coverage/risk terms and subtract battery/time cost |
| `_order_would_be_visible(order, state)` / filters | Filter visible `AVAILABLE` orders and orders already `LOADED` in this drone's cargo |
| `_make_mission_actions(drone, hub_or_pos, order_ids, ...)` | Build candidate action sequence (steer to hub/targets, load, deliver) for `forecast_drone_plan` |
| `_evaluate_order_task(drone, order, state, env)` | Evaluate single-order pickup+deliver mission; returns feasibility, predicted ticks, battery, utility |
| `_evaluate_batch_task(drone, orders, state, env)` | Evaluate batch from same hub (greedy/optimal small ordering of deliveries) |
| `_evaluate_cargo_task(drone, state, env)` | Evaluate delivering current carried cargo |
| `_generate_candidates(drone, state, env)` | Top-K candidate orders/batches per drone with deterministic tie-breaks |
| `_match_assignments(state, env, candidates)` | Global matching: lock cargo, assign best utility per drone/order without conflicts |
| `_plan_assignments(state)` | Orchestrator called **every tick**: refresh env forecasts once, generate candidates, evaluate/score, match, store/return fresh assignment dict |
| `_validate_assignment_plan(plan, state)` | Sanity checks: no duplicate orders, weight limits, valid IDs, steps non-empty for non-idle |

`env` bundle created once per `_plan_assignments` call:
```python
{
  "tick": t,
  "storms_forecast": forecast_storms(state, H),
  "hub_power_forecast": forecast_hub_power(state, H),
  "hubs": state["hubs"],
  "orders_by_id": {...},
  "order_weights": {...},
  "visible_available": [...],
  "drone_by_id": {...},
  "reserve_margin": ...,
}
```
Reuse `env` across all candidate evaluations to keep CPU down.

---

## 4. Hard feasibility gates (reject candidate if any fails)

1. **Order visibility / status:** order must be visible in `state["orders"]` and `AVAILABLE` for new pickup (or already in this drone's `cargo` for delivery). Never assign `LOADED` orders to another drone.
2. **Payload:** `current_payload_weight + sum(order weights) <= drone["max_payload"] + 1e-6`; each individual order weight must fit drone class.
3. **Drone state:** skip `crashed` drones; do not assign missions to drones that cannot act.
4. **Time feasibility:** predicted `deliver_tick <= expire_tick` (grace allowed if utility positive; on-time preferred) and `deliver_tick <= max_ticks - 1`. For perishable orders, predicted freshness should be checked; reject/freshness-penalize if too low (min 0.35 floor still yields some value but compare via utility).
5. **Battery reserve:** mission simulated with `forecast_drone_plan` must never crash and predicted `min_battery_after >= reserve_margin` where `reserve_margin = max(1.5, 0.04 * max_battery)` initially (tune). Account for observation rounding (`~1e-3`) and strict crash rule (`battery + 1e-6 < drain`).
6. **Reachability / charging:** if mission requires charge, simulate charge stop at a hub whose predicted status at needed ticks is not `OUTAGE`; verify predicted pad availability via `forecast_charge_schedule` if multiple own drones compete. If no feasible reachable powered hub and mission leaves battery below reserve, reject.
7. **Hazard constraints:**
   - Reject missions whose predicted plan has `nfz_violations > 0` or would end/stay inside active NFZ; no crossing active NFZ.
   - Storm exposure allowed only if battery/route simulation remains safe; risk penalty added to utility; if mission predicted crash/invalid reject.
8. **Invalid actions:** candidate plan should produce `invalid_actions == 0` in `forecast_drone_plan`; if generated candidate has invalid due to malformed step, drop/fix before matching.
9. **No duplicate assignment:** each `AVAILABLE` order assigned at most once across all drones.
10. **Deadline/grace classification:** keep `reward_credit/sla_credit/early_bonus_value` from `forecast_order_value`; grace deliveries allowed only if `reward_credit > 0` and score remains positive after costs.

---

## 5. Mission evaluation pipeline

### 5.1 Candidate mission action construction

Need helper `_steer_action_to_point` to build actions for `forecast_drone_plan` that navigate a drone to within a target radius despite wind drift:
- At current predicted position, compute vector to target; emit `MOVE` toward target (clamped `[0, map_size]`).
- If wind drift causes curvature/overshoot, aim at a lead/compensated point or aim at target until `distance <= radius`; because `forecast_drone_plan` simulates exact drift, stop when inside dock `25.0` / delivery `20.0`.
- Safety/timeout cap: reject candidate if not reached within `max_ticks - tick` or within a sensible max tick budget (e.g., `expire_tick - tick` and horizon estimate).
- For delivery target, `DELIVER` requires drone within `20.0` at start of tick. Plan must emit `DELIVER` on the tick position is already within radius (not same tick as arrival predict? In simulation, move action updates position during tick; next tick decision sees new pos; so `DELIVER` is on a subsequent tick). `forecast_drone_plan` reflects this; include this +1 tick.
- For hub: `LOAD` requires within `25.0` at start of tick; after MOVE arrives inside, next action `LOAD` on following tick. If drone already at hub at tick 0, can `LOAD` immediately or after delay; actions list starts at current tick.
- Note multi-order batch: `LOAD` all compatible orders in same tick (`order_ids` list); then deliver one per tick when within radius of each target; route order chosen greedily by `(predicted deadline urgency, distance)` — for batch size ≤3 could try permutations or nearest-neighbor + deadline ordering; keep max 2–3 orders/batch.

### 5.2 Evaluating a candidate via forecast functions

For a candidate action sequence:
1. `plan = forecast_drone_plan(drone, actions, state, horizon_steps, storms_forecast=env["storms_forecast"])`
2. Verify `plan["invalid_actions"] == 0`, `plan["nfz_violations"] == 0`, `not plan["crashed"]`; battery final/reserve check.
3. For each order in candidate:
   - Determine `deliver_tick` from `plan["delivered_ticks"][oid]`; skip if missing.
   - Determine `load_tick`: if order currently unloaded, use `plan["load_ticks"].get(oid)` or order's existing `first_loaded_tick`; for cargo task use order existing `first_loaded_tick`.
   - `val = forecast_order_value(order, {"deliver_tick": dt, "load_tick": lt}, state)`.
   - Sum `order_core_utility` from `val["reward_credit"]`, `val["sla_credit"]`, `val["early_bonus_value"]`.
4. Efficiency/useful work:
   - `useful = Σ (weight + 2.0) * distance(origin_hub_xy, order_xy)` using `origin_hub_id` and hub positions.
   - Battery cost: `predicted_drain = start_battery - final_battery` (plus charge gains if after charge; treat net drain) or track step drains; `forecast_drone_plan` final battery gives net battery change; if charging included, battery gain not cost; actual `total_battery_used` counts drains not gains, but approximate with total drains; can extend plan return with total drain later if needed (note: ask/implement when needed).
   - `task_utility = core_utility - w_bat*net_battery_used` (+ small efficiency/useful term) `- w_time*mission_ticks` + coverage bonus `* num_orders` if under coverage target - hazard/risk penalty.
5. Store evaluation details for debugging:
```python
{
  "utility": ...,
  "order_values": {oid: val},
  "deliver_ticks": {...},
  "load_ticks": {...},
  "battery_used": ...,
  "min_battery": ...,
  "finish_tick": ...,
  "feasible": True/False,
  "reject_reasons": [...],
  "actions": [...]   # may omit from stored task but keep for simulation/debug
}
```

### 5.3 Existing cargo handling

- Every active drone with `cargo` must get a plan to deliver its carried orders (cannot dump cargo unless explicitly relay/UNLOAD later M5).
- Evaluate cargo delivery task first; if cargo can be delivered feasibly, lock as starting task. If not feasible (e.g., order expiring, battery impossible to reach target with reserve), still find best rescue: reach nearest hub/land safely / relay later; in M3 default assign `charge`/`return_to_hub`/`idle` mode with safety rationale.
- If spare payload capacity after cargo, M3 may optionally combine with a pickup? Usually not worth complexity; keep cargo delivery-only step chain then next cycle re-plan after delivery. (Simplification for v1.)

---

## 6. Candidate generation & pruning

To bound CPU (`drones ≤ 14`, `orders ≤ 205`):
- Filter candidate orders per drone:
  - `weight <= max_payload` (and payload room).
  - Not already assigned/claimed this cycle.
  - `expire_tick >= tick + min_travel_ticks` quick estimate before full sim.
  - For already loaded orders, only own drone's cargo.
- Score pre-filter quickly with heuristics:
  - priority rank/reward/deadline urgency / `distance(drone, pickup hub) + distance(hub, order)`; keep top `K_single` (initial 8–12) per drone.
- Batching candidates (if budget allows):
  - Group available orders by `hub_id`; for each hub sort by urgency/route proximity; generate batches of 2 (and optionally 3) that fit `max_payload`, only from top orders near that hub; evaluate a small deterministic set (nearest-neighbor route + urgency-sorted route; choose better). Cap batches per drone `K_batch` (e.g., 4–6).
  - Batch only from one hub per task (loading at multiple hubs in one task is a later extension).
- Evaluate with full `forecast_drone_plan` only for top `K_eval` candidates per drone (e.g., 12–16 total evaluations/drone); discard quick rejects.
- CPU budget check in tests; if slow, reduce K or cache repeated storm/env snapshots (already reused via `env`).

---

## 7. Fleet-wide matching algorithm

Deterministic and simple enough for CPU:

1. **Start with locked cargo tasks:**
   - For each drone sorted by ID with non-empty feasible cargo plan, assign that task; mark its orders assigned.
2. **Available order pool:** all visible `AVAILABLE` orders not already carried/assigned; build feasible candidate task list per free drone from §6.
3. **Greedy with regret / best-marginal gain:**
   - Each candidate task has utility and a set of order IDs it consumes (for batch >1).
   - Iterate:
     - Maintain each free drone's best feasible candidate among orders not yet assigned.
     - Choose the `(drone, candidate)` with highest utility; deterministic tie-break `(-utility, drone_id, order_ids)`.
     - Assign it; mark orders used; remove those orders from all candidate lists.
   - Optionally include **regret-based priority**: assign drone/candidate with highest `(best_utility - second_best_utility)` first to avoid losing scarce options; simpler greedy by highest utility works as v1; evaluate both offline.
   - Stops when no candidates left; remaining drones get `mode="idle"` or `"charge"` if below comfortable battery (M3 can output a charge task placeholder; M1 handles).
4. **Optional limited local improvement (v1 maybe skip):**
   - Try single reassignment/swap between two drones if utility improves; max 1–2 passes; deterministic; only if fast enough. Mark as post-v1 experiment.
5. **Unassigned orders:** keep in result for the next tick's fresh replan (and because orders remain available in state); if not assignable due to battery/hub, do not force invalid plans.
6. **Idle/charge fallback tasks:**
   - If drone battery below comfortable threshold (e.g., `< 0.35 * max_battery` or not enough for any candidate), assign `charge` task to nearest dockable hub with predicted powered status and expected pad availability; if hub in outage, choose next online hub; otherwise `idle` (dock at current/nearest hub to avoid hover drain).
   - Note: actual charge execution / pad scheduling handled M1; M3 can store charge target.

---

## 8. Per-tick plan lifecycle (all updates every tick)

Aligned with `docs/PLAN.md` §4: **all updates happen every tick**. There is no periodic replan interval and no deferred/event-gated staleness.

- **Every tick in `decide(state)` (once M1 is integrated):**
  1. Ingest the live `state` and build the per-tick planning environment (`_build_plan_env(state)`): refresh `forecast_storms`, `forecast_hub_power`, hazard timelines, charge schedule info, visible orders/drones/cargo, reserve margin.
  2. Run `_plan_assignments(state)` from scratch: generate/evaluate/score candidates, match fleet-wide, produce fresh `self._assignment` for this tick, validate it.
  3. M1 executor converts the fresh per-drone task plan into this tick's valid actions, applies reactive safety overrides, and emits actions.
  4. Next tick discards the previous plan and recomputes everything from the new live `state` and refreshed forecasts.
- **Changes consumed immediately on every tick (no special event-gating needed):**
  - New orders spawn, order expiry/deadline state changes, order hub/status changes.
  - Drone position/battery/cargo/payload/status updates (delivery/load/unload/charge completion, crashes/idle).
  - Wind forecast updates; storm motion; `CALM→WARNING→SURGE` phase transitions and radius changes.
  - NFZ `WARNING`/`ACTIVE`/`END` transitions; hub blackout `WARNING`/`OUTAGE`/restore; hub pad occupancy.
  - Recon zone availability/reveal (M5).
- **Per-tick cache & determinism:**
  - Compute env forecasts and static lookups once at the start of the tick's `_plan_assignments`, reuse across all candidate evaluations in that tick.
  - Increment `self._assignment_version` each tick; include `tick`/version in tasks.
  - Do not use unordered `set` iteration for assignment decisions; convert to sorted lists when iterating.
  - Test determinism via `py run.py --check --all` once integrated; before integration verify repeated `_plan_assignments(state)` on the same state returns identical plan structure (compare JSON-serializable output), and check consecutive ticks produce deterministic outputs.
- **Performance guardrail for every-tick replanning:**
  - Bound per-tick candidate count with top-K pruning (`K_single`, `K_batch`), early quick rejects, and small batch cap.
  - Reuse per-tick `env` (storm snapshots, hub power timeline, hub geometry) across all drones/orders/candidates.
  - Profile worst-case dense ticks; target average `≤ 10–20 ms/tick` (well under `125 ms/tick` average and `2 s` single-tick caps). If needed, reduce top-K first before considering any optimization that skips ticks (all updates must remain every tick).

---

## 9. Risks & edge cases

| Case | Handling |
|---|---|
| No visible orders at tick 0 | Assign idle/dock/charge tasks; every-tick replan automatically picks up new spawns on subsequent ticks. |
| Order expires/changes before task completes | Live state is consumed every tick; evaluator uses current status/expiry; no stale plan survives across ticks. If cargo already loaded and expired, engine removes it from cargo. |
| Huge order > any drone payload | Skip in candidate generation (no assignment); stays unassigned. |
| Tight battery / no online hub | Reject missions leaving reserve; fallback dock/land or low-energy idle; never emit crash plan. |
| Blackout at charging hub | `forecast_hub_power` prevents choosing outage hub; next tick's fresh plan automatically routes to an alternate online hub if an outage begins. |
| Pad contention | Use `forecast_charge_schedule` when multiple own drones plan charge; stagger/choose different hub; M1 enforces actual grants. |
| Storm/NZF on path | Forecast check via `forecast_drone_plan`/`_simulate_move`; reject NFZ violations; battery multiplier included; penalty for storm exposure. |
| Perishable batch | Freshness decay from `first_loaded_tick`; avoid long batch detours before delivering perishables; prefer perishable first in batch order; freshness included in `forecast_order_value`. |
| Hidden orders | Not visible until scan (M5); assignment only sees revealed orders; next tick's fresh plan automatically includes newly revealed orders. |
| Cargo already loaded with multiple orders | Deliver carried cargo first in urgency/freshness route order; no duplicate reassignment. |
| Relay / UNLOAD | Not in M3 v1; interface/tasks reserve `relay` mode for M5. |
| End-of-scenario (few ticks left) | Reject tasks whose predicted finish/deliver exceeds `max_ticks - 1`; only assign feasible quick deliveries; otherwise idle/dock. |
| Ties / duplicate IDs | Deterministic sort keys `(-utility, drone_id, sorted(order_ids))`; no set-order dependence. |
| CPU blowup from every-tick replanning | Top-K pruning, caps on batch eval, reuse per-tick env, benchmark `_plan_assignments` each tick at dense states; reduce K/batch caps if needed. |

---

## 10. Implementation slices (recommended order)

- **M3.1 — Utility & data model (pure, no behavior change):**
  - Add class constants/weights inside `SkyFleetController`.
  - Implement `_order_core_utility(val)` and `_task_utility(...)` helpers with unit-test arithmetic.
  - Define task/assignment dict builders (`_make_task_dict`), and `_validate_assignment_plan`.
- **M3.2 — Mission action sequence builder + evaluation:**
  - Implement steering helper `_build_steps_to_hub` / `_build_steps_to_order` returning action lists for `forecast_drone_plan`.
  - Implement `_evaluate_order_task` for one order from current drone state: go to hub, load, go to target, deliver; predict `load_tick`, `deliver_tick`, battery, reserve, invalid/NFZ; call `forecast_order_value`; return eval/feasible/reject reasons.
  - Implement `_evaluate_cargo_task` for existing cargo.
  - Add `_evaluate_batch_task` (2–3 orders same hub) after singles work.
- **M3.3 — Candidate generation & pruning:**
  - `_generate_candidates(drone, state, env)` with quick prefilters + top-K; deterministic ordering.
  - Env bundle assembly inside `_build_plan_env(state)` calling forecast methods once.
- **M3.4 — Global matcher & per-tick orchestrator:**
  - `_match_assignments` (cargo lock + greedy with regret option + fallback idle/charge tasks).
  - `_plan_assignments(state)` runs every tick, stores fresh `self._assignment` for that tick, validates and returns it.
  - Keep `decide()` untouched for now so `--check --all` baseline remains valid.
- **M3.5 — Offline validation (no decide integration):**
  - Use inline scripts (or temporary local test harness outside repo; no extra committed modules) to:
    - Run `_plan_assignments` at multiple/consecutive ticks on public scenarios and check per-tick runtime/determinism.
    - Validate no duplicate orders, weight limits, all delivered ticks ≤ expiry, no NFZ violations/crashes predicted.
    - Compare predicted utility vs starter greedy choices (measure predicted rewards).
  - Optionally simulate plan action sequences through actual engine (`engine.step(actions)`) to verify predicted ticks/battery match (planning accuracy).
- **M3.6 — Handoff to M1:**
  - Document task dict contract and step types for M1 executor.
  - After M1 exists, call `_plan_assignments(state)` every tick, execute the fresh task plan, benchmark public scores, and tune weights/horizon/K values with `--all` and `--check --all`.

---

## 11. Tests & acceptance criteria for M3

**Unit / offline (before decide integration):**
- Determinism: calling `_plan_assignments` twice on same state yields identical tasks (compare structure/values; tie-breaks by IDs); consecutive ticks are deterministic across repeated runs.
- Invariants:
  - Every `AVAILABLE` order assigned to at most one drone.
  - `sum(weights)` per task ≤ `max_payload + 1e-6`.
  - Assigned order IDs exist in state and status matches expected.
  - Existing cargo orders are never assigned to other drones.
  - Rejected tasks never contain predictions with `crashed=True`, `invalid_actions>0`, `nfz_violations>0`, `deliver_tick > expire_tick`, `deliver_tick > max_ticks-1`.
  - `predicted_min_reserve >= reserve_margin`.
- Utility sanity:
  - Higher priority/deadline urgency/freshness yields higher utility ceteris paribus.
  - Grace delivery gets no early bonus and lower utility than same on-time delivery.
  - Covered count bonus applies only under coverage target.
- Runtime: because `_plan_assignments` runs **every tick**, per-tick average target `< ~20ms` and worst single call `< ~200ms` (hard limits: average `≤ 125ms/tick`, total `≤ 30s`, single tick `≤ 2s`); verify at dense public ticks (many orders) and over full 240-tick runs.
- Forecast consistency: for a sample task, generated action list fed into `forecast_drone_plan` matches engine simulation within rounding tolerance; actual predicted deliver ticks match when run through engine.

**After M1 integration:**
- `py run.py --check --all`: PASS (security, draft, timing, determinism).
- `py run.py --all`: zero crashes, zero NFZ violations, zero invalid actions; delivery count/coverage and round score improve vs baseline.
- Edge scenarios synthetic states: empty orders, all heavy orders, tight battery, all hubs outage, many simultaneous high-priority spawns → planner returns safe tasks or idle, no invalid plans.

---

## 12. Experiments / tuning hooks (after integration)

Record every experiment result in the planning/progress docs:
1. Greedy-by-utility vs regret-based matching vs 1-pass swap; compare Avg/Min.
2. Batch size 1 vs 2 vs 3; effect on delivery_value, SLA, efficiency.
3. Battery weight (`w_bat`) low/medium/high vs energy efficiency and crashes.
4. Time weight and coverage bonus; effect on total deliveries and coverage factor.
5. Every-tick replanning performance: top-K sizes, batch caps, per-tick caching; effect on score and CPU.
6. Cargo-first vs cargo combined with pickups (if implemented later).
7. Top-K cap values (`K_single`, `K_batch`) vs runtime and score.
8. Risk penalties (tight reserve, storm exposure) vs accepted tasks.

---

## 13. Open questions / decisions to confirm

1. **Scope of M3 idle tasks:** Should M3 also emit `charge` tasks for low-battery drones, or leave charging decisions entirely to M1 safety? Proposed: M3 emits `charge` fallback tasks only when no order task is assigned and battery is below threshold; M1 remains final authority for per-tick safety.
2. **Batching complexity:** Proposed batch cap of 2–3 orders from the same hub (v1: max 2, extend to 3 if CPU/score justify). Confirm cap.
3. **Recon/relay in M3 v1:** Proposed to exclude scan/relay tasks from M3 assignment (defer to M5), keeping task modes reserved for later. Confirm.
4. **Integration timing:** Proposed to keep `decide()` unchanged until M1 executor exists and then wire both together. Confirm you want M3 methods added now as unused testable layer.
