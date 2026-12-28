# PLAN — Decode the Storm Controller

Owner: our team · Engine: `Decode the Storm 2.1.0` · Deliverable: single Python controller file (`bot.py`, later copied to `<team_code>.py`)

Related docs:
- [`../AGENT.md`](../AGENT.md) — repo rules, contract, commands
- [`../README.md`](../README.md) — participant guide & scoring overview
- [`API_REFERENCE.md`](API_REFERENCE.md) — exact schemas/actions/sandbox
- [`RULES_AND_SCORING.md`](RULES_AND_SCORING.md) — physics & scoring rules
- [`../FORECASTS.md`](../FORECASTS.md) — detailed forecast/prediction layer spec
- [`../ASSIGNMENT-&-SCORING.md`](../ASSIGNMENT-&-SCORING.md) — detailed M3 assignment & scoring plan

---

## 1. Goal & success criteria

Build a **map-agnostic, deterministic, online controller** that generalizes across the 4 public and 7 hidden private scenarios (`145–205` orders, budgets `~1000–1100`, varied hazards).

Primary objective: maximize scenario score `delivery_value + ontime_sla + energy_efficiency + fleet_safety + early_bonus` and round score `0.70·Avg + 0.30·Min` (Min matters heavily).

Definition of done for the controller:
- `py run.py --all` produces strong positive scores with no catastrophic scenario (favor Min).
- `py run.py --check --all` passes: AST security, valid fleet draft, CPU limits (`init+select_fleet ≤ 5s`, total `decide ≤ 30s`, tick `≤ 2s`), determinism.
- Zero crashes, zero NFZ violations, zero invalid actions on all public scenarios.
- Generalizes: logic driven by `config`/`state`; no hardcoded hub IDs, coordinates, order IDs, or public-map assumptions.
- Single file, only allowed imports/builtins, plain `list` return from `decide()`.

---

## 2. Baseline & scoring levers

Starter `bot.py` behavior: balanced greedy fleet (`RUNNER, SCOUT, HEAVY`) and one-order-at-a-time greedy loop (`deliver cargo[0]`, charge below 40, load highest priority at current hub, else fly to a hub with an available order).

Scoring levers ranked by impact (max points):
1. **Delivered weighted reward — 450** and **on-time SLA — 250** (700 total): bid/assign the right orders to the right drones, respect deadlines, protect freshness of perishables. Coverage factor requires delivering at least `30%` of total orders for full efficiency score.
2. **Energy efficiency — 175**: `useful_work / total_battery_used` with half-saturation at 32.0; multiplied by coverage factor. Avoid pointless travel, hovering, storm/NZF drains, oversized drones for tiny loads, and unnecessary charging trips; batch payloads when possible.
3. **Fleet safety — 125**: `-20%` per crash, `-5%` per NFZ violation, `-0.4%` per invalid action. Strict zero-tolerance safety layer; prevent crashes/NZF/invalid actions by construction.
4. **Early bonus — up to +60**: on-time `CRITICAL`/`URGENT` deliveries weighted by `slack_frac = (deadline − delivered)/(deadline − spawn)`. Dispatch urgent/critical promptly; deliver fast.
5. **Recon/hidden orders**: hidden orders count in the denominator even if unscanned. Scanning reveals high-value supply; timing trade-off: deadlines start at scan tick.
6. **Relays/UNLOAD**: useful to transfer cargo when a drone needs to bail/charge, or to hand off to a faster drone; remember `first_loaded_tick` immutable (freshness keeps decaying) and same-tick order (`D01 UNLOAD` before `D02 LOAD`).
7. **Blackouts/pad contention**: charge proactively before outages, avoid `NO_POWER`/`WAITING_PAD` wasted ticks, prefer hubs with free pads.

---

## 3. Controller architecture (all inside `bot.py`)

```
SkyFleetController
├── select_fleet(config)        # stateless, adaptive fleet draft (pure function of config)
├── __init__(config)            # precompute static geometry/IDs, caches, RNG seed (fixed)
└── decide(state)
    ├── 1. Observation ingest + state tracking (every tick)
    │      detect transitions: warnings/outages/surge phases/new orders/expiries/own cargo
    ├── 2. Forecast refresh (every tick)
    │      wind_at, storm forecast, surge radius, hub power timeline, hazard timeline
    ├── 3. Decision layers (every tick)
    │      a. Global mission assignment / task allocation (full re-scoring/re-assignment every tick)
    │      b. Per-drone task execution state machine (every tick)
    │      c. Reactive safety overrides (every tick): battery/crash, storm/NFZ, invalid-action guard
    └── 4. Emit valid actions list (exactly one per active drone; deterministic order)
```

### 3.1 Fleet drafting (`select_fleet`)
Pure/stateless; must return `list` or `None`; total cost ≤ `fleet_budget`, size ≤ `max_fleet_size`, valid hubs/classes.

Adaptive rules (no hardcoded map):
- Read `fleet_budget`, `max_fleet_size`, `hubs`, `drone_specs`, `initial_recon_zones`, `initial_storms`, `initial_hub_blackouts`.
- Choose class mix by budget efficiency and capability needs:
  - `HEAVY` (150, 16 kg, 22 speed, 155 battery) for bulk/heavy payload and long endurance.
  - `RUNNER` (110, 7.5 kg, 32 speed, 115 battery) as efficient all-rounder.
  - `SCOUT` (80, 4 kg, 42 speed, 85 battery) for speed/early delivery and recon sensing (`sensor_radius 160`).
- Baseline heuristic: fill as many drones as budget allows with a sensible mix (e.g., prioritize ~1–2 SCOUTs if recon zones / speed needs, 1–2 HEAVY if budget permits for heavy orders, remainder RUNNER/smaller fill with cheapest that fits remainder). Greedy knapsack-style under budget, deterministic tie-break.
- Distribute home hubs across map/hub capacity (round-robin by hub, balancing geometry/charge pads; give more drones to hubs near map center if hubs vary, but avoid hardcoding).
- Always guarantee at least 1 valid drone (fallback to cheapest `SCOUT` at first hub if budget tiny); draft only combos whose sum ≤ budget.

### 3.2 Order/task assignment
Represent each drone with a committed plan/state: `IDLE` → `GO_PICKUP/HUB` → `LOAD` → `GO_DELIVER` (one or multiple orders) → `DELIVER` → recharge/top-up/next task; plus special roles: `SCAN_RECON`, `CHARGE`, `RELAY`, `EVADE`.

Candidate scoring for assigning an order to a drone (forecast-driven, §FORECASTS):
- Reward forecast: expected fresh reward credit × on-time probability (deadline feasibility from predicted deliver tick); add expected early-bonus contribution for URGENT/CRITICAL.
- Freshness penalty: for perishables, shorter `first_loaded_tick → delivered_tick` is strictly better; prioritize short decay rates and load timing.
- Cost: predicted travel distance/ticks, battery drain, storm/NFZ hazard exposure, opportunity cost of occupying drone time.
- Payload batching: allow multiple orders from same hub if their destinations are compatible and total weight ≤ `max_payload` (heavier payload increases drain `0.12/kg`; profit trade-off).
- Feasibility hard gate: battery reserve, can reach pickup hub, can deliver before expiry, return/charge viability, weight ≤ `max_payload`, hazard safety.
- Urgency/deadline ordering: prioritize CRITICAL/URGENT near deadline and grace-window salvage (`50%`) only when no on-time higher-value option.
- Matching approach: greedy by best marginal score per drone/order plus local improvement/regret; bounded top-K candidates per drone for CPU. **Every tick:** recompute forecasts, candidate mission evaluations, order scoring, and fleet-wide assignment from live `state` (no periodic/event-gated stale plans); all tasks/actions for that tick derive from the fresh assignment.

### 3.3 Per-drone execution state machine (every tick)
- If cargo has deliverable orders and within `DELIVERY_RADIUS=20` → `DELIVER` (one order per tick, prioritize urgent/expiring/critical; ensure valid).
- If airborne with cargo → `MOVE` toward next delivery target (clamped coords), using forecast-aware step; or divert to safe hub if battery margin violated.
- If at pickup hub with planned `AVAILABLE` orders and capacity → `LOAD` (only orders at that hub, available, within payload; avoid claiming already assigned/loaded).
- At hub and needs charge → `CHARGE` while within dock radius; if hub is/will be `OUTAGE` or pad contention forecast says wait → dock `IDLE` or move to alternate powered hub; pre-charge before known blackout.
- Idle/no viable order → either `SCAN_RECON` route (pass within `sensor_radius` of zone center while active), position at high-value hub, or dock `IDLE` (0 drain) rather than hover.
- Stationary actions drain 0 at hub; prefer docking over hovering.

### 3.4 Reactive safety layer (every tick, highest precedence)
- **Battery:** compute exact predicted drain for chosen action using current state; if `battery_after < reserve` (`max(2.0, 5% max_battery)` in flight, `10%` when launching from a hub), divert to nearest reachable powered hub with charging capacity; if no powered hub reachable, conserve (dock if able) and avoid crash. Account for wind/NFZ/storm multipliers and payload; remember strict `battery + 1e-6 < drain` crash and airborne `battery <= 0` crash.
- **Storm/NFZ:** check planned segment against predicted storm circles at this tick and radius for this tick using exact `segment_intersects_circle`; avoid NFZ active zones (slow + drain + violation); never emit an action that crosses an active NFZ if a safe alternative exists. If inside storm/NFZ, exit via shortest safe direction; if waiting, avoid being inside at surge expansion.
- **Invalid-action guard:** only emit actions known valid for current state (drone not crashed, within radii, cargo contains order for DELIVER/UNLOAD, order AVAILABLE at hub for LOAD, total payload ≤ max, coords finite in `[0,1000]`, hub exists, no duplicate actions, return `list` not tuple). Actions execute in fleet list order: arrange `UNLOAD` before downstream `LOAD` same tick if relay.
- **Determinism:** fixed iteration order over drones/orders/storms (IDs), tie-breakers IDs, no unseeded RNG.

### 3.5 Forecast integration (see `FORECASTS.md` for formulas)
- `wind_at(state, t')`.
- `forecast_storms(state, horizon)` — positions, wall bounces, velocity flips, surge expected/conservative radius, phase tracking.
- `simulate_move` / `forecast_drone_plan` — exact wind drift, speed multipliers, segment storm/NFZ battery effects, charging.
- `forecast_hub_power` — per-hub ONLINE/OUTAGE timeline from warnings.
- `forecast_charge_schedule` — pad contention/wait estimates.
- `forecast_order_value` — deadline/freshness/SLA/early-bonus forecast.
- `forecast_scan_opportunities` — earliest per-zone scan tick/path using `sensor_radius`.

---

## 4. Tick update architecture & cadence

**Principle:** **everything updates every tick.** Every `decide(state)` call performs the full observation ingest, forecast refresh, scoring, fleet-wide assignment/re-optimization, execution, and safety validation from the current live `state`.

| Cadence | Work |
|---|---|
| **Every tick — observation & state** | Ingest `state`; detect/use all current changes immediately: new orders spawned, order expiry/missed deadlines, warnings (`WARNING`/`ACTIVE`/`OUTAGE`), `CALM→WARNING→SURGE`, recon zone active/expired/scanned, wind changes, drone delivered/loaded/charged/depleted/crashed, cargo/payload/battery/pad state changes. |
| **Every tick — forecasts** | Refresh all forecasts from live state: `wind_at`, storm positions + surge radii/phases, hub power timeline, hazard timelines, charge/pad schedule, recon scan opportunities, drone plan battery/trajectory models. Forecasts are computed once per tick and reused by assignment/safety. |
| **Every tick — assignment & scoring** | Re-evaluate candidate missions, forecast order values (deadline/freshness/SLA/early bonus), payload batching, and fleet-wide matching from scratch using current forecasts/orders/drones. Produce a fresh per-drone task plan for this tick; no stale plan carried across ticks. |
| **Every tick — execution & safety** | Convert fresh per-drone task plan into one valid action per active drone; apply reactive safety overrides (battery reserve/crash guard, storm/NFZ segment checks, invalid-action guard); deterministic ordering; return plain `list`. |
| **Tick 0 / `__init__`** | Draft fleet, precompute static hub distances/maps, parse all recon zones/initial hazards/warnings. |

Rationale: `decide()` must emit per-tick actions (no persistent waypoints; omitted drones idle/hover), speeds/windows are smaller than 10 ticks, strict per-tick crash rules, storm drift and warnings change within ≤10–15 ticks, events occur on arbitrary ticks, and order/cargo/battery/pad states can change every tick. Per-tick replanning avoids stale assignments and reacts to every spawn/expiry/hazard transition immediately.

### Per-tick planning state & performance
- Each tick runs the full planning pipeline and produces `self._assignment` for **that tick only** (with `plan_version`/`plan_tick` for debugging); next tick recomputes everything from live state.
- No periodic cadence and no deferred/event-gated replan: every change is naturally consumed on the next (every) tick. Optional checks still validate emitted actions/tasks every tick.
- CPU budget: must stay well below limits (average `< 125 ms/tick`, total `decide ≤ 30 s`, single tick `≤ 2 s`); target much lower (e.g., average 10–30 ms/tick, worst tick < 100–200 ms) via top-K candidate pruning, within-tick cached forecasts/env, and bounded batch evaluations.

---

## 5. Milestones & implementation order

**M0 — Setup & baseline (done when baseline measured)**
- Read docs/engine; record starter scores via `py run.py --all`.
- Verify commands and `--check` on starter.
- Maintain `FORECASTS.md`, `PLAN.md`, `ASSIGNMENT-&-SCORING.md`.

**M1 — Safety-first control skeleton**
- Implement `decide()` architecture skeleton with state machine and strict valid-action guard.
- Every-tick movement toward target; delivery/load/charge/dock; battery reserve/divert; storm/NFZ avoidance (current tick first); deterministic ordering.
- Goal: zero crashes/invalid/NFZ on public maps; score ≥ starter.

**M2 — Forecast layer**
- Implement wind change-point + persistence; storm motion/reflection forecast; surge radius/phase; `simulate_move` + battery drain; hub power timeline; pad forecast.
- Integrate forecast checks into execution/safety and mission feasibility.
- Validate forecast predictions against subsequent real states (debug labels/logging offline only).

**M3 — Assignment & scoring**
- Order scoring with deadline/freshness/SLA/early bonus; payload batching; urgency prioritization; grace salvage; capacity-aware matching (top-K).
- **Reassignment every tick** from live state/forecasts (no periodic interval or event-gated staleness); bounded top-K scoring keeps per-tick cost within budget.
- Goal: major gains in delivery_value/ontime_sla/early_bonus.

**M4 — Adaptive fleet drafting**
- Budget-aware class mix and hub distribution; test across public budgets (`1000/1050/1100`) and simulated small-budget cases (budget low, many hubs, recon present, blackout present).
- Ensure `select_fleet` stateless and never invalid.

**M5 — Advanced mechanics**
- Recon scan routing/timing/value; hidden order integration after reveal.
- Relay `UNLOAD`/`LOAD` handoff where useful (battery, faster drone, storm/NFZ cutoff).
- Blackout-aware charging schedule; pad contention handling; pre-charge during the 15-tick warning (blackouts are usually unknown before it).
- Perishable cold-chain prioritization.

**M6 — Tuning & robustness**
- Evaluate all public scenarios; balance score pillars; stress-test edge cases: no orders early, all orders heavy, tight budget, one hub, multiple blackouts, surge overlaps, NFZ chokepoints, recon far away.
- Determinism & timing checks repeatedly; remove slow paths; verify CPU single tick.

**M7 — Finalization**
- Final `--check --all`; copy to `<team_code>.py`; record benchmark scores/results in the planning docs; prepare video walkthrough notes (replay with debug labels, presentation mode).

---

## 6. Experiments & hypotheses to test

1. Fleet mix: balanced vs runner-heavy vs heavy-heavy vs scout-heavy per budget; measure Avg/Min and coverage/energy.
2. Assignment: greedy immediate reward vs forecast reward × on-time probability vs batching-heavy; measure delivery/SLA/early bonus.
3. Cadence: verify full every-tick replanning score and CPU; compare top-K/pruning/caching strategies to keep per-tick cost low (no periodic cadence).
4. Charging strategy: fixed battery threshold vs forecast mission-energy threshold; before-blackout top-up; pad-aware hub choice.
5. Recon: always scan vs scan only when near/valuable; SCOUT vs RUNNER scan; timing effect on hidden orders.
6. Relay usefulness threshold; perishable special handling vs general weighting.
7. Battery reserve margin: 1–5% effects on crashes vs efficiency.

Record every experiment result and decision in the planning docs.

---

## 7. Risks & mitigations

| Risk | Mitigation |
|---|---|
| Crash from strict battery rule / rounding | Mission feasibility simulation + reserve margin; per-tick battery safety override; verify exact drain formula incl. wind drift `actual_dist`, storm `2.4×`, NFZ `+6`. |
| Invalid actions / non-list return | Central validator before append; deterministic builders; guard every state precondition; always return `list`. |
| Hidden scenario generalization | Only config/state-driven logic; no hardcoded IDs/coords; test synthetic configs (don't edit `scenarios/` or `skyfleet/`). |
| CPU overrun on 14 drones × 205 orders under every-tick replanning | Top-K pruning, cache static distances, compute forecasts/env once per tick and reuse across candidates, bounded batch evaluations; profile per-tick worst case. |
| Stale/inconsistent plan | Plan is recomputed every tick from live state/forecasts; per-tick task/action validity checks still validate every emitted action. |
| Reed/blackout/NFZ cornered | Conservative hazard envelopes (surge `target_radius`), multiple powered hub alternatives, early warnings. |
| Hidden order deadlines anchored to scan tick | Pre-position early; monitor scan window; scan only when route feasible; evaluate remaining horizon. |
| Determinism failure | fixed RNG seed, ID tie-breakers, sorted iteration, no set-order dependence. |

---

## 8. Verification checklist (each milestone)
- `py run.py --all` — review per-scenario breakdown + round score and record results in planning docs.
- `py run.py --check --all` — security, draft validity, timing, determinism all pass.
- Manual replay check `--scenario <id> --view` for edge behavior (crashes, violations, wasted energy, idle drones).
- Confirm no changes to `skyfleet/` or `scenarios/`; only `bot.py` (and allowed docs/tooling).
