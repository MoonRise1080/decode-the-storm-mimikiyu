# Fleet Drafting & Online Task Allocation

> **Status update (2026-12-28):** M4 drafting is now **implemented** in `bot.py` (`select_fleet` + `_draft_*` helpers). See [`M4_M5_PIPELINE_PLAN.md`](M4_M5_PIPELINE_PLAN.md) §0 for current constants, benchmark results, and open issues (CPU gate, Q12 K2 regression, confirmation seeds). **Cadence is every tick** — the “every 5–10 ticks / periodic re-optimization” text in §5.2/§5.4 below is superseded by `PLAN.md` and `WORK_PROCESS.md`.

Status: proposed design (2026-12-28) · Engine: `Decode the Storm 2.1.0` · Deliverable: single file `bot.py` defining `SkyFleetController`

Related docs:
- [`../AGENT.md`](../AGENT.md) — submission rules, sandbox, commands
- [`PLAN.md`](PLAN.md) — overall controller architecture and milestones
- [`../FORECASTS.md`](../FORECASTS.md) — forecast layer specification
- [`../UPDATE-TICKS.md`](../UPDATE-TICKS.md) — dated change log

> **Scope of this document:** tick-0 fleet drafting (`select_fleet`) and how it connects to the online task assignment layer (`decide`). The dispatch problem is modelled as a dynamic air-cargo / vehicle-routing problem, not as a pure knapsack.

---

## 1. Problem framing

There are two separate decisions that are often confused:

| Decision | When | What is decided |
| :--- | :--- | :--- |
| **Fleet drafting** (`select_fleet`) | Tick 0, once, before `__init__` | Which drone classes to buy within `fleet_budget` (`SCOUT`/`RUNNER`/`HEAVY`) and each drone's `home_hub`. |
| **Online task allocation** (`decide`) | Every tick `0..239` | What each existing drone does now: which order/hub/charge/recon mission, in which order, with which route. |

The overall game is best described as a **rolling-horizon, multi-depot, heterogeneous-fleet, prize-collecting VRPTW with capacity, recharging, and dynamic hazards** — an **online air-cargo transport problem**.

### 1.1 Why this is an air-cargo / VRP problem

| Game element | Air-cargo / VRP analogue |
| :--- | :--- |
| Hubs with charge pads | Depots / airports with ground capacity |
| `SCOUT`, `RUNNER`, `HEAVY` | Heterogeneous aircraft fleet (speed, capacity, range, sensor) |
| Orders at hubs with drop coordinates | Cargo shipments: pickup at airport, delivery to customer |
| `URGENT`/`CRITICAL` weights, deadlines, expiry | Cargo priority, time windows, service deadlines |
| Perishable freshness decay | Time-sensitive / cold-chain cargo |
| Max payload per class | Aircraft capacity |
| Battery, charging, blackouts | Fuel/range, refuelling, airport power outage |
| Storms, NFZ, wind | Weather avoidance, airspace closures, wind drift |
| More orders than fleet can serve | Prize-collecting / orienteering (serve the best subset) |
| Orders spawn during the run; hidden recon orders | Dynamic online requests, unknown cargo until discovered |
| Replan every tick | Rolling-horizon / receding-horizon control |

### 1.2 Why knapsack alone is not enough

- **Knapsack** fits only **choosing the fleet composition under budget** (and arguably choosing a subset of orders fitting payload/battery).
- It does not decide **routing, scheduling, charging, hazard avoidance, or which drone does what each tick**.
- The fleet draft objective is also **non-linear and uncertain**: value depends on class synergy (need for ≥1 `HEAVY`), unknown order distribution, hub layout, recon zones, blackouts, and future online allocation.

**Chosen approach:** use a **custom bounded-knapsack-style enumeration + nonlinear utility** for fleet drafting, and a **rolling-horizon prize-collecting VRPTW / Team Orienteering heuristic** for online task allocation.

Why not exact MILP/CP or reinforcement learning:
- No solver libraries allowed; single-file, deterministic sandbox.
- Online orders/hazards make offline exact solutions stale immediately.
- CPU budget is limited (`30 s` total, `125 ms/tick` average), and explainability is needed for the video.

---

## 2. What is known at tick-0 drafting time

`select_fleet(config)` receives only the static initial configuration. It is **pure and stateless**.

### 2.1 Available forecast inputs (`config`)

- `scenario_id`, `biome`, `map_size` (`1000`), `max_ticks` (`240`)
- `fleet_budget`, `max_fleet_size` (`14`)
- `drone_specs` (`drone_class → cost, max_speed, max_payload, max_battery, base_drain, sensor_radius`)
- `hubs`: `id`, `name`, `x`, `y`, `charge_pads`
- `default_fleet` (fallback if returning `None`)
- `initial_storms`: positions/velocities/radii and surge metadata visible at tick 0
- `initial_wind_forecast`: wind change points up to tick 20
- `initial_hub_blackouts`: blackouts with `warn_tick <= 20`
- `initial_recon_zones`: all recon zones, including `active_tick`, `expire_tick`, `hidden_order_count`, coordinates

### 2.2 Not available at tick 0

- Any order details (count, weights, priorities, destinations, rewards, perishables)
- Hidden order contents (only `hidden_order_count` per recon zone)
- Future order spawn locations/times
- NFZ locations until their 15-tick warning window appears
- Blackouts with `warn_tick > 20`
- Wind beyond the 20-tick horizon
- Exact future storm surge start/end ticks

**Consequence:** drafting decisions must be driven by **config geometry + generic capability needs** and calibrated constants, never hardcoded map IDs, hub coordinates, or biome tables. Unknowns are handled by online replanning in `decide()`.

---

## 3. Technique names

| Layer | Technique | Why |
| :--- | :--- | :--- |
| Fleet drafting | **Bounded knapsack-style enumeration with nonlinear utility scoring** + **deterministic hub-allocation heuristic** | Tiny feasible space; constraints easy to enforce; captures non-linear class synergy and forecast features without a solver. |
| Online assignment / routing | **Rolling-horizon prize-collecting VRPTW / Team Orienteering with Time Windows (TOP-TW) heuristic** | Over-subscribed orders → choose subset (orienteering); deadlines/capacity → VRPTW; online → receding horizon. |
| Route construction | **Greedy insertion / regret insertion / savings-style candidate generation** | Build 1–3 order trips quickly, payload-aware. |
| Global conflict resolution | **Marginal-utility greedy auction (bidding) + order/pad reservations** | Fast, deterministic matching of drones to missions. |
| Periodic improvement | **Bounded local search** (relocate, swap, 2-opt within small batches); optional ALNS destroy/repair if CPU allows | Improves assignment without unbounded search. |
| Execution | **Per-drone finite-state machine + reactive safety filter** | One valid action per drone per tick, forecast-aware, crash-safe. |

---

## 4. Fleet drafting (`select_fleet`) design

### 4.1 Requirements

- Input: `config` only; **do not mutate `self`** (a fresh instance is created for `__init__`/`decide`).
- Output: **plain `list`** of `{"drone_class": ..., "home_hub": ...}` dicts, or `None`.
- Constraints: `1 <= len(draft) <= max_fleet_size`; every class in `SCOUT/RUNNER/HEAVY`; every hub ID valid; total cost `<= fleet_budget`.
- Use only `DRONE_SPECS` from `skyfleet.helpers` (already imported) and allowed imports.
- Deterministic tie-breakers. No randomness needed.
- Must never raise; any invalid/empty result falls back to a safe single `SCOUT` at the first hub if affordable, else `None`.

### 4.2 Why bounded knapsack-style enumeration works

- Only 3 item types, each with a cost and a copy bound `<= max_fleet_size`.
- Feasible class-count vectors `(n_s, n_r, n_h)` satisfy:

```text
n_s + n_r + n_h <= max_fleet_size
n_s + n_r + n_h >= 1
n_s*cost(SCOUT) + n_r*cost(RUNNER) + n_h*cost(HEAVY) <= fleet_budget
```

- The total number of feasible vectors is tiny (under ~680 at max size 14), so exhaustive enumeration is deterministic, fast, and simpler than a general DP.
- Optional alternative: bounded-knapsack DP over `cost` dimensions, but enumeration is preferred for clarity and CPU.

### 4.3 Draft utility scoring (custom, forecast-feature-based)

Compute normalized config features (all map-agnostic):

- `n_hubs`, per-hub `charge_pads`, hub spatial spread (mean pairwise distance, nearest-hub spacing, coverage proxy of map corners/center).
- `n_recon_zones`, active windows, nearest-hub distance, total `hidden_order_count`.
- `has_early_blackout`: hub IDs with initial blackout warning; penalty for concentrating all home drones on those hubs.
- `storm_near_hub` / initial storm positions (weak signal only; storms drift).
- `budget_utilization`, `max_fleet_size`.

For each candidate mix, compute a utility such as:

```text
utility(mix) =
    base_value[S] * n_s + base_value[R] * n_r + base_value[H] * n_h
  + heavy_necessity_bonus(mix)         # at least 1 HEAVY covers >7.5 kg orders
  + heavy_saturation_penalty(mix)      # probe: 3+ HEAVY is consistently worse
  + recon_bonus(mix)                   # if recon zones exist, reward >=1 SCOUT
  + scout_speed_bonus(mix)             # early SLA / CRITICAL bonus, sensor reach
  + hub/pad coverage term              # fleet spread across hubs/pads (evaluated after hub allocation)
  - blackout_concentration_risk        # fewer drones based at warned outage hubs
  - over/under-fill penalty            # avoid leaving large unused budget if useful drones fit
```

Initial parameter choices are calibrated from public + generated/jittered maps and the probe results in `docs/PLAN.md`; store as class-level constants inside `SkyFleetController` (no hardcoded map facts). Keep the weights simple and robust; do not encode `biome → mix` lookup tables.

Public-map capability facts to reflect generally:
- Orders over 7.5 kg require `HEAVY` (13–27% of orders on public maps), so usually include at least one `HEAVY` when budget allows.
- `SCOUT` is fastest and best for recon sensor (160) and early deliveries; `RUNNER` is the balanced workhorse.
- Excessive `HEAVY` counts hurt throughput (probe: 3–4 HEAVY ≈ −42 to −47, 5–6 much worse).

### 4.4 Home-hub allocation heuristic

After choosing class counts, assign each drone to a `home_hub`:

1. **Base hub weight** from `charge_pads` (more pads → more capacity) and spatial responsibility (hubs serving larger/less-covered map regions get more).
2. **Blackout discount**: reduce weight for hubs referenced by `initial_hub_blackouts` (especially outage near start); online charging still adapts.
3. **Recon affinity**: if recon zones exist, prefer placing at least one `SCOUT` at the hub nearest the earliest/nearest zone (best-effort start position only; not hardcoded).
4. **Spread**: maximize minimum distance / balanced Voronoi-like spread so fleet is not stacked at one corner.
5. Greedy deterministic assignment:
   - build desired hub shares from weights (largest-remainder rounding),
   - assign classes in fixed order (e.g., HEAVY, RUNNER, SCOUT or sorted by class need) to highest-scoring hubs by `(hub_score - current_count/hub_capacity, hub_id)`,
   - tie-break hub ID ascending; keep all drift order deterministic.
6. Class/hub assignment affects execution order (`D01_S`, `D02_R`, …). Keep a deterministic order; if relay handoffs are later added, remember earlier drone actions execute first (same-tick `UNLOAD` before later `LOAD`).

### 4.5 Draft pipeline (implementation order)

```text
select_fleet(config):
  1. Parse specs/budget/max_size/hubs; validate non-empty hubs.
  2. Compute config features (_draft_features).
  3. Enumerate all feasible (n_s, n_r, n_h) mixes.
  4. Score each mix with draft utility + best hub allocation score.
  5. Pick best deterministic candidate (tie: utility, cost, size, class order).
  6. Expand counts into draft entries with assigned home hubs.
  7. Validate constraints (cost, size, class, hub).
  8. On any failure: fallback to single cheapest valid drone or None.
```

Suggested new methods inside `SkyFleetController` (kept isolated from forecast helpers):

- `_draft_features(config) -> dict`
- `_enumerate_draft_mixes(config) -> list[dict]`
- `_score_draft_mix(mix, features, config) -> float`
- `_allocate_home_hubs(mix, features, config) -> list[dict]`
- `_validate_draft(draft, config) -> list[dict] | None`

### 4.6 Draft edge cases

- Budget below cheapest class cost: return `None` (use default if engine permits) or whatever single drone is affordable; never return empty list.
- `max_fleet_size` small / `1`: return one valid drone.
- One hub only: all drones at that hub; no division by zero.
- Tight budget: prefer capability mix that still covers >7.5 kg orders if possible; otherwise fill with affordable classes.
- More hubs than drones: assign to best-weighted hubs, deterministic.
- Pad-poor hubs: spread load; do not put all home drones at a 1-pad hub if alternatives exist.

---

## 5. Online task allocation (`decide`) — how drafting feeds it

Drafting only chooses **fleet capability and starting locations**. Per-tick decisions need the rolling-horizon orienteering/VRPTW pipeline below.

### 5.1 Forecast dependency

Reuse existing forecast methods (do not duplicate formulas):

- `wind_at`, `forecast_storms` (use `danger_radius` for safety; expected `radius` only for cost/ETA)
- `forecast_hub_power`, `forecast_charge_schedule`
- `forecast_order_value`, `forecast_scan_opportunities`, `forecast_drone_plan`, `_simulate_move`

**Forecast prerequisites before wiring decisions** (see review of `FORECASTS.md`):

1. `forecast_drone_plan` must model **charging pads/queue** (call `forecast_charge_schedule` or pass pad results), not always grant `+9`.
2. Simulate **order expiry / cargo removal** at tick transitions.
3. Use conservative **`danger_radius`** in hazard checks.
4. Add **scan value/serviceability forecast**, not only earliest scan geometry.
5. Add **marginal score utility** forecast: reward + SLA + early bonus + efficiency contribution (`useful_work = (weight+2) × dist(origin_hub, order)`, coverage factor progress) − battery/time/hazard/safety penalty.
6. Reserve orders and charge-pad slots globally to avoid same-tick conflicts.

### 5.2 Per-tick decision pipeline

| Step | Work |
| :--- | :--- |
| A. Ingest & track | Read `state`; track own deliveries, active missions, surge phases, claimed orders, pad requests; refresh event triggers. |
| B. Forecast refresh | Once per tick cache wind/storm/surge/power timelines over horizon `<= 20`; cheaper event-driven updates. |
| C. Candidate missions | For each active drone, generate 1–3 order trips (more only if payload allows), plus `SCAN_RECON`, `CHARGE`, reposition, or `IDLE`/dock candidates. Use top-K candidate orders pruned by hub/proximity/deadline/priority/payload. |
| D. Mission scoring | Run `forecast_drone_plan` for each candidate; compute predicted delivery ticks, freshness, on-time/grace, early bonus, battery/charge stops, hazard/NZF/violation counts, marginal utility = expected score gain / time+battery cost. Reject hard-infeasible plans. |
| E. Global assignment | Greedy/auction by marginal utility with order reservation; optional regret insertion and small local search (swap/relocate) within fixed evaluation cap; periodic full re-optimization every 5–10 ticks + on events. |
| F. Commit & execute | Update per-drone committed task state machine; emit one valid action per active drone via safety filter; every tick revalidate task, battery reserve, storm/NFZ danger radius, dock/deliver/load radii. |

### 5.3 Per-drone finite-state machine

States: `IDLE/DOCKED`, `GO_PICKUP`, `LOADING`, `GO_DELIVER`, `DELIVERING`, `RETURN_CHARGE`, `CHARGING`, `SCAN_RECON`, `RELAY`, `EVADE`.

Rules:
- Prefer docked `IDLE` over airborne hover (0 vs 0.6× drain).
- Deliver cargo before accepting more if close/urgent; otherwise complete committed mission.
- If battery after current action would violate reserve, divert to reachable powered hub (account for pads/outage).
- If inside or predicted to enter NFZ/storm danger radius, leave/route around early.
- Never emit invalid actions; return plain `list` always.

### 5.4 Cadence and CPU

- Every tick: execute state machine + safety + action validation.
- Every 5–10 ticks + events: global reassignment/re-optimization.
- Target: average `< 10–20 ms/tick`, single tick `< 100 ms`, total well below `30 s`; fixed evaluation counts for determinism.
- Cache storm/wind/hazard timelines once per tick; avoid re-simulating from scratch for every candidate (precompute hub distances, top-K order candidates, mission horizons).

---

## 6. Integration plan (modular, low-conflict with teammates)

Current state: forecast helpers exist in `bot.py` inside `SkyFleetController`; `select_fleet` and `decide` are still starter behavior. Other teammates may be working on forecast fixes/safety/execution. To integrate safely:

1. **Stay inside `SkyFleetController` in `bot.py`.**
   - Do not edit `skyfleet/`, `scenarios/`, `run.py`, or add imported helper modules.
   - Submit only `<team_code>.py` later; docs are not part of judging.
2. **Isolate drafting work.**
   - Implement drafting as private methods called only by `select_fleet` (see §4.5 names). Do not alter existing forecast methods while adding drafting.
   - `select_fleet` stays pure/stateless; no dependence on `__init__` state.
3. **Agree interfaces with teammates.**
   - Forecast owner owns forecast method signatures; drafting and assignment call them read-only.
   - If forecast fixes are needed (pad contention, expiry, `danger_radius`, scan value, utility), coordinate and change only those methods with tests; keep method names stable.
   - Define a common mission dict contract, e.g. `{drone_id, type, order_ids, hub_id, target_x, target_y, score, deliver_ticks, predicted_battery, risk}` — additive fields only, no breaking renames.
4. **Merge ordering.**
   - Branch A: drafting methods + validation/benchmark (independent of `decide`).
   - Branch B: forecast fixes (safety/danger radius, expiry, pads, score utility).
   - Branch C: execution state machine + safety layer (uses forecast + committed missions).
   - Final integration: wire mission generator/assignment between forecast and execution.
   - Re-run checks and update `docs/PLAN.md` / `UPDATE-TICKS.md` after merge.
5. **Verification per step.**
   - `py -B run.py --check --all` passes security/draft/timing/determinism.
   - Draft unit sanity on synthetic configs: tight budget, 1 hub, many hubs, 1–2 pads, recon zones, early blackout, low budget fallback (generate temp JSON outside `scenarios/`; pass path to `run.py --bot ... --scenario <path>` or evaluate config directly).
   - Benchmark fleet mixes against current baseline on public + jittered maps; record per-scenario breakdown and round score (`0.7 Avg + 0.3 Min`).
   - Confirm deterministic replays; zero crashes/NFZ/invalid once execution is wired.

---

## 7. Execution roadmap

1. **Draft-only milestone (M4a):** implement `_draft_features`, mix enumeration, utility scoring, hub allocation, validation; test on public + synthetic configs; compare against starter/balanced mix. Keep `decide` untouched so results isolate drafting effect (though starter may crash, compare fleet score breakdown).
2. **Forecast readiness (coordinate):** fix/confirm pad-aware plan simulation, expiry handling, danger-radius safety, scan value, marginal score utility.
3. **Execution state machine + safety (M1/M2):** valid actions, zero crashes/NFZ/invalid on public maps.
4. **Mission generation & assignment (M3):** rolling-horizon VRPTW/orienteering greedy + reservation; then local search/cadence tuning.
5. **Advanced features (M5):** recon timing, pad/blackout-aware charging, relays if useful, perishable prioritisation.
6. **Tuning & final checks (M6/M7):** held-out generated maps, CPU profiling, final `--check --all`, team-code copy, video walkthrough notes.

---

## 8. Risks & mitigations

| Risk | Mitigation |
| :--- | :--- |
| Draft weights overfit public maps | Tune on jittered/generated configs; keep utility terms generic; test across budgets/hub counts/pads/recon/blackout combinations. |
| Unknown order distribution at draft | Use only config geometry + robust capability mix; online reassignment handles actual orders; do not encode map-specific rules. |
| `select_fleet` raises or returns invalid draft (0 score) | Wrap in validation/fallback; deterministic; never return tuple/empty; always verify cost/size/hub/class. |
| CPU blow-up after wiring forecasts | Candidate pruning/top-K, periodic replan, fixed eval counts, cache per tick; keep well under 30 s. |
| Merge conflicts with teammates | Method isolation, additive interfaces, no edits to forecast signatures without coordination; doc changes logged. |
| Forecast inaccuracies (wind >20 ticks, unseen NFZ/blackout, surge end) | Conservative danger margins, replan every tick, event triggers, battery reserve; treat unknown as risk, not certainty. |
| Knapsack/VRP confusion in implementation | Draft = bounded knapsack-like enumeration; routing = rolling-horizon prize-collecting VRPTW heuristic; keep layers separate. |

---

## 9. Open questions for team sync

- Who owns wiring `decide()` and which forecast fixes can merge first?
- Desired mission/candidate dict contract between assignment and execution layers.
- Acceptable per-tick CPU target once forecast simulation is called per candidate.
- Whether relays are in scope for M5 given hidden-map emphasis; keep interface relay-ready regardless.
- Draft parameter ownership and tuning log location (`UPDATE-TICKS.md`).
