# Forecast & Prediction Layer — Design Specification

Engine: `Decode the Storm 2.1.0` · Read-only references: `skyfleet/engine.py`, `skyfleet/helpers.py`
Scope: all forward-looking calculations the controller (`bot.py`) needs, with exact formulas and data sources from `config` / `state`.

The controller is **online and map-agnostic**. Every forecast below is recomputed each tick from the live `config` / `state`, uses only visible information, and must be deterministic (fixed tie-breakers, no set-iteration order, no unseeded randomness).

---

## 0. Common conventions

- **Time base:** `state` at tick `t` reflects the environment at tick `t`. A chosen action executes during tick `t`; then the engine increments to `t + 1` and updates wind, storms, surge radii, NFZs/blackouts lifecycle, and order spawns/expiry. A forecast transition `t -> t + 1` therefore applies the schedules valid at `t + 1` for environment drift (wind, storm motion, radii), while **action effects** (MOVE speed/drift/drain) use the environment at tick `t`.
- **Planning horizon `H`:** wind/storm schedules are known up to `t + 20` (`wind_forecast_horizon = 20`). Use `H <= 20` for exact forecasts; beyond that use a persistence assumption and re-plan next tick.
- **Determinism:** iterate storms/zones/hubs/drones/orders in sorted or list order (tie-break by ID). All floats deterministic.
- **Observation rounding:** storm coords/velocities are rounded to `1e-3`, storm radii to `1e-2`, drone battery to `1e-3`. Forecasts must keep a safety margin; never plan to land on an exact zero battery.
- **Engine update order (important):** actions → validate/execute → charging pads → replay → tick++ → wind/storm/surge/blackout updates → order spawn/expiry. The first `decide()` is at tick `0` with initial config already exposed.

---

## 1. Wind Forecast (supporting layer)

### Inputs
- `state["wind"] = {vx, vy}` — current wind at tick `t`.
- `state["wind_forecast"]` — list of `{tick, vx, vy}` change-point entries with `t < tick <= t + 20`.
- `config["initial_wind_forecast"]` — entries with `tick <= 20` at tick 0.

### Model
- `wind_forecast` entries are **change points**, not per-tick values. Wind becomes `(vx, vy)` at `entry.tick` and holds until the next entry.
- `wind_at(t')` for `t' > t`:
  1. Use the entry with the greatest `tick <= t'` among `state["wind_forecast"]` plus current wind as the fallback baseline.
  2. If `t'` is beyond the forecast horizon (no entry <= `t'` after the last entry), **persist** the last known wind vector.
  3. At `t'` before the first entry, persist current `state["wind"]`.
- Wind affects two separate things:
  - Drone drift: `+0.35 * (wx, wy)` added to every `MOVE` displacement (even when the target equals the current position).
  - Storm motion: `+0.15 * (wx, wy)` added to storm velocity each engine tick.

### Output
- `wind_at(t') -> (vx, vy)` for `t' in [t, t + H]`.

### Limitations
- Beyond the 20-tick horizon wind is unknown; persistence is an assumption. Re-plan each tick as new forecast entries enter the window.

---

## 2. Storm Position Forecast

### Inputs
- `state["storms"]` (or `config["initial_storms"]` at tick 0): per storm `id, x, y, vx, vy, radius, base_radius, surge_status, target_radius`.
- `wind_at(t')` from §1.
- `map_size = 1000.0`, `storm_wind_coupling = 0.15`.

### Motion model (exact engine transition, applied after tick increments)
For each storm, from state at tick `t` to tick `t+1`:
```
wx, wy = wind_at(t + 1)
nx = x + vx + 0.15 * wx
ny = y + vy + 0.15 * wy

# wall reflection (single reflection per axis, then clamp)
if nx < 0:    nx = -nx;        if vx < 0: vx = -vx
elif nx > M:  nx = 2*M - nx;   if vx > 0: vx = -vx
if ny < 0:    ny = -ny;        if vy < 0: vy = -vy
elif ny > M:  ny = 2*M - ny;   if vy > 0: vy = -vy

x', y' = clamp(nx, 0, M), clamp(ny, 0, M)
```
Note that a wall bounce also **flips the sign of that velocity component** (and the engine only reflects once, then clamps). Storm velocity `(vx, vy)` otherwise stays constant; the wind coupling is added only to position each tick, not stored into `vx/vy`.

### Output
- Per storm `id`, a list of predicted `{tick: t', x, y, vx, vy, radius}` for `t' = t+1 .. t+H`.
- Helper predicate: `storm_at(x, y, t')` / `segment_hits_storm(p0, p1, t')` using the exact `segment_intersects_circle` test (same as `helpers.intersects_storm`).

### Uses
- Route and hover/delivery-storm safety (storm speed penalty when **starting** inside a circle; `2.4x` battery multiplier when the movement **segment** intersects any storm circle).
- ETA/battery feasibility forecasts (§4, §5).
- Finding safe wait points / alternate waypoints outside future storm discs.

### Limitations
- Uses `wind_forecast` only to 20 ticks; beyond that persistence.
- Small rounding error (`~1e-3`) means keep a geometric margin (e.g., `radius + 2..5` units) for "near-storm" risk decisions.

---

## 3. Storm Surge Radius Forecast

### Inputs
- Per storm: `radius`, `base_radius`, `surge_status` (`CALM` / `WARNING` / `SURGE`), `target_radius`.
- Rule constants: warning starts `warn_tick = start_tick - 10`; inside `[start_tick, end_tick]` status is `SURGE`; radius ramp length is 5 ticks up and 5 ticks down.

### Phase tracking / inference (state does not expose surge timestamps)
- **CALM:** radius = `base_radius`, no forecast change.
- **CALM -> WARNING observed at tick `t_w`:** this is `warn_tick`, so infer `start_tick_est = t_w + 10`. During WARNING radius stays `base_radius`; `target_radius` already equals the upcoming surge radius. Plan to be outside `target_radius` before `start_tick_est`.
- **Already WARNING at tick 0:** `start_tick` is somewhere within the next `1..10` ticks (warning began at `warn_tick <= 0`). Assume the next tick, and move the estimate forward each tick the status is still `WARNING`. Use `target_radius` as danger radius from now on.
- **Ticks skipped between calls:** the warning began after the last observed tick, so use the earliest possible start (`last_tick + 11`). When `SURGE` is first seen, re-derive the start from the observed radius. `decide()` calls the tracker every tick.
- **SURGE:** engine radius formula during `[start_tick, end_tick]`:
```
ramp_up = min(1, (t' - start_tick) / 5)
ramp_dn = min(1, (end_tick - t') / 5)
radius(t') = base_radius + (target_radius - base_radius) * min(ramp_up, ramp_dn)
```
  - First 5 ticks: linear expansion `base -> target`.
  - Plateau at `target_radius`.
  - Last 5 ticks: linear contraction `target -> base`; radius reaches `base_radius` at `end_tick`.
  - `end_tick` is **not exposed**. Detect ramp-down from observed `radius`: once `radius < target_radius` while `SURGE`, estimate `end_tick_est ≈ t + 5 * (radius - base_radius) / (target_radius - base_radius)`. When status returns `CALM`, the surge ended on the previous tick.
  - Because `end_tick` is unknown, the **conservative danger radius** is `max(target_radius, observed_radius)` (i.e. treat the storm as `target_radius` until status returns `CALM`), while `expected_radius(t')` may model the remaining plateau.
- Multiple surges per storm are possible; the engine returns the first active/scheduled one; track transitions per storm id.

### Output
- Per storm, per future tick: `expected_radius(t')`, `danger_radius(t')` (conservative envelope), inferred `start_tick_est`, `target_radius`, phase (`CALM/WARNING/SURGE`), estimated end when detectable.

### Uses
- Hazard-zone expansion forecast: plan routes/charging/wait points outside the *future* expanded circle, not today's radius.
- Move drones out of the WARNING zone before expansion starts (10-tick head start).
- Storm battery/speed risk checks use the predicted radius at each tick.

---

## 4. Drone Motion & Wind-Drift Forecast

### Inputs
- Drone: `x, y, max_speed, sensor_radius, payload_weight, drone_class, status`.
- Planned action sequence (or candidate next action), `wind_at(t')`, storm forecast (§2/§3), NFZ active forecast (§6).
- Constants: `WIND_DRIFT_FACTOR = 0.35`, `STORM_SPEED_MULT = 0.55`, `NFZ_SPEED_MULT = 0.50`, `map_size = 1000`.

### Exact action physics (per tick `t`)
- **`MOVE(tx, ty)`:**
  1. `storm_start = in_storm(x, y, storms@t)`; `nfz_start = in_nfz(x, y, active_nfzs@t)` (ACTIVE zones only).
  2. `eff_speed = max_speed * (0.55 if storm_start else 1) * (0.50 if nfz_start else 1)` (multipliers stack).
  3. `dist = hypot(tx - x, ty - y)`. If `dist > 1e-6`: `step = min(dist, eff_speed)` toward `(tx, ty)`; else `step = 0`.
  4. `new = clamp((x, y) + step_vec + 0.35 * wind(t), 0, 1000)` — wind drift is applied even if `dist <= 1e-6`; final coords clamped.
  5. `actual_dist = hypot(new - (x, y))` — this includes the wind drift and is what battery drain uses.
  6. Storm battery check uses the exact segment `(x, y) -> new` against storms at tick `t` (post-drift endpoint).
  7. NFZ check uses the same segment against ACTIVE NFZs at tick `t`.
  8. Recon sweep uses the same segment.
- **`LOAD` / `UNLOAD` / `CHARGE` / `IDLE` / `DELIVER`:** position unchanged (no drift). They still trigger stationary recon sweep checks.
- Recommended control: simulate the exact MOVE toward the target; to compensate for wind, either aim at an offset point or accept entering the radius (`DELIVERY_RADIUS=20`, `HUB_DOCK_RADIUS=25`, or sensor radius for recon) since drift bends the path.

### Output
- Predicted trajectory `{tick: (x, y)}` for a candidate action plan.
- Derived: arrival tick at a point/radius, minimum distance to a point/segment, list of storm/NFZ intersections per tick, recon scan ticks.
- Waypoint/energy calculations must **not** rely on `helpers.eta_ticks` / `estimate_battery` alone (they ignore wind drift and NFZ slowdown); use this simulator or add margins.

### Limitations
- Future actions are policy-dependent; forecast candidate plans explicitly.
- Wind beyond 20 ticks is uncertain; replan each tick.

---

## 5. Battery, Energy & Mission Feasibility Forecast

### Inputs
- Drone class specs (`base_drain`, `max_speed`, `max_battery`, `max_payload`), `battery`, `payload_weight`, `x, y`.
- Forecast trajectory (§4), storm geometry/radius (§2/§3), NFZ active set (§6), hub positions/power/pads (§6, §7).
- Constants: `DIST_DRAIN_COEFF=0.035`, `WEIGHT_DRAIN_COEFF=0.12`, `STORM_BATTERY_MULT=2.4`, `NFZ_EXTRA_DRAIN=6.0`, `HOVER_DRAIN=0.6`, `CHARGE_RATE=9.0`.

### Per-action drain / gain (tick `t`)
- **`MOVE`:**
  - `drain = (base_drain + 0.035 * actual_dist + 0.12 * payload_weight) * storm_mult + nfz_extra`
  - `storm_mult = 2.4` if the segment `start -> new` intersects any storm circle at tick `t`, else `1.0`.
  - `nfz_extra = 6.0` if the segment intersects any ACTIVE NFZ, else `0.0` (also counts `nfz_violations += 1`).
- **`IDLE`:**
  - At a hub (`distance <= 25`): drain `0.0`.
  - Airborne: `0.6 * storm_mult + nfz_extra`, where `storm_mult = 2.4` if inside a storm, and `nfz_extra = 6.0` if inside an ACTIVE NFZ.
- **`DELIVER`:**
  - Within `25` of any hub: drain `0.0`.
  - Else: `0.3 * storm_mult + nfz_extra` (storm if inside a storm; NFZ if inside an ACTIVE NFZ).
- **`LOAD` / `UNLOAD` / `CHARGE`:** drain `0.0` (but invalid actions still behave as airborne hovers; avoid invalid actions).
- **`CHARGE(hub_id)`:** at `hub` within `25`, hub not in `OUTAGE`, and assigned a pad -> `+9.0` capped at `max_battery`; if no pad assigned -> `0.0` (`WAITING_PAD`); if hub in `OUTAGE` -> `0.0` (`NO_POWER`).
- **Strict crash rule:** drain is applied in full before docking. If `battery + 1e-6 < drain`, the drone **crashes immediately** (even moving into a hub's dock radius). Also, ending a tick with `battery <= 0.0` while airborne (not docked at a hub) crashes; landing at a hub on exact `0.0` survives.
- Use a reserve margin above zero (e.g., require `battery_after >= max(2.0, 5% max_battery)` and account for the `1e-3` observation rounding) for any planned leg/dock.

### Mission feasibility simulation
For a candidate route `(pickups, drop points, charge stops)`:
1. Step the trajectory and battery tick by tick with the formulas above (payload changes at LOAD/UNLOAD/DELIVER).
2. Include **charging forecast**: ticks to reach target SOC = `ceil(deficit / 9.0)` (only ticks with pad grant and non-OUTAGE hub), plus travel to/from charging hub.
3. Simulate until: all deliveries done, or failure (battery reserve violated, deadline/expiry missed, drone unable to reach a powered hub).
4. Return: `feasible`, predicted deliver tick(s), battery trace, minimum battery, energy used, charge ticks, charge hub(s), expired orders.
5. Orders are removed (with their weight) once `tick > expire_tick`, including cargo in flight.
6. Missions launched from a hub keep a larger reserve (`10%`) than flights already under way (`max(2.0, 5%)`), because hazards can be announced mid-flight.

### Output
- Per candidate mission/action: feasibility flag, ETA, leftover battery, crash risk, required charging schedule.

---

## 6. Hazard Timing Forecast (NFZ + Hub Blackouts)

### 6a. NFZ forecast
- **Inputs:** `state["no_fly_zones"]` — zones with `x, y, radius, warn_tick, start_tick, end_tick, status` visible from `warn_tick = start_tick - 15` (`WARNING`) and active on `[start_tick, end_tick]` (`ACTIVE`).
- **Prediction:** for future tick `t'`, zone is active iff `start_tick <= t' <= end_tick` (and visible, i.e. warned by then). Zones not yet warned are unknown and may appear later (15-tick warning gives reaction time).
- **Costs when active:** starting inside -> speed `0.50x` (stacks with storm speed mult); segment crossing -> `+6.0` drain and `+1 nfz_violation` (also speed `0.50x` only if starting inside); hovering/delivering inside while airborne adds `+6.0` and violation. Violations hurt `fleet_safety` (`-0.05` each).
- **Timing decision:** forecast whether a route reaches the zone before `start_tick` (cross now) or must route around / wait until after `end_tick`. Warning gives 15 ticks, so reposition/reroute early.

### 6b. Hub blackout forecast
- **Inputs:**
  - `state["hub_blackouts"]`: `{id, hub_id, warn_tick, start_tick, end_tick, status}` visible from `warn_tick = start_tick - 15` through `end_tick`.
  - `state["hubs"][i]`: `power_status` (`ONLINE`/`WARNING`/`OUTAGE`), `blackout_in` (countdown during WARNING, `0` during OUTAGE, `None` if ONLINE), `blackout_end`.
  - `config["initial_hub_blackouts"]`: blackouts with `warn_tick <= 20` at tick 0.
- **Prediction:** per hub per future tick `t'`: `ONLINE` for `t' < start_tick`; `OUTAGE` for `start_tick <= t' <= end_tick`; `ONLINE` for `t' > end_tick`. During `OUTAGE`, `CHARGE` yields `0` and status `NO_POWER`; `LOAD`, `UNLOAD`, docked `IDLE`, and `DELIVER` within dock radius still work.
- **Planning response:** top up before `start_tick`; avoid sending drones to a hub to charge during OUTAGE; choose an alternative online hub (compute travel time + pads + battery reserve) or delay charging until after `end_tick`; consider relays via hubs unaffected by outage.

### Combined hazard timeline
For each future tick `t'` and position/leg, expose:
`{active_nfzs(t'), storms(t') with predicted radius, hub_power(t') per hub}` so routing/battery feasibility can be evaluated consistently.

---

## 7. Charging Pad & Queue Forecast

### Inputs
- Hubs: `charge_pads`, `occupied_pads` (previous tick only, `0` at tick 0), `x, y`.
- Drones near/at hubs: `battery`, `max_battery`, `id`, positions; planned CHARGE requests.

### Rule
At each tick, among drones requesting `CHARGE` within `25` of the same hub, pads are assigned to the lowest `battery / max_battery` first, tie-broken by `drone_id` (ascending). Drones beyond `charge_pads` get `WAITING_PAD` with `0` gain/drain. Hub in `OUTAGE` grants nothing to all requesters (`NO_POWER`).

### Forecast model
- Given our planned charge requests and expected co-located requesters (from our own fleet plan), compute each drone's rank by battery ratio and expected pad grant.
- **Pads are reassigned every tick**, so a drone does not hold a pad until full: drones with similar battery ratios take turns. Simulate the queue tick by tick (arrivals, blackouts, new ranking each tick) to get first grant, grant ticks and full tick. `ceil(needed_energy / 9.0)` counts granted ticks only, not elapsed ticks.
- A drone leaves the queue when it reaches its target battery.
- Avoid predictable contention: stagger charge requests, split fleets across hubs, or choose shorter queues; if a drone would be `WAITING_PAD`, it's better to dock/IDLE at hub (0 drain) or do another mission.
- Account for blackout: no pad income during OUTAGE; queue ordering on restore may favor low-battery drones.

### Output
- Expected grant/wait ticks and charging timeline per drone/hub; recommended charge hub and start tick.

---

## 8. Order Deadline, Freshness, Reward & Early-Bonus Forecast

### Inputs
- Visible orders from `state["orders"]`: `id, x, y, hub_id, origin_hub_id, weight, priority, spawn_tick, deadline_tick, expire_tick, base_reward, perishable, decay_rate, first_loaded_tick, status`.
- Predicted mission timeline from §4/§5: predicted `load_tick`, `deliver_tick`.

### Formulas (engine scoring semantics)
- `priority_weight`: `STANDARD=1.0`, `URGENT=2.0`, `CRITICAL=4.0`.
- **On-time** if `deliver_tick <= deadline_tick`: reward credit = `base_reward * W * freshness`, SLA credit = same (100%).
- **Grace window** if `deadline_tick < deliver_tick <= expire_tick`: reward credit = `0.5 * base_reward * W * freshness`, SLA credit = `0`; no early bonus.
- **Missed** if `deliver_tick > expire_tick`: reward `0`, order expired (cargo removed).
- **Freshness:**
  - Non-perishable (`perishable == False` or `decay_rate <= 0`) or never loaded yet: `freshness = 1.0`.
  - Perishable after first load: `freshness = max(0.35, 1.0 - decay_rate * max(0, deliver_tick - first_loaded_tick))`.
  - `first_loaded_tick` is set at the first `LOAD` and is **immutable** (UNLOAD relay does not reset it). If the order is unloaded now, forecast `first_loaded_tick = predicted first LOAD tick`; if already carried, use the known field.
- **Early bonus** (only on-time `CRITICAL`/`URGENT`):
  - `fresh_val = base_reward * W * freshness`
  - `slack_frac = clamp01((deadline_tick - deliver_tick) / max(1, deadline_tick - spawn_tick))`
  - contribution = `fresh_val * slack_frac` (summed across deliveries; score weight `60 / total_possible_weighted`).
  - For hidden (recon) orders, `spawn_tick` becomes the scan tick when revealed, so `deadline_tick - spawn_tick = rel_deadline`.
- **Energy efficiency (up to 175 points):** a delivery adds `useful_work = (weight + 2.0) * distance(origin_hub, drop)`; compare plans by `useful_work / battery used`.
- Deadline/expiry margins: flag a plan as risky if predicted `deliver_tick` is within a small buffer of `deadline_tick`/`expire_tick` (weather/drift/rounding).

### Output
- Per candidate order-drone-route: predicted `load_tick`, `deliver_tick`, `freshness`, expected reward credit, SLA credit, early-bonus contribution, on-time/grace/miss classification, and feasibility flag.
- Use in assignment scoring: prioritize urgent/critical + short perishable decay + near deadline; note multiple orders can be loaded together up to `max_payload`.

---

## 9. Recon Scan Opportunity & Value Forecast

### Inputs
- `config["initial_recon_zones"]`: all zones from tick 0 — `id, x, y, radius, active_tick, expire_tick, hidden_order_count`.
- `state["recon_zones"]`: only **unscanned** zones with `active_tick <= tick <= expire_tick` (same fields + `scanned: False`).
- Drone `sensor_radius`: `SCOUT=160`, `RUNNER=100`, `HEAVY=80`.

### Scan rule (important: zone `radius` is visual-only)
- A zone is scanned when a drone, during tick `t` with `active_tick <= t <= expire_tick` and zone unscanned, either:
  - executes `MOVE`: the **segment** `(start -> end after drift)` intersects the circle centered at `(zone.x, zone.y)` with radius `drone.sensor_radius` (exact segment-circle test), or
  - executes any stationary action (`IDLE`, `LOAD`, `UNLOAD`, `CHARGE`, `DELIVER`) while `distance(drone, zone center) <= sensor_radius`.
- On scan: all `hidden_order_count` orders in that zone become `AVAILABLE` immediately at their `origin_hub_id`, with `spawn_tick = scan_tick`, `deadline_tick = scan_tick + rel_deadline`, `expire_tick = scan_tick + rel_expire` (`rel_deadline`, `rel_expire` hidden). One scan per zone.
- Hidden orders are invisible until scanned (unknown location, hub, weight, priority, perishability, rewards, relative deadlines). Only count is known.

### Forecast model
- For each unscanned zone and candidate drone/route: simulate trajectory and find the **earliest tick** where a segment passes within that drone's `sensor_radius` of the zone center while the zone is active (or stationary pass within radius).
- Compare detour cost: extra distance/time/battery/hazard exposure vs benefit of revealing `hidden_order_count` orders.
- Timing considerations:
  - Scanning earlier reveals orders sooner and leaves more ticks to complete them; deadlines are anchored to scan tick, so all revealed orders have their full relative deadline from reveal (`deadline = scan_tick + rel_deadline`).
  - Scanning too late (near `expire_tick` or late in scenario) leaves too few ticks to service `rel_deadline`/`rel_expire`.
  - Must scan during `[active_tick, expire_tick]`; all zones known at tick 0, so long-term routing can pre-position a drone (prefer `SCOUT` for largest sensor radius).
  - Hidden order value is uncertain before scan; estimate expected value from `hidden_order_count` and typical order mix; reveal lets you assign properly.
- Output: per zone earliest scan tick/drone/path, detour cost, expected serviceable window (`expire_tick` / remaining ticks after scan), and priority recommendation for scanning.

---

## 10. Explicit non-forecasts / assumptions

- **Future order spawns:** not visible until `spawn_tick <= tick`; cannot be predicted from `state`. Re-plan each tick when new orders appear.
- **Hidden order contents:** unknown until scan (only `hidden_order_count` known). Forecast value as an estimate based on count, not exact.
- **Wind beyond horizon (beyond 20 ticks):** unknown — persist last known vector and re-plan.
- **Not-yet-warned hazards:** NFZs/blackouts only appear at their warning ticks (15 ticks ahead); storm surges 10 ticks ahead. Do not assume their absence far ahead; keep adaptive replanning when warnings arrive.
- **Other drones' future actions:** determined by our own controller — the pad/queue forecast is a consistency check on our planned requests, not an external prediction.

---

## 11. Recommended implementation structure (inside single `bot.py`)

Deterministic pure helper functions (no I/O, no external modules beyond allowed imports):

1. `wind_at(state, t')` — §1 change-point lookup with persistence.
2. `forecast_storms(state, horizon)` — returns per-tick storm snapshots (`x, y, vx, vy, radius` expected + danger radius) and surge phase metadata. §2/§3.
3. `_simulate_move(drone, tx, ty, wind, storms, active_nfzs)` — one tick exact physics; returns new pos, `actual_dist`, storm/NfZ/scan events. §4.
4. `forecast_drone_plan(drone, actions, state, horizon)` — unified trajectory + battery + hazard + scan + reward trace. §4/§5/§6/§8.
5. `forecast_hub_power(state, horizon)` — per-hub ONLINE/OUTAGE timeline. §6b.
6. `forecast_charge_schedule(requests, state)` — pad allocation/waits/energy timeline. §7.
7. `forecast_order_value(order, mission_result, state)` — reward/SLA/early-bonus/freshness/risk. §8.
8. `forecast_scan_opportunities(state, horizon)` — earliest battery-safe scan per zone per drone + detour energy; default horizon covers every zone opening. §9.
9. `forecast_hazards(state, horizon)` — combined per-tick timeline (wind, storms, danger radii, active NFZs, hub power), with `storm_at` / `segment_hits_storm`. §2/§6.
10. `wind_corrected_target(...)` — MOVE target that cancels sideways drift. §4.
11. `forecast_plan_value(plan, state)` — reward and efficiency totals for a `forecast_drone_plan` result. §8.

Validation: `python3 -m unittest tests.test_forecasts` compares all of this with the real engine.

Performance guidelines:
- Recompute once per tick for all drones/orders; reuse storm/wind tower arrays across candidates.
- Keep horizon `~20` for exact environment, optionally extend storm/drone route with persistence for long trips.
- Bound candidate order/drone pairs (e.g., nearest/top-K by score per drone) to stay within `<= 125 ms/tick` average (`30 s` total) and `<= 2 s` single tick.
- Use deterministic tie-breakers (order ID, drone ID) everywhere.
- Apply safety margins for observation rounding (`battery`, coordinates) and strict crash rule (`battery + 1e-6 < drain` crashes; reserve margin required).
