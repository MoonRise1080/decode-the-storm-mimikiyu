# PLAN.md — Controller Design

**Status:** proposed on 2026-12-28. No controller code has been written yet.

## 1. Approach

Build a **rolling-horizon planner**. On each tick it lists the short delivery trips each free drone could fly, picks the best combination with a small local search, and commits only the trips that start now. Everything else is replanned from live state.

Goals, in order:

1. No crashes, no invalid actions, and no exceptions on any map.
2. A strong worst map, since each round scores `0.70 × average + 0.30 × minimum`.
3. A high average on unseen maps. The 7 hidden maps are 60% of the final score.

## 2. Why a metaheuristic and not RL

| | RL | Rolling-horizon search |
|---|---|---|
| **Simulator model** | Has to learn physics we already have exactly | Uses the engine's formulas directly |
| **Unseen maps** | Only 4 real maps to learn from | Replans from live state, so there is no map to memorise |
| **Actions** | Up to 14 drones choosing among order subsets and sequences | Natural fit for routing and assignment |
| **Sandbox** | No torch, and weights must be inlined in one file | Plain Python |
| **Video** | Hard to explain | Every decision has a stated reason |

Learning is still useful offline: tune about 10–15 parameters on generated maps, then freeze them in the submission.

## 3. Evidence so far

These results come from a throwaway probe bot, not the submission. On its first run it scored 431–535 on the four public maps, against 100–216 for the starter, using about 0.4 s of the 30 s CPU limit.

The tests below used 32 runs per setting: the 4 public maps plus 7 jittered variants of each. Figures are average points per map, ± one standard error.

| Question | Result | Design consequence |
|---|---|---|
| **Hazard steering** | Removing it costs 63 ± 8 | Essential |
| **Battery reserve** | 6 units is 40 ± 9 worse than 20; 30 is no clear improvement | Start at 20, then trim once prediction is exact |
| **Orders per trip** | One order is 13 ± 8 worse than up to six; a limit of two is about equal to six | Short trips are enough, so they can be enumerated |
| **Flying empty to another hub** | Worst-map average rises from 397 to 484; overall gain is 13 ± 12; raw energy efficiency falls from 40 to 32 | Allow it, but charge for time and energy |
| **Charging stops mid-haul** | The probe's crude version cost 19 ± 7 | Leave until last |

Fleet mixes, all tested at a budget of 1000 and compared with 3 SCOUT, 4 RUNNER, 2 HEAVY:

| Mix | Difference |
|---|---|
| 0–2 HEAVY with a mix of SCOUT and RUNNER | −12 to +15, mostly within noise |
| 3–4 HEAVY | −42 to −47 |
| 5–6 HEAVY | −72 to −149 |
| 12 SCOUT only | −48 |

**Caveat:** the probe still crashed about once per map, so the fleet ranking is provisional and must be re-tested with the real controller.

## 4. Rules that shape the design

- **No-fly zones:** the engine charges a violation for every tick inside, not per crossing. Each costs 6.25 points and 6 battery.
- **Order value:** on the public maps, an average on-time CRITICAL order is worth about 8–12 points and a STANDARD about 1.3–1.9.
- **Crashes:** each costs 25 points plus that drone's future deliveries.
- **Perishables:** decay starts at first load, so charge first and load last.
- **Charging with cargo:** this is allowed, so a long haul can stop at a hub without unloading.
- **Endgame:** drones don't need to return to a hub after their last delivery.
- **Recon:** hidden orders are 5–10% of the value on the three public maps that have them. Their deadline starts at the scan, so scan when a drone is free to serve them.
- **Search limits:** `time` can't be imported, so search is capped by a fixed evaluation count. This also keeps results deterministic.

## 5. Controller components

1. **Forecaster.** Predicts wind, storm drift, surges, no-fly zones and blackouts using the engine's update rules. Beyond the 20-tick forecast, it widens safety margins.
2. **Flight simulator.** Steps each leg tick by tick with wind correction and detours. Returns arrival time, battery use and violations.
3. **Trip generator.** Lists trips of 1–3 orders for each drone (more for HEAVY), including charging time and the end hub. It drops any trip that can't reach a powered charger afterwards, except in the endgame.
4. **Trip value.** Expected score points, minus the cost of drone time, energy and risk. This decides when a STANDARD order is worth taking.
5. **Selection.** Starts with a greedy choice, then improves it by removing and reinserting trips.
6. **Safety layer.** Rechecks every move against exact battery drain, diverts if needed, and validates every action. If planning throws an exception, a simple return-to-hub fallback takes over.
7. **Draft.** Picks the class mix from budget and hub spacing, and spreads drones by hub position and charging pads. The starting point is mostly RUNNER and SCOUT plus 1 HEAVY, as cover for heavy cargo.

Hub IDs and coordinates are never hardcoded.

## 6. Milestones

| # | Work | Done when |
|---|---|---|
| 1 | Forecaster, flight simulator, safety layer | Predictions match the engine within the known forecast; no crashes on public maps |
| 2 | Trip generator with greedy selection | Beats the probe on all four public maps |
| 3 | Map generator (dev only) with separate tuning and held-out sets | Covers tight budgets, heavy cargo, few pads and long hauls |
| 4 | Local search, recon timing, fleet tuning | Each is kept only if it improves held-out maps |
| 5 | Relays, if time allows | Same test as milestone 4 |
| 6 | Final check and video explanation | `python3 run.py --bot <team_code>.py --check --all` passes |

The video explanation will cover strategy and trade-offs, replay moments, generalization and limitations.

## 7. Risks and open questions

- **Local search may add little over greedy**, because future orders are unknown. That is why it comes after the safety work.
- **Overfitting to the public maps.** Tuning decisions use the held-out generated maps, not the public scores alone.
- **Generated maps may not resemble the hidden ones.** Prefer settings that hold up across varied maps over the best score on any one type.
- **CPU time.** The tick-by-tick simulator will be slower than the probe's estimates, and the judging machine's speed is unknown. Leave a wide margin below 30 s.
- **Team code** is not known yet. Develop in `bot.py`, then copy it to `<team_code>.py`.
