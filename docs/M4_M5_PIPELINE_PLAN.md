# M4 & M5 Plan: How They Work With M3 in the Pipeline

Status: proposed, not implemented (2026-12-28) · Based on `dev` at `9213978` · Engine 2.1.0

Related docs:
- [`PLAN.md`](PLAN.md): overall architecture and milestones
- [`ADAPTIVE_FLEET_DRAFTING.md`](ADAPTIVE_FLEET_DRAFTING.md): detailed M4 design
- [`../ASSIGNMENT-&-SCORING.md`](../ASSIGNMENT-&-SCORING.md): M3 assignment and scoring
- [`../FORECASTS.md`](../FORECASTS.md): forecast layer
- [`M1_SAFETY_FIRST_CONTROL.md`](M1_SAFETY_FIRST_CONTROL.md): the `_m1_decide` executor

## 1. Summary

**Connect M3 to the current `decide()` first, then build M4, then M5.**

M3 loses drones when its plans are flown directly. It works well when it only chooses the orders and the existing safety code in `decide()` does the flying.

Prototype results:

| Setup | Public round score | Average on 30 generated maps |
|---|---:|---:|
| Current `decide()` | 517.51 | 391.1 |
| + M3 chooses orders | 581.18 | 424.1 |
| + one-Heavy fleet (M4) | 591.77 | 445.6 |
| + value-per-tick scoring (M3) | 609.84 | not tested together |
| + recon scouting (M5) | 616.68 | not tested together |

- M3 choosing orders beat the current `decide()` on 29 of the 30 generated maps.
- None of these setups crashed a drone on the public maps. The one-Heavy fleet had one crash across the 30 generated maps.
- Treat public round score changes of around 10 points as possible noise.

These numbers come from prototypes outside the repo. The real implementation must be measured again.

## 2. The pipeline

```text
Before tick 0
  M4 select_fleet    choose drone classes and home hubs

Every tick, in decide()
  1. M2 forecasts    storms, wind, hub power, no-fly zones (computed once)
  2. M5 recon        reserve at most one empty drone per zone
  3. M3 assignment   match the other empty drones to orders
  4. Safety code     check the whole trip: pickup, delivery, powered hub
                       safe:   fly it
                       unsafe: next choice, then the greedy choice, then charge
  5. Final guard     only valid actions are returned
```

### Rules between the parts

1. **M3 suggests, the safety code decides.** No M3 or M5 choice skips the checks in `_mission`, `_flight` and `_guard_action`.
2. **Each drone has one owner per tick.** Loaded drones finish their delivery first, recon then reserves drones, and M3 gets the remaining empty ones.
3. **An order assigned to one drone is hidden from the others**, including in the greedy fallback.
4. **M4 and M5 never call each other.** M4 only makes sure the fleet has a drone suited to scouting.
5. **There is one executor.** `decide()` flies the drones, and `_m1_decide` stays as a reference.
6. **Everything is replanned every tick**, as `PLAN.md` requires. Section 5 of the drafting doc says every 5–10 ticks and should be updated.

### Why not `_m1_decide`?

It is safe, but scores 239.31. With a return-to-hub check and better charging added to M3 it reached 430.62, still below the current `decide()`.

`decide()` already checks the trip back to a powered hub and handles charging, so M3 does not need its own version of either.

## 3. Step 1: Connect and improve M3

1. **Connect it.** Give M3's chosen order to `_act_empty` as the first option. Keep the current greedy choice as the fallback.
2. **Score by value per tick.** Divide the order's value by the time the job uses, including charging and the trip back. On generated maps this beat the current M3 scoring by 10.7 points on average (standard error 3.8).
3. **Allow changes before pickup.** Locking drones to their first choice lowered the public score from 581 to 486. A small bonus for the current target is enough to limit switching.
4. **Leave the candidate limits for last.** Raising them gave mixed results.

The value-per-tick prototype used:

```text
score = order value / (ticks until delivery, including charging first
                       + 0.5 * ticks to fly back to the nearest hub
                       + 0.5 * ticks to recharge)
```

The current target's value was multiplied by 1.3. All of these constants are starting points and have not been tuned.

**Done when:** the public round score is clearly above 517.51 with no crashes, and the generated-map average improves.

## 4. Step 2: M4 fleet drafting

Do this after step 1, because the best fleet depends on how orders are chosen.

1. List every mix that fits the budget and the 14-drone limit.
2. Aim for **one Heavy**, spend nearly the whole budget, and balance Runners and Scouts.
3. Spread drones across hubs, with fewer at hubs that have an early blackout or few charging pads.
4. If there are recon zones, start a Scout at the hub closest to one.
5. Always return a valid list, including with a tiny budget or a single hub.

The prototype tested rule 2 with drones spread evenly across hubs. Rules 3 and 4 are untested.

### Evidence on Heavies

Average change against the starter fleet on the 30 generated maps, with M3 choosing orders:

| Heavies | Average change |
|---:|---:|
| 0 | +22.0 |
| 1 | +21.5 |
| 2 | +4.0 |

Zero and one are about equal on generated maps. One did better on the public maps (591.77 against 559.59), mainly because of `pub_04`. Orders over 7.5 kg also need a Heavy, and they are 12–28% of orders on the public maps.

Make "one Heavy" a mild preference in the scoring, not a hard rule.

**Done when:** the new fleet beats the starter fleet on both map sets, and every draft is valid on odd configs.

## 5. Step 3: M5 advanced features

In this order:

| Order | Feature | What was measured | Plan |
|---:|---|---|---|
| 1 | Perishables | Decay costs 8–12% of total order value | Charge before loading, prefer short trips, deliver perishables first |
| 2 | Recon | Hidden orders are 5–10% of value on three public maps | Scout only when the detour is cheap |
| 3 | Batching | About +6 on generated maps, but lower on the public ones | Add a second order only if it is close by and does not make the first late |
| 4 | Pads and blackouts | At most 4% of drone time is spent waiting for a pad | Avoid full hubs and charge before outages |
| 5 | Relays | Not tested | Skip unless time is left |

### Perishables
The freshness clock starts at the first load and never resets, so a drone should not load a perishable and then wait or charge. No prototype exists yet.

### Recon
- Use `forecast_scan_opportunities` to find drones that can scan a zone and still reach a powered hub.
- Only use empty drones, and only leave in time to arrive as the zone opens.
- Hidden orders' deadlines start at the scan, so scan when drones are free to deliver them.
- Compare the expected value of the hidden orders with the delivery the drone gives up.

Gains were mixed: +2.4 points on generated maps (standard error 3.7), which is within noise.

### Batching
Check both deliveries and the trip back before loading the second order. If the check fails, load only the first.

## 6. When to keep a change

Add one change at a time, and keep it only if:

1. it raises the average on generated maps without lowering the public round score;
2. it causes no crashes, no-fly-zone violations or invalid actions on the public maps;
3. it adds no crashes on generated maps;
4. `python3 tests/test_forecasts.py` passes;
5. `python3 run.py --check --all` passes;
6. total `decide()` CPU stays well below the 30 s limit (M3 with the one-Heavy fleet used about 2 s on `pub_04`).

Tune on one set of generated maps and confirm on another, so the controller does not overfit to the four public maps. `synthetic()` in `tests/test_forecasts.py` makes suitable maps. The results here used seeds 1000–1029, so use different seeds to confirm.

## 7. Risks

| Risk | What to do |
|---|---|
| M3 and the greedy fallback pick the same order | Hide assigned orders from other drones |
| Drones keep switching targets | Small bonus for the current target, not a lock |
| Recon takes a drone from a valuable delivery | Compare values before reserving it |
| The fleet is tuned to the public maps | Choose it from the config only, and confirm on generated maps |
| The rare crash seen on generated maps | Find its cause before finishing M4 |
