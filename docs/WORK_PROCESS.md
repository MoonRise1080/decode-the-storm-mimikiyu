# WORK_PROCESS — Decode the Storm

Owner: our team · Engine: `Decode the Storm 2.1.0` · Deliverable: single `bot.py` (later copied to `<team_code>.py`)

Related docs: [`../AGENT.md`](../AGENT.md) · [`PLAN.md`](PLAN.md) · [`M4_M5_PIPELINE_PLAN.md`](M4_M5_PIPELINE_PLAN.md) · [`PROGRESS.md`](PROGRESS.md)

---

## 1. Work loop

1. **Read first:** `AGENT.md`, then the relevant design doc (`M4_M5_PIPELINE_PLAN.md` for M3/M4/M5 work).
2. **Tests first:** for a new milestone/feature, add or update the test files under `tests/` before changing `bot.py`:
   - `tests/benchmark.py` — public + synthetic benchmark harness (also comparison against saved JSON).
   - `tests/test_m4_drafting.py` — M4 adaptive fleet drafting contract and edge cases.
   - `tests/test_regressions.py` — Q12 synthetic crash/NFZ/invalid regression seeds.
   - `tests/test_forecasts.py` — existing forecast/safety suite.
3. **One change at a time:** implement a single behavior change inside `SkyFleetController` in `bot.py`. Do not edit `skyfleet/` or `scenarios/`.
4. **Verify against the gates (§2).** If a change fails a gate, revert it and record why in `docs/PROGRESS.md`.
5. **Record results** (scores, safety counters, CPU, decision) in `docs/PROGRESS.md` after every accepted change.
6. **Final checks:** `py -B run.py --check --all` plus `tests/test_forecasts.py`, `tests/test_m4_drafting.py`, `tests/test_regressions.py`.

---

## 2. Acceptance gates (Q1/Q2 decisions)

For each candidate change, compare against the currently accepted controller on the same benchmark set:

| Gate | Requirement |
|---|---|
| Safety (public + tuning) | 0 crashes, 0 NFZ violations, 0 invalid actions, 0 fatal/draft errors |
| Tuning set (seeds 1000–1029, 30 synthetic maps) | mean score gain **≥ +5.0** and **≥ 2× paired standard error** (or wins ≥ 20/30 maps) |
| Public set (4 scenarios) | round score drop **≤ 10** (noise tolerance) |
| Worst single map | score drop **≤ 25** |
| Existing tests | `tests/test_forecasts.py` passes; `run.py --check --all` passes |
| CPU | total `decide()` **≤ 8 s** and single tick **≤ 500 ms** on the worst public/synthetic map |
| Confirmation (final combo) | re-check on fresh seeds 2000–2029; if held-out mean drops materially vs tuning gain, investigate/revisit |

**Noise handling:** public round changes around ±10 are treated as noise; tuning uses paired per-seed differences on the fixed seed set, not just the mean.

**Commands:**

```powershell
py -B tests/benchmark.py --suite public --jobs 4
py -B tests/benchmark.py --suite tuning --jobs 4 --save-json local_tests/bench_X.json --compare-json local_tests/bench_base.json
py -B tests/benchmark.py --suite confirm --jobs 4 --verbose
py -B -m unittest tests.test_forecasts -v
py -B -m unittest tests.test_m4_drafting -v
py -B -m unittest tests.test_regressions -v
py -B run.py --check --all
```

---

## 3. Conventions

- Everything lives inside `SkyFleetController` in `bot.py`; only allowed imports/builtins per `AGENT.md`.
- Deterministic tie-breaks by IDs; no set-iteration order dependence; no unseeded randomness.
- `select_fleet()` is pure/stateless and reads only `config`, including `config["drone_specs"]` costs.
- `decide()` returns a plain `list`; every action is validated by the guard.
- M3 suggests, the safety code decides: no M3/M5 choice skips `_mission`, `_flight`, `_guard_action`.
- An order assigned to one drone is hidden from every other drone for that whole tick (even if the assigned drone rejects it).
- `_seek` is target memory only (for the 1.3× current-target bonus), never a hard lock.
- Debug labels are short and descriptive (≤32 chars) for the Viewer replay/video.

## 3a. Current status pointer (2026-12-28)

See [`M4_M5_PIPELINE_PLAN.md`](M4_M5_PIPELINE_PLAN.md) §0 for the handoff snapshot (implemented methods/constants, open M4 gates: CPU ≤ 8 s and K2 seed-1017 regression, confirmation seeds 2000–2029 not run, M5 not started) and [`PROGRESS.md`](PROGRESS.md) for dated benchmarks. Latest snapshot: `local_tests/bench_current_all.json` (public round 589.30, tuning synthetic avg 451.95, 0/0/0 safety, worst synthetic CPU 10.89 s).

## 4. Definition of done (milestone)

- All gates in §2 pass for the milestone change.
- New behavior is covered by a test file added before the implementation.
- `docs/PROGRESS.md` has an entry with benchmark table (public per-map + synthetic avg/min/round, crashes/NFZ/invalid, CPU).
- Forecast tests, M4 tests, regression tests, and `run.py --check --all` pass.
- No edits to `skyfleet/` or `scenarios/`.
