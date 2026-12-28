# AGENT.md — Decode the Storm

This file is the entry point for any AI agent or developer working in this repository. Read it fully before changing anything. It explains what the project is, how the repo is laid out, which file owns which responsibility, the rules you must not break, and where the planning / work-process / progress documents live.

---

## 1. Project summary

**Decode the Storm** is a programming competition (Decode December Final Round, engine `2.1.0`). Each team writes a **single Python controller file** that commands a heterogeneous fleet of delivery drones across a `1000 × 1000` disaster zone for `240` simulated ticks against unseen, over-subscribed scenarios (`145–205` orders each).

The controller must handle:

- Fleet drafting within a budget (`SCOUT`, `RUNNER`, `HEAVY` drone classes)
- Wind drift, wind-coupled drifting/surging storms
- Dynamic no-fly zones (NFZs) with advance warnings
- Hub power blackouts (charging unavailable during outages)
- Perishable cold-chain orders (freshness decays after first load)
- Hub-to-hub relays via `UNLOAD` / `LOAD`
- Passive reconnaissance zones hiding orders until scanned

**Deliverables (official judging):**

1. One Python file `<team_code>.py` defining `class SkyFleetController` with `__init__(self, config)`, `decide(self, state)`, and optional `select_fleet(self, config)`.
2. A 3–5 minute explanatory video (no AI-generated voiceovers).

**Composite score:** `0.60 × Private Final (7 hidden scenarios) + 0.10 × Public Final (4 public scenarios) + 0.30 × Video`. Scenario scores = `1000` base + uncapped `early_bonus` up to `+60`. Round score = `0.70 × Avg + 0.30 × Min`.

---

## 2. Hard rules (DO NOT BREAK)

- **Do NOT modify `skyfleet/` or `scenarios/`.** Official judging ignores them and uses the organizer's copies. Treat them as read-only reference.
- **The submission must be a single `.py` file** (locally developed in `bot.py`, submitted as `<team_code>.py`). No helper modules, no relative imports.
- **Only allowed imports:** `__future__`, `math`, `heapq`, `collections`, `itertools`, `statistics`, `random`, `dataclasses`, `typing`, `functools`, `bisect`, `copy`, `enum`, `json`, `numpy` (excluding blocked submodules like `ctypeslib`, `f2py`, `distutils`, `testing`, `npyio`), and `skyfleet.helpers` (only via `from skyfleet.helpers import ...` or `import skyfleet.helpers as h` — **not** bare `import skyfleet.helpers`).
- **Blocked builtins / names:** `open`, `eval`, `exec`, `compile`, `__import__`, `breakpoint`, `input`, `globals`, `locals`, `vars`, `dir`, `memoryview`, `help`, `exit`, `quit`, `setattr`, `delattr`, `SystemExit`, `KeyboardInterrupt`, `BaseException`. Also avoid dunder / frame attributes (`__class__`, `__dict__`, `f_code`, etc.) and dynamic `getattr` (constant-string `getattr(obj, "attr")` is allowed).
- **Runtime limits:** `__init__ + select_fleet ≤ 5,000 ms` CPU; total `decide()` per scenario `≤ 30,000 ms` CPU; single-tick wall clock `≤ 2,000 ms`.
- **Determinism is mandatory:** use fixed-seed `random.Random(seed)`, deterministic tie-breakers (e.g. IDs), no set-iteration-order dependence.
- **Return types:** `decide()` must return a `list` of action dicts (a tuple/non-list is a fatal `RUNTIME` error = score `0.0`); `select_fleet()` must return `None` or a plain `list` of draft dicts, or the scenario scores `0.0` (`DRAFT_INVALID`).
- **Invalid actions** are dropped and penalize `fleet_safety`. See `docs/API_REFERENCE.md` for the exact table.
- Keep any controller changes consistent with the starter structure in `bot.py`.

Use `python3` on macOS/Linux and `py` on Windows.

---

## 3. Repository structure

```text
Decode-The-Storm/
├── AGENT.md
├── README.md
├── bot.py
├── run.py
├── Decode_the_Storm_Final_Round_Guide.pdf
├── docs/
│   ├── API_REFERENCE.md
│   ├── RULES_AND_SCORING.md
│   ├── DEBUGGING_AND_TOOLING.md
│   ├── PLAN.md
│   ├── WORK_PROCESS.md
│   └── PROGRESS.md
├── scenarios/
│   ├── pub_01_valley_ops.json
│   ├── pub_02_gale_corridor.json
│   ├── pub_03_cold_chain_surge.json
│   └── pub_04_frontier_relay.json
├── skyfleet/                     # READ-ONLY engine package
│   ├── __init__.py
│   ├── engine.py
│   ├── helpers.py
│   ├── scoring.py
│   ├── security.py
│   └── validator.py
└── viewer/                       # Offline Viewer v2 replay console
    ├── index.html
    ├── pixel_assets.js
    └── assets/                   # Sprite PNGs
```

`run.py --view` writes the generated `viewer/replay.json` (gitignored); `--save-replay <path>` writes a replay JSON anywhere.

---

## 4. File responsibilities (who does what)

| Path | Responsibility | Editable? |
| :--- | :--- | :---: |
| `AGENT.md` | Agent entry point, repo map, rules, pointers to docs. | Yes (keep current) |
| `README.md` | Participant-facing guide: event format, quickstart, scoring overview, rules at a glance, submission checklist. | Yes (docs) |
| `bot.py` | **Submission controller.** Defines `class SkyFleetController` with `select_fleet`, `__init__`, `decide`. This is where all solution logic goes. Rename/copy to `<team_code>.py` for submission. | **Yes — primary file** |
| `run.py` | Local CLI: resolves bot/scenario paths, loads controller under sandbox, runs scenarios, prints tick snapshots & score breakdown, writes replay JSON, launches Viewer v2 over localhost, compares determinism, and runs `--check` (security, draft, timing, determinism). | Yes (tooling only; official judging does not use it) |
| `docs/API_REFERENCE.md` | Authoritative **API/contract** reference: `SkyFleetController`, `select_fleet`, `config`, `state`, 6 action formats, `skyfleet.helpers`, allowed imports & sandbox rules, invalid-action behavior. | Yes (docs) |
| `docs/RULES_AND_SCORING.md` | Authoritative **game rules** reference: tick order, drone classes/specs, movement/wind, storms, NFZs, battery/crash rules, charging/blackouts, relays, orders/priorities/perishables, recon zones, scoring formulas, scenario suite. | Yes (docs) |
| `docs/DEBUGGING_AND_TOOLING.md` | Tooling reference: `run.py` flags, Viewer v2 UI, keyboard shortcuts, Video Presentation Mode, Compare Mode, `debug_label`, troubleshooting FAQ. | Yes (docs) |
| `docs/PLAN.md` | **Planning doc** — goals, strategy, milestones, experiments to run. | Yes (to create) |
| `docs/WORK_PROCESS.md` | **Work process doc** — how we work: edit/test/review loop, conventions, definition of done. | Yes (to create) |
| `docs/PROGRESS.md` | **Progress doc** — dated log of changes, benchmark scores per scenario, decisions, open issues. Update after each meaningful change. | Yes (to create) |
| `scenarios/*.json` | Four public scenario definitions (biome, budget, hubs, storms, wind schedule, NFZs, blackouts, recon zones, orders, hidden orders). | **No** |
| `skyfleet/engine.py` | Core deterministic simulation: tick stepping, movement/wind/storms/NFZ/blackout/drain/charge/load/unload/deliver/recon logic, order spawning/expiry, event log, replay frames. | **No** |
| `skyfleet/helpers.py` | Public helper API for controllers: constants (`DRONE_SPECS`, radii, multipliers, etc.) and utilities (`distance`, `segment_intersects_circle`, `intersects_storm`, `intersects_nfz`, `eta_ticks`, `estimate_battery`, `nearest_hub`, `reachable_hubs`). | **No** |
| `skyfleet/scoring.py` | Score computation: order freshness, `compute_scenario_score`, `aggregate_round_scores` (0.70 Avg + 0.30 Min), `compute_composite_final_score`. | **No** |
| `skyfleet/security.py` | AST validation of the bot source (allowed imports, blocked builtins/names/attrs, `getattr` policy) and restricted-builtin execution environment. | **No** |
| `skyfleet/validator.py` | Validates `select_fleet()` draft (sizes, classes, hubs, budget) and per-tick actions (types, coords, proximity, cargo, duplicate drone actions). | **No** |
| `skyfleet/__init__.py` | Re-exports engine, helpers, scoring, security, validator symbols. | **No** |
| `viewer/index.html` | Offline replay console: canvas map, biomes, sprite rendering, fleet roster, Summary/Inspector/Log sidebar, layers, Compare Mode, Video Presentation Mode (`V`), keyboard shortcuts. | Yes (tooling only) |
| `viewer/pixel_assets.js` | Embedded base64 sprite map used by the viewer. | Yes (tooling only) |
| `viewer/assets/*.png` | Individual sprite PNGs (drone classes, hubs, storms, biomes, orders, medals, icons). | Yes (tooling only) |
| `Decode_the_Storm_Final_Round_Guide.pdf` | Official event guide / rules PDF. | No |

---

## 5. Controller contract (quick reference)

```python
from __future__ import annotations

class SkyFleetController:
    def select_fleet(self, config: dict) -> list[dict] | None:  # optional, pure/stateless
        ...
    def __init__(self, config: dict) -> None:                    # finalized fleet in config["drones"]
        ...
    def decide(self, state: dict) -> list[dict]:                 # once per tick, ≤1 action per drone
        ...
```

- `select_fleet` returns `None` or a list of `{"drone_class": "SCOUT"|"RUNNER"|"HEAVY", "home_hub": "<hub_id>"}` respecting `fleet_budget` and `max_fleet_size` (`14`). Draft IDs: `D01_S`, `D02_R`, `D03_H`, ...
- Actions: `MOVE`, `LOAD`, `UNLOAD`, `DELIVER`, `CHARGE`, `IDLE`. Optional `debug_label` (≤32 chars) is ignored for scoring.
- `state` per tick contains: `tick`, `max_ticks`, `map_size`, `wind`, `wind_forecast`, `storms`, `no_fly_zones`, `hub_blackouts`, `recon_zones`, `hubs`, `drones`, `orders`. Only spawned, non-expired, non-hidden orders appear.
- Full schemas, action semantics, helper signatures, physics, and scoring formulas: see the **Documentation map** in §8.

---

## 6. Common commands

Run from the repository root (`python3` on macOS/Linux, `py` on Windows):

```bash
# Run starter controller on one scenario and launch Viewer v2
python3 run.py --scenario pub_01_valley_ops --view

# Evaluate controller across all 4 public scenarios (prints 0.70*Avg + 0.30*Min)
python3 run.py --all

# Test a specific submission file
python3 run.py --bot MYTEAM.py --all

# Pre-submission validation: AST security, fleet draft, timing, determinism
python3 run.py --check --all

# Concise output (no periodic tick tables)
python3 run.py --scenario pub_02_gale_corridor --no-snapshots

# Save a replay JSON (for Viewer / Compare Mode)
python3 run.py --scenario pub_01_valley_ops --save-replay viewer/v1.json

# Compare two versions in Viewer v2: open ... > Compare runs, load A and B
```

---

## 7. How to work in this repo (agent workflow)

1. **Orient:** read this file, then the docs in §8 (API, rules/scoring, tooling, README).
2. **Plan:** record the approach/strategy/milestones in `docs/PLAN.md`.
3. **Follow process:** use the conventions and definition-of-done in `docs/WORK_PROCESS.md`.
4. **Implement:** make all controller changes inside `bot.py` (or a single `<team_code>.py` copy). Do not add separate imported helper modules. Do not edit `skyfleet/` or `scenarios/`.
5. **Test:** run `python3 run.py --all` for scores and `python3 run.py --check --all` for security/timing/determinism after every meaningful change.
6. **Debug visually:** use `--view`, `--save-replay`, and Compare Mode to inspect behavior; use `debug_label` tags for clarity.
7. **Record progress:** append dated changes, benchmark scores (all 4 public scenarios + round score), decisions, and open issues to `docs/PROGRESS.md`.
8. **Before submission:** ensure `python3 run.py --bot <team_code>.py --check --all` passes with zero errors and deterministic replays, stays within the limits in §2, and uses only allowed imports/builtins. Also prepare the 3–5 min explanatory video (see `README.md` and `docs/DEBUGGING_AND_TOOLING.md`).

---

## 8. Documentation map

**Official references** (authoritative):

- [`README.md`](README.md) — participant guide, setup, event format, scoring summary, submission checklist.
- [`docs/API_REFERENCE.md`](docs/API_REFERENCE.md) — controller contract, `select_fleet`, `config`/`state` schemas, actions, `skyfleet.helpers`, allowed imports/sandbox, invalid actions.
- [`docs/RULES_AND_SCORING.md`](docs/RULES_AND_SCORING.md) — tick order, drone classes, physics/hazards, perishables, relays, recon, scoring formulas, scenario suite.
- [`docs/DEBUGGING_AND_TOOLING.md`](docs/DEBUGGING_AND_TOOLING.md) — `run.py` CLI, Viewer v2, shortcuts, presentation/compare mode, troubleshooting.
- [`Decode_the_Storm_Final_Round_Guide.pdf`](Decode_the_Storm_Final_Round_Guide.pdf) — official event guide PDF.

**Planning / work tracking** (in `docs/`):

- [`docs/PLAN.md`](docs/PLAN.md) — plan / strategy (goals, design strategy, experiments, milestones).
- [`docs/WORK_PROCESS.md`](docs/WORK_PROCESS.md) — work process (agreed workflow, edit/test/review loop, conventions, definition of done).
- [`docs/PROGRESS.md`](docs/PROGRESS.md) — progress log (dated changes, scores/benchmarks, decisions, open issues).

> Note: `docs/PLAN.md`, `docs/WORK_PROCESS.md`, and `docs/PROGRESS.md` do not exist yet. Create them in `docs/` when starting planning/work tracking, and keep the links above valid.
