#!/usr/bin/env python3
"""Benchmark harness for Decode the Storm controllers.

Runs the four public scenarios and generated synthetic maps (via
``tests.test_forecasts.synthetic``) with fixed seeds, records scores, safety
counters and CPU time, and supports paired comparison against a saved JSON
result (mean gain, paired standard error, win count).

Examples:
    py -B tests/benchmark.py --suite public
    py -B tests/benchmark.py --suite tuning --jobs 4 --save-json bench_base.json
    py -B tests/benchmark.py --suite all --compare-json bench_base.json

This is local tooling only; it is not part of the submission.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import importlib.util
import json
import math
import statistics
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from skyfleet.engine import SimulationEngine  # noqa: E402
from skyfleet.validator import validate_fleet_draft  # noqa: E402

TUNING_SEEDS = tuple(range(1000, 1030))
CONFIRM_SEEDS = tuple(range(2000, 2030))

_BOT_CACHE: dict[str, Any] = {}


def _load_controller_class(bot_path: str):
    cls = _BOT_CACHE.get(bot_path)
    if cls is not None:
        return cls
    path = Path(bot_path).resolve()
    spec = importlib.util.spec_from_file_location(f"storm_bench_bot_{abs(hash(str(path)))}", str(path))
    if spec is None or spec.loader is None:
        raise ImportError(f"Cannot load controller from {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    cls = module.SkyFleetController
    _BOT_CACHE[bot_path] = cls
    return cls


def run_case(task: tuple[str, str, str, int | None, str]) -> dict[str, Any]:
    """Worker: run one scenario. Task = (bot_path, scenario_json, label, seed, kind)."""
    bot_path, scenario_json, label, seed, kind = task
    scenario = json.loads(scenario_json)
    cls = _load_controller_class(bot_path)

    meta = SimulationEngine(scenario, record_replay=False)
    init_config = meta.get_init_config()

    t_init0 = time.process_time()
    draft_ctrl = cls(meta.get_init_config())
    raw_draft: Any = None
    if hasattr(draft_ctrl, "select_fleet") and callable(draft_ctrl.select_fleet):
        raw_draft = draft_ctrl.select_fleet(meta.get_init_config())

    draft_errors: list[str] = []
    validated_draft: list[dict[str, str]] | None = None
    if raw_draft is not None:
        if type(raw_draft) is not list:
            draft_errors = [f"select_fleet() must return a plain list or None (got {type(raw_draft).__name__})"]
        else:
            norm, errs = validate_fleet_draft(
                raw_draft,
                fleet_budget=meta.fleet_budget,
                max_fleet_size=meta.max_fleet_size,
                known_hub_ids={h["id"] for h in meta.hubs},
            )
            if errs:
                draft_errors = list(errs)
            else:
                validated_draft = norm

    engine = SimulationEngine(scenario, record_replay=False, fleet_draft=validated_draft)
    if validated_draft is not None:
        controller = cls(engine.get_init_config())
    else:
        controller = draft_ctrl
    init_cpu_ms = max(0.0, (time.process_time() - t_init0) * 1000.0)

    cpu_total_ms = 0.0
    ticks_ms: list[float] = []
    tick_errors: list[str] = []
    fatal_error: str | None = None
    ticks_run = 0
    try:
        for tick_idx in range(engine.max_ticks):
            obs = engine.get_observation()
            c0 = time.process_time()
            w0 = time.perf_counter()
            raw_actions = controller.decide(obs)
            ticks_ms.append((time.perf_counter() - w0) * 1000.0)
            cpu_total_ms += (time.process_time() - c0) * 1000.0
            ticks_run += 1
            if type(raw_actions) is not list:
                fatal_error = f"decide() tick {tick_idx} returned {type(raw_actions).__name__}, not list"
                break
            errs = engine.step(raw_actions)
            if errs:
                tick_errors.extend(errs)
    except Exception as exc:  # noqa: BLE001 - benchmark must report failures
        fatal_error = f"{type(exc).__name__}: {exc}"

    score_data = engine.get_score()
    comp = score_data["components"]
    stats = score_data["stats"]
    return {
        "kind": kind,
        "label": label,
        "seed": seed,
        "scenario_id": engine.scenario_id,
        "fleet": dict(engine.fleet_summary),
        "score": float(score_data["total_score"]),
        "components": {
            "delivery_value": float(comp.get("delivery_value", 0.0)),
            "ontime_sla": float(comp.get("ontime_sla", 0.0)),
            "energy_efficiency": float(comp.get("energy_efficiency", 0.0)),
            "fleet_safety": float(comp.get("fleet_safety", 0.0)),
            "early_bonus": float(comp.get("early_bonus", 0.0)),
        },
        "delivered": int(stats.get("delivered_orders", 0)),
        "total_orders": int(stats.get("total_orders", 0)),
        "ontime": int(stats.get("ontime_orders", 0)),
        "recon_scanned": int(stats.get("recon_scanned", 0)),
        "recon_total": int(stats.get("recon_total", 0)),
        "crashes": int(stats.get("crashed_drones", 0)),
        "nfz": int(stats.get("nfz_violations", 0)),
        "invalid": int(stats.get("invalid_actions", 0)),
        "cpu_ms": round(cpu_total_ms, 2),
        "max_tick_ms": round(max(ticks_ms) if ticks_ms else 0.0, 2),
        "init_cpu_ms": round(init_cpu_ms, 2),
        "ticks_run": ticks_run,
        "draft_errors": draft_errors,
        "tick_errors": tick_errors[:10],
        "fatal_error": fatal_error,
        "synthetic_seed": seed if kind != "public" else None,
    }


def _synthetic_scenario(seed: int) -> dict[str, Any]:
    from tests.test_forecasts import synthetic  # packaged test helper

    import random

    return synthetic(random.Random(seed))


def build_tasks(bot_path: str, suite: str, seeds: list[int] | None = None) -> list[tuple[str, str, str, int | None, str]]:
    tasks: list[tuple[str, str, str, int | None, str]] = []
    if suite in ("all", "public"):
        for path in sorted((ROOT / "scenarios").glob("*.json")):
            scenario = json.loads(path.read_text(encoding="utf-8-sig"))
            tasks.append((bot_path, json.dumps(scenario), path.stem, None, "public"))
    if seeds is None:
        if suite == "tuning":
            seeds = list(TUNING_SEEDS)
        elif suite == "confirm":
            seeds = list(CONFIRM_SEEDS)
        elif suite == "all":
            seeds = list(TUNING_SEEDS)
        else:
            seeds = []
    for seed in seeds:
        scenario = _synthetic_scenario(seed)
        tasks.append((bot_path, json.dumps(scenario), f"syn_{seed}", seed, "synthetic"))
    return tasks


def run_tasks(tasks: list[tuple[str, str, str, int | None, str]], jobs: int) -> list[dict[str, Any]]:
    if jobs <= 1 or len(tasks) <= 1:
        return [run_case(t) for t in tasks]
    results: list[dict[str, Any]] = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=jobs) as pool:
        for res in pool.map(run_case, tasks):
            results.append(res)
    return results


def summarize(results: list[dict[str, Any]]) -> dict[str, Any]:
    def agg(items: list[dict[str, Any]]) -> dict[str, Any]:
        scores = [r["score"] for r in items]
        if not scores:
            return {"count": 0}
        avg = statistics.mean(scores)
        mn = min(scores)
        return {
            "count": len(scores),
            "avg": round(avg, 3),
            "min": round(mn, 3),
            "max": round(max(scores), 3),
            "round": round(0.70 * avg + 0.30 * mn, 3),
            "crashes": sum(r["crashes"] for r in items),
            "nfz": sum(r["nfz"] for r in items),
            "invalid": sum(r["invalid"] for r in items),
            "draft_errors": sum(1 for r in items if r["draft_errors"]),
            "fatal_errors": sum(1 for r in items if r["fatal_error"]),
            "worst_cpu_ms": round(max(r["cpu_ms"] for r in items), 2),
            "worst_tick_ms": round(max(r["max_tick_ms"] for r in items), 2),
            "total_delivered": sum(r["delivered"] for r in items),
            "avg_delivered": round(statistics.mean([r["delivered"] for r in items]), 2),
            "cpu_ms_avg": round(statistics.mean([r["cpu_ms"] for r in items]), 2),
        }

    public = [r for r in results if r["kind"] == "public"]
    synthetic = [r for r in results if r["kind"] == "synthetic"]
    return {"public": agg(public), "synthetic": agg(synthetic), "all": agg(results)}


def print_results(results: list[dict[str, Any]], verbose: bool = False) -> None:
    public = [r for r in results if r["kind"] == "public"]
    synthetic = [r for r in results if r["kind"] == "synthetic"]
    if public:
        print("\nPUBLIC SCENARIOS")
        print(
            f"{'Scenario':<24} {'Score':>7} {'Val':>6} {'SLA':>6} {'Eff':>6} {'Safe':>6} {'Early':>6} "
            f"{'Deliv':>7} {'Rec':>4} {'Cr':>2} {'NFZ':>3} {'Inv':>3} {'CPUms':>8} {'MaxTick':>8} Fleet"
        )
        for r in public:
            c = r["components"]
            fs = r["fleet"]
            fleet = f"{fs.get('SCOUT', 0)}/{fs.get('RUNNER', 0)}/{fs.get('HEAVY', 0)} ${fs.get('total_cost', 0)}"
            print(
                f"{r['label']:<24} {r['score']:>7.2f} {c['delivery_value']:>6.1f} {c['ontime_sla']:>6.1f} "
                f"{c['energy_efficiency']:>6.1f} {c['fleet_safety']:>6.1f} {c['early_bonus']:>6.2f} "
                f"{r['delivered']:>3}/{r['total_orders']:<3} {r['recon_scanned']}/{r['recon_total']:<2} "
                f"{r['crashes']:>2} {r['nfz']:>3} {r['invalid']:>3} {r['cpu_ms']:>8.1f} {r['max_tick_ms']:>8.1f} {fleet}"
            )
            if r["draft_errors"]:
                print(f"    DRAFT ERRORS: {r['draft_errors'][:2]}")
            if r["fatal_error"]:
                print(f"    FATAL: {r['fatal_error']}")
    if synthetic:
        print("\nSYNTHETIC MAPS")
        if verbose:
            print(
                f"{'Seed':>5} {'Score':>7} {'Val':>6} {'SLA':>6} {'Eff':>6} {'Safe':>6} {'Early':>6} "
                f"{'Deliv':>7} {'Cr':>2} {'NFZ':>3} {'Inv':>3} {'CPUms':>8} Fleet"
            )
            for r in synthetic:
                c = r["components"]
                fs = r["fleet"]
                fleet = f"{fs.get('SCOUT', 0)}/{fs.get('RUNNER', 0)}/{fs.get('HEAVY', 0)} ${fs.get('total_cost', 0)}"
                print(
                    f"{r['seed']:>5} {r['score']:>7.2f} {c['delivery_value']:>6.1f} {c['ontime_sla']:>6.1f} "
                    f"{c['energy_efficiency']:>6.1f} {c['fleet_safety']:>6.1f} {c['early_bonus']:>6.2f} "
                    f"{r['delivered']:>3}/{r['total_orders']:<3} {r['crashes']:>2} {r['nfz']:>3} {r['invalid']:>3} "
                    f"{r['cpu_ms']:>8.1f} {fleet}"
                )
        agg = summarize(synthetic)["synthetic"]
        print(
            f"  n={agg['count']} avg={agg['avg']:.2f} min={agg['min']:.2f} max={agg['max']:.2f} "
            f"round={agg['round']:.2f} crashes={agg['crashes']} nfz={agg['nfz']} invalid={agg['invalid']} "
            f"worst_cpu={agg['worst_cpu_ms']:.0f}ms worst_tick={agg['worst_tick_ms']:.0f}ms "
            f"avg_deliv={agg['avg_delivered']:.1f}"
        )
        bad = [r for r in synthetic if r["crashes"] or r["nfz"] or r["invalid"] or r["fatal_error"] or r["draft_errors"]]
        if bad:
            print("  SAFETY / ERROR FLAGS:")
            for r in bad:
                print(
                    f"    seed={r['seed']} crashes={r['crashes']} nfz={r['nfz']} invalid={r['invalid']} "
                    f"draft={r['draft_errors'][:1]} fatal={r['fatal_error']}"
                )
    s = summarize(results)
    if public:
        p = s["public"]
        print(
            f"PUBLIC ROUND: {p['round']:.2f} (avg={p['avg']:.2f}, min={p['min']:.2f}) "
            f"crashes={p['crashes']} nfz={p['nfz']} invalid={p['invalid']} "
            f"worst_cpu={p['worst_cpu_ms']:.0f}ms worst_tick={p['worst_tick_ms']:.0f}ms"
        )
    if synthetic:
        y = s["synthetic"]
        print(
            f"SYNTHETIC ROUND: {y['round']:.2f} (avg={y['avg']:.2f}, min={y['min']:.2f}) "
            f"crashes={y['crashes']} nfz={y['nfz']} invalid={y['invalid']}"
        )


def compare_results(results: list[dict[str, Any]], base_results: list[dict[str, Any]]) -> dict[str, Any]:
    base_by_key = {(r["kind"], r["label"], r["seed"]): r for r in base_results}
    out: dict[str, Any] = {"public": {}, "synthetic": {}}
    for kind in ("public", "synthetic"):
        pairs = []
        for r in results:
            if r["kind"] != kind:
                continue
            key = (r["kind"], r["label"], r["seed"])
            b = base_by_key.get(key)
            if b is not None:
                pairs.append((r, b))
        if not pairs:
            continue
        diffs = [r["score"] - b["score"] for r, b in pairs]
        mean_diff = statistics.mean(diffs)
        se = (statistics.stdev(diffs) / math.sqrt(len(diffs))) if len(diffs) > 1 else 0.0
        wins = sum(1 for d in diffs if d > 1e-9)
        losses = sum(1 for d in diffs if d < -1e-9)
        ties = len(diffs) - wins - losses
        info = {
            "count": len(pairs),
            "mean_diff": round(mean_diff, 3),
            "stderr": round(se, 3),
            "wins": wins,
            "losses": losses,
            "ties": ties,
            "worst_diff": round(min(diffs), 3),
            "best_diff": round(max(diffs), 3),
            "new_crashes": sum(r["crashes"] - b["crashes"] for r, b in pairs),
            "new_nfz": sum(r["nfz"] - b["nfz"] for r, b in pairs),
            "new_invalid": sum(r["invalid"] - b["invalid"] for r, b in pairs),
            "new_worst_cpu_ms": round(max(r["cpu_ms"] for r, _ in pairs), 2),
            "new_worst_tick_ms": round(max(r["max_tick_ms"] for r, _ in pairs), 2),
        }
        if kind == "public":
            base_round = summarize([b for _, b in pairs])["public"]["round"]
            new_round = summarize([r for r, _ in pairs])["public"]["round"]
            info["round_diff"] = round(new_round - base_round, 3)
            info["base_round"] = base_round
            info["new_round"] = new_round
        else:
            base_agg = summarize([b for _, b in pairs])["synthetic"]
            new_agg = summarize([r for r, _ in pairs])["synthetic"]
            info["base_avg"] = base_agg["avg"]
            info["new_avg"] = new_agg["avg"]
            info["base_round"] = base_agg["round"]
            info["new_round"] = new_agg["round"]
        out[kind] = info
    return out


def print_comparison(cmp: dict[str, Any]) -> None:
    for kind in ("public", "synthetic"):
        info = cmp.get(kind)
        if not info:
            continue
        label = "PUBLIC" if kind == "public" else "SYNTHETIC"
        print(f"\nCOMPARE vs BASELINE ({label}, n={info['count']})")
        print(
            f"  mean diff={info['mean_diff']:+.2f}  stderr={info['stderr']:.2f}  "
            f"wins/losses/ties={info['wins']}/{info['losses']}/{info['ties']}  "
            f"worst={info['worst_diff']:+.2f}  best={info['best_diff']:+.2f}"
        )
        if kind == "public":
            print(f"  round: {info['base_round']:.2f} -> {info['new_round']:.2f} ({info['round_diff']:+.2f})")
        else:
            print(
                f"  avg: {info['base_avg']:.2f} -> {info['new_avg']:.2f} "
                f"(delta {info['new_avg'] - info['base_avg']:+.2f}); "
                f"round: {info['base_round']:.2f} -> {info['new_round']:.2f}"
            )
        print(
            f"  new crashes={info['new_crashes']:+d} nfz={info['new_nfz']:+d} invalid={info['new_invalid']:+d} "
            f"worst_cpu={info['new_worst_cpu_ms']:.0f}ms worst_tick={info['new_worst_tick_ms']:.0f}ms"
        )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Decode the Storm benchmark harness")
    parser.add_argument("--bot", default=str(ROOT / "bot.py"), help="Controller file to benchmark")
    parser.add_argument(
        "--suite",
        choices=("public", "tuning", "confirm", "all"),
        default="public",
        help="public = 4 scenarios; tuning = seeds 1000-1029; confirm = seeds 2000-2029; all = public + tuning",
    )
    parser.add_argument("--seeds", default=None, help="Comma-separated synthetic seeds (overrides suite seeds)")
    parser.add_argument("--jobs", type=int, default=4, help="Parallel worker processes")
    parser.add_argument("--verbose", action="store_true", help="Print per-seed synthetic rows")
    parser.add_argument("--save-json", default=None, help="Write raw results and summaries to JSON")
    parser.add_argument("--compare-json", default=None, help="Compare against a previously saved JSON file")
    args = parser.parse_args(argv)

    seeds = None
    if args.seeds:
        seeds = [int(s.strip()) for s in args.seeds.split(",") if s.strip()]
    tasks = build_tasks(str(Path(args.bot).resolve()), args.suite, seeds)
    t0 = time.perf_counter()
    results = run_tasks(tasks, args.jobs)
    elapsed = time.perf_counter() - t0
    print_results(results, verbose=args.verbose)
    print(f"\nElapsed: {elapsed:.1f}s ({len(results)} cases, jobs={args.jobs})")

    summaries = summarize(results)
    if args.compare_json:
        try:
            base = json.loads(Path(args.compare_json).read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            print(f"Could not read compare JSON: {exc}")
            return 2
        base_results = base.get("results", base)
        cmp = compare_results(results, base_results)
        print_comparison(cmp)
        summaries["comparison"] = cmp
    if args.save_json:
        payload = {"results": results, "summary": summaries, "bot": str(Path(args.bot).resolve())}
        Path(args.save_json).write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"Saved: {args.save_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
