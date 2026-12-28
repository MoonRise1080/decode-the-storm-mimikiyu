"""Tests for M4 adaptive fleet drafting (`select_fleet`).

Run from the repository root:
    py -B -m unittest tests.test_m4_drafting -v
"""

from __future__ import annotations

import copy
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from bot import SkyFleetController  # noqa: E402
from skyfleet.engine import SimulationEngine  # noqa: E402
from skyfleet.validator import validate_fleet_draft  # noqa: E402

SCENARIO_DIR = ROOT / "scenarios"


def public_scenarios() -> dict[str, dict]:
    return {p.stem: json.loads(p.read_text(encoding="utf-8-sig")) for p in sorted(SCENARIO_DIR.glob("*.json"))}


def public_config(scenario: dict) -> dict:
    return SimulationEngine(scenario, record_replay=False).get_init_config()


def validate(draft, config: dict) -> list[str]:
    if draft is None:
        return []
    if type(draft) is not list:
        return [f"not a list: {type(draft).__name__}"]
    _, errs = validate_fleet_draft(
        draft,
        fleet_budget=int(config["fleet_budget"]),
        max_fleet_size=int(config["max_fleet_size"]),
        known_hub_ids={h["id"] for h in config["hubs"]},
    )
    return errs


def draft_cost(draft: list[dict], config: dict) -> int:
    specs = config["drone_specs"]
    return sum(int(specs[d["drone_class"]]["cost"]) for d in draft)


def class_counts(draft: list[dict]) -> dict[str, int]:
    return {
        "SCOUT": sum(1 for d in draft if d["drone_class"] == "SCOUT"),
        "RUNNER": sum(1 for d in draft if d["drone_class"] == "RUNNER"),
        "HEAVY": sum(1 for d in draft if d["drone_class"] == "HEAVY"),
    }


def anchor_recon_zone(config: dict) -> dict | None:
    zones = config.get("initial_recon_zones") or []
    if not zones:
        return None
    return sorted(
        zones,
        key=lambda z: (int(z.get("active_tick", 0)), -int(z.get("hidden_order_count", 0)), str(z.get("id", ""))),
    )[0]


class M4FleetDraftingTests(unittest.TestCase):
    def test_public_drafts_valid_deterministic_and_pure(self):
        bot = SkyFleetController({})
        for name, scenario in public_scenarios().items():
            config = public_config(scenario)
            before = copy.deepcopy(config)
            d1 = bot.select_fleet(copy.deepcopy(config))
            d2 = SkyFleetController({}).select_fleet(copy.deepcopy(config))
            self.assertEqual(config, before, f"{name}: select_fleet mutated config")
            self.assertIsInstance(d1, list, name)
            self.assertEqual(d1, d2, f"{name}: draft is not deterministic")
            self.assertEqual(validate(d1, config), [], f"{name}: invalid draft {d1}")
            self.assertGreaterEqual(len(d1), 1, name)
            self.assertLessEqual(len(d1), int(config["max_fleet_size"]), name)

    def test_public_draft_capability_and_budget_use(self):
        bot = SkyFleetController({})
        for name, scenario in public_scenarios().items():
            config = public_config(scenario)
            draft = bot.select_fleet(copy.deepcopy(config))
            self.assertIsInstance(draft, list, name)
            counts = class_counts(draft)
            # Public budgets (1000-1100) can always afford at least one HEAVY.
            self.assertGreaterEqual(counts["HEAVY"], 1, f"{name}: one HEAVY expected, got {counts}")
            self.assertLessEqual(counts["HEAVY"], 2, f"{name}: too many heavies {counts}")
            # Spend nearly all of the budget unless the fleet-size cap is reached.
            spent = draft_cost(draft, config)
            cheapest = min(int(s["cost"]) for s in config["drone_specs"].values())
            remaining = int(config["fleet_budget"]) - spent
            if len(draft) < int(config["max_fleet_size"]):
                self.assertLess(remaining, cheapest, f"{name}: left ${remaining} unused with room for a {cheapest} drone")
            # A balanced fleet should use more than one class on these budgets.
            self.assertGreaterEqual(sum(1 for v in counts.values() if v > 0), 2, f"{name}: unbalanced {counts}")

    def test_public_hub_spread_and_recon_scout_anchor(self):
        bot = SkyFleetController({})
        for name, scenario in public_scenarios().items():
            config = public_config(scenario)
            draft = bot.select_fleet(copy.deepcopy(config))
            self.assertIsInstance(draft, list, name)
            hub_ids = {h["id"] for h in config["hubs"]}
            used = {d["home_hub"] for d in draft}
            for hid in used:
                self.assertIn(hid, hub_ids, name)
            if len(draft) >= len(hub_ids):
                self.assertEqual(used, hub_ids, f"{name}: not every hub got a drone: {used}")
            zone = anchor_recon_zone(config)
            if zone is not None and class_counts(draft)["SCOUT"] > 0:
                hubs = config["hubs"]
                best_key = min(
                    ((h["x"] - zone["x"]) ** 2 + (h["y"] - zone["y"]) ** 2, str(h["id"])) for h in hubs
                )
                nearest_ids = {
                    str(h["id"])
                    for h in hubs
                    if (h["x"] - zone["x"]) ** 2 + (h["y"] - zone["y"]) ** 2 <= best_key[0] + 1e-9
                }
                scout_hubs = {d["home_hub"] for d in draft if d["drone_class"] == "SCOUT"}
                self.assertTrue(scout_hubs & nearest_ids, f"{name}: no SCOUT at recon-nearest hub {nearest_ids} (scouts {scout_hubs})")

    def test_odd_configs_always_valid(self):
        base_scenario = public_scenarios()["pub_03_cold_chain_surge"]
        base = public_config(base_scenario)
        bot = SkyFleetController({})

        # Tiny budget: nothing can be drafted; None is valid and uses default fleet.
        cfg = copy.deepcopy(base)
        cfg["fleet_budget"] = 40
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsNone(draft)

        # Exact cheapest drone budget.
        cfg = copy.deepcopy(base)
        cfg["fleet_budget"] = 80
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsInstance(draft, list)
        self.assertEqual(validate(draft, cfg), [])
        self.assertEqual(len(draft), 1)
        self.assertEqual(draft[0]["drone_class"], "SCOUT")

        # max_fleet_size = 1.
        cfg = copy.deepcopy(base)
        cfg["max_fleet_size"] = 1
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsInstance(draft, list)
        self.assertEqual(len(draft), 1)
        self.assertEqual(validate(draft, cfg), [])

        # Single hub.
        cfg = copy.deepcopy(base)
        cfg["hubs"] = [dict(cfg["hubs"][0])]
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsInstance(draft, list)
        self.assertEqual(validate(draft, cfg), [])
        self.assertTrue(all(d["home_hub"] == cfg["hubs"][0]["id"] for d in draft))

        # Many hubs, small budget, no recon zones / no blackouts.
        cfg = copy.deepcopy(base)
        hub_template = dict(cfg["hubs"][0])
        cfg["hubs"] = [
            {**hub_template, "id": f"HQ{i}", "x": 100.0 + 150.0 * i, "y": 100.0 + 120.0 * i}
            for i in range(6)
        ]
        cfg["fleet_budget"] = 240
        cfg["max_fleet_size"] = 3
        cfg["initial_recon_zones"] = []
        cfg["initial_hub_blackouts"] = []
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsInstance(draft, list)
        self.assertEqual(validate(draft, cfg), [])
        self.assertTrue(all(d["home_hub"] in {h["id"] for h in cfg["hubs"]} for d in draft))

        # Uses config drone_specs costs, not hardcoded tables.
        cfg = copy.deepcopy(base)
        cfg["drone_specs"] = copy.deepcopy(cfg["drone_specs"])
        cfg["drone_specs"]["SCOUT"]["cost"] = 200
        cfg["drone_specs"]["RUNNER"]["cost"] = 210
        cfg["drone_specs"]["HEAVY"]["cost"] = 250
        cfg["fleet_budget"] = 450
        cfg["max_fleet_size"] = 4
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsInstance(draft, list)
        self.assertEqual(validate(draft, cfg), [])
        self.assertLessEqual(draft_cost(draft, cfg), 450)

        # Renamed hubs and scenario metadata (no hardcoded public-map assumptions).
        cfg = copy.deepcopy(base)
        rename = {h["id"]: f"Z{i}" for i, h in enumerate(cfg["hubs"])}
        cfg["scenario_id"] = "renamed_test"
        cfg["biome"] = "custom_biome"
        cfg["hubs"] = [{**h, "id": rename[h["id"]], "x": 1000.0 - h["x"]} for h in cfg["hubs"]]
        for zone in cfg.get("initial_recon_zones", []):
            zone["x"] = 1000.0 - zone["x"]
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsInstance(draft, list)
        self.assertEqual(validate(draft, cfg), [])

        # No recon zones and blackout-heavy initial config still yields a valid draft.
        cfg = copy.deepcopy(base)
        cfg["initial_recon_zones"] = []
        cfg["hubs"] = [{**h, "charge_pads": 1} for h in cfg["hubs"]]
        cfg["initial_hub_blackouts"] = [
            {"id": f"B{i}", "hub_id": h["id"], "warn_tick": 10, "start_tick": 25, "end_tick": 65}
            for i, h in enumerate(cfg["hubs"])
        ]
        draft = bot.select_fleet(copy.deepcopy(cfg))
        self.assertIsInstance(draft, list)
        self.assertEqual(validate(draft, cfg), [])


if __name__ == "__main__":
    unittest.main()
