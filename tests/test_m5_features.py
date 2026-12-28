"""M5 tests: recon scouting, safe two-order batches, waiting out hazards, end-of-run hovering.

Run: python3 -B -m unittest tests.test_m5_features -v
"""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from bot import SkyFleetController  # noqa: E402
from skyfleet.engine import SimulationEngine  # noqa: E402


def play(name: str) -> tuple[SimulationEngine, list[dict]]:
    scenario = json.loads((ROOT / "scenarios" / f"{name}.json").read_text(encoding="utf-8-sig"))
    config = SimulationEngine(scenario, record_replay=False).get_init_config()
    draft = SkyFleetController(config).select_fleet(config)
    engine = SimulationEngine(scenario, record_replay=False, fleet_draft=draft)
    bot = SkyFleetController(engine.get_init_config())
    actions: list[dict] = []
    while engine.tick < engine.max_ticks:
        acts = bot.decide(engine.get_observation())
        actions.extend(acts)
        engine.step(acts)
    return engine, actions


def calm_hazards(ticks: int, nfzs: list[dict] | None = None) -> dict:
    env = {"wind": {"vx": 0.0, "vy": 0.0}, "storms": [], "danger_storms": [], "nfzs": nfzs or [], "hub_power": {}}
    return {"start_tick": 0, "end_tick": ticks, "by_tick": {t: env for t in range(ticks + 1)}, "hubs": [], "blackouts": [], "nfz_known": []}


class M5FeatureTests(unittest.TestCase):
    def test_recon_and_batches_are_used_cleanly(self):
        engine, actions = play("pub_03_cold_chain_surge")
        stats = engine.get_score()["stats"]
        self.assertEqual(stats["recon_scanned"], 1)
        self.assertTrue(any(str(a.get("debug_label", "")).startswith("recon_") for a in actions))
        self.assertTrue(any(a["type"] == "LOAD" and len(a["order_ids"]) == 2 for a in actions))
        self.assertEqual((stats["crashed_drones"], stats["nfz_violations"], stats["invalid_actions"]), (0, 0, 0))

    def test_hover_respects_battery_and_nfz(self):
        bot = SkyFleetController({})
        body = {"x": 500.0, "y": 500.0, "battery": 10.0, "max_battery": 100.0}
        self.assertIsNotNone(bot._hover(body, 0, 10, calm_hazards(60), 1.0))
        self.assertIsNone(bot._hover(body, 0, 40, calm_hazards(60), 1.0))
        zone = {"id": "N", "x": 500.0, "y": 500.0, "radius": 50.0, "status": "ACTIVE"}
        self.assertIsNone(bot._hover(body, 0, 3, calm_hazards(60, [zone]), 1.0))
        self.assertEqual(body["battery"], 10.0)

    def test_hover_finish_only_near_the_end(self):
        bot = SkyFleetController({})
        body = {"x": 500.0, "y": 500.0, "battery": 90.0, "max_battery": 100.0}
        hazards = calm_hazards(240)
        self.assertFalse(bot._can_finish_hovering(body, 100, hazards, 5.0))
        self.assertTrue(bot._can_finish_hovering(body, 230, hazards, 5.0))


if __name__ == "__main__":
    unittest.main()
