"""Regression tests for crashes / NFZ / invalid actions on generated maps (Q12).

Seed list is filled in once a failing synthetic map is reproduced and fixed;
every seed here must stay clean forever.

Run: py -B -m unittest tests.test_regressions -v
"""

from __future__ import annotations

import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from bot import SkyFleetController  # noqa: E402
from skyfleet.engine import SimulationEngine  # noqa: E402
from tests.test_forecasts import synthetic  # noqa: E402

# Synthetic seeds that previously crashed, violated an NFZ, or emitted invalid actions.
# Seed 1017: a HEAVY that delivered near (731, 223) got trapped between active NFZ N1,
# a hub inside active NFZ N0, and a surprise surge of storm S2; the old no-hub fallback
# flew a doomed NFZ-crossing path and crashed at tick 162 (reproduced with M3_K_SINGLE=2
# and with later widened scans).
REGRESSION_SEEDS: tuple[int, ...] = (1017,)


class _K2KnownCrashController(SkyFleetController):
    """Reproduces the original Q12 failure mode deterministically in the regression test."""

    M3_K_SINGLE = 2


def play_scenario(scenario: dict, controller_cls=SkyFleetController) -> tuple[SimulationEngine, dict]:
    config = SimulationEngine(scenario, record_replay=False).get_init_config()
    draft = controller_cls(config).select_fleet(config)
    engine = SimulationEngine(scenario, record_replay=False, fleet_draft=draft)
    bot = controller_cls(engine.get_init_config())
    while engine.tick < engine.max_ticks:
        engine.step(bot.decide(engine.get_observation()))
    return engine, engine.get_score()


class SyntheticRegressionTests(unittest.TestCase):
    def _assert_clean(self, seed: int, controller_cls=SkyFleetController) -> None:
        engine, score = play_scenario(synthetic(random.Random(seed)), controller_cls)
        crashed = [d["id"] for d in engine.drones if d["crashed"]]
        self.assertEqual(crashed, [], f"seed {seed} ({controller_cls.__name__}): crashed drones {crashed}")
        self.assertEqual(engine.nfz_violations, 0, f"seed {seed} ({controller_cls.__name__}): NFZ violations")
        self.assertEqual(engine.invalid_actions, 0, f"seed {seed} ({controller_cls.__name__}): invalid actions")
        self.assertTrue(score["total_score"] > 0.0, f"seed {seed} ({controller_cls.__name__}): zero score")

    def test_known_regression_seeds_are_clean_and_tracked(self):
        for seed in REGRESSION_SEEDS:
            self._assert_clean(seed)

    def test_seed_1017_original_k2_failure_mode_stays_fixed(self):
        # The K2 config used to crash D02_H at tick 162 and log 2 NFZ violations on seed 1017.
        self._assert_clean(1017, _K2KnownCrashController)

    def test_regression_list_has_seed(self):
        # Q12 gate: the known rare synthetic crash must be recorded here before M4 is done.
        self.assertGreaterEqual(len(REGRESSION_SEEDS), 1, "Add the reproduced Q12 crash seed to REGRESSION_SEEDS")


if __name__ == "__main__":
    unittest.main()
