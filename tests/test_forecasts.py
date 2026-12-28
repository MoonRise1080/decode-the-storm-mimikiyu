"""Compare bot.py forecasts and safety with the real engine.

Run from the repository root:  python3 -m unittest tests.test_forecasts -v
"""

from __future__ import annotations

import json
import math
import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bot import SkyFleetController  # noqa: E402
from skyfleet.engine import SimulationEngine  # noqa: E402

MAPS = {p.stem[:6]: json.loads(p.read_text()) for p in sorted((ROOT / "scenarios").glob("*.json"))}


def start(scenario: dict) -> tuple[SimulationEngine, SkyFleetController]:
    config = SimulationEngine(scenario, record_replay=False).get_init_config()
    draft = SkyFleetController(config).select_fleet(config)
    engine = SimulationEngine(scenario, record_replay=False, fleet_draft=draft)
    return engine, SkyFleetController(engine.get_init_config())


def copy_map(name: str) -> dict:
    return json.loads(json.dumps(MAPS[name]))


def synthetic(rng: random.Random) -> dict:
    """Public map with moved hubs/orders/hazards, stronger wind, extra surges and blackouts."""
    s = copy_map(rng.choice(sorted(MAPS)))
    s["fleet_budget"] = rng.choice([700, 900, 1000, 1100])
    for h in s["hubs"]:
        h["x"] = min(950.0, max(50.0, h["x"] + rng.uniform(-120, 120)))
        h["y"] = min(950.0, max(50.0, h["y"] + rng.uniform(-120, 120)))
        h["charge_pads"] = rng.randint(1, 3)
    for o in s["orders"]:
        o["x"], o["y"] = rng.uniform(20, 980), rng.uniform(20, 980)
    for w in s["wind_schedule"]:
        w["vx"], w["vy"] = rng.uniform(-22, 22), rng.uniform(-22, 22)
    s["storms"] = [
        {
            "id": f"S{i}", "x": rng.uniform(100, 900), "y": rng.uniform(100, 900),
            "vx": rng.uniform(-6, 6), "vy": rng.uniform(-6, 6), "radius": rng.uniform(60, 95),
            "surges": [
                {"warn_tick": a - 10, "start_tick": a, "end_tick": a + 45, "surge_radius": 125.0}
                for a in (rng.randint(20, 80), rng.randint(140, 180))
            ],
        }
        for i in range(rng.randint(1, 3))
    ]
    s["no_fly_zones"] = []
    for i in range(rng.randint(1, 4)):
        a = rng.randint(15, 150)
        s["no_fly_zones"].append(
            {"id": f"N{i}", "x": rng.uniform(100, 900), "y": rng.uniform(100, 900), "radius": rng.uniform(60, 95),
             "warn_tick": a - 15, "start_tick": a, "end_tick": a + 65}
        )
    s["hub_blackouts"] = []
    for i, h in enumerate(s["hubs"][:-1]):
        a = rng.randint(20, 160)
        s["hub_blackouts"].append({"id": f"B{i}", "hub_id": h["id"], "warn_tick": a - 15, "start_tick": a, "end_tick": a + 40})
    return s


class EnvironmentForecast(unittest.TestCase):
    def test_storms_and_power_match_engine(self):
        for name in MAPS:
            engine, bot = start(MAPS[name])
            states, forecasts = {}, []
            while engine.tick < engine.max_ticks:
                st = engine.get_observation()
                states[engine.tick] = st
                forecasts.append((st, bot.forecast_hazards(st, 20)))
                engine.step([])
            for st, fc in forecasts:
                now = {s["id"]: s["surge_status"] for s in st["storms"]}
                known = {b["hub_id"] for b in st["hub_blackouts"]}
                for ft, env in fc["by_tick"].items():
                    real = {s["id"]: s for s in states[ft]["storms"]}
                    for s in env["storms"]:
                        self.assertLess(math.hypot(s["x"] - real[s["id"]]["x"], s["y"] - real[s["id"]]["y"]), 0.05)
                        if now[s["id"]] == "WARNING" and real[s["id"]]["surge_status"] == "SURGE" and ft - st["tick"] <= 15:
                            self.assertAlmostEqual(s["radius"], real[s["id"]]["radius"], delta=0.05)
                        if now[s["id"]] != "CALM":
                            self.assertGreaterEqual(s["danger_radius"] + 0.05, real[s["id"]]["radius"])
                    for h in states[ft]["hubs"]:
                        if h["id"] in known:
                            self.assertEqual(env["hub_power"][h["id"]] == "OUTAGE", h["power_status"] == "OUTAGE")

    def test_surge_start_with_gaps_and_unknown_warning(self):
        engine, bot = start(MAPS["pub_02"])  # S1 warns at 60 and surges at 70
        while engine.tick <= 85:
            if engine.tick % 10 == 5:
                est = bot.forecast_storms(engine.get_observation(), 5)["surge"]["S1"]["start_est"]
                if engine.tick == 65:
                    self.assertTrue(65 < est <= 70, est)
                elif engine.tick >= 75:
                    self.assertEqual(est, 70)
            engine.step([])
        s = copy_map("pub_01")
        s["storms"][0]["surges"] = [{"warn_tick": -2, "start_tick": 8, "end_tick": 40, "surge_radius": 108.0}]
        engine, bot = start(s)
        for _ in range(39):
            info = bot.forecast_storms(engine.get_observation(), 3)["surge"]["S1"]
            if engine.tick < 8:
                self.assertEqual(info["start_est"], engine.tick + 1)
            else:
                self.assertEqual(info["start_est"], 8)
            if engine.tick >= 36:
                self.assertEqual(info["end_est"], 40)
            engine.step([])


class PlanForecast(unittest.TestCase):
    def test_random_plans_match_engine(self):
        """All six actions, valid and invalid, with cargo expiry."""
        rng = random.Random(7)
        compared = delivered = expired = invalid = 0
        for trial in range(400):
            engine, bot = start(MAPS[rng.choice(sorted(MAPS))])
            for _ in range(rng.randrange(0, 180)):
                st = engine.get_observation()
                bot.forecast_storms(st, 0)
                engine.step([])
            d = rng.choice(engine.drones)
            local = [o for o in engine.get_observation()["orders"] if o["hub_id"] == engine._is_at_hub(d)["id"] and o["weight"] <= d["max_payload"]]
            d["battery"] = rng.uniform(0.2, 1.0) * d["max_battery"]
            hub_id = engine._is_at_hub(d)["id"]
            acts = [{"type": "CHARGE", "hub_id": hub_id}] * rng.randint(0, 3)
            tx, ty = rng.uniform(0, 1000), rng.uniform(0, 1000)
            if local:
                o = rng.choice(local)
                acts.append({"type": "LOAD", "hub_id": hub_id, "order_ids": [o["id"], o["id"]]})
                if rng.random() < 0.2:
                    acts.append({"type": "UNLOAD", "hub_id": hub_id, "order_ids": [o["id"]]})
                tx, ty = o["x"], o["y"]
            acts += [{"type": "MOVE", "x": tx, "y": ty}] * rng.randint(1, 30)
            if local:
                acts += [{"type": "DELIVER", "order_id": o["id"]}] * 2
            acts += [{"type": "IDLE"}] * rng.randint(0, 25)
            st = engine.get_observation()
            me = next(q for q in st["drones"] if q["id"] == d["id"])
            plan = bot.forecast_drone_plan(me, acts, st)
            inv0, nfz0, used0 = engine.invalid_actions, engine.nfz_violations, engine.total_battery_used
            calm = True
            for step, act in zip(plan["ticks"], acts):
                # Surges, NFZs and wind that were not announced when the plan was made cannot be predicted.
                now = engine.get_observation()
                calm = calm and {z["id"] for z in now["no_fly_zones"]} <= {z["id"] for z in st["no_fly_zones"]}
                calm = calm and all(a["surge_status"] == "CALM" or b["surge_status"] != "CALM" for a, b in zip(now["storms"], st["storms"]))
                wind = (now["wind"]["vx"], now["wind"]["vy"])
                if calm and bot.wind_at(st, now["tick"]) != wind:
                    self.assertGreater(now["tick"], st["tick"] + 20)  # beyond the visible wind forecast
                    calm = False
                # The state never says when a surge ends, so a plan made during one can be wrong afterwards.
                for real, seen in zip(now["storms"], st["storms"]):
                    if seen["surge_status"] != "CALM" and real["surge_status"] != "WARNING" and now["tick"] > st["tick"] + 5:
                        calm = calm and (real["surge_status"] == "SURGE" and abs(real["radius"] - real["target_radius"]) < 0.01)
                if not calm:
                    break
                engine.step([{**act, "drone_id": d["id"]}])
                self.assertAlmostEqual(step["x"], d["x"], delta=0.05)
                self.assertAlmostEqual(step["battery"], d["battery"], delta=0.05)
                self.assertEqual(step["crashed"], d["crashed"])
                self.assertEqual(step["status"], d["status"])
            if calm:
                compared += 1
                self.assertEqual(plan["invalid_actions"], engine.invalid_actions - inv0)
                self.assertEqual(plan["nfz_violations"], engine.nfz_violations - nfz0)
                self.assertAlmostEqual(plan["energy_used"], engine.total_battery_used - used0, delta=0.1)
                for oid, tick in plan["delivered_ticks"].items():
                    self.assertEqual(engine._order_map[oid]["delivered_tick"], tick)
                    delivered += 1
                expired += len(plan["expired_orders"])
                invalid += plan["invalid_actions"]
        for count in (compared - 150, delivered - 20, expired, invalid):
            self.assertGreater(count, 0, (compared, delivered, expired, invalid))

    def test_short_storm_forecast_is_extended(self):
        engine, bot = start(MAPS["pub_02"])
        st = engine.get_observation()
        acts = [{"type": "MOVE", "x": 500.0, "y": 500.0}] * 30
        short = bot.forecast_drone_plan(st["drones"][0], acts, st, storms_forecast=bot.forecast_storms(st, 5))
        self.assertEqual(short, bot.forecast_drone_plan(st["drones"][0], acts, st))

    def test_plan_result_feeds_order_value(self):
        engine, bot = start(MAPS["pub_01"])
        d = engine.drones[0]
        o = next(q for q in engine._all_orders if q["status"] == "AVAILABLE" and q["weight"] <= d["max_payload"])
        o["x"], o["y"], o["hub_id"] = d["x"], d["y"], engine._is_at_hub(d)["id"]
        st = engine.get_observation()
        acts = [{"type": "LOAD", "hub_id": o["hub_id"], "order_ids": [o["id"]]}, {"type": "DELIVER", "order_id": o["id"]}]
        plan = bot.forecast_drone_plan(st["drones"][0], acts, st)
        self.assertTrue(plan["feasible"])
        value = bot.forecast_plan_value(plan, st)
        self.assertEqual(value["orders"][0]["classification"], "on_time")
        self.assertGreater(value["reward_credit"], 0)


class ChargeForecast(unittest.TestCase):
    def test_queue_matches_engine_through_blackout(self):
        s = copy_map("pub_03")
        hub = next(h for h in s["hubs"] if h["charge_pads"] == 1)
        s["hub_blackouts"] = [{"id": "B", "hub_id": hub["id"], "warn_tick": 0, "start_tick": 6, "end_tick": 12}]
        engine, bot = start(s)
        drones = engine.drones[:3]
        for d, battery in zip(drones, (20.0, 30.0, 40.0)):
            d.update(x=hub["x"], y=hub["y"], battery=battery)
        st = engine.get_observation()
        requests = [{"drone_id": d["id"], "hub_id": hub["id"]} for d in drones]
        got = {r["drone_id"]: r for r in bot.forecast_charge_schedule(requests, st)["results"]}
        rivals = [{**r, "battery": d["battery"], "max_battery": d["max_battery"]} for r, d in zip(requests[:2], drones)]
        plan = bot.forecast_drone_plan(st["drones"][2], [{"type": "CHARGE", "hub_id": hub["id"]}] * 20, st, charge_rivals=rivals)
        grants, full = {d["id"]: [] for d in drones}, {}
        while len(full) < 3:
            tick = engine.tick
            engine.step([{"type": "CHARGE", **r} for r in requests if r["drone_id"] not in full])
            for d in drones:
                if d["id"] not in full and d["status"] == "CHARGING":
                    grants[d["id"]].append(tick)
                if d["battery"] >= d["max_battery"] - 1e-6:
                    full.setdefault(d["id"], engine.tick)
        for d in drones:
            self.assertEqual(got[d["id"]]["grant_ticks"], grants[d["id"]])
            self.assertEqual(got[d["id"]]["full_tick"], full[d["id"]])
        third = [q["tick"] for q in plan["ticks"] if q["charge_gain"] > 0]
        self.assertEqual(third, [q for q in grants[drones[2]["id"]] if q < 20])

    def test_far_drone_is_not_charging(self):
        engine, bot = start(MAPS["pub_01"])
        st = engine.get_observation()
        d = st["drones"][0]
        far = max(st["hubs"], key=lambda h: math.dist((h["x"], h["y"]), (d["x"], d["y"])))
        r = bot.forecast_charge_schedule([{"drone_id": d["id"], "hub_id": far["id"], "battery": 10.0}], st)["results"][0]
        self.assertEqual(r["status"], "NOT_AT_HUB")


class ScanForecast(unittest.TestCase):
    def test_finds_zone_at_tick_zero_and_respects_battery(self):
        for name in ("pub_02", "pub_03", "pub_04"):
            engine, bot = start(MAPS[name])
            zone = bot.forecast_scan_opportunities(engine.get_observation())["zones"][0]
            self.assertIsNotNone(zone["earliest_drone_id"])
            self.assertEqual(zone["earliest_scan_tick"], zone["active_tick"])
            best = zone["per_drone"][0]
            for r in zone["per_drone"]:
                if r["feasible"] and r["scan_tick"] == best["scan_tick"]:
                    self.assertLessEqual(best["energy"], r["energy"])
            for d in engine.drones:
                d["battery"] = 5.0
            zone = bot.forecast_scan_opportunities(engine.get_observation())["zones"][0]
            self.assertIsNone(zone["earliest_drone_id"])


class ControllerSafety(unittest.TestCase):
    def play(self, scenario: dict) -> SimulationEngine:
        engine, bot = start(scenario)
        while engine.tick < engine.max_ticks:
            engine.step(bot.decide(engine.get_observation()))
        return engine

    def test_public_maps_are_clean(self):
        for name in MAPS:
            engine = self.play(MAPS[name])
            self.assertEqual([d["id"] for d in engine.drones if d["crashed"]], [], name)
            self.assertEqual((engine.nfz_violations, engine.invalid_actions), (0, 0), name)

    def test_synthetic_maps(self):
        """Harsher than the public maps. A rare crash is possible on other seeds; these must stay clean."""
        nfz = 0
        for seed in range(20):
            engine = self.play(synthetic(random.Random(seed)))
            self.assertEqual([d["id"] for d in engine.drones if d["crashed"]], [], seed)
            self.assertEqual(engine.invalid_actions, 0, seed)
            nfz += engine.nfz_violations
        self.assertEqual(nfz, 0)


if __name__ == "__main__":
    unittest.main()
