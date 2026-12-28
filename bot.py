"""Decode the Storm controller: safety-checked execution + forecast layer inside SkyFleetController."""

from __future__ import annotations

import math

from skyfleet.helpers import (
    CHARGE_RATE_PER_TICK,
    DELIVERY_RADIUS,
    DIST_DRAIN_COEFF,
    DRONE_SPECS,
    HOVER_DRAIN,
    HUB_DOCK_RADIUS,
    NFZ_EXTRA_DRAIN,
    NFZ_SPEED_MULT,
    PERISHABLE_MIN_FRESHNESS,
    STORM_BATTERY_MULT,
    STORM_SPEED_MULT,
    STORM_WIND_COUPLING,
    WEIGHT_DRAIN_COEFF,
    WIND_DRIFT_FACTOR,
    WORK_WEIGHT_FLOOR,
    distance,
    in_nfz,
    in_storm,
    intersects_storm,
    segment_intersects_circle,
)

SURGE_WARN_TICKS = 10
SURGE_RAMP_TICKS = 5
DEADLINE_RISK_TICKS = 3
HAZARD_HORIZON = 100  # ticks of storm/wind/power timeline built each decide()
MAX_FLIGHT_TICKS = 80
LAUNCH_RESERVE = 0.10  # battery fraction that must remain when a mission is planned from a hub
NFZ_MARGIN = 6.0
STORM_MARGIN = 6.0
ARRIVAL_MARGIN = 0.01  # state coordinates are rounded to 1e-3
MAX_CANDIDATES = 6  # orders safety-checked per drone and tick


class SkyFleetController:
    """Greedy order choice behind forecast-driven safety checks."""

    PRIORITY_RANK = {"CRITICAL": 3, "URGENT": 2, "STANDARD": 1}
    PRIORITY_WEIGHT = {"CRITICAL": 4.0, "URGENT": 2.0, "STANDARD": 1.0}

    def __init__(self, config: dict) -> None:
        self.hubs = {h["id"]: h for h in config["hubs"]}
        self.hub_list = [dict(h) for h in config["hubs"]]
        self.map_size = float(config.get("map_size", 1000.0))
        self.max_ticks = int(config.get("max_ticks", 240))
        self.initial_storms = [dict(s) for s in config.get("initial_storms", [])]
        self.initial_hub_blackouts = [dict(b) for b in config.get("initial_hub_blackouts", [])]
        self.initial_recon_zones = [dict(z) for z in config.get("initial_recon_zones", [])]
        self._surge_tracker: dict[str, dict] = {}
        self._seek: dict[str, str] = {}  # drone id -> order id it is flying to pick up

    def select_fleet(self, config: dict) -> list[dict] | None:
        """Draft a balanced mix of SCOUT, RUNNER, and HEAVY within budget."""
        budget = int(config["fleet_budget"])
        max_size = int(config["max_fleet_size"])
        hub_ids = [h["id"] for h in config["hubs"]]
        pattern = ["RUNNER", "SCOUT", "HEAVY"]

        draft: list[dict] = []
        spent = 0
        idx = 0
        while len(draft) < max_size:
            dclass = pattern[idx % len(pattern)]
            cost = int(DRONE_SPECS[dclass]["cost"])
            if spent + cost <= budget:
                draft.append({"drone_class": dclass, "home_hub": hub_ids[idx % len(hub_ids)]})
                spent += cost
                idx += 1
            elif spent + int(DRONE_SPECS["SCOUT"]["cost"]) <= budget:
                draft.append({"drone_class": "SCOUT", "home_hub": hub_ids[idx % len(hub_ids)]})
                spent += int(DRONE_SPECS["SCOUT"]["cost"])
                idx += 1
            else:
                break
        return draft if draft else None

    def decide(self, state: dict) -> list[dict]:
        """Starter order choice, but every flight must be battery-safe through to a powered hub."""
        tick = int(state["tick"])
        hazards = self.forecast_hazards(state, HAZARD_HORIZON)
        orders = {o["id"]: o for o in state["orders"]}
        available = [o for o in state["orders"] if o["status"] == "AVAILABLE"]
        available_ids = {o["id"] for o in available}
        alive = {d["id"] for d in state["drones"] if not d["crashed"] and not d["cargo"]}
        # Keep each drone's pickup target until it is gone, so drones do not change course every tick.
        self._seek = {did: oid for did, oid in self._seek.items() if did in alive and oid in available_ids}
        claimed = set(self._seek.values())

        actions: list[dict] = []
        for drone in state["drones"]:
            if drone["crashed"]:
                continue
            if any(oid in orders for oid in drone["cargo"]):
                act = self._act_loaded(drone, orders, tick, hazards)
            else:
                act = self._act_empty(drone, available, claimed, tick, hazards)
            actions.append(self._guard_action(act, drone, orders, hazards["hubs"]))
        return actions

    # ------------------------------------------------------------------
    # Safety layer: hazard-aware flights and battery-gated actions
    # ------------------------------------------------------------------

    def _reserve(self, body: dict) -> float:
        return max(2.0, 0.05 * float(body["max_battery"]))

    def _body(self, drone: dict, **changes) -> dict:
        """Minimal mutable drone copy used by flight simulation."""
        keys = ("x", "y", "battery", "max_battery", "max_speed", "payload_weight", "drone_class")
        body = {k: drone[k] for k in keys}
        body.update(changes)
        return body

    def _dock(self, body: dict, hubs: list[dict]) -> dict | None:
        """Hub we are certainly docked at, allowing for observation rounding."""
        for h in hubs:
            if distance(body["x"], body["y"], h["x"], h["y"]) <= HUB_DOCK_RADIUS - ARRIVAL_MARGIN:
                return h
        return None

    def _obstacles(self, body: dict, tx: float, ty: float, tick: int, hazards: dict, avoid_storms: bool) -> list[tuple]:
        """Circles (x, y, radius) to route around, placed where they will be when the drone gets there."""
        x, y, speed = body["x"], body["y"], body["max_speed"]
        out: list[tuple] = []
        for z in hazards["nfz_known"]:
            zx, zy, core = float(z["x"]), float(z["y"]), float(z["radius"])
            r = core + NFZ_MARGIN
            d = distance(x, y, zx, zy)
            enter = tick + max(0.0, (d - r) / speed) - 2
            leave = tick + 1.5 * (d + r) / speed + 2
            td = distance(tx, ty, zx, zy)
            if td <= r:
                leave = tick + 1.2 * distance(x, y, tx, ty) / speed + 1  # stops inside: only the arrival matters
            if d <= core or z["start_tick"] > leave or z["end_tick"] < enter:
                continue
            if core < td <= r:
                r = max(core, td - 0.5)
            out.append((zx, zy, r if d > r else d * 0.9999, "nfz"))
        if avoid_storms:
            env_now = self._env_at(hazards, tick)["danger_storms"]
            for k, now in enumerate(env_now):
                d = distance(x, y, now["x"], now["y"])
                circles = [self._env_at(hazards, tick + int(d / speed))["danger_storms"][k]]
                if d <= now["radius"] + 2.0 * speed:
                    circles.append(now)
                for s in circles:
                    d = distance(x, y, s["x"], s["y"])
                    # A storm over the start or the target cannot be routed around.
                    if d <= s["radius"] or distance(tx, ty, s["x"], s["y"]) <= s["radius"]:
                        continue
                    r = min(s["radius"] + STORM_MARGIN, d * 0.9999, distance(tx, ty, s["x"], s["y"]) * 0.9999)
                    out.append((s["x"], s["y"], r, "storm"))
        return out

    def _pick_waypoint(self, x: float, y: float, tx: float, ty: float, speed: float, circles: list[tuple]) -> tuple | None:
        """Target itself if the line is clear, else the best clear tangent point; None if boxed in."""

        def clear(px: float, py: float) -> bool:
            return not any(segment_intersects_circle(x, y, px, py, c[0], c[1], c[2] - 0.01) for c in circles)

        if clear(tx, ty):
            return tx, ty
        best = None
        for cx, cy, r, _ in circles:
            d = distance(x, y, cx, cy)
            base = math.atan2(cy - y, cx - x)
            half = math.asin(min(1.0, r / d))
            length = max(speed, math.sqrt(max(0.0, d * d - r * r)))
            for side in (-1.0, 1.0):
                wx = x + length * math.cos(base + side * half)
                wy = y + length * math.sin(base + side * half)
                if not (5.0 <= wx <= self.map_size - 5.0 and 5.0 <= wy <= self.map_size - 5.0) or not clear(wx, wy):
                    continue
                cost = length + distance(wx, wy, tx, ty)
                if best is None or cost < best[0] - 1e-9:
                    best = (cost, wx, wy)
        return (best[1], best[2]) if best is not None else None

    def _steer(self, body: dict, tx: float, ty: float, tick: int, hazards: dict, avoid_storms: bool) -> tuple[float, float, bool]:
        """Wind-corrected MOVE target for this tick, and whether storms changed the route."""
        env = self._env_at(hazards, tick)
        circles = self._obstacles(body, tx, ty, tick, hazards, avoid_storms)
        way = self._pick_waypoint(body["x"], body["y"], tx, ty, body["max_speed"], circles) if circles else (tx, ty)
        deflected = way != (tx, ty) and any(c[3] == "storm" for c in circles)
        if way is None:
            nfz_only = [c for c in circles if c[3] == "nfz"]
            way = self._pick_waypoint(body["x"], body["y"], tx, ty, body["max_speed"], nfz_only) or (tx, ty)
        speed = body["max_speed"]
        # Same radii as _simulate_move uses in _fly, so the heading matches the simulated speed.
        if in_storm(body["x"], body["y"], env["danger_storms"]):
            speed *= STORM_SPEED_MULT
        if in_nfz(body["x"], body["y"], env["nfzs"]):
            speed *= NFZ_SPEED_MULT
        ax, ay = self.wind_corrected_target(body["x"], body["y"], way[0], way[1], speed, env["wind"])
        return ax, ay, deflected

    def _fly(self, body: dict, tx: float, ty: float, radius: float, tick: int, hazards: dict, reserve: float, avoid_storms: bool) -> dict:
        """Fly until within radius of the target. Fails on low battery, a new NFZ entry, or running out of ticks."""
        cur = dict(body)
        out = {"ok": False, "body": cur, "aim": None, "tick": tick, "nfz": 0, "deflected": False}
        for _ in range(MAX_FLIGHT_TICKS):
            if distance(cur["x"], cur["y"], tx, ty) <= radius:
                out["ok"] = True
                return out
            if out["tick"] >= self.max_ticks:
                return out
            env = self._env_at(hazards, out["tick"])
            ax, ay, deflected = self._steer(cur, tx, ty, out["tick"], hazards, avoid_storms)
            sim = self._simulate_move(cur, ax, ay, env["wind"], env["danger_storms"], env["nfzs"])
            if out["aim"] is None:
                out["aim"] = (ax, ay)
            out["deflected"] = out["deflected"] or deflected
            if sim["nfz_hit_id"] is not None:
                out["nfz"] += 1
                if not sim["nfz_start"]:
                    return out
            cur["battery"] -= sim["drain"]
            if cur["battery"] < reserve:
                return out
            cur["x"], cur["y"] = sim["new_x"], sim["new_y"]
            out["tick"] += 1
        return out

    def _flight(self, body: dict, tx: float, ty: float, radius: float, tick: int, hazards: dict, reserve: float) -> dict:
        """Best of routing around storms and flying through them (by battery left)."""
        around = self._fly(body, tx, ty, radius, tick, hazards, reserve, True)
        if not around["deflected"]:
            return around
        through = self._fly(body, tx, ty, radius, tick, hazards, reserve, False)
        if through["ok"] and (not around["ok"] or through["body"]["battery"] > around["body"]["battery"]):
            return through
        return around

    def _hub_ready_tick(self, hub_id: str, tick: int, hazards: dict) -> int:
        """First tick from `tick` on when the hub has power, using announced blackouts."""
        ready = tick
        for b in sorted(hazards["blackouts"], key=lambda q: int(q["start_tick"])):
            if b["hub_id"] == hub_id and int(b["start_tick"]) <= ready <= int(b["end_tick"]):
                ready = int(b["end_tick"]) + 1
        return ready

    def _best_hub(self, body: dict, tick: int, hazards: dict, reserve: float, need_power: bool = True, exclude: str | None = None) -> dict | None:
        """Reachable hub where charging can start soonest. With need_power, only hubs powered on arrival."""
        best = None
        for h in sorted(hazards["hubs"], key=lambda q: (distance(body["x"], body["y"], q["x"], q["y"]), q["id"])):
            if h["id"] == exclude:
                continue
            gap = max(0.0, distance(body["x"], body["y"], h["x"], h["y"]) - HUB_DOCK_RADIUS)
            if best is not None and tick + gap / (body["max_speed"] + 10.0) >= best["ready"]:
                continue
            flight = self._flight(body, h["x"], h["y"], HUB_DOCK_RADIUS - ARRIVAL_MARGIN, tick, hazards, reserve)
            if not flight["ok"]:
                continue
            ready = self._hub_ready_tick(h["id"], flight["tick"], hazards)
            if need_power and ready > flight["tick"]:
                continue
            if best is None or ready < best["ready"]:
                best = {**flight, "hub": h, "ready": ready}
        return best

    def _mission(self, body: dict, order: dict, tick: int, hazards: dict, launch: bool = True) -> dict:
        """Fly a loaded order to its drop, deliver before expiry, then reach a powered hub, all above reserve.

        Launching needs a bigger reserve than continuing: hazards can be announced mid-flight.
        """
        reserve = LAUNCH_RESERVE * body["max_battery"] if launch else self._reserve(body)
        flight = self._flight(body, order["x"], order["y"], DELIVERY_RADIUS - ARRIVAL_MARGIN, tick, hazards, reserve)
        out = {"ok": False, "aim": flight["aim"], "deliver_tick": flight["tick"], "nfz": flight["nfz"]}
        value = self.forecast_order_value(order, {"deliver_tick": flight["tick"]}, {})
        if not flight["ok"] or flight["tick"] >= self.max_ticks or value["classification"] == "missed":
            return out
        end = flight["body"]
        env = self._env_at(hazards, flight["tick"])
        drain, violation = self._stationary_drain(end["x"], end["y"], hazards["hubs"], env["danger_storms"], env["nfzs"], "deliver")
        end["battery"] -= drain
        end["payload_weight"] = max(0.0, end["payload_weight"] - order["weight"])
        if end["battery"] < reserve or violation:
            return out
        if flight["tick"] + 1 >= self.max_ticks:
            out["ok"] = True
            return out
        back = self._best_hub(end, flight["tick"] + 1, hazards, reserve)
        if back is not None:
            out["ok"] = True
            out["nfz"] += back["nfz"]
        return out

    def _move(self, drone: dict, aim: tuple | None, label: str) -> dict:
        if aim is None:
            return {"type": "IDLE", "drone_id": drone["id"], "debug_label": label}
        return {"type": "MOVE", "drone_id": drone["id"], "x": aim[0], "y": aim[1], "debug_label": label}

    def _act_loaded(self, drone: dict, orders: dict, tick: int, hazards: dict) -> dict:
        did = drone["id"]
        cargo = sorted((orders[oid] for oid in drone["cargo"] if oid in orders), key=lambda o: (o["deadline_tick"], o["id"]))
        body = self._body(drone)
        env = self._env_at(hazards, tick)
        for o in cargo:
            if distance(drone["x"], drone["y"], o["x"], o["y"]) <= DELIVERY_RADIUS - ARRIVAL_MARGIN / 2:
                drain, _ = self._stationary_drain(drone["x"], drone["y"], hazards["hubs"], env["danger_storms"], env["nfzs"], "deliver")
                if drone["battery"] > drain + 0.01 or drain == 0.0:
                    return {"type": "DELIVER", "drone_id": did, "order_id": o["id"], "debug_label": "deliver"}
        here = self._dock(drone, hazards["hubs"])
        for o in cargo:
            mission = self._mission(body, o, tick, hazards, launch=here is not None)
            if mission["ok"] and (here is None or mission["nfz"] == 0):
                return self._move(drone, mission["aim"], "to_drop")
        if here is not None:
            full = self._body(drone, battery=drone["max_battery"])
            ready = tick + self._charge_ticks(drone)
            if drone["battery"] < drone["max_battery"] - 0.01 and any(self._mission(full, o, ready, hazards)["ok"] for o in cargo):
                return self._recharge(drone, here, tick, hazards)
            return {"type": "UNLOAD", "drone_id": did, "hub_id": here["id"], "order_ids": [o["id"] for o in cargo], "debug_label": "unload_unsafe"}
        return self._divert(drone, tick, hazards, cargo)

    def _act_empty(self, drone: dict, available: list[dict], claimed: set[str], tick: int, hazards: dict) -> dict:
        did = drone["id"]
        here = self._dock(drone, hazards["hubs"])
        body = self._body(drone)
        full = self._body(drone, battery=drone["max_battery"])
        mine = self._seek.get(did)
        fits = [o for o in available if o["weight"] <= drone["max_payload"] and (o["id"] == mine or o["id"] not in claimed)]
        can_charge = drone["battery"] < drone["max_battery"] - 0.01

        # 1. Load the best local order this drone can finish safely, or charge for it.
        if here is not None:
            local = [o for o in fits if o["hub_id"] == here["id"]]
            local.sort(key=lambda o: (-self.PRIORITY_RANK.get(o["priority"], 1), -o["base_reward"], o["deadline_tick"], o["id"]))
            for o in local[:MAX_CANDIDATES]:
                loaded = {"payload_weight": o["weight"]}
                mission = self._mission({**body, **loaded}, o, tick + 1, hazards)
                if mission["ok"] and mission["nfz"] == 0:
                    self._seek.pop(did, None)
                    claimed.add(o["id"])
                    return {"type": "LOAD", "drone_id": did, "hub_id": here["id"], "order_ids": [o["id"]], "debug_label": f"load_{o['priority'][:4]}"}
                if can_charge and self._mission({**full, **loaded}, o, tick + 1 + self._charge_ticks(drone), hazards)["ok"]:
                    claimed.discard(self._seek.pop(did, None))
                    return self._recharge(drone, here, tick, hazards)

        # 2. Fly to a hub with an order this drone could then finish safely.
        remote = [o for o in fits if here is None or o["hub_id"] != here["id"]]
        remote.sort(
            key=lambda o: (
                o["id"] != mine,
                -self.PRIORITY_RANK.get(o["priority"], 1),
                -o["base_reward"],
                distance(drone["x"], drone["y"], self.hubs[o["hub_id"]]["x"], self.hubs[o["hub_id"]]["y"]),
                o["id"],
            )
        )
        flights: dict[str, dict] = {}
        for o in remote[:MAX_CANDIDATES]:
            hub = self.hubs[o["hub_id"]]
            if hub["id"] not in flights:
                flights[hub["id"]] = self._flight(body, hub["x"], hub["y"], HUB_DOCK_RADIUS - ARRIVAL_MARGIN, tick, hazards, self._reserve(body))
            flight = flights[hub["id"]]
            if not flight["ok"] or (here is not None and flight["nfz"]):
                continue
            arrived = {**flight["body"], "payload_weight": o["weight"]}
            start = flight["tick"] + 1
            ok = self._mission(arrived, o, start, hazards)["ok"]
            if not ok and self._hub_ready_tick(hub["id"], flight["tick"], hazards) == flight["tick"]:
                start += self._charge_ticks(arrived)
                ok = self._mission({**arrived, "battery": drone["max_battery"]}, o, start, hazards)["ok"]
            if ok:
                claimed.discard(mine)
                claimed.add(o["id"])
                self._seek[did] = o["id"]
                return self._move(drone, flight["aim"], f"seek_{hub['id']}")
        claimed.discard(self._seek.pop(did, None))

        # 3. Nothing safe to do: charge, park, or head for a hub.
        if here is not None:
            if can_charge:
                return self._recharge(drone, here, tick, hazards)
            return {"type": "IDLE", "drone_id": did, "debug_label": "idle"}
        return self._divert(drone, tick, hazards, [])

    def _charge_ticks(self, body: dict) -> int:
        return int(math.ceil(max(0.0, body["max_battery"] - body["battery"]) / CHARGE_RATE_PER_TICK))

    def _recharge(self, drone: dict, here: dict, tick: int, hazards: dict) -> dict:
        """Charge here, or during an outage move to a hub that can charge sooner."""
        ready = self._hub_ready_tick(here["id"], tick, hazards)
        if ready == tick:
            return {"type": "CHARGE", "drone_id": drone["id"], "hub_id": here["id"], "debug_label": "charge"}
        other = self._best_hub(self._body(drone), tick, hazards, self._reserve(drone), exclude=here["id"])
        if other is not None and other["nfz"] == 0 and other["ready"] < ready:
            return self._move(drone, other["aim"], "leave_outage")
        return {"type": "IDLE", "drone_id": drone["id"], "debug_label": "wait_power"}

    def _divert(self, drone: dict, tick: int, hazards: dict, cargo: list[dict]) -> dict:
        """Airborne with no safe job: reach a hub, relaxing the reserve only when nothing else works."""
        body = self._body(drone)
        for reserve, need_power in ((self._reserve(body), True), (self._reserve(body), False), (0.05, False)):
            hub = self._best_hub(body, tick, hazards, reserve, need_power)
            if hub is not None:
                return self._move(drone, hub["aim"], f"divert_{hub['hub']['id']}")
        # Danger radii assume the worst; a crash is certain otherwise, so retry with the expected storms.
        expected = {**hazards, "by_tick": {ft: {**env, "danger_storms": env["storms"]} for ft, env in hazards["by_tick"].items()}}
        hub = self._best_hub(body, tick, expected, 0.05, False)
        if hub is not None:
            return self._move(drone, hub["aim"], f"divert_{hub['hub']['id']}")
        for o in cargo:
            flight = self._flight(body, o["x"], o["y"], DELIVERY_RADIUS - ARRIVAL_MARGIN, tick, expected, 0.8)
            if flight["ok"]:
                return self._move(drone, flight["aim"], "last_drop")
        # An NFZ violation costs less than a crash.
        no_nfz = {**expected, "nfz_known": [], "by_tick": {ft: {**env, "nfzs": []} for ft, env in expected["by_tick"].items()}}
        toll = self._active_nfz_toll(hazards, tick)
        hub = self._best_hub({**body, "battery": max(0.0, body["battery"] - toll)}, tick, no_nfz, 0.05, False)
        if hub is not None:
            return self._move(drone, hub["aim"], f"escape_{hub['hub']['id']}")
        # Nothing is reachable as forecast: take the route that gets closest to a hub.
        best = None
        for h in hazards["hubs"]:
            for avoid in (True, False):
                flight = self._fly(body, h["x"], h["y"], HUB_DOCK_RADIUS - ARRIVAL_MARGIN, tick, no_nfz, 0.05, avoid)
                left = distance(flight["body"]["x"], flight["body"]["y"], h["x"], h["y"])
                if best is None or left < best[0]:
                    best = (left, flight["aim"])
        return self._move(drone, best[1], "emergency")

    def _active_nfz_toll(self, hazards: dict, tick: int) -> float:
        """Battery allowance for crossing an active NFZ (at most a few ticks inside)."""
        return 4.0 * NFZ_EXTRA_DRAIN if self._env_at(hazards, tick)["nfzs"] else 0.0

    def _guard_action(self, act: dict, drone: dict, orders: dict, hubs: list[dict]) -> dict:
        """Last check that the engine will accept the action; otherwise IDLE."""
        kind = act["type"]
        ok = kind == "IDLE"
        if kind == "MOVE":
            ok = all(math.isfinite(act[k]) and 0.0 <= act[k] <= self.map_size for k in ("x", "y"))
        elif kind == "DELIVER":
            o = orders.get(act["order_id"])
            ok = o is not None and o["id"] in drone["cargo"] and distance(drone["x"], drone["y"], o["x"], o["y"]) <= DELIVERY_RADIUS
        elif kind in ("CHARGE", "LOAD", "UNLOAD"):
            ok = self._hub_at(drone["x"], drone["y"], hubs, act["hub_id"]) is not None
            if kind == "LOAD":
                picks = [orders.get(oid) for oid in act["order_ids"]]
                ok = ok and all(o is not None and o["status"] == "AVAILABLE" and o["hub_id"] == act["hub_id"] for o in picks)
                ok = ok and drone["payload_weight"] + sum(o["weight"] for o in picks if o) <= drone["max_payload"] + 1e-6
            elif kind == "UNLOAD":
                ok = ok and all(oid in drone["cargo"] for oid in act["order_ids"])
        return act if ok else {"type": "IDLE", "drone_id": drone["id"], "debug_label": "guard_idle"}

    # ------------------------------------------------------------------
    # Forecast layer (all inside SkyFleetController)
    # ------------------------------------------------------------------

    # ---- small shared helpers ----

    def _hub_at(self, x: float, y: float, hubs: list[dict], hub_id: str | None = None) -> dict | None:
        if hub_id is not None:
            for h in hubs:
                if h.get("id") == hub_id:
                    if distance(x, y, h["x"], h["y"]) <= HUB_DOCK_RADIUS:
                        return h
                    return None
            return None
        for h in hubs:
            if distance(x, y, h["x"], h["y"]) <= HUB_DOCK_RADIUS:
                return h
        return None

    def _apply_battery_drain(self, battery: float, drain: float, x: float, y: float, hubs: list[dict]) -> tuple[float, bool]:
        insufficient = (battery + 1e-6) < drain
        new_battery = max(0.0, battery - drain)
        crashed = insufficient or (new_battery <= 0.0 and self._hub_at(x, y, hubs) is None)
        if crashed:
            new_battery = 0.0
        return new_battery, crashed

    def _stationary_drain(self, x: float, y: float, hubs: list[dict], storms: list[dict], active_nfzs: list[dict], kind: str) -> tuple[float, bool]:
        at_hub = self._hub_at(x, y, hubs) is not None
        if kind == "idle":
            if at_hub:
                return 0.0, False
            mult = STORM_BATTERY_MULT if in_storm(x, y, storms) else 1.0
            drain = HOVER_DRAIN * mult
            nfz_v = in_nfz(x, y, active_nfzs)
            if nfz_v:
                drain += NFZ_EXTRA_DRAIN
            return drain, nfz_v
        # deliver outside hub
        if at_hub:
            return 0.0, False
        mult = STORM_BATTERY_MULT if in_storm(x, y, storms) else 1.0
        drain = 0.3 * mult
        nfz_v = in_nfz(x, y, active_nfzs)
        if nfz_v:
            drain += NFZ_EXTRA_DRAIN
        return drain, nfz_v

    def _active_nfzs_at(self, state: dict, tick: int) -> list[dict]:
        out: list[dict] = []
        for z in state.get("no_fly_zones", []):
            start_t = z.get("start_tick")
            end_t = z.get("end_tick")
            if start_t is not None and end_t is not None:
                if int(start_t) <= tick <= int(end_t):
                    copy = dict(z)
                    copy["status"] = "ACTIVE"
                    out.append(copy)
            elif z.get("status", "ACTIVE") == "ACTIVE":
                out.append(dict(z))
        return out

    def _merged_blackouts(self, state: dict) -> list[dict]:
        by_id: dict[str, dict] = {}
        for b in self.initial_hub_blackouts:
            by_id[str(b.get("id"))] = dict(b)
        for b in state.get("hub_blackouts", []):
            by_id[str(b.get("id"))] = dict(b)
        return [by_id[k] for k in sorted(by_id.keys())]

    def _power_status_for(self, hub_id: str, tick: int, blackouts: list[dict]) -> str:
        for b in blackouts:
            if b.get("hub_id") != hub_id:
                continue
            st = int(b.get("start_tick", 0))
            en = int(b.get("end_tick", -1))
            if st <= tick <= en:
                return "OUTAGE"
        for b in blackouts:
            if b.get("hub_id") != hub_id:
                continue
            st = int(b.get("start_tick", 0))
            wn = int(b.get("warn_tick", st))
            if wn <= tick < st:
                return "WARNING"
        return "ONLINE"

    # ---- 1. wind_at ----

    def wind_at(self, state: dict, target_tick: int) -> tuple[float, float]:
        """Return (vx, vy) using change-point forecast entries, persisting last known wind."""
        cur_t = int(state.get("tick", 0))
        cur_wind = state.get("wind") or {"vx": 0.0, "vy": 0.0}
        if target_tick <= cur_t:
            return float(cur_wind.get("vx", 0.0)), float(cur_wind.get("vy", 0.0))
        best_tick = cur_t
        best_vx = float(cur_wind.get("vx", 0.0))
        best_vy = float(cur_wind.get("vy", 0.0))
        for entry in state.get("wind_forecast", []):
            et = int(entry.get("tick", cur_t))
            if best_tick < et <= target_tick:
                best_tick = et
                best_vx = float(entry.get("vx", 0.0))
                best_vy = float(entry.get("vy", 0.0))
        return best_vx, best_vy

    # ---- 2 & 3. storm position + surge radius forecast ----

    def _update_surge_tracker(self, storms: list[dict], tick: int) -> dict[str, dict]:
        """Infer surge start/end ticks. Call every tick; gaps are handled with the earliest possible start."""
        tracker: dict[str, dict] = {}
        for s in sorted(storms, key=lambda q: str(q.get("id", ""))):
            sid = str(s.get("id", ""))
            prev = self._surge_tracker.get(sid)
            if prev is not None and prev["last_tick"] == tick:
                tracker[sid] = prev
                continue
            status = str(s.get("surge_status", "CALM"))
            base = float(s.get("base_radius", s.get("radius", 0.0)))
            target = float(s.get("target_radius", base))
            rad = float(s.get("radius", base))
            prev_phase = prev["phase"] if prev is not None else None
            start_est = None
            end_est = None
            if status == "WARNING":
                if prev_phase == "CALM":
                    # Warning began in (last_tick, tick] and always lasts 10 ticks.
                    start_est = float(prev["last_tick"] + 1 + SURGE_WARN_TICKS)
                elif prev_phase == "WARNING":
                    start_est = prev["start_est"]
                # Still WARNING now, so the surge cannot start before the next tick.
                start_est = max(float(tick + 1), start_est if start_est is not None else 0.0)
            elif status == "SURGE":
                span = target - base
                ramp = round(SURGE_RAMP_TICKS * max(0.0, min(1.0, (rad - base) / span))) if span > 1e-9 else 0
                if prev_phase == "SURGE" and rad < prev["radius"] - 1e-9:
                    start_est = prev["start_est"]
                    end_est = float(tick + ramp)
                elif prev_phase == "SURGE" and (ramp >= SURGE_RAMP_TICKS or ramp == 0):
                    start_est = prev["start_est"]
                    end_est = prev["end_est"]
                else:
                    start_est = float(tick - ramp)
            tracker[sid] = {
                "phase": status,
                "last_tick": tick,
                "base": base,
                "target": target,
                "radius": rad,
                "start_est": start_est,
                "end_est": end_est,
            }
        self._surge_tracker = tracker
        return tracker

    def _surge_radius_at(self, info: dict, future_tick: int, cur_tick: int) -> tuple[float, float]:
        """Return (expected_radius, conservative_danger_radius) for a surge tracker entry."""
        phase = info.get("phase", "CALM")
        base = float(info.get("base", 0.0))
        target = float(info.get("target", base))
        if phase == "CALM":
            return base, base
        if phase == "WARNING":
            start = info.get("start_est")
            if start is None:
                start = float(cur_tick + 1)
            if future_tick < start:
                return base, target
            up = min(1.0, max(0.0, (float(future_tick) - float(start)) / 5.0))
            exp_rad = base + (target - base) * up
            return exp_rad, max(target, exp_rad)
        # SURGE
        start = info.get("start_est")
        end_est = info.get("end_est")
        if target <= base + 1e-9:
            exp_rad = base
        else:
            if start is None:
                up = 1.0
            else:
                up = min(1.0, max(0.0, (float(future_tick) - float(start)) / 5.0))
            if end_est is None:
                dn = 1.0
            else:
                dn = min(1.0, max(0.0, (float(end_est) - float(future_tick)) / 5.0))
            exp_rad = base + (target - base) * min(up, dn)
        exp_rad = max(base, exp_rad)
        return exp_rad, max(target, exp_rad)

    def forecast_storms(self, state: dict, horizon: int = 20) -> dict:
        """Forecast storm positions and surge radii for future ticks."""
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        requested_h = max(0, int(horizon))
        last_t = min(t + requested_h, max_ticks - 1)
        storms = state.get("storms")
        if storms is None:
            storms = self.initial_storms
        ordered = sorted([dict(s) for s in storms], key=lambda s: str(s.get("id", "")))
        tracker = self._update_surge_tracker(ordered, t)
        map_size = float(state.get("map_size", self.map_size))
        cur_wind = state.get("wind") or {"vx": 0.0, "vy": 0.0}
        wind_by_tick: dict[int, dict] = {
            t: {"vx": float(cur_wind.get("vx", 0.0)), "vy": float(cur_wind.get("vy", 0.0))}
        }
        snapshots: dict[int, list[dict]] = {}
        cur_snap: list[dict] = []
        for s in ordered:
            sid = str(s.get("id", ""))
            info = tracker[sid]
            rad = float(s.get("radius", info["base"]))
            if info["phase"] in ("WARNING", "SURGE"):
                danger_now = max(rad, float(info["target"]))
            else:
                danger_now = max(rad, float(info["base"]))
            cur_snap.append(
                {
                    "id": sid,
                    "x": float(s["x"]),
                    "y": float(s["y"]),
                    "vx": float(s.get("vx", 0.0)),
                    "vy": float(s.get("vy", 0.0)),
                    "radius": rad,
                    "danger_radius": danger_now,
                    "base_radius": float(info["base"]),
                    "surge_status": info["phase"],
                    "target_radius": float(info["target"]),
                }
            )
        snapshots[t] = cur_snap
        work: dict[str, dict] = {}
        for s in cur_snap:
            work[s["id"]] = {
                "x": s["x"],
                "y": s["y"],
                "vx": s["vx"],
                "vy": s["vy"],
            }
        for ft in range(t + 1, last_t + 1):
            wx, wy = self.wind_at(state, ft)
            wind_by_tick[ft] = {"vx": wx, "vy": wy}
            snap: list[dict] = []
            for sid in sorted(work.keys()):
                w = work[sid]
                nx = w["x"] + w["vx"] + STORM_WIND_COUPLING * wx
                ny = w["y"] + w["vy"] + STORM_WIND_COUPLING * wy
                nvx = w["vx"]
                nvy = w["vy"]
                if nx < 0.0:
                    nx = -nx
                    if nvx < 0.0:
                        nvx = -nvx
                elif nx > map_size:
                    nx = 2.0 * map_size - nx
                    if nvx > 0.0:
                        nvx = -nvx
                if ny < 0.0:
                    ny = -ny
                    if nvy < 0.0:
                        nvy = -nvy
                elif ny > map_size:
                    ny = 2.0 * map_size - ny
                    if nvy > 0.0:
                        nvy = -nvy
                nx = max(0.0, min(map_size, nx))
                ny = max(0.0, min(map_size, ny))
                info = tracker[sid]
                exp_rad, danger = self._surge_radius_at(info, ft, t)
                if info["phase"] == "CALM":
                    ph = "CALM"
                elif info["phase"] == "WARNING":
                    start = info.get("start_est")
                    if start is None:
                        start = float(t + 1)
                    ph = "WARNING" if float(ft) < float(start) else "SURGE"
                else:
                    ph = "SURGE"
                w["x"] = nx
                w["y"] = ny
                w["vx"] = nvx
                w["vy"] = nvy
                snap.append(
                    {
                        "id": sid,
                        "x": nx,
                        "y": ny,
                        "vx": nvx,
                        "vy": nvy,
                        "radius": exp_rad,
                        "danger_radius": danger,
                        "base_radius": float(info["base"]),
                        "surge_status": ph,
                        "target_radius": float(info["target"]),
                    }
                )
            snapshots[ft] = snap
        return {
            "start_tick": t,
            "end_tick": last_t,
            "horizon": last_t - t,
            "storms_by_tick": snapshots,
            "wind_by_tick": wind_by_tick,
            "surge": tracker,
        }

    # ---- 4. single-tick move simulation ----

    def _simulate_move(self, drone: dict, tx: float, ty: float, wind: dict, storms: list[dict], active_nfzs: list[dict]) -> dict:
        start_x = float(drone["x"])
        start_y = float(drone["y"])
        map_size = self.map_size
        storm_start = in_storm(start_x, start_y, storms)
        nfz_start = in_nfz(start_x, start_y, active_nfzs)
        eff_speed = float(drone["max_speed"])
        if storm_start:
            eff_speed *= STORM_SPEED_MULT
        if nfz_start:
            eff_speed *= NFZ_SPEED_MULT
        dx = float(tx) - start_x
        dy = float(ty) - start_y
        dist_to_target = math.hypot(dx, dy)
        wx = float(wind.get("vx", 0.0))
        wy = float(wind.get("vy", 0.0))
        if dist_to_target > 1e-6:
            step_len = min(dist_to_target, eff_speed)
            ux = dx / dist_to_target
            uy = dy / dist_to_target
            move_dx = ux * step_len + WIND_DRIFT_FACTOR * wx
            move_dy = uy * step_len + WIND_DRIFT_FACTOR * wy
        else:
            move_dx = WIND_DRIFT_FACTOR * wx
            move_dy = WIND_DRIFT_FACTOR * wy
        nx = max(0.0, min(map_size, start_x + move_dx))
        ny = max(0.0, min(map_size, start_y + move_dy))
        actual_dist = math.hypot(nx - start_x, ny - start_y)
        storm_hit = intersects_storm(start_x, start_y, nx, ny, storms)
        nfz_hit = None
        for z in active_nfzs:
            if z.get("status", "ACTIVE") != "ACTIVE":
                continue
            if segment_intersects_circle(start_x, start_y, nx, ny, float(z["x"]), float(z["y"]), float(z["radius"])):
                nfz_hit = z
                break
        spec = DRONE_SPECS.get(drone.get("drone_class", "SCOUT"), DRONE_SPECS["SCOUT"])
        base_drain = float(drone.get("base_drain", spec["base_drain"]))
        payload_weight = float(drone.get("payload_weight", 0.0))
        mult = STORM_BATTERY_MULT if storm_hit else 1.0
        drain = (base_drain + DIST_DRAIN_COEFF * actual_dist + WEIGHT_DRAIN_COEFF * payload_weight) * mult
        if nfz_hit is not None:
            drain += NFZ_EXTRA_DRAIN
        return {
            "start_x": start_x,
            "start_y": start_y,
            "new_x": nx,
            "new_y": ny,
            "actual_dist": actual_dist,
            "effective_speed": eff_speed,
            "storm_start": storm_start,
            "nfz_start": nfz_start,
            "storm_hit": storm_hit,
            "nfz_hit_id": nfz_hit.get("id") if nfz_hit is not None else None,
            "drain": drain,
        }

    # ---- 6. hub power timeline ----

    def forecast_hub_power(self, state: dict, horizon: int = 20) -> dict:
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        last_t = min(t + max(0, int(horizon)), max_ticks - 1)
        hubs = state.get("hubs") or self.hub_list
        hub_ids = sorted(str(h["id"]) for h in hubs)
        blackouts = self._merged_blackouts(state)
        status_by_tick: dict[int, dict] = {}
        current_map = {str(h["id"]): str(h.get("power_status", "ONLINE")) for h in hubs}
        for ft in range(t, last_t + 1):
            row: dict[str, str] = {}
            for hid in hub_ids:
                if ft == t:
                    row[hid] = current_map.get(hid, "ONLINE")
                else:
                    row[hid] = self._power_status_for(hid, ft, blackouts)
            status_by_tick[ft] = row
        return {
            "start_tick": t,
            "end_tick": last_t,
            "horizon": last_t - t,
            "status_by_tick": status_by_tick,
            "known_blackouts": blackouts,
        }

    # ---- combined hazard timeline + predicates ----

    def forecast_hazards(self, state: dict, horizon: int = 20) -> dict:
        """Combined per-tick timeline: wind, storms (expected + danger radius), active NFZs, hub power."""
        storms_fc = self.forecast_storms(state, horizon)
        power_fc = self.forecast_hub_power(state, horizon)
        by_tick: dict[int, dict] = {}
        for ft, storms in storms_fc["storms_by_tick"].items():
            by_tick[ft] = {
                "wind": storms_fc["wind_by_tick"][ft],
                "storms": storms,
                "danger_storms": self._danger_storms(storms),
                "nfzs": self._active_nfzs_at(state, ft),
                "hub_power": power_fc["status_by_tick"].get(ft, {}),
            }
        return {
            "start_tick": storms_fc["start_tick"],
            "end_tick": storms_fc["end_tick"],
            "by_tick": by_tick,
            "nfz_known": [dict(z) for z in state.get("no_fly_zones", [])],
            "blackouts": power_fc["known_blackouts"],
            "hubs": state.get("hubs") or self.hub_list,
        }

    def _danger_storms(self, storms: list[dict]) -> list[dict]:
        return [{**s, "radius": max(float(s["radius"]), float(s.get("danger_radius", s["radius"])))} for s in storms]

    def _env_at(self, hazards: dict, tick: int) -> dict:
        """Environment for a tick, holding the last forecast tick beyond the horizon."""
        return hazards["by_tick"][max(hazards["start_tick"], min(hazards["end_tick"], tick))]

    def storm_at(self, x: float, y: float, tick: int, hazards: dict, conservative: bool = True) -> bool:
        env = self._env_at(hazards, tick)
        return in_storm(x, y, env["danger_storms" if conservative else "storms"])

    def segment_hits_storm(self, p0: tuple, p1: tuple, tick: int, hazards: dict, conservative: bool = True) -> bool:
        env = self._env_at(hazards, tick)
        return intersects_storm(p0[0], p0[1], p1[0], p1[1], env["danger_storms" if conservative else "storms"])

    def wind_corrected_target(self, x: float, y: float, tx: float, ty: float, speed: float, wind: dict) -> tuple[float, float]:
        """MOVE target whose drifted displacement stays on the straight line to (tx, ty)."""
        wx = WIND_DRIFT_FACTOR * float(wind.get("vx", 0.0))
        wy = WIND_DRIFT_FACTOR * float(wind.get("vy", 0.0))
        ax, ay = tx - wx, ty - wy
        if math.hypot(ax - x, ay - y) > speed:
            dist = math.hypot(tx - x, ty - y)
            if dist <= 1e-9:
                return tx, ty
            ux, uy = (tx - x) / dist, (ty - y) / dist
            cross = -wx * uy + wy * ux
            if abs(cross) >= speed:
                return tx, ty
            along = math.sqrt(speed * speed - cross * cross)
            ax = x + along * ux + cross * uy
            ay = y + along * uy - cross * ux
        return max(0.0, min(self.map_size, ax)), max(0.0, min(self.map_size, ay))

    # ---- 7. charging pad / queue forecast ----

    def _allocate_pads(self, requests: list[dict], pads: int) -> set[str]:
        """Engine rule: every tick pads go to the lowest battery ratio, then drone id."""
        ranked = sorted(requests, key=lambda r: (r["battery"] / max(1e-9, r["max_battery"]), r["drone_id"]))
        return {r["drone_id"] for r in ranked[: max(0, pads)]}

    def forecast_charge_schedule(self, requests: list, state: dict) -> dict:
        """Simulate the pad queue tick by tick until each request reaches its target battery.

        Request keys: drone_id, optional hub_id, battery, max_battery, arrival_tick, target_battery.
        A drone stops requesting once it reaches its target.
        """
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        hubs = state.get("hubs") or self.hub_list
        hub_map = {str(h["id"]): h for h in hubs}
        drone_map = {str(d["id"]): d for d in state.get("drones", [])}
        blackouts = self._merged_blackouts(state)
        results: list[dict] = []
        queues: dict[str, list[dict]] = {}
        for req in requests:
            item = req if isinstance(req, dict) else {"drone_id": str(req)}
            did = str(item.get("drone_id", ""))
            drone = drone_map.get(did, {})
            battery = float(item["battery"] if item.get("battery") is not None else drone.get("battery", 0.0))
            cap = float(item["max_battery"] if item.get("max_battery") is not None else drone.get("max_battery", 0.0))
            target = min(cap, float(item["target_battery"])) if item.get("target_battery") is not None else cap
            arrival = max(t, int(item.get("arrival_tick", t)))
            hub_id = item.get("hub_id")
            if hub_id is None and drone:
                here = self._hub_at(float(drone["x"]), float(drone["y"]), hubs)
                hub_id = here["id"] if here is not None else None
            hub = hub_map.get(str(hub_id))
            deficit = max(0.0, target - battery)
            r = {
                "drone_id": did,
                "hub_id": str(hub_id) if hub_id is not None else None,
                "battery": battery,
                "max_battery": cap,
                "battery_ratio": battery / cap if cap > 0.0 else 0.0,
                "granted": False,
                "status": "NOT_AT_HUB",
                "gain_this_tick": 0.0,
                "ticks_to_full": int(math.ceil(deficit / CHARGE_RATE_PER_TICK - 1e-9)),
                "estimated_wait_ticks": None,
                "arrival_tick": arrival,
                "grant_ticks": [],
                "full_tick": None,
            }
            results.append(r)
            docked = bool(drone) and hub is not None and distance(drone["x"], drone["y"], hub["x"], hub["y"]) <= HUB_DOCK_RADIUS
            if drone.get("crashed", False):
                r["status"] = "CRASHED"
            elif hub is not None and (docked or arrival > t):
                r["status"] = "EN_ROUTE" if arrival > t else "FULL"
                if deficit <= 1e-9:
                    r["full_tick"] = arrival
                else:
                    queues.setdefault(str(hub["id"]), []).append(
                        {"drone_id": did, "battery": battery, "max_battery": cap, "target": target, "arrival": arrival, "result": r}
                    )
        for hid in sorted(queues):
            waiting = queues[hid]
            pads = int(hub_map[hid].get("charge_pads", 0))
            for ft in range(t, max_ticks):
                if not waiting:
                    break
                here_now = [q for q in waiting if q["arrival"] <= ft]
                outage = self._power_status_for(hid, ft, blackouts) == "OUTAGE"
                granted = set() if outage else self._allocate_pads(here_now, pads)
                for q in here_now:
                    r = q["result"]
                    if q["drone_id"] in granted:
                        gain = min(CHARGE_RATE_PER_TICK, q["max_battery"] - q["battery"])
                        q["battery"] += gain
                        r["grant_ticks"].append(ft)
                        if r["estimated_wait_ticks"] is None:
                            r["estimated_wait_ticks"] = ft - q["arrival"]
                        if q["battery"] >= q["target"] - 1e-9:
                            r["full_tick"] = ft + 1
                    if ft == t:
                        r["granted"] = q["drone_id"] in granted
                        r["gain_this_tick"] = gain if r["granted"] else 0.0
                        r["status"] = "NO_POWER" if outage else ("CHARGING" if r["granted"] else "WAITING_PAD")
                waiting = [q for q in waiting if q["result"]["full_tick"] is None]
        return {"tick": t, "results": results}

    # ---- 8. order value forecast ----

    def forecast_order_value(self, order: dict, mission_result: dict, state: dict) -> dict:
        """Reward forecast for one order. Accepts {deliver_tick, load_tick} or a forecast_drone_plan result."""
        oid = str(order.get("id"))
        if "delivered_ticks" in mission_result:
            deliver_raw = mission_result["delivered_ticks"].get(oid)
            load_tick = mission_result["load_ticks"].get(oid)
        else:
            deliver_raw = mission_result.get("deliver_tick")
            load_tick = mission_result.get("load_tick", mission_result.get("first_loaded_tick"))
        deadline = int(order.get("deadline_tick", 0))
        expire = int(order.get("expire_tick", 0))
        spawn = int(order.get("spawn_tick", 0))
        priority = str(order.get("priority", "STANDARD"))
        weight = float(self.PRIORITY_WEIGHT.get(priority, 1.0))
        decay_rate = float(order.get("decay_rate", 0.0)) if order.get("perishable", False) else 0.0
        first_loaded = order.get("first_loaded_tick")
        if first_loaded is None:
            first_loaded = load_tick
        out = {
            "order_id": order.get("id"),
            "deliver_tick": None,
            "load_tick": load_tick,
            "first_loaded_tick": first_loaded,
            "priority_weight": weight,
            "freshness": 0.0,
            "fresh_val": 0.0,
            "reward_credit": 0.0,
            "sla_credit": 0.0,
            "early_bonus_value": 0.0,
            "slack_frac": 0.0,
            "classification": "unknown",
            "on_time": False,
            "at_risk": True,
            "useful_work": 0.0,
            "deadline_tick": deadline,
            "expire_tick": expire,
            "spawn_tick": spawn,
        }
        if deliver_raw is None:
            return out
        deliver_tick = int(deliver_raw)
        freshness = 1.0
        if decay_rate > 0.0 and first_loaded is not None:
            freshness = max(PERISHABLE_MIN_FRESHNESS, 1.0 - decay_rate * max(0, deliver_tick - int(first_loaded)))
        fresh_val = float(order.get("base_reward", 0.0)) * weight * freshness
        out.update({"deliver_tick": deliver_tick, "freshness": freshness, "fresh_val": fresh_val, "classification": "missed"})
        if deliver_tick > expire:
            return out
        limit = expire
        if deliver_tick <= deadline:
            limit = deadline
            out.update({"classification": "on_time", "on_time": True, "reward_credit": fresh_val, "sla_credit": fresh_val})
            if priority in ("CRITICAL", "URGENT"):
                slack = max(0.0, min(1.0, (deadline - deliver_tick) / float(max(1, deadline - spawn))))
                out.update({"slack_frac": slack, "early_bonus_value": fresh_val * slack})
        else:
            out.update({"classification": "grace", "reward_credit": 0.5 * fresh_val})
        out["at_risk"] = limit - deliver_tick < DEADLINE_RISK_TICKS
        origin = self.hubs.get(order.get("origin_hub_id"))
        if origin is not None:
            trip = distance(origin["x"], origin["y"], float(order["x"]), float(order["y"]))
            out["useful_work"] = (float(order.get("weight", 0.0)) + WORK_WEIGHT_FLOOR) * trip
        return out

    def forecast_plan_value(self, plan: dict, state: dict) -> dict:
        """Totals and per-order values for everything a forecast_drone_plan result delivers."""
        values = [
            self.forecast_order_value(o, plan, state)
            for o in sorted(state.get("orders", []), key=lambda q: str(q["id"]))
            if str(o["id"]) in plan["delivered_ticks"]
        ]
        work = sum(v["useful_work"] for v in values)
        return {
            "orders": values,
            "reward_credit": sum(v["reward_credit"] for v in values),
            "sla_credit": sum(v["sla_credit"] for v in values),
            "early_bonus_value": sum(v["early_bonus_value"] for v in values),
            "useful_work": work,
            "work_per_battery": work / plan["energy_used"] if plan["energy_used"] > 1e-9 else 0.0,
        }

    # ---- 9. recon scan opportunities ----

    def _plan_zone_list(self, state: dict, tick_now: int) -> tuple[list[dict], set[str]]:
        state_zones = state.get("recon_zones") or []
        state_ids = {str(z.get("id")) for z in state_zones}
        merged: dict[str, dict] = {}
        for z in self.initial_recon_zones:
            merged[str(z.get("id"))] = dict(z)
        for z in state_zones:
            merged[str(z.get("id"))] = dict(z)
        out: list[dict] = []
        already_scanned: set[str] = set()
        for zid in sorted(merged.keys()):
            z = merged[zid]
            active_t = int(z.get("active_tick", 0))
            expire_t = int(z.get("expire_tick", -1))
            if expire_t < tick_now:
                continue
            if active_t <= tick_now <= expire_t and zid not in state_ids:
                already_scanned.add(zid)
                continue
            out.append(z)
        return out, already_scanned

    def _sweep_zones_at(self, zones: list[dict], scanned: set[str], tick: int, sx: float, sy: float, ex: float, ey: float, sensor_radius: float) -> list[str]:
        hits: list[str] = []
        for z in zones:
            zid = str(z.get("id"))
            if zid in scanned:
                continue
            active_t = int(z.get("active_tick", 0))
            expire_t = int(z.get("expire_tick", -1))
            if not (active_t <= tick <= expire_t):
                continue
            if segment_intersects_circle(sx, sy, ex, ey, float(z["x"]), float(z["y"]), sensor_radius):
                scanned.add(zid)
                hits.append(zid)
        return hits

    def forecast_scan_opportunities(self, state: dict, horizon: int | None = None) -> dict:
        """Earliest battery-safe scan per zone and drone, including the flight on to a powered hub.

        Default horizon covers every zone's opening plus a map crossing. A docked drone waits at
        its hub (0 drain) until it can arrive as the zone opens.
        """
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        zones, _ = self._plan_zone_list(state, t)
        if horizon is None:
            horizon = max([0] + [int(z.get("active_tick", 0)) - t for z in zones]) + MAX_FLIGHT_TICKS
        max_t = min(t + max(0, int(horizon)), max_ticks - 1)
        hazards = self.forecast_hazards(state, max(1, max_t - t))
        drones = sorted([d for d in state.get("drones", []) if not d.get("crashed", False)], key=lambda d: str(d["id"]))
        zone_results: list[dict] = []
        for z in zones:
            zx, zy = float(z["x"]), float(z["y"])
            active_t = int(z.get("active_tick", 0))
            expire_t = int(z.get("expire_tick", -1))
            per_drone: list[dict] = []
            for d in drones:
                body = self._body(d)
                sensor_r = float(d["sensor_radius"])
                docked = self._hub_at(body["x"], body["y"], hazards["hubs"]) is not None
                in_range = distance(body["x"], body["y"], zx, zy) <= sensor_r
                depart = t
                flight = self._flight(body, zx, zy, sensor_r, t, hazards, 0.0)
                if docked and not in_range and flight["ok"] and flight["tick"] - 1 < active_t:
                    depart = t + active_t - (flight["tick"] - 1)
                    flight = self._flight(body, zx, zy, sensor_r, depart, hazards, 0.0)
                if not flight["ok"]:
                    continue
                end = flight["body"]
                # The last MOVE scans during its own tick; otherwise the drone scans while stationary.
                scan_tick = max(active_t, t if in_range else flight["tick"] - 1)
                if scan_tick > min(expire_t, max_t):
                    continue
                waited = max(0, scan_tick + 1 - flight["tick"])
                for ft in range(flight["tick"], flight["tick"] + waited):
                    env = self._env_at(hazards, ft)
                    end["battery"] -= self._stationary_drain(end["x"], end["y"], hazards["hubs"], env["danger_storms"], env["nfzs"], "idle")[0]
                back = self._best_hub(end, scan_tick + 1, hazards, self._reserve(end)) if end["battery"] > 0.0 else None
                per_drone.append(
                    {
                        "drone_id": str(d["id"]),
                        "scan_tick": scan_tick,
                        "depart_tick": depart,
                        "detour_ticks": scan_tick - depart,
                        "detour_distance": max(0.0, distance(body["x"], body["y"], zx, zy) - sensor_r),
                        "energy": body["battery"] - (back["body"]["battery"] if back is not None else max(0.0, end["battery"])),
                        "battery_after_scan": max(0.0, end["battery"]),
                        "return_hub_id": back["hub"]["id"] if back is not None else None,
                        "feasible": back is not None and flight["nfz"] + back["nfz"] == 0,
                        "nfz_violations": flight["nfz"],
                        "sensor_radius": sensor_r,
                    }
                )
            per_drone.sort(key=lambda r: (not r["feasible"], r["scan_tick"], r["energy"], r["drone_id"]))
            best = per_drone[0] if per_drone and per_drone[0]["feasible"] else None
            zone_results.append(
                {
                    "zone_id": str(z.get("id")),
                    "x": zx,
                    "y": zy,
                    "active_tick": active_t,
                    "expire_tick": expire_t,
                    "hidden_order_count": int(z.get("hidden_order_count", 0)),
                    "zone_radius_visual_only": float(z.get("radius", 0.0)),
                    "earliest_drone_id": best["drone_id"] if best else None,
                    "earliest_scan_tick": best["scan_tick"] if best else None,
                    "earliest_detour_ticks": best["detour_ticks"] if best else None,
                    "earliest_detour_distance": best["detour_distance"] if best else None,
                    "per_drone": per_drone,
                }
            )
        return {"start_tick": t, "end_tick": max_t, "horizon": max_t - t, "zones": zone_results}

    # ---- 5. drone plan simulation ----

    def _charge_rivals(self, drone_id: str, state: dict, hubs: list[dict]) -> list[dict]:
        out: list[dict] = []
        for d in state.get("drones", []):
            if d["id"] == drone_id or d.get("crashed") or d.get("status") not in ("CHARGING", "WAITING_PAD", "NO_POWER"):
                continue
            hub = self._hub_at(d["x"], d["y"], hubs)
            if hub is not None:
                out.append({"drone_id": d["id"], "hub_id": hub["id"], "battery": d["battery"], "max_battery": d["max_battery"]})
        return out

    def forecast_drone_plan(
        self,
        drone: dict,
        actions: list,
        state: dict,
        horizon: int | None = None,
        storms_forecast: dict | None = None,
        conservative: bool = False,
        charge_rivals: list | None = None,
    ) -> dict:
        """Simulate a candidate action sequence for one drone tick by tick.

        conservative=True uses the danger radius of every storm (for safety checks).
        charge_rivals: other pad requests ({drone_id, hub_id, battery, max_battery, arrival_tick});
        defaults to drones already charging or waiting at a hub in this state.
        """
        t = int(state.get("tick", 0))
        remaining = max(0, int(state.get("max_ticks", self.max_ticks)) - t)
        n = min(len(actions) if horizon is None else max(0, int(horizon)), remaining)
        storms_fc = storms_forecast
        if storms_fc is None or (n > 0 and (t + n - 1) not in storms_fc["storms_by_tick"]):
            storms_fc = self.forecast_storms(state, max(1, n))
        blackouts = self._merged_blackouts(state)
        hubs = state.get("hubs") or self.hub_list
        spec = DRONE_SPECS.get(drone.get("drone_class", "SCOUT"), DRONE_SPECS["SCOUT"])
        cur = {
            "id": drone.get("id"),
            "drone_class": drone.get("drone_class", "SCOUT"),
            "x": float(drone.get("x", 0.0)),
            "y": float(drone.get("y", 0.0)),
            "battery": float(drone.get("battery", 0.0)),
            "max_battery": float(drone.get("max_battery", spec["max_battery"])),
            "max_speed": float(drone.get("max_speed", spec["max_speed"])),
            "max_payload": float(drone.get("max_payload", spec["max_payload"])),
            "sensor_radius": float(drone.get("sensor_radius", spec["sensor_radius"])),
            "payload_weight": float(drone.get("payload_weight", 0.0)),
            "cargo": list(drone.get("cargo", [])),
            "crashed": bool(drone.get("crashed", False)),
            "status": str(drone.get("status", "IDLE")),
        }
        # Only orders this plan can touch matter to the simulation.
        relevant = set(cur["cargo"])
        for act in actions:
            if isinstance(act, dict):
                relevant.add(str(act.get("order_id")))
                if isinstance(act.get("order_ids"), (list, tuple)):
                    relevant.update(str(q) for q in act["order_ids"])
        plan_orders = {str(o["id"]): dict(o) for o in state.get("orders", []) if str(o["id"]) in relevant}
        zones, scanned = self._plan_zone_list(state, t)
        rivals: list[dict] = []
        if any(isinstance(a, dict) and a.get("type") == "CHARGE" for a in actions):
            rivals = self._charge_rivals(cur["id"], state, hubs) if charge_rivals is None else [dict(r) for r in charge_rivals]
        reserve = self._reserve(cur)
        steps: list[dict] = []
        delivered_ticks: dict[str, int] = {}
        load_ticks: dict[str, int] = {}
        expired: list[str] = []
        failed: list[str] = []
        scanned_all: list[dict] = []
        charge_hubs: list[str] = []
        invalid = 0
        nfz_violations = 0
        energy_used = 0.0
        charge_ticks = 0
        charge_blocked = 0
        min_battery = cur["battery"]
        min_battery_tick = t
        below_reserve = False

        for i in range(n):
            if cur["crashed"]:
                break
            tick = t + i
            storms = storms_fc["storms_by_tick"][tick]
            if conservative:
                storms = self._danger_storms(storms)
            wx, wy = self.wind_at(state, tick)
            active_nfzs = self._active_nfzs_at(state, tick)
            for oid in sorted(plan_orders):
                o = plan_orders[oid]
                if o["status"] in ("AVAILABLE", "LOADED") and tick > int(o["expire_tick"]):
                    o["status"] = "EXPIRED"
                    if oid in cur["cargo"]:
                        cur["cargo"].remove(oid)
                        cur["payload_weight"] = max(0.0, round(cur["payload_weight"] - float(o["weight"]), 4))
                        expired.append(oid)
            act = actions[i] if i < len(actions) and isinstance(actions[i], dict) else {"type": "IDLE"}
            atype = str(act.get("type", "IDLE"))
            info = {
                "tick": tick, "action": atype, "scans": [], "delivered": [], "loaded": [],
                "unloaded": [], "charge_gain": 0.0, "nfz_violation": False, "invalid": 0,
            }
            sx, sy = cur["x"], cur["y"]
            drain = 0.0
            hub = None
            ids: list[str] = []
            ok = atype == "IDLE"
            if atype == "MOVE":
                ok = all(
                    isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and 0.0 <= v <= self.map_size
                    for v in (act.get("x"), act.get("y"))
                )
            elif atype in ("LOAD", "UNLOAD", "CHARGE"):
                hub = self._hub_at(cur["x"], cur["y"], hubs, str(act.get("hub_id")))
                ok = hub is not None
                if atype != "CHARGE" and ok:
                    raw_ids = act.get("order_ids")
                    ids = list(dict.fromkeys(str(q) for q in raw_ids)) if isinstance(raw_ids, (list, tuple)) else []
                    ok = bool(ids) and all(q in plan_orders and plan_orders[q]["status"] in ("AVAILABLE", "LOADED") for q in ids)
            elif atype == "DELIVER":
                oid = str(act.get("order_id"))
                o = plan_orders.get(oid)
                ok = (
                    o is not None and oid in cur["cargo"] and o["status"] == "LOADED"
                    and distance(cur["x"], cur["y"], float(o["x"]), float(o["y"])) <= DELIVERY_RADIUS
                )
            if not ok:
                info["invalid"] += 1

            if not ok or atype == "IDLE":
                drain, info["nfz_violation"] = self._stationary_drain(sx, sy, hubs, storms, active_nfzs, "idle")
                cur["status"] = "DOCKED" if self._hub_at(sx, sy, hubs) is not None else "HOVER"
            elif atype == "MOVE":
                sim = self._simulate_move(cur, float(act["x"]), float(act["y"]), {"vx": wx, "vy": wy}, storms, active_nfzs)
                cur["x"], cur["y"] = sim["new_x"], sim["new_y"]
                drain = sim["drain"]
                info["nfz_violation"] = sim["nfz_hit_id"] is not None
                cur["status"] = "MOVING"
            elif atype == "LOAD":
                for oid in ids:
                    o = plan_orders[oid]
                    w = float(o["weight"])
                    if (
                        o["status"] == "AVAILABLE" and str(o["hub_id"]) == str(hub["id"])
                        and cur["payload_weight"] + w <= cur["max_payload"] + 1e-6
                    ):
                        o["status"] = "LOADED"
                        if o.get("first_loaded_tick") is None:
                            o["first_loaded_tick"] = tick
                        load_ticks[oid] = tick
                        cur["cargo"].append(oid)
                        cur["payload_weight"] = round(cur["payload_weight"] + w, 4)
                        info["loaded"].append(oid)
                    else:
                        info["invalid"] += 1
                cur["status"] = "LOADING" if info["loaded"] else "DOCKED"
            elif atype == "UNLOAD":
                for oid in ids:
                    o = plan_orders[oid]
                    if oid in cur["cargo"]:
                        o["status"] = "AVAILABLE"
                        o["hub_id"] = hub["id"]
                        cur["cargo"].remove(oid)
                        cur["payload_weight"] = max(0.0, round(cur["payload_weight"] - float(o["weight"]), 4))
                        info["unloaded"].append(oid)
                    else:
                        info["invalid"] += 1
                cur["status"] = "UNLOADING" if info["unloaded"] else "DOCKED"
            elif atype == "DELIVER":
                drain, info["nfz_violation"] = self._stationary_drain(sx, sy, hubs, storms, active_nfzs, "deliver")
                # Engine refuses the delivery when the drain cannot be paid (the drone crashes below).
                if cur["battery"] + 1e-6 >= drain:
                    o["status"] = "DELIVERED"
                    cur["cargo"].remove(oid)
                    cur["payload_weight"] = max(0.0, round(cur["payload_weight"] - float(o["weight"]), 4))
                    delivered_ticks[oid] = tick
                    info["delivered"].append(oid)
                cur["status"] = "DELIVERING"

            # Pads are reassigned every tick among everyone requesting at the hub.
            charging_hub = str(hub["id"]) if ok and atype == "CHARGE" else None
            mine = {"drone_id": str(cur["id"]), "hub_id": charging_hub, "battery": cur["battery"], "max_battery": cur["max_battery"]}
            for h in hubs if rivals or charging_hub else []:
                hid = str(h["id"])
                queue = [r for r in rivals if str(r["hub_id"]) == hid and int(r.get("arrival_tick", t)) <= tick and r["battery"] < r["max_battery"] - 1e-9]
                if hid == charging_hub:
                    queue.append(mine)
                outage = (h.get("power_status") if tick == t else self._power_status_for(hid, tick, blackouts)) == "OUTAGE"
                granted = set() if outage else self._allocate_pads(queue, int(h.get("charge_pads", 0)))
                for r in queue:
                    if r["drone_id"] in granted:
                        r["battery"] = min(r["max_battery"], r["battery"] + CHARGE_RATE_PER_TICK)
                if hid == charging_hub:
                    if mine["drone_id"] in granted:
                        info["charge_gain"] = mine["battery"] - cur["battery"]
                        cur["battery"] = mine["battery"]
                        cur["status"] = "CHARGING"
                        charge_ticks += 1
                        if hid not in charge_hubs:
                            charge_hubs.append(hid)
                    else:
                        cur["status"] = "NO_POWER" if outage else "WAITING_PAD"
                        charge_blocked += 1

            if drain > 0.0:
                energy_used += drain
                cur["battery"], cur["crashed"] = self._apply_battery_drain(cur["battery"], drain, cur["x"], cur["y"], hubs)
                if cur["battery"] < min_battery:
                    min_battery, min_battery_tick = cur["battery"], tick
                below_reserve = below_reserve or cur["battery"] < reserve
            invalid += info["invalid"]
            nfz_violations += int(info["nfz_violation"])
            if cur["crashed"]:
                failed = list(cur["cargo"])
                cur.update({"status": "CRASHED", "cargo": [], "payload_weight": 0.0})
            else:
                info["scans"] = self._sweep_zones_at(zones, scanned, tick, sx, sy, cur["x"], cur["y"], cur["sensor_radius"])
                scanned_all.extend({"zone_id": zid, "tick": tick} for zid in info["scans"])
            steps.append(self._snapshot_step(cur, info))

        final_tick = t + len(steps) - 1 if steps else t
        return {
            "drone_id": cur["id"],
            "start_tick": t,
            "end_tick": final_tick,
            "ticks": steps,
            "final": {
                "tick": final_tick, "x": cur["x"], "y": cur["y"], "battery": cur["battery"],
                "payload_weight": cur["payload_weight"], "cargo": list(cur["cargo"]),
                "status": cur["status"], "crashed": cur["crashed"],
            },
            "feasible": not (cur["crashed"] or below_reserve or invalid or nfz_violations or expired),
            "reserve": reserve,
            "min_battery": min_battery,
            "min_battery_tick": min_battery_tick,
            "energy_used": energy_used,
            "charge_ticks": charge_ticks,
            "charge_blocked_ticks": charge_blocked,
            "charge_hubs": charge_hubs,
            "load_ticks": load_ticks,
            "delivered_ticks": delivered_ticks,
            "delivered_orders": list(delivered_ticks),
            "expired_orders": expired,
            "failed_orders": failed,
            "scanned_zones": scanned_all,
            "invalid_actions": invalid,
            "nfz_violations": nfz_violations,
            "crashed": cur["crashed"],
        }

    def _snapshot_step(self, cur: dict, step_info: dict) -> dict:
        out = dict(step_info)
        out["x"] = cur["x"]
        out["y"] = cur["y"]
        out["battery"] = cur["battery"]
        out["payload_weight"] = cur["payload_weight"]
        out["cargo"] = list(cur["cargo"])
        out["status"] = cur["status"]
        out["crashed"] = cur["crashed"]
        return out
