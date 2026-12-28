"""Decode the Storm controller: starter execution + forecast layer inside SkyFleetController."""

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
    distance,
    in_nfz,
    in_storm,
    intersects_storm,
    nearest_hub,
    segment_intersects_circle,
)


class SkyFleetController:
    """Greedy baseline execution with map-agnostic forecast helpers inside the controller."""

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
        actions: list[dict] = []
        orders = {o["id"]: o for o in state["orders"]}
        available = [o for o in state["orders"] if o["status"] == "AVAILABLE"]
        claimed: set[str] = set()

        for drone in state["drones"]:
            if drone["crashed"]:
                continue
            did = drone["id"]
            dx, dy = drone["x"], drone["y"]
            here = nearest_hub(dx, dy, state["hubs"])
            at_hub = distance(dx, dy, here["x"], here["y"]) <= HUB_DOCK_RADIUS

            # 1. Deliver loaded cargo before accepting new orders
            if drone["cargo"]:
                target = orders.get(drone["cargo"][0])
                if target:
                    if distance(dx, dy, target["x"], target["y"]) <= DELIVERY_RADIUS:
                        actions.append({"type": "DELIVER", "drone_id": did, "order_id": target["id"], "debug_label": "deliver"})
                    else:
                        actions.append({"type": "MOVE", "drone_id": did, "x": target["x"], "y": target["y"], "debug_label": "to_drop"})
                    continue

            # 2. Naive fixed battery threshold: return and charge below 40
            if drone["battery"] < 40.0:
                if at_hub:
                    actions.append({"type": "CHARGE", "drone_id": did, "hub_id": here["id"], "debug_label": "charge"})
                else:
                    actions.append({"type": "MOVE", "drone_id": did, "x": here["x"], "y": here["y"], "debug_label": "rtb_charge"})
                continue

            # 3. Load the highest-priority order waiting at the current hub
            if at_hub:
                local = [
                    o for o in available
                    if o["hub_id"] == here["id"]
                    and o["id"] not in claimed
                    and o["weight"] <= drone["max_payload"]
                ]
                if local:
                    best = max(local, key=lambda o: (self.PRIORITY_RANK.get(o["priority"], 1), o["base_reward"], -o["deadline_tick"]))
                    claimed.add(best["id"])
                    actions.append({"type": "LOAD", "drone_id": did, "hub_id": here["id"], "order_ids": [best["id"]], "debug_label": f"load_{best['priority'][:4]}"})
                    continue

            # 4. Fly to a hub that has available orders that fit this drone class
            candidates = [o for o in available if o["id"] not in claimed and o["weight"] <= drone["max_payload"]]
            if candidates:
                best = max(
                    candidates,
                    key=lambda o: (
                        self.PRIORITY_RANK.get(o["priority"], 1),
                        o["base_reward"],
                        -distance(dx, dy, self.hubs[o["hub_id"]]["x"], self.hubs[o["hub_id"]]["y"]),
                    ),
                )
                hub = self.hubs[best["hub_id"]]
                claimed.add(best["id"])
                actions.append({"type": "MOVE", "drone_id": did, "x": hub["x"], "y": hub["y"], "debug_label": f"seek_{hub['id']}"})
            elif at_hub and drone["battery"] < drone["max_battery"]:
                actions.append({"type": "CHARGE", "drone_id": did, "hub_id": here["id"], "debug_label": "top_up"})
            elif not at_hub:
                actions.append({"type": "MOVE", "drone_id": did, "x": here["x"], "y": here["y"], "debug_label": "idle_rtb"})
            else:
                actions.append({"type": "IDLE", "drone_id": did, "debug_label": "idle"})

        return actions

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
        tracker: dict[str, dict] = {}
        ordered = sorted(storms, key=lambda s: str(s.get("id", "")))
        for s in ordered:
            sid = str(s.get("id", ""))
            status = str(s.get("surge_status", "CALM"))
            base = float(s.get("base_radius", s.get("radius", 0.0)))
            target = float(s.get("target_radius", base))
            rad = float(s.get("radius", base))
            prev = self._surge_tracker.get(sid)
            if prev is not None and prev.get("last_tick") == tick:
                tracker[sid] = prev
                continue
            info = {
                "phase": status,
                "last_tick": tick,
                "base": base,
                "target": target,
                "radius": rad,
                "start_est": None,
                "end_est": None,
            }
            if status == "WARNING":
                if prev is not None and prev.get("phase") == "CALM":
                    info["start_est"] = float(tick + 10)
                elif prev is not None and prev.get("phase") == "WARNING" and prev.get("start_est") is not None:
                    info["start_est"] = float(prev["start_est"])
                else:
                    info["start_est"] = float(tick + 1)
            elif status == "SURGE":
                start_est = None
                if prev is not None:
                    start_est = prev.get("start_est")
                    if start_est is not None and float(start_est) > float(tick):
                        start_est = float(tick)
                if start_est is None:
                    if target > base + 1e-9:
                        frac = max(0.0, min(1.0, (rad - base) / (target - base)))
                        if frac < 1.0 - 1e-9:
                            prev_rad = float(prev.get("radius", rad)) if prev is not None else rad
                            if rad < prev_rad - 1e-9:
                                info["end_est"] = float(tick) + 5.0 * frac
                                start_est = None
                            else:
                                start_est = float(tick) - 5.0 * frac
                        else:
                            start_est = float(tick) - 5.0
                    else:
                        start_est = float(tick)
                info["start_est"] = start_est
                if target > base + 1e-9 and rad < target - 1e-9:
                    if prev is not None and rad < float(prev.get("radius", rad)) - 1e-9:
                        frac = max(0.0, min(1.0, (rad - base) / (target - base)))
                        info["end_est"] = float(tick) + 5.0 * frac
                    elif prev is not None and prev.get("end_est") is not None:
                        info["end_est"] = prev.get("end_est")
                elif prev is not None and prev.get("end_est") is not None:
                    info["end_est"] = prev.get("end_est")
            tracker[sid] = info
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

    def _power_at(self, state: dict, power_fc: dict, tick: int, hub_id: str) -> str:
        if tick == int(state.get("tick", 0)):
            for h in state.get("hubs", []):
                if str(h.get("id")) == hub_id:
                    return str(h.get("power_status", "ONLINE"))
        row = power_fc.get("status_by_tick", {}).get(tick)
        if row is not None and hub_id in row:
            return row[hub_id]
        return "ONLINE"

    # ---- 7. charging pad / queue forecast ----

    def forecast_charge_schedule(self, requests: list, state: dict) -> dict:
        t = int(state.get("tick", 0))
        hubs = state.get("hubs") or self.hub_list
        hub_map = {str(h["id"]): h for h in hubs}
        drone_map = {str(d["id"]): d for d in state.get("drones", [])}
        results: list[dict] = []
        for req in requests:
            item = req if isinstance(req, dict) else {"drone_id": str(req)}
            did = str(item.get("drone_id", ""))
            drone = drone_map.get(did)
            battery = item.get("battery")
            if battery is None:
                battery = drone.get("battery", 0.0) if drone is not None else 0.0
            battery = float(battery)
            max_battery = item.get("max_battery")
            if max_battery is None:
                max_battery = drone.get("max_battery", 0.0) if drone is not None else 0.0
            max_battery = float(max_battery)
            hub_id = item.get("hub_id")
            if hub_id is None:
                if drone is not None:
                    h = self._hub_at(float(drone["x"]), float(drone["y"]), hubs)
                    hub_id = h["id"] if h is not None else None
                else:
                    hub_id = None
            hub_id_s = str(hub_id) if hub_id is not None else None
            ratio = (battery / max_battery) if max_battery > 0.0 else 0.0
            results.append(
                {
                    "drone_id": did,
                    "hub_id": hub_id_s,
                    "battery": battery,
                    "max_battery": max_battery,
                    "battery_ratio": ratio,
                    "granted": False,
                    "status": "NOT_AT_HUB",
                    "gain_this_tick": 0.0,
                    "ticks_to_full": 0,
                    "estimated_wait_ticks": None,
                }
            )
        # group by hub deterministically
        hub_ids = sorted({r["hub_id"] for r in results if r["hub_id"] in hub_map})
        for hid in hub_ids:
            idxs = [i for i, r in enumerate(results) if r["hub_id"] == hid]
            hub = hub_map[hid]
            pads = int(hub.get("charge_pads", 0))
            power = str(hub.get("power_status", "ONLINE"))
            idxs.sort(key=lambda i: (results[i]["battery_ratio"], results[i]["drone_id"]))
            if power == "OUTAGE":
                for i in idxs:
                    r = results[i]
                    deficit = max(0.0, r["max_battery"] - r["battery"])
                    r["ticks_to_full"] = int(math.ceil(deficit / CHARGE_RATE_PER_TICK)) if deficit > 1e-9 else 0
                    r["status"] = "NO_POWER"
                    r["granted"] = False
                    r["gain_this_tick"] = 0.0
                    r["estimated_wait_ticks"] = None
                continue
            if pads <= 0:
                for i in idxs:
                    r = results[i]
                    deficit = max(0.0, r["max_battery"] - r["battery"])
                    r["ticks_to_full"] = int(math.ceil(deficit / CHARGE_RATE_PER_TICK)) if deficit > 1e-9 else 0
                    r["status"] = "WAITING_PAD"
                    r["granted"] = False
                    r["gain_this_tick"] = 0.0
                    r["estimated_wait_ticks"] = None
                continue
            pad_free: list[int] = []
            for rank, i in enumerate(idxs):
                r = results[i]
                deficit = max(0.0, r["max_battery"] - r["battery"])
                t_full = int(math.ceil(deficit / CHARGE_RATE_PER_TICK)) if deficit > 1e-9 else 0
                r["ticks_to_full"] = t_full
                r["estimated_wait_ticks"] = 0
                if rank < pads:
                    r["granted"] = True
                    r["status"] = "CHARGING"
                    r["gain_this_tick"] = min(CHARGE_RATE_PER_TICK, deficit)
                    pad_free.append(max(1, t_full))
                else:
                    if len(pad_free) < pads:
                        wait = 1
                        pad_free.append(wait + max(1, t_full))
                    else:
                        p = min(i for i in range(len(pad_free)) if pad_free[i] == min(pad_free))
                        wait = pad_free[p]
                        pad_free[p] = wait + max(1, t_full)
                    r["granted"] = False
                    r["status"] = "WAITING_PAD"
                    r["gain_this_tick"] = 0.0
                    r["estimated_wait_ticks"] = wait
        return {"tick": t, "results": results}

    # ---- 8. order value forecast ----

    def forecast_order_value(self, order: dict, mission_result: dict, state: dict) -> dict:
        deliver_tick_raw = mission_result.get("deliver_tick")
        deadline = int(order.get("deadline_tick", 0))
        expire = int(order.get("expire_tick", 0))
        spawn = int(order.get("spawn_tick", 0))
        priority = str(order.get("priority", "STANDARD"))
        weight = float(self.PRIORITY_WEIGHT.get(priority, 1.0))
        base_reward = float(order.get("base_reward", 0.0))
        perishable = bool(order.get("perishable", False))
        decay_rate = float(order.get("decay_rate", 0.0))
        first_loaded = order.get("first_loaded_tick")
        if first_loaded is None:
            first_loaded = mission_result.get("load_tick", mission_result.get("first_loaded_tick"))
        if deliver_tick_raw is None:
            return {
                "order_id": order.get("id"),
                "deliver_tick": None,
                "load_tick": mission_result.get("load_tick", mission_result.get("first_loaded_tick")),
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
                "deadline_tick": deadline,
                "expire_tick": expire,
                "spawn_tick": spawn,
            }
        deliver_tick = int(deliver_tick_raw)
        if (not perishable) or decay_rate <= 0.0 or first_loaded is None:
            freshness = 1.0
        else:
            transit = max(0, deliver_tick - int(first_loaded))
            freshness = max(PERISHABLE_MIN_FRESHNESS, 1.0 - decay_rate * transit)
        fresh_val = base_reward * weight * freshness
        classification = "missed"
        reward_credit = 0.0
        sla_credit = 0.0
        early_value = 0.0
        slack_frac = 0.0
        on_time = False
        if deliver_tick <= deadline:
            classification = "on_time"
            on_time = True
            reward_credit = fresh_val
            sla_credit = fresh_val
            if priority in ("CRITICAL", "URGENT"):
                denom = max(1, deadline - spawn)
                slack_frac = max(0.0, min(1.0, (deadline - deliver_tick) / float(denom)))
                early_value = fresh_val * slack_frac
        elif deliver_tick <= expire:
            classification = "grace"
            reward_credit = 0.5 * fresh_val
        return {
            "order_id": order.get("id"),
            "deliver_tick": deliver_tick,
            "load_tick": mission_result.get("load_tick", mission_result.get("first_loaded_tick")),
            "first_loaded_tick": int(first_loaded) if first_loaded is not None else None,
            "priority_weight": weight,
            "freshness": freshness,
            "fresh_val": fresh_val,
            "reward_credit": reward_credit,
            "sla_credit": sla_credit,
            "early_bonus_value": early_value,
            "slack_frac": slack_frac,
            "classification": classification,
            "on_time": on_time,
            "deadline_tick": deadline,
            "expire_tick": expire,
            "spawn_tick": spawn,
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

    def forecast_scan_opportunities(self, state: dict, horizon: int = 20) -> dict:
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        requested_h = max(0, int(horizon))
        max_t = min(t + requested_h, max_ticks - 1)
        storm_fc = self.forecast_storms(state, max(1, max_t - t))
        zones, already_scanned = self._plan_zone_list(state, t)
        drones = sorted([d for d in state.get("drones", []) if not d.get("crashed", False)], key=lambda d: str(d.get("id", "")))
        zone_results: list[dict] = []
        for z in sorted(zones, key=lambda q: str(q.get("id", ""))):
            zid = str(z.get("id"))
            zx = float(z["x"])
            zy = float(z["y"])
            active_t = int(z.get("active_tick", 0))
            expire_t = int(z.get("expire_tick", -1))
            hidden_count = int(z.get("hidden_order_count", 0))
            per_drone: list[dict] = []
            for d in drones:
                did = str(d.get("id", ""))
                spec = DRONE_SPECS.get(d.get("drone_class", "SCOUT"), DRONE_SPECS["SCOUT"])
                sensor_r = float(d.get("sensor_radius", spec["sensor_radius"]))
                max_speed = float(d.get("max_speed", spec["max_speed"]))
                x = float(d["x"])
                y = float(d["y"])
                start_dist = distance(x, y, zx, zy)
                detour_dist = max(0.0, start_dist - sensor_r)
                scan_tick = None
                reason = "out_of_window"
                if expire_t >= t and active_t <= max_t:
                    if active_t <= t <= expire_t and start_dist <= sensor_r:
                        scan_tick = t
                        reason = "in_range_now"
                    else:
                        for ft in range(t, max_t + 1):
                            storms = storm_fc.get("storms_by_tick", {}).get(ft)
                            if storms is None:
                                storms = state.get("storms", [])
                            wx, wy = self.wind_at(state, ft)
                            if ft == t:
                                sw = state.get("wind") or {"vx": wx, "vy": wy}
                                wx = float(sw.get("vx", wx))
                                wy = float(sw.get("vy", wy))
                            wind = {"vx": wx, "vy": wy}
                            active_nfzs = self._active_nfzs_at(state, ft)
                            eff_speed = max_speed
                            if in_storm(x, y, storms):
                                eff_speed *= STORM_SPEED_MULT
                            if in_nfz(x, y, active_nfzs):
                                eff_speed *= NFZ_SPEED_MULT
                            dx = zx - x
                            dy = zy - y
                            dist = math.hypot(dx, dy)
                            if dist > 1e-6:
                                step = min(dist, eff_speed)
                                ux = dx / dist
                                uy = dy / dist
                                nx = x + ux * step + WIND_DRIFT_FACTOR * wx
                                ny = y + uy * step + WIND_DRIFT_FACTOR * wy
                            else:
                                nx = x + WIND_DRIFT_FACTOR * wx
                                ny = y + WIND_DRIFT_FACTOR * wy
                            nx = max(0.0, min(self.map_size, nx))
                            ny = max(0.0, min(self.map_size, ny))
                            hit = segment_intersects_circle(x, y, nx, ny, zx, zy, sensor_r)
                            if active_t <= ft <= expire_t and hit:
                                scan_tick = ft
                                reason = "path"
                                break
                            if ft < active_t and active_t <= max_t and active_t <= expire_t and math.hypot(nx - zx, ny - zy) <= sensor_r:
                                scan_tick = active_t
                                reason = "wait_for_active"
                                break
                            x = nx
                            y = ny
                if scan_tick is not None:
                    per_drone.append(
                        {
                            "drone_id": did,
                            "scan_tick": scan_tick,
                            "detour_ticks": scan_tick - t,
                            "detour_distance": detour_dist,
                            "reason": reason,
                            "sensor_radius": sensor_r,
                        }
                    )
            per_drone.sort(key=lambda r: (r["scan_tick"], r["drone_id"]))
            best = per_drone[0] if per_drone else None
            zone_results.append(
                {
                    "zone_id": zid,
                    "x": zx,
                    "y": zy,
                    "active_tick": active_t,
                    "expire_tick": expire_t,
                    "hidden_order_count": hidden_count,
                    "zone_radius_visual_only": float(z.get("radius", 0.0)),
                    "earliest_drone_id": best["drone_id"] if best is not None else None,
                    "earliest_scan_tick": best["scan_tick"] if best is not None else None,
                    "earliest_detour_ticks": best["detour_ticks"] if best is not None else None,
                    "earliest_detour_distance": best["detour_distance"] if best is not None else None,
                    "per_drone": per_drone,
                }
            )
        return {
            "start_tick": t,
            "end_tick": max_t,
            "horizon": max_t - t,
            "zones": zone_results,
        }

    # ---- 5. drone plan simulation ----

    def _apply_idle_tick(self, cur: dict, tick: int, storms: list[dict], active_nfzs: list[dict], hubs: list[dict], zones: list[dict], scanned: set[str]) -> tuple[bool, list[str]]:
        drain, nfz_v = self._stationary_drain(cur["x"], cur["y"], hubs, storms, active_nfzs, "idle")
        new_bat, crashed = self._apply_battery_drain(cur["battery"], drain, cur["x"], cur["y"], hubs)
        cur["battery"] = new_bat
        cur["crashed"] = crashed
        scans: list[str] = []
        if crashed:
            cur["status"] = "CRASHED"
            cur["cargo"] = []
            cur["payload_weight"] = 0.0
        else:
            cur["status"] = "DOCKED" if self._hub_at(cur["x"], cur["y"], hubs) is not None else "HOVER"
            scans = self._sweep_zones_at(zones, scanned, tick, cur["x"], cur["y"], cur["x"], cur["y"], cur["sensor_radius"])
        return nfz_v, scans

    def forecast_drone_plan(self, drone: dict, actions: list, state: dict, horizon: int | None = None, storms_forecast: dict | None = None) -> dict:
        """Simulate a candidate action sequence for one drone tick by tick."""
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        remaining = max(0, max_ticks - t)
        if horizon is None:
            n = min(len(actions), remaining)
        else:
            n = min(max(0, int(horizon)), remaining)
        storms_fc = storms_forecast
        if storms_fc is None:
            storms_fc = self.forecast_storms(state, max(1, n))
        power_fc = self.forecast_hub_power(state, max(1, n))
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
        plan_orders: dict[str, dict] = {}
        for o in state.get("orders", []):
            plan_orders[str(o.get("id"))] = dict(o)
        zones, scanned = self._plan_zone_list(state, t)
        steps: list[dict] = []
        delivered_ticks: dict[str, int] = {}
        load_ticks: dict[str, int] = {}
        delivered_orders: list[str] = []
        scanned_all: list[dict] = []
        invalid = 0
        nfz_violations = 0
        for i in range(n):
            if cur["crashed"]:
                break
            tick = t + i
            storms = storms_fc.get("storms_by_tick", {}).get(tick)
            if storms is None:
                storms = storms_fc.get("storms_by_tick", {}).get(t) or state.get("storms", [])
            wx, wy = self.wind_at(state, tick)
            if tick == t:
                sw = state.get("wind") or {"vx": wx, "vy": wy}
                wx = float(sw.get("vx", wx))
                wy = float(sw.get("vy", wy))
            wind = {"vx": wx, "vy": wy}
            active_nfzs = self._active_nfzs_at(state, tick)
            act = actions[i] if i < len(actions) and isinstance(actions[i], dict) else {"type": "IDLE"}
            atype = str(act.get("type", "IDLE")).upper()
            step_info = {
                "tick": tick,
                "action": atype,
                "scans": [],
                "delivered": [],
                "loaded": [],
                "unloaded": [],
                "charge_gain": 0.0,
                "nfz_violation": False,
                "invalid": 0,
            }
            if atype not in ("MOVE", "LOAD", "UNLOAD", "DELIVER", "CHARGE", "IDLE"):
                invalid += 1
                step_info["invalid"] = 1
                atype_fallback = "IDLE"
            else:
                atype_fallback = atype

            if atype_fallback == "MOVE":
                tx = act.get("x")
                ty = act.get("y")
                valid = False
                if (
                    isinstance(tx, (int, float))
                    and not isinstance(tx, bool)
                    and isinstance(ty, (int, float))
                    and not isinstance(ty, bool)
                ):
                    tfx = float(tx)
                    tfy = float(ty)
                    if math.isfinite(tfx) and math.isfinite(tfy) and 0.0 <= tfx <= self.map_size and 0.0 <= tfy <= self.map_size:
                        valid = True
                if not valid:
                    invalid += 1
                    step_info["invalid"] += 1
                    nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                    if nfz_v:
                        nfz_violations += 1
                        step_info["nfz_violation"] = True
                    step_info["scans"] = scans
                    for zid in scans:
                        scanned_all.append({"zone_id": zid, "tick": tick})
                else:
                    sx, sy = cur["x"], cur["y"]
                    sim = self._simulate_move(cur, tfx, tfy, wind, storms, active_nfzs)
                    cur["x"] = sim["new_x"]
                    cur["y"] = sim["new_y"]
                    if sim["nfz_hit_id"] is not None:
                        nfz_violations += 1
                        step_info["nfz_violation"] = True
                    new_bat, crashed = self._apply_battery_drain(cur["battery"], sim["drain"], cur["x"], cur["y"], hubs)
                    cur["battery"] = new_bat
                    cur["crashed"] = crashed
                    if crashed:
                        cur["status"] = "CRASHED"
                        cur["cargo"] = []
                        cur["payload_weight"] = 0.0
                    else:
                        cur["status"] = "MOVING"
                        scans = self._sweep_zones_at(zones, scanned, tick, sx, sy, cur["x"], cur["y"], cur["sensor_radius"])
                        step_info["scans"] = scans
                        for zid in scans:
                            scanned_all.append({"zone_id": zid, "tick": tick})

            elif atype_fallback == "LOAD":
                hub_id = act.get("hub_id")
                hub = self._hub_at(cur["x"], cur["y"], hubs, str(hub_id) if hub_id is not None else None)
                order_ids = act.get("order_ids", [])
                if hub is None or not isinstance(order_ids, list) or len(order_ids) == 0:
                    invalid += 1
                    step_info["invalid"] += 1
                    nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                    if nfz_v:
                        nfz_violations += 1
                        step_info["nfz_violation"] = True
                    step_info["scans"] = scans
                    for zid in scans:
                        scanned_all.append({"zone_id": zid, "tick": tick})
                else:
                    unknown = False
                    for oid_raw in order_ids:
                        if str(oid_raw) not in plan_orders:
                            unknown = True
                            break
                    if unknown:
                        invalid += 1
                        step_info["invalid"] += 1
                        nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                        if nfz_v:
                            nfz_violations += 1
                            step_info["nfz_violation"] = True
                        step_info["scans"] = scans
                        for zid in scans:
                            scanned_all.append({"zone_id": zid, "tick": tick})
                    else:
                        loaded_here: list[str] = []
                        for oid_raw in order_ids:
                            oid = str(oid_raw)
                            o = plan_orders[oid]
                            w = float(o.get("weight", 0.0))
                            if (
                                o.get("status") == "AVAILABLE"
                                and str(o.get("hub_id")) == str(hub["id"])
                                and cur["payload_weight"] + w <= cur["max_payload"] + 1e-6
                            ):
                                o["status"] = "LOADED"
                                o["assigned_drone"] = cur["id"]
                                if o.get("first_loaded_tick") is None:
                                    o["first_loaded_tick"] = tick
                                    load_ticks[oid] = tick
                                cur["payload_weight"] = cur["payload_weight"] + w
                                cur["cargo"].append(oid)
                                loaded_here.append(oid)
                            else:
                                invalid += 1
                                step_info["invalid"] += 1
                        step_info["loaded"] = loaded_here
                        cur["status"] = "LOADING" if loaded_here else "DOCKED"
                        scans = self._sweep_zones_at(zones, scanned, tick, cur["x"], cur["y"], cur["x"], cur["y"], cur["sensor_radius"])
                        step_info["scans"] = scans
                        for zid in scans:
                            scanned_all.append({"zone_id": zid, "tick": tick})

            elif atype_fallback == "UNLOAD":
                hub_id = act.get("hub_id")
                hub = self._hub_at(cur["x"], cur["y"], hubs, str(hub_id) if hub_id is not None else None)
                order_ids = act.get("order_ids", [])
                if hub is None or not isinstance(order_ids, list) or len(order_ids) == 0:
                    invalid += 1
                    step_info["invalid"] += 1
                    nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                    if nfz_v:
                        nfz_violations += 1
                        step_info["nfz_violation"] = True
                    step_info["scans"] = scans
                    for zid in scans:
                        scanned_all.append({"zone_id": zid, "tick": tick})
                else:
                    unknown = False
                    for oid_raw in order_ids:
                        if str(oid_raw) not in plan_orders:
                            unknown = True
                            break
                    if unknown:
                        invalid += 1
                        step_info["invalid"] += 1
                        nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                        if nfz_v:
                            nfz_violations += 1
                            step_info["nfz_violation"] = True
                        step_info["scans"] = scans
                        for zid in scans:
                            scanned_all.append({"zone_id": zid, "tick": tick})
                    else:
                        unloaded_here: list[str] = []
                        for oid_raw in order_ids:
                            oid = str(oid_raw)
                            o = plan_orders[oid]
                            if oid in cur["cargo"] and o.get("status") == "LOADED":
                                cur["cargo"].remove(oid)
                                w = float(o.get("weight", 0.0))
                                cur["payload_weight"] = max(0.0, cur["payload_weight"] - w)
                                o["status"] = "AVAILABLE"
                                o["hub_id"] = hub["id"]
                                o["assigned_drone"] = None
                                unloaded_here.append(oid)
                            else:
                                invalid += 1
                                step_info["invalid"] += 1
                        step_info["unloaded"] = unloaded_here
                        cur["status"] = "UNLOADING" if unloaded_here else "DOCKED"
                        scans = self._sweep_zones_at(zones, scanned, tick, cur["x"], cur["y"], cur["x"], cur["y"], cur["sensor_radius"])
                        step_info["scans"] = scans
                        for zid in scans:
                            scanned_all.append({"zone_id": zid, "tick": tick})

            elif atype_fallback == "DELIVER":
                oid = act.get("order_id")
                oid_s = str(oid) if oid is not None else ""
                o = plan_orders.get(oid_s)
                valid = False
                if o is not None and oid_s in cur["cargo"] and o.get("status") == "LOADED" and o.get("x") is not None and o.get("y") is not None:
                    if distance(cur["x"], cur["y"], float(o["x"]), float(o["y"])) <= DELIVERY_RADIUS:
                        valid = True
                if not valid:
                    invalid += 1
                    step_info["invalid"] += 1
                    nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                    if nfz_v:
                        nfz_violations += 1
                        step_info["nfz_violation"] = True
                    step_info["scans"] = scans
                    for zid in scans:
                        scanned_all.append({"zone_id": zid, "tick": tick})
                else:
                    at_hub = self._hub_at(cur["x"], cur["y"], hubs) is not None
                    drain = 0.0
                    if not at_hub:
                        mult = STORM_BATTERY_MULT if in_storm(cur["x"], cur["y"], storms) else 1.0
                        drain = 0.3 * mult
                        if in_nfz(cur["x"], cur["y"], active_nfzs):
                            drain += NFZ_EXTRA_DRAIN
                            nfz_violations += 1
                            step_info["nfz_violation"] = True
                        if cur["battery"] + 1e-6 < drain:
                            new_bat, crashed = self._apply_battery_drain(cur["battery"], drain, cur["x"], cur["y"], hubs)
                            cur["battery"] = new_bat
                            cur["crashed"] = crashed
                            if crashed:
                                cur["status"] = "CRASHED"
                                cur["cargo"] = []
                                cur["payload_weight"] = 0.0
                            steps.append(self._snapshot_step(cur, step_info))
                            continue
                    # valid delivery
                    cur["cargo"].remove(oid_s)
                    w = float(o.get("weight", 0.0))
                    cur["payload_weight"] = max(0.0, round(cur["payload_weight"] - w, 4))
                    o["status"] = "DELIVERED"
                    o["assigned_drone"] = None
                    o["delivered_tick"] = tick
                    delivered_ticks[oid_s] = tick
                    delivered_orders.append(oid_s)
                    step_info["delivered"] = [oid_s]
                    cur["status"] = "DELIVERING"
                    if not at_hub:
                        new_bat, crashed = self._apply_battery_drain(cur["battery"], drain, cur["x"], cur["y"], hubs)
                        cur["battery"] = new_bat
                        cur["crashed"] = crashed
                        if crashed:
                            cur["status"] = "CRASHED"
                            cur["cargo"] = []
                            cur["payload_weight"] = 0.0
                    if not cur["crashed"]:
                        scans = self._sweep_zones_at(zones, scanned, tick, cur["x"], cur["y"], cur["x"], cur["y"], cur["sensor_radius"])
                        step_info["scans"] = scans
                        for zid in scans:
                            scanned_all.append({"zone_id": zid, "tick": tick})

            elif atype_fallback == "CHARGE":
                hub_id = act.get("hub_id")
                hub = self._hub_at(cur["x"], cur["y"], hubs, str(hub_id) if hub_id is not None else None)
                if hub is None:
                    invalid += 1
                    step_info["invalid"] += 1
                    nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                    if nfz_v:
                        nfz_violations += 1
                        step_info["nfz_violation"] = True
                    step_info["scans"] = scans
                    for zid in scans:
                        scanned_all.append({"zone_id": zid, "tick": tick})
                else:
                    power = self._power_at(state, power_fc, tick, str(hub["id"]))
                    if power == "OUTAGE":
                        cur["status"] = "NO_POWER"
                    else:
                        gain = min(CHARGE_RATE_PER_TICK, max(0.0, cur["max_battery"] - cur["battery"]))
                        cur["battery"] = min(cur["max_battery"], cur["battery"] + CHARGE_RATE_PER_TICK)
                        step_info["charge_gain"] = gain
                        cur["status"] = "CHARGING"
                    scans = self._sweep_zones_at(zones, scanned, tick, cur["x"], cur["y"], cur["x"], cur["y"], cur["sensor_radius"])
                    step_info["scans"] = scans
                    for zid in scans:
                        scanned_all.append({"zone_id": zid, "tick": tick})

            else:  # IDLE / fallback
                nfz_v, scans = self._apply_idle_tick(cur, tick, storms, active_nfzs, hubs, zones, scanned)
                if nfz_v:
                    nfz_violations += 1
                    step_info["nfz_violation"] = True
                step_info["scans"] = scans
                for zid in scans:
                    scanned_all.append({"zone_id": zid, "tick": tick})

            steps.append(self._snapshot_step(cur, step_info))
        final_tick = t + len(steps) - 1 if steps else t
        return {
            "drone_id": cur["id"],
            "start_tick": t,
            "end_tick": final_tick,
            "ticks": steps,
            "final": {
                "tick": final_tick,
                "x": cur["x"],
                "y": cur["y"],
                "battery": cur["battery"],
                "payload_weight": cur["payload_weight"],
                "cargo": list(cur["cargo"]),
                "status": cur["status"],
                "crashed": cur["crashed"],
            },
            "load_ticks": load_ticks,
            "delivered_ticks": delivered_ticks,
            "delivered_orders": delivered_orders,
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
