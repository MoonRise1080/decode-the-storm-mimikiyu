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

    # M3 assignment / decision-utility weights (internal heuristic, not official scoring)
    M3_CORE_WEIGHT = 1.0
    M3_USEFUL_WORK_WEIGHT = 0.0005
    M3_BATTERY_WEIGHT = 0.25
    M3_TIME_WEIGHT = 0.05
    M3_COVERAGE_BONUS = 5.0
    M3_GRACE_PENALTY = 1.0
    M3_STORM_TICK_PENALTY = 0.5
    M3_TIGHT_RESERVE_BUFFER = 5.0
    M3_TIGHT_RESERVE_PENALTY = 3.0
    M3_RESERVE_FRACTION = 0.04
    M3_RESERVE_MIN = 1.5
    M3_K_SINGLE = 3
    M3_K_BATCH = 1
    M3_MAX_BATCH = 2
    M3_BATCH_POOL = 3
    M3_PLAN_HORIZON = 80
    M3_CHARGE_THRESHOLD_FRACTION = 0.35

    def __init__(self, config: dict) -> None:
        self.hubs = {h["id"]: h for h in config["hubs"]}
        self.hub_list = [dict(h) for h in config["hubs"]]
        self.map_size = float(config.get("map_size", 1000.0))
        self.max_ticks = int(config.get("max_ticks", 240))
        self.initial_storms = [dict(s) for s in config.get("initial_storms", [])]
        self.initial_hub_blackouts = [dict(b) for b in config.get("initial_hub_blackouts", [])]
        self.initial_recon_zones = [dict(z) for z in config.get("initial_recon_zones", [])]
        self._surge_tracker: dict[str, dict] = {}
        self._assignment: dict | None = None
        self._assignment_version = 0
        self._assignment_tick: int | None = None
        self._max_visible_orders = 0
        self._seen_order_ids: set[str] = set()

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
        """M1 safety-first control: every-tick plan + state machine + safety guard."""
        actions: list[dict] = []
        claimed_orders: set[str] = set()
        try:
            plan = self._plan_assignments(state)
        except Exception:
            plan = {"tasks": {}}
        tasks = plan.get("tasks", {}) if isinstance(plan, dict) else {}

        for drone in state.get("drones", []):
            if drone.get("crashed"):
                continue
            did = str(drone.get("id"))
            task = tasks.get(did) if isinstance(tasks, dict) else None
            action = None
            try:
                desired = self._m1_task_action(drone, task, state)
                safe = self._m1_apply_safety(drone, desired, state)
                guarded = self._m1_guard_action(drone, safe, state, claimed_orders)
                if guarded is None:
                    fallback = self._m1_safe_fallback_action(drone, state)
                    guarded = self._m1_guard_action(drone, fallback, state, claimed_orders)
                if guarded is None:
                    guarded = self._m1_last_resort_action(drone, state)
                if guarded is not None:
                    action = guarded
                    action["drone_id"] = did
                    if action.get("type") == "LOAD":
                        for oid in action.get("order_ids", []):
                            claimed_orders.add(str(oid))
            except Exception:
                action = None
            if action is None:
                try:
                    fallback = self._m1_safe_fallback_action(drone, state)
                    fallback = self._m1_apply_safety(drone, fallback, state)
                    guarded = self._m1_guard_action(drone, fallback, state, claimed_orders)
                    if guarded is None:
                        guarded = self._m1_last_resort_action(drone, state)
                    if guarded is not None:
                        guarded["drone_id"] = did
                        action = guarded
                        if action.get("type") == "LOAD":
                            for oid in action.get("order_ids", []):
                                claimed_orders.add(str(oid))
                except Exception:
                    action = None
            if action is not None:
                actions.append(action)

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

    def forecast_drone_plan(self, drone: dict, actions: list, state: dict, horizon: int | None = None, storms_forecast: dict | None = None, power_forecast: dict | None = None, record_steps: bool = True, track_scans: bool = True, order_subset: list | None = None, nfz_by_tick: dict | None = None) -> dict:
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
        power_fc = power_forecast
        if power_fc is None:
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
        subset_set = None
        if order_subset is not None:
            subset_set = {str(x) for x in order_subset}
        for o in state.get("orders", []):
            oid_key = str(o.get("id"))
            if subset_set is None or oid_key in subset_set:
                plan_orders[oid_key] = dict(o)
        if track_scans:
            zones, scanned = self._plan_zone_list(state, t)
        else:
            zones, scanned = [], set()
        steps: list[dict] = []
        steps_done = 0
        min_battery_seen = float(cur.get("battery", 0.0))
        delivered_ticks: dict[str, int] = {}
        load_ticks: dict[str, int] = {}
        delivered_orders: list[str] = []
        scanned_all: list[dict] = []
        invalid = 0
        nfz_violations = 0
        expired_orders: list[str] = []
        storm_exposure_ticks = 0
        for i in range(n):
            if cur["crashed"]:
                break
            tick = t + i
            # Mirror engine order expiry: orders past expire_tick are removed before actions.
            expired_here: list[str] = []
            for oid_key in sorted(plan_orders.keys()):
                po = plan_orders[oid_key]
                if po.get("status") in ("AVAILABLE", "LOADED"):
                    et = po.get("expire_tick")
                    if et is not None and int(et) < tick:
                        po["status"] = "EXPIRED"
                        po["assigned_drone"] = None
                        if oid_key in cur["cargo"]:
                            cur["cargo"].remove(oid_key)
                            pw = float(po.get("weight", 0.0))
                            cur["payload_weight"] = max(0.0, cur["payload_weight"] - pw)
                        expired_here.append(oid_key)
                        expired_orders.append(oid_key)
            storms = storms_fc.get("storms_by_tick", {}).get(tick)
            if storms is None:
                storms = storms_fc.get("storms_by_tick", {}).get(t) or state.get("storms", [])
            wx, wy = self.wind_at(state, tick)
            if tick == t:
                sw = state.get("wind") or {"vx": wx, "vy": wy}
                wx = float(sw.get("vx", wx))
                wy = float(sw.get("vy", wy))
            wind = {"vx": wx, "vy": wy}
            if nfz_by_tick is not None:
                active_nfzs = nfz_by_tick.get(tick, [])
            else:
                active_nfzs = self._active_nfzs_at(state, tick)
            act = actions[i] if i < len(actions) and isinstance(actions[i], dict) else {"type": "IDLE"}
            atype = str(act.get("type", "IDLE")).upper()
            storm_tick_hit = in_storm(cur["x"], cur["y"], storms)
            step_info = {
                "tick": tick,
                "action": atype,
                "scans": [],
                "delivered": [],
                "loaded": [],
                "unloaded": [],
                "expired": expired_here,
                "charge_gain": 0.0,
                "nfz_violation": False,
                "storm_hit": False,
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
                    if sim["storm_hit"] or sim["storm_start"]:
                        storm_tick_hit = True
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
                            if storm_tick_hit or in_storm(cur["x"], cur["y"], storms):
                                storm_tick_hit = True
                            if storm_tick_hit:
                                storm_exposure_ticks += 1
                                step_info["storm_hit"] = True
                            if record_steps:
                                steps.append(self._snapshot_step(cur, step_info))
                            steps_done += 1
                            if cur["battery"] < min_battery_seen:
                                min_battery_seen = cur["battery"]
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

            if in_storm(cur["x"], cur["y"], storms):
                storm_tick_hit = True
            if storm_tick_hit:
                storm_exposure_ticks += 1
                step_info["storm_hit"] = True
            if record_steps:
                steps.append(self._snapshot_step(cur, step_info))
            steps_done += 1
            if cur["battery"] < min_battery_seen:
                min_battery_seen = cur["battery"]
        final_tick = t + steps_done - 1 if steps_done else t
        return {
            "drone_id": cur["id"],
            "start_tick": t,
            "end_tick": final_tick,
            "ticks": steps,
            "min_battery": float(min_battery_seen),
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
            "expired_orders": expired_orders,
            "scanned_zones": scanned_all,
            "invalid_actions": invalid,
            "nfz_violations": nfz_violations,
            "storm_exposure_ticks": storm_exposure_ticks,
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

    # ------------------------------------------------------------------
    # M3: Assignment & scoring (decision utility heuristic; every tick)
    # ------------------------------------------------------------------

    def _reserve_margin(self, drone: dict) -> float:
        return max(self.M3_RESERVE_MIN, self.M3_RESERVE_FRACTION * float(drone.get("max_battery", 0.0)))

    def _order_core_utility(self, val: dict) -> float:
        return (
            self.M3_CORE_WEIGHT * float(val.get("reward_credit", 0.0))
            + (250.0 / 450.0) * float(val.get("sla_credit", 0.0))
            + (60.0 / 450.0) * float(val.get("early_bonus_value", 0.0))
        )

    def _task_utility(self, task_eval: dict, order_evals: dict, state: dict) -> float:
        order_ids = [str(o) for o in task_eval.get("order_ids", [])]
        core = 0.0
        for oid in order_ids:
            val = order_evals.get(oid)
            if val is not None:
                core += self._order_core_utility(val)
        battery_used = float(task_eval.get("battery_used", 0.0))
        mission_ticks = float(task_eval.get("mission_ticks", 0.0))
        useful_work = float(task_eval.get("useful_work", 0.0))
        num_orders = len(order_ids)
        storm_ticks = float(task_eval.get("storm_exposure_ticks", 0.0))
        grace_count = float(task_eval.get("grace_count", 0))
        risk_penalty = self.M3_GRACE_PENALTY * grace_count + self.M3_STORM_TICK_PENALTY * storm_ticks
        min_battery = task_eval.get("min_battery")
        reserve_margin = task_eval.get("reserve_margin")
        if min_battery is not None and reserve_margin is not None:
            slack = float(min_battery) - float(reserve_margin)
            if slack < self.M3_TIGHT_RESERVE_BUFFER:
                tight = max(0.0, self.M3_TIGHT_RESERVE_BUFFER - max(0.0, slack))
                risk_penalty += self.M3_TIGHT_RESERVE_PENALTY * (tight / self.M3_TIGHT_RESERVE_BUFFER)
        coverage_bonus = self.M3_COVERAGE_BONUS * num_orders if task_eval.get("under_coverage", True) else 0.0
        utility = (
            self.M3_CORE_WEIGHT * core
            - self.M3_BATTERY_WEIGHT * battery_used
            - self.M3_TIME_WEIGHT * mission_ticks
            + self.M3_USEFUL_WORK_WEIGHT * useful_work
            + coverage_bonus
            - risk_penalty
        )
        return utility

    def _build_plan_env(self, state: dict) -> dict:
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        horizon = max(0, min(self.M3_PLAN_HORIZON, max_ticks - 1 - t))
        storms_fc = self.forecast_storms(state, horizon)
        power_fc = self.forecast_hub_power(state, horizon)
        hubs = sorted([dict(h) for h in (state.get("hubs") or self.hub_list)], key=lambda h: str(h.get("id")))
        hub_map = {str(h["id"]): h for h in hubs}
        orders = state.get("orders", [])
        orders_by_id = {str(o.get("id")): o for o in orders}
        visible_available = sorted(
            [o for o in orders if o.get("status") == "AVAILABLE"],
            key=lambda o: str(o.get("id")),
        )
        drones_list = state.get("drones", [])
        active_drones = sorted(
            [d for d in drones_list if not d.get("crashed", False)],
            key=lambda d: str(d.get("id")),
        )
        drone_by_id = {str(d.get("id")): d for d in drones_list}
        reserve_by_drone = {str(d.get("id")): self._reserve_margin(d) for d in active_drones}
        zones, scanned_zones = self._plan_zone_list(state, t)
        hidden_unrevealed = 0
        for z in zones:
            hidden_unrevealed += int(z.get("hidden_order_count", 0))
        current_ids = set(orders_by_id.keys())
        self._seen_order_ids.update(current_ids)
        finished_est = max(0, len(self._seen_order_ids) - len(current_ids))
        total_est = len(orders_by_id) + hidden_unrevealed
        coverage_target = 0.30 * max(1, total_est)
        under_coverage = finished_est < coverage_target
        active_nfzs_by_tick = {}
        for ft in range(t, t + horizon + 1):
            active_nfzs_by_tick[ft] = self._active_nfzs_at(state, ft)
        return {
            "tick": t,
            "max_ticks": max_ticks,
            "horizon": horizon,
            "storms_forecast": storms_fc,
            "hub_power_forecast": power_fc,
            "active_nfzs_by_tick": active_nfzs_by_tick,
            "hubs": hubs,
            "hub_map": hub_map,
            "orders_by_id": orders_by_id,
            "order_weights": {oid: float(o.get("weight", 0.0)) for oid, o in orders_by_id.items()},
            "visible_available": visible_available,
            "drones": list(drones_list),
            "active_drones": active_drones,
            "drone_by_id": drone_by_id,
            "reserve_by_drone": reserve_by_drone,
            "under_coverage": under_coverage,
            "coverage_target": coverage_target,
            "finished_est": finished_est,
            "total_orders_est": total_est,
            "plan_version": self._assignment_version,
        }

    def _reject_eval(self, order_ids: list, reasons: list, state: dict) -> dict:
        t = int(state.get("tick", 0))
        return {
            "feasible": False,
            "reject_reasons": list(reasons),
            "order_ids": [str(x) for x in order_ids],
            "order_values": {},
            "deliver_ticks": {},
            "load_ticks": {},
            "utility": 0.0,
            "battery_used": 0.0,
            "min_battery": 0.0,
            "finish_tick": t,
            "mission_ticks": 0,
            "useful_work": 0.0,
            "storm_exposure_ticks": 0,
            "grace_count": 0,
            "actions": [],
            "risk_flags": [],
        }

    def _build_mission_actions(self, drone: dict, hub: dict | None, order_seq: list[dict], state: dict, env: dict) -> list[dict] | None:
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        end_t = int(env["storms_forecast"].get("end_tick", t))
        max_actions = min(self.M3_PLAN_HORIZON + 1, max_ticks - t, end_t - t + 1)
        if max_actions <= 0:
            return None
        actions: list[dict] = []
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        dclass = str(drone.get("drone_class", "SCOUT"))
        spec = DRONE_SPECS.get(dclass, DRONE_SPECS["SCOUT"])
        max_speed = float(drone.get("max_speed", spec["max_speed"]))
        payload_w = float(drone.get("payload_weight", 0.0))

        def append_move(tx: float, ty: float) -> None:
            nonlocal x, y
            cur_tick = t + len(actions)
            storms = env["storms_forecast"].get("storms_by_tick", {}).get(cur_tick)
            if storms is None:
                storms = state.get("storms", [])
            wdict = env["storms_forecast"].get("wind_by_tick", {}).get(cur_tick)
            if wdict is None:
                wx, wy = self.wind_at(state, cur_tick)
                wdict = {"vx": wx, "vy": wy}
            if cur_tick == t:
                sw = state.get("wind") or wdict
                wdict = {
                    "vx": float(sw.get("vx", wdict.get("vx", 0.0))),
                    "vy": float(sw.get("vy", wdict.get("vy", 0.0))),
                }
            active_nfzs = env.get("active_nfzs_by_tick", {}).get(cur_tick)
            if active_nfzs is None:
                active_nfzs = self._active_nfzs_at(state, cur_tick)
            storm_start = False
            for s in storms:
                if math.hypot(x - float(s["x"]), y - float(s["y"])) <= float(s["radius"]):
                    storm_start = True
                    break
            nfz_start = False
            for z in active_nfzs:
                if z.get("status", "ACTIVE") != "ACTIVE":
                    continue
                if math.hypot(x - float(z["x"]), y - float(z["y"])) <= float(z["radius"]):
                    nfz_start = True
                    break
            eff_speed = max_speed
            if storm_start:
                eff_speed *= STORM_SPEED_MULT
            if nfz_start:
                eff_speed *= NFZ_SPEED_MULT
            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)
            if dist > 1e-6:
                step = min(dist, eff_speed)
                ux = dx / dist
                uy = dy / dist
                nx = x + ux * step + WIND_DRIFT_FACTOR * float(wdict.get("vx", 0.0))
                ny = y + uy * step + WIND_DRIFT_FACTOR * float(wdict.get("vy", 0.0))
            else:
                nx = x + WIND_DRIFT_FACTOR * float(wdict.get("vx", 0.0))
                ny = y + WIND_DRIFT_FACTOR * float(wdict.get("vy", 0.0))
            x = max(0.0, min(self.map_size, nx))
            y = max(0.0, min(self.map_size, ny))
            actions.append({"type": "MOVE", "x": float(tx), "y": float(ty)})

        if hub is not None:
            hx = float(hub["x"])
            hy = float(hub["y"])
            guard = 0
            while distance(x, y, hx, hy) > HUB_DOCK_RADIUS:
                if len(actions) >= max_actions or guard > max_actions + 2:
                    return None
                append_move(hx, hy)
                guard += 1
            if len(actions) >= max_actions:
                return None
            actions.append(
                {
                    "type": "LOAD",
                    "hub_id": str(hub["id"]),
                    "order_ids": [str(o.get("id")) for o in order_seq],
                }
            )
        for o in order_seq:
            ox = float(o.get("x", 0.0))
            oy = float(o.get("y", 0.0))
            guard = 0
            while distance(x, y, ox, oy) > DELIVERY_RADIUS:
                if len(actions) >= max_actions or guard > max_actions + 2:
                    return None
                append_move(ox, oy)
                guard += 1
            if len(actions) >= max_actions:
                return None
            actions.append({"type": "DELIVER", "order_id": str(o.get("id"))})
        return actions

    def _evaluate_actions_task(self, drone: dict, order_list: list[dict], hub: dict | None, actions: list[dict], state: dict, env: dict) -> dict:
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        order_ids = [str(o.get("id")) for o in order_list]
        reasons: list[str] = []
        if not actions:
            reasons.append("no_actions")
        if t + len(actions) - 1 > max_ticks - 1:
            reasons.append("exceeds_scenario")
        if reasons:
            return self._reject_eval(order_ids, reasons, state)

        plan = self.forecast_drone_plan(
            drone,
            actions,
            state,
            len(actions),
            storms_forecast=env["storms_forecast"],
            power_forecast=env["hub_power_forecast"],
            record_steps=False,
            track_scans=False,
            order_subset=order_ids,
            nfz_by_tick=env.get("active_nfzs_by_tick"),
        )
        if plan.get("invalid_actions", 0) > 0:
            reasons.append("invalid_actions")
        if plan.get("nfz_violations", 0) > 0:
            reasons.append("nfz_violation")
        if plan.get("crashed"):
            reasons.append("crashed")

        deliver_ticks: dict[str, int] = {}
        load_ticks_out: dict[str, int] = {}
        order_values: dict[str, dict] = {}
        grace_count = 0
        for o in order_list:
            oid = str(o.get("id"))
            if oid not in plan.get("delivered_ticks", {}):
                reasons.append("not_delivered:" + oid)
                continue
            dt = int(plan["delivered_ticks"][oid])
            expire_t = int(o.get("expire_tick", max_ticks - 1))
            if dt > expire_t:
                reasons.append("expired_delivery:" + oid)
            if dt > max_ticks - 1:
                reasons.append("after_scenario:" + oid)
            deliver_ticks[oid] = dt
            lt_raw = plan.get("load_ticks", {}).get(oid)
            if lt_raw is None:
                lt_raw = o.get("first_loaded_tick")
            if lt_raw is None:
                lt_raw = t
            lt = int(lt_raw)
            load_ticks_out[oid] = lt
            val = self.forecast_order_value(o, {"deliver_tick": dt, "load_tick": lt}, state)
            order_values[oid] = val
            if val.get("classification") == "missed" or val.get("classification") == "unknown":
                reasons.append("missed:" + oid)
            if float(val.get("reward_credit", 0.0)) <= 0.0:
                reasons.append("zero_reward:" + oid)
            if val.get("classification") == "grace":
                grace_count += 1

        min_battery = float(plan.get("min_battery", drone.get("battery", 0.0)))
        reserve_margin = self._reserve_margin(drone)
        if min_battery + 1e-9 < reserve_margin:
            reasons.append("battery_reserve")

        useful_work = 0.0
        for o in order_list:
            origin_id = str(o.get("origin_hub_id") or o.get("hub_id"))
            origin_hub = env["hub_map"].get(origin_id)
            if origin_hub is not None:
                useful_work += (float(o.get("weight", 0.0)) + 2.0) * distance(
                    float(origin_hub["x"]), float(origin_hub["y"]), float(o.get("x", 0.0)), float(o.get("y", 0.0))
                )
        finish_tick = max(deliver_ticks.values()) if deliver_ticks else t
        mission_ticks = finish_tick - t + 1
        battery_used = max(0.0, float(drone.get("battery", 0.0)) - float(plan.get("final", {}).get("battery", 0.0)))
        storm_ticks = int(plan.get("storm_exposure_ticks", 0))
        task_eval = {
            "order_ids": order_ids,
            "battery_used": battery_used,
            "mission_ticks": mission_ticks,
            "useful_work": useful_work,
            "under_coverage": bool(env.get("under_coverage", True)),
            "storm_exposure_ticks": storm_ticks,
            "grace_count": grace_count,
            "min_battery": min_battery,
            "reserve_margin": reserve_margin,
        }
        utility = self._task_utility(task_eval, order_values, state)
        if utility <= 0.0:
            reasons.append("nonpositive_utility")
        risk_flags: list[str] = []
        if grace_count > 0:
            risk_flags.append("grace")
        if storm_ticks > 0:
            risk_flags.append("storm_exposure")
        if min_battery < reserve_margin + self.M3_TIGHT_RESERVE_BUFFER:
            risk_flags.append("tight_reserve")
        return {
            "feasible": len(reasons) == 0,
            "reject_reasons": reasons,
            "order_ids": order_ids,
            "order_values": order_values,
            "deliver_ticks": deliver_ticks,
            "load_ticks": load_ticks_out,
            "utility": utility,
            "battery_used": battery_used,
            "min_battery": min_battery,
            "reserve_margin": reserve_margin,
            "finish_tick": finish_tick,
            "mission_ticks": mission_ticks,
            "useful_work": useful_work,
            "storm_exposure_ticks": storm_ticks,
            "grace_count": grace_count,
            "actions": list(actions),
            "risk_flags": risk_flags,
            "under_coverage": bool(env.get("under_coverage", True)),
        }

    def _evaluate_order_task(self, drone: dict, order: dict, state: dict, env: dict) -> dict:
        oid = str(order.get("id"))
        reasons: list[str] = []
        if order.get("status") != "AVAILABLE":
            reasons.append("not_available")
        hub = env["hub_map"].get(str(order.get("hub_id")))
        if hub is None:
            reasons.append("bad_hub")
        if float(order.get("weight", 0.0)) > float(drone.get("max_payload", 0.0)) + 1e-6:
            reasons.append("overweight")
        if float(drone.get("payload_weight", 0.0)) + float(order.get("weight", 0.0)) > float(drone.get("max_payload", 0.0)) + 1e-6:
            reasons.append("payload_full")
        if reasons:
            return self._reject_eval([oid], reasons, state)
        actions = self._build_mission_actions(drone, hub, [order], state, env)
        if actions is None:
            return self._reject_eval([oid], ["unreachable_or_timeout"], state)
        return self._evaluate_actions_task(drone, [order], hub, actions, state, env)

    def _evaluate_batch_task(self, drone: dict, orders: list[dict], state: dict, env: dict) -> dict:
        order_ids = [str(o.get("id")) for o in orders]
        if len(orders) == 0:
            return self._reject_eval([], ["empty_batch"], state)
        if len(orders) > self.M3_MAX_BATCH:
            return self._reject_eval(order_ids, ["batch_too_large"], state)
        hub_id = str(orders[0].get("hub_id"))
        if any(str(o.get("hub_id")) != hub_id for o in orders):
            return self._reject_eval(order_ids, ["mixed_hubs"], state)
        hub = env["hub_map"].get(hub_id)
        if hub is None:
            return self._reject_eval(order_ids, ["bad_hub"], state)
        max_payload = float(drone.get("max_payload", 0.0))
        current_payload = float(drone.get("payload_weight", 0.0))
        total_w = sum(float(o.get("weight", 0.0)) for o in orders)
        reasons_pre: list[str] = []
        if total_w + current_payload > max_payload + 1e-6:
            reasons_pre.append("overweight")
        for o in orders:
            if o.get("status") != "AVAILABLE":
                reasons_pre.append("not_available:" + str(o.get("id")))
                break
        if reasons_pre:
            return self._reject_eval(order_ids, reasons_pre, state)
        seqs = [list(orders)]
        if len(orders) == 2:
            seqs.append([orders[1], orders[0]])
        best = None
        for seq in seqs:
            actions = self._build_mission_actions(drone, hub, seq, state, env)
            if actions is None:
                ev = self._reject_eval([str(o.get("id")) for o in seq], ["unreachable_or_timeout"], state)
            else:
                ev = self._evaluate_actions_task(drone, seq, hub, actions, state, env)
            if ev.get("feasible"):
                if best is None or not best.get("feasible"):
                    best = ev
                else:
                    ev_key = (-float(ev.get("utility", 0.0)), tuple(ev.get("order_ids", [])))
                    best_key = (-float(best.get("utility", 0.0)), tuple(best.get("order_ids", [])))
                    if ev_key < best_key:
                        best = ev
            elif best is None:
                best = ev
        return best if best is not None else self._reject_eval(order_ids, ["no_sequence"], state)

    def _evaluate_cargo_task(self, drone: dict, state: dict, env: dict) -> dict:
        cargo_ids = [str(x) for x in drone.get("cargo", [])]
        orders: list[dict] = []
        for oid in sorted(cargo_ids):
            o = env["orders_by_id"].get(oid)
            if o is not None and o.get("status") == "LOADED":
                orders.append(o)
        if not orders:
            return self._reject_eval([], ["no_cargo"], state)
        orders_sorted = sorted(
            orders,
            key=lambda o: (
                int(o.get("deadline_tick", 10**9)),
                -int(self.PRIORITY_RANK.get(str(o.get("priority", "STANDARD")), 1)),
                str(o.get("id")),
            ),
        )
        seqs = [orders_sorted]
        if len(orders_sorted) == 2:
            seqs.append([orders_sorted[1], orders_sorted[0]])
        best = None
        for seq in seqs:
            actions = self._build_mission_actions(drone, None, seq, state, env)
            if actions is None:
                ev = self._reject_eval([str(o.get("id")) for o in seq], ["unreachable_or_timeout"], state)
            else:
                ev = self._evaluate_actions_task(drone, seq, None, actions, state, env)
            if ev.get("feasible"):
                if best is None or not best.get("feasible"):
                    best = ev
                else:
                    ev_key = (-float(ev.get("utility", 0.0)), tuple(ev.get("order_ids", [])))
                    best_key = (-float(best.get("utility", 0.0)), tuple(best.get("order_ids", [])))
                    if ev_key < best_key:
                        best = ev
            elif best is None:
                best = ev
        return best if best is not None else self._reject_eval([str(o.get("id")) for o in orders], ["no_sequence"], state)

    def _make_task_dict(self, drone_id: str, mode: str, hub: dict | None, eval_result: dict, state: dict, env: dict) -> dict:
        t = int(state.get("tick", 0))
        order_ids = [str(x) for x in eval_result.get("order_ids", [])] if eval_result else []
        steps: list[dict] = []
        if mode == "pickup_deliver" and hub is not None:
            steps.append(
                {
                    "action": "goto_hub",
                    "hub_id": str(hub["id"]),
                    "x": float(hub["x"]),
                    "y": float(hub["y"]),
                    "radius": HUB_DOCK_RADIUS,
                }
            )
            steps.append({"action": "load", "hub_id": str(hub["id"]), "order_ids": list(order_ids)})
        if mode in ("pickup_deliver", "deliver_cargo"):
            for oid in order_ids:
                o = env["orders_by_id"].get(oid)
                if o is not None:
                    steps.append(
                        {
                            "action": "goto_order",
                            "order_id": oid,
                            "x": float(o.get("x", 0.0)),
                            "y": float(o.get("y", 0.0)),
                            "radius": DELIVERY_RADIUS,
                        }
                    )
                steps.append({"action": "deliver", "order_id": oid})
        deliver_ticks = {}
        load_ticks = {}
        if eval_result:
            for oid, v in sorted(eval_result.get("deliver_ticks", {}).items()):
                deliver_ticks[str(oid)] = int(v)
            for oid, v in sorted(eval_result.get("load_ticks", {}).items()):
                load_ticks[str(oid)] = int(v)
        return {
            "drone_id": str(drone_id),
            "mode": mode,
            "order_ids": order_ids,
            "steps": steps,
            "expected_utility": float(eval_result.get("utility", 0.0)) if eval_result else 0.0,
            "predicted_deliver_ticks": deliver_ticks,
            "predicted_load_ticks": load_ticks,
            "predicted_battery_drain": float(eval_result.get("battery_used", 0.0)) if eval_result else 0.0,
            "predicted_min_reserve": float(eval_result.get("min_battery", 0.0)) if eval_result else 0.0,
            "predicted_finish_tick": int(eval_result.get("finish_tick", t)) if eval_result else None,
            "created_tick": t,
            "plan_version": int(env.get("plan_version", self._assignment_version)),
            "risk_flags": list(eval_result.get("risk_flags", [])) if eval_result else [],
        }

    def _fallback_task(self, drone: dict, state: dict, env: dict) -> dict:
        did = str(drone.get("id"))
        t = int(state.get("tick", 0))
        battery = float(drone.get("battery", 0.0))
        max_b = float(drone.get("max_battery", 0.0))
        low = max_b > 0.0 and (battery / max_b) < self.M3_CHARGE_THRESHOLD_FRACTION
        risk_flags: list[str] = ["low_battery"] if low else []
        if low:
            x = float(drone.get("x", 0.0))
            y = float(drone.get("y", 0.0))
            power_row = env["hub_power_forecast"].get("status_by_tick", {}).get(t, {})
            choices: list[tuple[float, str, dict]] = []
            for h in env["hubs"]:
                hid = str(h["id"])
                status = power_row.get(hid, str(h.get("power_status", "ONLINE")))
                if status == "OUTAGE":
                    continue
                choices.append((distance(x, y, float(h["x"]), float(h["y"])), hid, h))
            if choices:
                choices.sort(key=lambda item: (item[0], item[1]))
                _, hid, h = choices[0]
                steps = [
                    {
                        "action": "goto_hub",
                        "hub_id": hid,
                        "x": float(h["x"]),
                        "y": float(h["y"]),
                        "radius": HUB_DOCK_RADIUS,
                    },
                    {"action": "charge", "hub_id": hid},
                ]
                return {
                    "drone_id": did,
                    "mode": "charge",
                    "order_ids": [],
                    "steps": steps,
                    "expected_utility": 0.0,
                    "predicted_deliver_ticks": {},
                    "predicted_load_ticks": {},
                    "predicted_battery_drain": 0.0,
                    "predicted_min_reserve": battery,
                    "predicted_finish_tick": None,
                    "created_tick": t,
                    "plan_version": int(env.get("plan_version", self._assignment_version)),
                    "risk_flags": risk_flags,
                }
        return {
            "drone_id": did,
            "mode": "idle",
            "order_ids": [],
            "steps": [],
            "expected_utility": 0.0,
            "predicted_deliver_ticks": {},
            "predicted_load_ticks": {},
            "predicted_battery_drain": 0.0,
            "predicted_min_reserve": battery,
            "predicted_finish_tick": None,
            "created_tick": t,
            "plan_version": int(env.get("plan_version", self._assignment_version)),
            "risk_flags": risk_flags,
        }

    def _generate_candidates(self, drone: dict, state: dict, env: dict, excluded_order_ids: set) -> tuple[list[dict], dict]:
        did = str(drone.get("id"))
        t = int(env.get("tick", 0))
        spec = DRONE_SPECS.get(str(drone.get("drone_class", "SCOUT")), DRONE_SPECS["SCOUT"])
        max_speed = max(1.0, float(drone.get("max_speed", spec["max_speed"])))
        max_payload = float(drone.get("max_payload", spec["max_payload"]))
        current_payload = float(drone.get("payload_weight", 0.0))
        remaining_capacity = max_payload - current_payload
        stats = {"generated": 0, "evaluated": 0, "feasible": 0}
        if remaining_capacity <= 1e-9:
            return [], stats
        dx = float(drone.get("x", 0.0))
        dy = float(drone.get("y", 0.0))
        prefiltered: list[tuple] = []
        for o in env["visible_available"]:
            oid = str(o.get("id"))
            if oid in excluded_order_ids:
                continue
            w = float(o.get("weight", 0.0))
            if w > remaining_capacity + 1e-6:
                continue
            hub = env["hub_map"].get(str(o.get("hub_id")))
            if hub is None:
                continue
            hx = float(hub.get("x", 0.0))
            hy = float(hub.get("y", 0.0))
            ox = float(o.get("x", 0.0))
            oy = float(o.get("y", 0.0))
            dist_hub = distance(dx, dy, hx, hy)
            dist_order = distance(hx, hy, ox, oy)
            min_ticks = int(math.ceil(dist_hub / max_speed)) + int(math.ceil(dist_order / max_speed)) + 2
            expire_t = int(o.get("expire_tick", t + min_ticks))
            if t + min_ticks > expire_t:
                continue
            priority = str(o.get("priority", "STANDARD"))
            pweight = float(self.PRIORITY_WEIGHT.get(priority, 1.0))
            reward = float(o.get("base_reward", 0.0))
            deadline_gap = max(0, int(o.get("deadline_tick", t)) - t)
            pre_score = (
                reward * pweight / (1.0 + (dist_hub + dist_order) / 400.0)
                + 25.0 / (1.0 + deadline_gap)
            )
            prefiltered.append((-pre_score, oid, o))
        prefiltered.sort(key=lambda item: (item[0], item[1]))

        candidates: list[dict] = []
        # singles: top K_SINGLE
        for neg_score, oid, o in prefiltered[: self.M3_K_SINGLE]:
            stats["generated"] += 1
            stats["evaluated"] += 1
            ev = self._evaluate_order_task(drone, o, state, env)
            if ev.get("feasible"):
                stats["feasible"] += 1
                hub = env["hub_map"].get(str(o.get("hub_id")))
                task = self._make_task_dict(did, "pickup_deliver", hub, ev, state, env)
                candidates.append(
                    {
                        "drone_id": did,
                        "mode": "pickup_deliver",
                        "order_ids": list(ev.get("order_ids", [])),
                        "task": task,
                        "eval": ev,
                        "utility": float(ev.get("utility", 0.0)),
                        "locked": False,
                    }
                )
        # batches: pairs from same hub
        if self.M3_MAX_BATCH >= 2 and remaining_capacity > 0.0:
            by_hub: dict[str, list[tuple]] = {}
            for neg_score, oid, o in prefiltered:
                hid = str(o.get("hub_id"))
                by_hub.setdefault(hid, []).append((neg_score, oid, o))
            pair_proposals: list[tuple] = []
            for hid in sorted(by_hub.keys()):
                pool = sorted(by_hub[hid], key=lambda item: (item[0], item[1]))[: self.M3_BATCH_POOL]
                for i in range(len(pool)):
                    for j in range(i + 1, len(pool)):
                        oi = pool[i][2]
                        oj = pool[j][2]
                        if float(oi.get("weight", 0.0)) + float(oj.get("weight", 0.0)) > remaining_capacity + 1e-6:
                            continue
                        pair_score = pool[i][0] + pool[j][0]  # both are negative pre_scores
                        pair_ids = tuple(sorted((str(oi.get("id")), str(oj.get("id")))))
                        pair_proposals.append((pair_score, pair_ids, hid, oi, oj))
            pair_proposals.sort(key=lambda item: (item[0], item[1], item[2]))
            for pair_score, pair_ids, hid, oi, oj in pair_proposals[: self.M3_K_BATCH]:
                stats["generated"] += 1
                stats["evaluated"] += 1
                ev = self._evaluate_batch_task(drone, [oi, oj], state, env)
                if ev.get("feasible"):
                    stats["feasible"] += 1
                    hub = env["hub_map"].get(hid)
                    task = self._make_task_dict(did, "pickup_deliver", hub, ev, state, env)
                    candidates.append(
                        {
                            "drone_id": did,
                            "mode": "pickup_deliver",
                            "order_ids": list(ev.get("order_ids", [])),
                            "task": task,
                            "eval": ev,
                            "utility": float(ev.get("utility", 0.0)),
                            "locked": False,
                        }
                    )
        candidates.sort(key=lambda c: (-float(c["utility"]), tuple(str(x) for x in c["order_ids"])))
        return candidates, stats

    def _match_assignments(self, state: dict, env: dict, candidates_by_drone: dict) -> tuple[dict, set]:
        selected: dict[str, dict] = {}
        used_orders: set[str] = set()
        for did in sorted(candidates_by_drone.keys()):
            for cand in candidates_by_drone[did]:
                if cand.get("locked"):
                    oids = [str(x) for x in cand.get("order_ids", [])]
                    if any(oid in used_orders for oid in oids):
                        continue
                    selected[did] = cand
                    for oid in oids:
                        used_orders.add(oid)
                    break
        remaining_drones = [did for did in sorted(candidates_by_drone.keys()) if did not in selected]
        while True:
            best_key = None
            best_did = None
            best_cand = None
            for did in remaining_drones:
                if did in selected:
                    continue
                best_for_drone_key = None
                best_for_drone_cand = None
                for cand in candidates_by_drone[did]:
                    if cand.get("locked"):
                        continue
                    oids = [str(x) for x in cand.get("order_ids", [])]
                    if any(oid in used_orders for oid in oids):
                        continue
                    drone_key = (-float(cand.get("utility", 0.0)), tuple(oids))
                    if best_for_drone_key is None or drone_key < best_for_drone_key:
                        best_for_drone_key = drone_key
                        best_for_drone_cand = cand
                if best_for_drone_cand is None:
                    continue
                key = (
                    -float(best_for_drone_cand.get("utility", 0.0)),
                    did,
                    tuple(str(x) for x in best_for_drone_cand.get("order_ids", [])),
                )
                if best_key is None or key < best_key:
                    best_key = key
                    best_did = did
                    best_cand = best_for_drone_cand
            if best_cand is None or best_did is None:
                break
            selected[best_did] = best_cand
            for oid in best_cand.get("order_ids", []):
                used_orders.add(str(oid))
        return selected, used_orders

    def _plan_assignments(self, state: dict) -> dict:
        plan_tick = int(state.get("tick", 0))
        if self._assignment_tick is None or self._assignment_tick != plan_tick:
            self._assignment_version += 1
        env = self._build_plan_env(state)
        env["plan_version"] = self._assignment_version
        active_drones = env["active_drones"]
        candidates_by_drone: dict[str, list[dict]] = {}
        stats = {"generated": 0, "evaluated": 0, "feasible": 0}
        for drone in active_drones:
            did = str(drone.get("id"))
            cargo = [str(x) for x in drone.get("cargo", [])]
            if cargo:
                stats["generated"] += 1
                stats["evaluated"] += 1
                ev = self._evaluate_cargo_task(drone, state, env)
                if ev.get("feasible"):
                    stats["feasible"] += 1
                    task = self._make_task_dict(did, "deliver_cargo", None, ev, state, env)
                    candidates_by_drone[did] = [
                        {
                            "drone_id": did,
                            "mode": "deliver_cargo",
                            "order_ids": list(ev.get("order_ids", [])),
                            "task": task,
                            "eval": ev,
                            "utility": float(ev.get("utility", 0.0)),
                            "locked": True,
                        }
                    ]
                else:
                    fallback = self._fallback_task(drone, state, env)
                    candidates_by_drone[did] = [
                        {
                            "drone_id": did,
                            "mode": str(fallback.get("mode", "idle")),
                            "order_ids": [],
                            "task": fallback,
                            "eval": ev,
                            "utility": 0.0,
                            "locked": True,
                        }
                    ]
            else:
                cand_list, cstats = self._generate_candidates(drone, state, env, set())
                candidates_by_drone[did] = cand_list
                for key in stats:
                    stats[key] += int(cstats.get(key, 0))
        selected, _used = self._match_assignments(state, env, candidates_by_drone)
        tasks: dict[str, dict] = {}
        assigned_orders: dict[str, str] = {}
        for drone in active_drones:
            did = str(drone.get("id"))
            if did in selected:
                task = selected[did]["task"]
                tasks[did] = task
                for oid in task.get("order_ids", []):
                    assigned_orders[str(oid)] = did
            else:
                tasks[did] = self._fallback_task(drone, state, env)
        tasks_sorted = {did: tasks[did] for did in sorted(tasks.keys())}
        assigned_sorted = {oid: assigned_orders[oid] for oid in sorted(assigned_orders.keys())}
        available_ids = {str(o.get("id")) for o in env["visible_available"]}
        unassigned = sorted(available_ids - set(assigned_sorted.keys()))
        plan = {
            "tick": int(env.get("tick", 0)),
            "plan_version": self._assignment_version,
            "tasks": tasks_sorted,
            "assigned_orders": assigned_sorted,
            "unassigned_orders": unassigned,
            "candidate_stats": stats,
        }
        self._assignment = plan
        self._assignment_tick = int(env.get("tick", 0))
        return plan

    def _validate_assignment_plan(self, plan: dict, state: dict) -> list[str]:
        errors: list[str] = []
        if not isinstance(plan, dict):
            return ["plan_not_dict"]
        if not isinstance(plan.get("tick"), int):
            errors.append("bad_tick")
        tasks = plan.get("tasks")
        if not isinstance(tasks, dict):
            errors.append("tasks_not_dict")
            tasks = {}
        drones_by_id = {str(d.get("id")): d for d in state.get("drones", [])}
        orders_by_id = {str(o.get("id")): o for o in state.get("orders", [])}
        active_ids = sorted(did for did, d in drones_by_id.items() if not d.get("crashed", False))
        task_ids = set(str(k) for k in tasks.keys())
        for did in active_ids:
            if did not in task_ids:
                errors.append("missing_task:" + did)
        for did in sorted(task_ids):
            if did not in active_ids:
                errors.append("unknown_or_crashed_drone:" + did)
        assigned = plan.get("assigned_orders")
        if not isinstance(assigned, dict):
            errors.append("assigned_orders_not_dict")
            assigned = {}
        seen_orders: dict[str, str] = {}
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        for did in sorted(task_ids):
            task = tasks.get(did)
            if not isinstance(task, dict):
                errors.append("task_not_dict:" + did)
                continue
            mode = str(task.get("mode", ""))
            if mode not in ("idle", "deliver_cargo", "pickup_deliver", "charge", "scan", "relay"):
                errors.append("bad_mode:" + did)
            oids = [str(x) for x in task.get("order_ids", [])]
            if not isinstance(task.get("steps", []), list):
                errors.append("bad_steps:" + did)
            elif mode != "idle" and len(task.get("steps", [])) == 0:
                errors.append("empty_steps:" + did)
            if len(oids) != len(set(oids)):
                errors.append("duplicate_order_in_task:" + did)
            drone = drones_by_id.get(did)
            for oid in oids:
                if oid in seen_orders:
                    errors.append("duplicate_order_assignment:" + oid)
                else:
                    seen_orders[oid] = did
                if oid not in orders_by_id:
                    errors.append("unknown_order:" + oid)
                    continue
                o = orders_by_id[oid]
                if mode == "pickup_deliver":
                    if o.get("status") != "AVAILABLE":
                        errors.append("order_not_available:" + oid)
                elif mode == "deliver_cargo":
                    if drone is None or oid not in [str(c) for c in drone.get("cargo", [])]:
                        errors.append("cargo_not_owned:" + oid)
                else:
                    errors.append("orders_in_non_order_mode:" + did)
                if mode in ("pickup_deliver", "deliver_cargo"):
                    pdt = task.get("predicted_deliver_ticks", {})
                    if oid not in pdt:
                        errors.append("missing_predicted_deliver:" + oid)
                    else:
                        dt = int(pdt[oid])
                        if dt > int(o.get("expire_tick", 10**9)):
                            errors.append("deliver_after_expire:" + oid)
                        if dt > max_ticks - 1:
                            errors.append("deliver_after_scenario:" + oid)
            if drone is not None and oids:
                wsum = sum(float(orders_by_id[oid].get("weight", 0.0)) for oid in oids if oid in orders_by_id)
                cap = float(drone.get("max_payload", 0.0))
                if mode == "pickup_deliver":
                    if float(drone.get("payload_weight", 0.0)) + wsum > cap + 1e-6:
                        errors.append("overweight_task:" + did)
                elif mode == "deliver_cargo":
                    if wsum > cap + 1e-6:
                        errors.append("overweight_task:" + did)
            if mode in ("pickup_deliver", "deliver_cargo") and drone is not None:
                min_res = task.get("predicted_min_reserve")
                if min_res is not None and float(min_res) + 1e-9 < self._reserve_margin(drone):
                    errors.append("reserve_violation:" + did)
        if set(str(k) for k in assigned.keys()) != set(seen_orders.keys()):
            errors.append("assigned_map_mismatch")
        else:
            for oid, did in assigned.items():
                if seen_orders.get(str(oid)) != str(did):
                    errors.append("assigned_wrong_drone:" + str(oid))
        available_ids = sorted(str(o.get("id")) for o in state.get("orders", []) if o.get("status") == "AVAILABLE")
        unassigned = plan.get("unassigned_orders", [])
        if not isinstance(unassigned, list):
            errors.append("unassigned_not_list")
        else:
            if len(unassigned) != len(set(str(x) for x in unassigned)):
                errors.append("duplicate_unassigned")
            expected = sorted(set(available_ids) - set(seen_orders.keys()))
            if sorted(str(x) for x in unassigned) != expected:
                errors.append("unassigned_mismatch")
        return errors

    # ------------------------------------------------------------------
    # M1: Safety-first execution layer
    # ------------------------------------------------------------------

    # M1 safety-first execution constants
    M1_MIN_BATTERY_AFTER = 0.10
    M1_RADIUS_EPS = 0.05
    M1_STORM_CHECK_PAD = 0.50
    M1_NFZ_CHECK_PAD = 0.05
    M1_RETURN_ENERGY_FACTOR = 1.35
    M1_RETURN_ENERGY_BUFFER = 0.50
    M1_RETURN_STORM_FACTOR = 3.0
    M1_RETURN_NFZ_FACTOR = 2.0
    M1_DETOUR_CLEARANCE = 35.0
    M1_DETOUR_ANGLES = 12
    M1_RADIUS_TRIGGER_EPS = 0.20

    def _m1_active_nfzs(self, state: dict) -> list[dict]:
        return self._active_nfzs_at(state, int(state.get("tick", 0)))

    def _m1_padded_storms(self, state: dict) -> list[dict]:
        out: list[dict] = []
        for s in sorted(state.get("storms", []), key=lambda q: str(q.get("id", ""))):
            c = dict(s)
            c["radius"] = float(c.get("radius", 0.0)) + self.M1_STORM_CHECK_PAD
            out.append(c)
        return out

    def _m1_padded_nfzs(self, state: dict) -> list[dict]:
        out: list[dict] = []
        for z in sorted(self._m1_active_nfzs(state), key=lambda q: str(q.get("id", ""))):
            c = dict(z)
            c["radius"] = float(c.get("radius", 0.0)) + self.M1_NFZ_CHECK_PAD
            c["status"] = "ACTIVE"
            out.append(c)
        return out

    def _m1_energy_to_hub(self, x: float, y: float, payload_weight: float, drone: dict, hub: dict, state: dict) -> float:
        hx = float(hub.get("x", 0.0))
        hy = float(hub.get("y", 0.0))
        dist = max(0.0, distance(x, y, hx, hy) - (HUB_DOCK_RADIUS - self.M1_RADIUS_EPS))
        if dist <= 1e-9:
            return 0.0
        spec = DRONE_SPECS.get(str(drone.get("drone_class", "SCOUT")), DRONE_SPECS["SCOUT"])
        max_speed = max(1.0, float(drone.get("max_speed", spec["max_speed"])))
        base_drain = float(spec["base_drain"])
        speed = max(1.0, max_speed * 0.85)  # conservative wind headroom
        drain_mult = 1.0
        padded_storms = self._m1_padded_storms(state)
        padded_nfzs = self._m1_padded_nfzs(state)
        if padded_storms and intersects_storm(x, y, hx, hy, padded_storms):
            speed *= STORM_SPEED_MULT
            drain_mult *= STORM_BATTERY_MULT
        for z in padded_nfzs:
            if segment_intersects_circle(
                x, y, hx, hy, float(z.get("x", 0.0)), float(z.get("y", 0.0)), float(z.get("radius", 0.0))
            ):
                speed *= NFZ_SPEED_MULT
                drain_mult *= self.M1_RETURN_NFZ_FACTOR
                break
        ticks = max(1, int(math.ceil(dist / max(1.0, speed))))
        step = dist / ticks
        per_tick = (base_drain + DIST_DRAIN_COEFF * step + WEIGHT_DRAIN_COEFF * max(0.0, payload_weight)) * drain_mult
        return ticks * per_tick * self.M1_RETURN_ENERGY_FACTOR + self.M1_RETURN_ENERGY_BUFFER

    def _m1_min_hub_energy(self, x: float, y: float, payload_weight: float, drone: dict, state: dict) -> tuple[float, dict | None]:
        hubs = state.get("hubs") or self.hub_list
        best_cost = None
        best_hub = None
        for h in sorted(hubs, key=lambda q: str(q.get("id", ""))):
            cost = self._m1_energy_to_hub(x, y, payload_weight, drone, h, state)
            if best_cost is None or cost < best_cost - 1e-12:
                best_cost = cost
                best_hub = h
        if best_cost is None:
            return 0.0, None
        return best_cost, best_hub

    def _m1_pick_return_hub(self, drone: dict, state: dict) -> dict | None:
        hubs = state.get("hubs") or self.hub_list
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        payload = float(drone.get("payload_weight", 0.0))
        battery = float(drone.get("battery", 0.0))
        best_any = None
        best_any_cost = None
        best_powered = None
        best_powered_cost = None
        for h in sorted(hubs, key=lambda q: str(q.get("id", ""))):
            cost = self._m1_energy_to_hub(x, y, payload, drone, h, state)
            if best_any_cost is None or cost < best_any_cost - 1e-12:
                best_any_cost = cost
                best_any = h
            if str(h.get("power_status", "ONLINE")) != "OUTAGE":
                if best_powered_cost is None or cost < best_powered_cost - 1e-12:
                    best_powered_cost = cost
                    best_powered = h
        if best_powered is not None and best_powered_cost is not None:
            if best_powered_cost <= max(0.0, battery - self.M1_MIN_BATTERY_AFTER):
                return best_powered
        return best_any if best_any is not None else best_powered

    def _m1_simulate_action(self, drone: dict, action: dict, state: dict, padded_storms: list[dict], padded_nfzs: list[dict]) -> dict:
        hubs = state.get("hubs") or self.hub_list
        wind = state.get("wind") or {"vx": 0.0, "vy": 0.0}
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        battery = float(drone.get("battery", 0.0))
        payload = float(drone.get("payload_weight", 0.0))
        atype = str(action.get("type", "IDLE")).upper() if isinstance(action, dict) else "IDLE"
        out = {
            "type": atype,
            "new_x": x,
            "new_y": y,
            "battery_after": battery,
            "payload_after": payload,
            "crashed": False,
            "nfz_hit": False,
            "storm_hit": False,
            "drain": 0.0,
            "invalid": False,
        }
        if atype == "MOVE":
            tx = action.get("x")
            ty = action.get("y")
            if (
                isinstance(tx, bool)
                or isinstance(ty, bool)
                or not isinstance(tx, (int, float))
                or not isinstance(ty, (int, float))
            ):
                out["invalid"] = True
                return out
            tx_f = float(tx)
            ty_f = float(ty)
            if not (math.isfinite(tx_f) and math.isfinite(ty_f)):
                out["invalid"] = True
                return out
            if not (0.0 <= tx_f <= self.map_size and 0.0 <= ty_f <= self.map_size):
                out["invalid"] = True
                return out
            sim = self._simulate_move(drone, tx_f, ty_f, wind, padded_storms, padded_nfzs)
            nx = sim["new_x"]
            ny = sim["new_y"]
            drain = float(sim["drain"])
            new_bat, crashed = self._apply_battery_drain(battery, drain, nx, ny, hubs)
            out.update(
                {
                    "new_x": nx,
                    "new_y": ny,
                    "battery_after": new_bat,
                    "crashed": crashed,
                    "nfz_hit": sim["nfz_hit_id"] is not None,
                    "storm_hit": bool(sim["storm_hit"] or sim["storm_start"]),
                    "drain": drain,
                }
            )
            return out
        if atype == "IDLE":
            drain, nfz_v = self._stationary_drain(x, y, hubs, padded_storms, padded_nfzs, "idle")
            new_bat, crashed = self._apply_battery_drain(battery, drain, x, y, hubs)
            out.update(
                {
                    "battery_after": new_bat,
                    "crashed": crashed,
                    "nfz_hit": bool(nfz_v),
                    "storm_hit": in_storm(x, y, padded_storms),
                    "drain": drain,
                }
            )
            return out
        if atype == "DELIVER":
            drain, nfz_v = self._stationary_drain(x, y, hubs, padded_storms, padded_nfzs, "deliver")
            new_bat, crashed = self._apply_battery_drain(battery, drain, x, y, hubs)
            payload_after = payload
            oid = str(action.get("order_id", ""))
            orders_by_id = {str(o.get("id")): o for o in state.get("orders", [])}
            o = orders_by_id.get(oid)
            if o is not None and oid in [str(c) for c in drone.get("cargo", [])] and o.get("status") == "LOADED":
                payload_after = max(0.0, round(payload - float(o.get("weight", 0.0)), 4))
            out.update(
                {
                    "battery_after": new_bat,
                    "payload_after": payload_after,
                    "crashed": crashed,
                    "nfz_hit": bool(nfz_v),
                    "storm_hit": in_storm(x, y, padded_storms),
                    "drain": drain,
                }
            )
            return out
        if atype == "LOAD":
            payload_after = payload
            hub_id = str(action.get("hub_id", ""))
            orders_by_id = {str(o.get("id")): o for o in state.get("orders", [])}
            max_payload = float(drone.get("max_payload", 0.0))
            add = 0.0
            for oid_raw in action.get("order_ids", []) if isinstance(action.get("order_ids"), list) else []:
                oid = str(oid_raw)
                o = orders_by_id.get(oid)
                if o is not None and o.get("status") == "AVAILABLE" and str(o.get("hub_id")) == hub_id:
                    w = float(o.get("weight", 0.0))
                    if payload + add + w <= max_payload + 1e-6:
                        add += w
            payload_after = min(max_payload, payload + add)
            out["payload_after"] = payload_after
            return out
        if atype in ("UNLOAD", "CHARGE"):
            return out
        out["invalid"] = True
        return out

    def _m1_choose_move_target(
        self,
        drone: dict,
        state: dict,
        desired_x: float,
        desired_y: float,
        enforce_return_invariant: bool,
        avoid_storm: bool = True,
    ) -> dict | None:
        x0 = float(drone.get("x", 0.0))
        y0 = float(drone.get("y", 0.0))
        battery = float(drone.get("battery", 0.0))
        payload = float(drone.get("payload_weight", 0.0))
        map_size = float(state.get("map_size", self.map_size))
        map_size = self.map_size if map_size <= 0.0 else map_size
        storms = self._m1_padded_storms(state)
        nfzs = self._m1_padded_nfzs(state)
        hubs = state.get("hubs") or self.hub_list
        wind = state.get("wind") or {"vx": 0.0, "vy": 0.0}
        reserve = self._reserve_margin(drone)

        dx = max(0.0, min(map_size, float(desired_x)))
        dy = max(0.0, min(map_size, float(desired_y)))
        candidates: list[tuple[float, float]] = []
        seen: set[tuple[float, float]] = set()

        def add_candidate(tx: float, ty: float) -> None:
            if not (math.isfinite(tx) and math.isfinite(ty)):
                return
            cx = max(0.0, min(map_size, float(tx)))
            cy = max(0.0, min(map_size, float(ty)))
            key = (round(cx, 4), round(cy, 4))
            if key in seen:
                return
            seen.add(key)
            candidates.append((cx, cy))

        add_candidate(dx, dy)
        start_in_nfz = in_nfz(x0, y0, nfzs)
        start_in_storm = in_storm(x0, y0, storms)

        blockers: list[tuple[float, float, float]] = []
        for z in nfzs:
            zx = float(z.get("x", 0.0))
            zy = float(z.get("y", 0.0))
            zr = float(z.get("radius", 0.0))
            inside = math.hypot(x0 - zx, y0 - zy) <= zr
            crosses = segment_intersects_circle(x0, y0, dx, dy, zx, zy, zr)
            if inside or crosses:
                blockers.append((zx, zy, zr))
        for s in storms:
            sx = float(s.get("x", 0.0))
            sy = float(s.get("y", 0.0))
            sr = float(s.get("radius", 0.0))
            inside = math.hypot(x0 - sx, y0 - sy) <= sr
            crosses = segment_intersects_circle(x0, y0, dx, dy, sx, sy, sr)
            if inside or crosses:
                blockers.append((sx, sy, sr))

        for bx, by, br in blockers:
            for i in range(self.M1_DETOUR_ANGLES):
                ang = 2.0 * math.pi * i / float(self.M1_DETOUR_ANGLES)
                rr = br + self.M1_DETOUR_CLEARANCE
                add_candidate(bx + rr * math.cos(ang), by + rr * math.sin(ang))

        best_action = None
        best_key = None
        for tx, ty in candidates:
            sim = self._simulate_move(drone, tx, ty, wind, storms, nfzs)
            nx = float(sim["new_x"])
            ny = float(sim["new_y"])
            drain = float(sim["drain"])
            new_bat, crashed = self._apply_battery_drain(battery, drain, nx, ny, hubs)
            if crashed or new_bat <= self.M1_MIN_BATTERY_AFTER:
                continue
            nfz_hit = sim["nfz_hit_id"] is not None
            if nfz_hit and not start_in_nfz:
                continue
            nfz_key = 0
            if start_in_nfz:
                nfz_key = 1 if in_nfz(nx, ny, nfzs) else 0
            storm_hit = bool(sim["storm_hit"] or sim["storm_start"] or in_storm(nx, ny, storms))
            storm_key = 1 if storm_hit else 0
            if enforce_return_invariant:
                energy_hub, _hub = self._m1_min_hub_energy(nx, ny, payload, drone, state)
                if new_bat + 1e-9 < energy_hub + reserve:
                    continue
            rem = distance(nx, ny, dx, dy)
            if avoid_storm:
                key = (nfz_key, storm_key, round(rem, 6), round(-new_bat, 6), round(tx, 6), round(ty, 6))
            else:
                key = (nfz_key, round(rem, 6), storm_key, round(-new_bat, 6), round(tx, 6), round(ty, 6))
            if best_key is None or key < best_key:
                best_key = key
                best_action = {"type": "MOVE", "x": float(tx), "y": float(ty)}
        return best_action

    def _m1_choose_return_action(self, drone: dict, state: dict) -> dict | None:
        hubs = state.get("hubs") or self.hub_list
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        battery = float(drone.get("battery", 0.0))
        max_battery = float(drone.get("max_battery", 0.0))
        current_hub = self._hub_at(x, y, hubs)
        target_hub = self._m1_pick_return_hub(drone, state)
        if target_hub is None:
            if current_hub is not None:
                return {"type": "IDLE"}
            return None
        if current_hub is not None and str(current_hub.get("id")) == str(target_hub.get("id")):
            if str(current_hub.get("power_status", "ONLINE")) != "OUTAGE":
                if battery < max_battery - 1e-6:
                    return {"type": "CHARGE", "hub_id": str(current_hub.get("id"))}
                return {"type": "IDLE"}
            return {"type": "IDLE"}
        move = self._m1_choose_move_target(
            drone,
            state,
            float(target_hub.get("x", 0.0)),
            float(target_hub.get("y", 0.0)),
            enforce_return_invariant=False,
            avoid_storm=False,
        )
        if move is not None:
            return move
        if current_hub is not None:
            return {"type": "IDLE"}
        return None

    def _m1_cargo_action(self, drone: dict, task_order_ids: list[str], state: dict) -> dict | None:
        orders_by_id = {str(o.get("id")): o for o in state.get("orders", [])}
        cargo = [str(c) for c in drone.get("cargo", [])]
        cargo_set = set(cargo)
        ordered_ids: list[str] = []
        for oid in task_order_ids:
            if oid in cargo_set and oid not in ordered_ids:
                ordered_ids.append(oid)
        for oid in sorted(cargo):
            if oid not in ordered_ids:
                ordered_ids.append(oid)
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        for oid in ordered_ids:
            o = orders_by_id.get(oid)
            if o is None or o.get("status") != "LOADED":
                continue
            ox = float(o.get("x", 0.0))
            oy = float(o.get("y", 0.0))
            if distance(x, y, ox, oy) <= DELIVERY_RADIUS - self.M1_RADIUS_TRIGGER_EPS:
                return {"type": "DELIVER", "order_id": oid}
            return {"type": "MOVE", "x": ox, "y": oy}
        return None

    def _m1_task_action(self, drone: dict, task: dict | None, state: dict) -> dict | None:
        if not isinstance(task, dict):
            return self._m1_safe_fallback_action(drone, state)
        mode = str(task.get("mode", "idle"))
        orders_by_id = {str(o.get("id")): o for o in state.get("orders", [])}
        hubs = state.get("hubs") or self.hub_list
        hub_map = {str(h.get("id")): h for h in hubs}
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        battery = float(drone.get("battery", 0.0))
        max_battery = float(drone.get("max_battery", 0.0))
        cargo = [str(c) for c in drone.get("cargo", [])]
        task_order_ids = [str(o) for o in task.get("order_ids", [])] if isinstance(task.get("order_ids"), list) else []

        if mode == "pickup_deliver":
            if cargo:
                act = self._m1_cargo_action(drone, task_order_ids, state)
                if act is not None:
                    return act
            hub = None
            steps = task.get("steps", [])
            if isinstance(steps, list):
                for st in steps:
                    if isinstance(st, dict) and st.get("hub_id") is not None:
                        hub = hub_map.get(str(st.get("hub_id")))
                        if hub is not None:
                            break
            if hub is None:
                for oid in task_order_ids:
                    o = orders_by_id.get(oid)
                    if o is not None:
                        hub = hub_map.get(str(o.get("hub_id")))
                        if hub is not None:
                            break
            if hub is None:
                return self._m1_safe_fallback_action(drone, state)
            hx = float(hub.get("x", 0.0))
            hy = float(hub.get("y", 0.0))
            if distance(x, y, hx, hy) <= HUB_DOCK_RADIUS - self.M1_RADIUS_TRIGGER_EPS:
                hub_id = str(hub.get("id"))
                loadable: list[str] = []
                for oid in task_order_ids:
                    o = orders_by_id.get(oid)
                    if (
                        o is not None
                        and o.get("status") == "AVAILABLE"
                        and str(o.get("hub_id")) == hub_id
                        and oid not in loadable
                    ):
                        loadable.append(oid)
                if loadable:
                    return {"type": "LOAD", "hub_id": hub_id, "order_ids": loadable}
                return self._m1_safe_fallback_action(drone, state)
            return {"type": "MOVE", "x": hx, "y": hy}

        if mode == "deliver_cargo":
            act = self._m1_cargo_action(drone, task_order_ids, state)
            if act is not None:
                return act
            return self._m1_safe_fallback_action(drone, state)

        if mode == "charge":
            hub = None
            steps = task.get("steps", [])
            if isinstance(steps, list):
                for st in steps:
                    if isinstance(st, dict) and st.get("hub_id") is not None:
                        hub = hub_map.get(str(st.get("hub_id")))
                        if hub is not None:
                            break
            if hub is None:
                hub = self._m1_pick_return_hub(drone, state)
            if hub is None:
                return {"type": "IDLE"}
            hx = float(hub.get("x", 0.0))
            hy = float(hub.get("y", 0.0))
            if distance(x, y, hx, hy) <= HUB_DOCK_RADIUS - self.M1_RADIUS_TRIGGER_EPS:
                if str(hub.get("power_status", "ONLINE")) != "OUTAGE":
                    if battery < max_battery - 1e-6:
                        return {"type": "CHARGE", "hub_id": str(hub.get("id"))}
                    return {"type": "IDLE"}
                alt = None
                for h in sorted(hubs, key=lambda q: str(q.get("id", ""))):
                    if str(h.get("power_status", "ONLINE")) == "OUTAGE":
                        continue
                    if str(h.get("id")) == str(hub.get("id")):
                        continue
                    if alt is None or distance(x, y, float(h.get("x", 0.0)), float(h.get("y", 0.0))) < distance(
                        x, y, float(alt.get("x", 0.0)), float(alt.get("y", 0.0))
                    ):
                        alt = h
                if alt is not None:
                    return {"type": "MOVE", "x": float(alt.get("x", 0.0)), "y": float(alt.get("y", 0.0))}
                return {"type": "IDLE"}
            return {"type": "MOVE", "x": hx, "y": hy}

        if mode == "idle":
            if self._hub_at(x, y, hubs) is not None:
                return {"type": "IDLE"}
            hub = self._m1_pick_return_hub(drone, state)
            if hub is not None:
                return {"type": "MOVE", "x": float(hub.get("x", 0.0)), "y": float(hub.get("y", 0.0))}
            return {"type": "IDLE"}

        return self._m1_safe_fallback_action(drone, state)

    def _m1_apply_safety(self, drone: dict, action: dict | None, state: dict) -> dict | None:
        if not isinstance(action, dict):
            return self._m1_safe_fallback_action(drone, state)
        atype = str(action.get("type", "IDLE")).upper()
        hubs = state.get("hubs") or self.hub_list
        hub_map = {str(h.get("id")): h for h in hubs}
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        battery = float(drone.get("battery", 0.0))
        max_battery = float(drone.get("max_battery", 0.0))
        payload = float(drone.get("payload_weight", 0.0))
        padded_storms = self._m1_padded_storms(state)
        padded_nfzs = self._m1_padded_nfzs(state)
        current_hub = self._hub_at(x, y, hubs)

        if atype == "MOVE":
            tx = action.get("x")
            ty = action.get("y")
            if (
                isinstance(tx, bool)
                or isinstance(ty, bool)
                or not isinstance(tx, (int, float))
                or not isinstance(ty, (int, float))
            ):
                return self._m1_choose_return_action(drone, state) or self._m1_safe_fallback_action(drone, state)
            tx_f = float(tx)
            ty_f = float(ty)
            if not (math.isfinite(tx_f) and math.isfinite(ty_f)):
                return self._m1_choose_return_action(drone, state) or self._m1_safe_fallback_action(drone, state)
            move = self._m1_choose_move_target(drone, state, tx_f, ty_f, enforce_return_invariant=True)
            if move is not None:
                return move
            return self._m1_choose_return_action(drone, state) or self._m1_safe_fallback_action(drone, state)

        if atype == "CHARGE":
            hub = hub_map.get(str(action.get("hub_id", "")))
            if hub is None or distance(x, y, float(hub.get("x", 0.0)), float(hub.get("y", 0.0))) > HUB_DOCK_RADIUS - self.M1_RADIUS_EPS:
                return self._m1_safe_fallback_action(drone, state)
            if str(hub.get("power_status", "ONLINE")) == "OUTAGE":
                return self._m1_choose_return_action(drone, state) or {"type": "IDLE"}
            return {"type": "CHARGE", "hub_id": str(hub.get("id"))}

        if atype in ("IDLE", "DELIVER") and current_hub is None and in_nfz(x, y, padded_nfzs):
            target_hub = self._m1_pick_return_hub(drone, state)
            if target_hub is not None:
                esc = self._m1_choose_move_target(
                    drone,
                    state,
                    float(target_hub.get("x", 0.0)),
                    float(target_hub.get("y", 0.0)),
                    enforce_return_invariant=False,
                    avoid_storm=False,
                )
                if esc is not None:
                    return esc
            esc = self._m1_choose_move_target(drone, state, x + 200.0, y + 200.0, enforce_return_invariant=False)
            if esc is not None:
                return esc

        sim = self._m1_simulate_action(drone, action, state, padded_storms, padded_nfzs)
        if sim.get("invalid"):
            return self._m1_safe_fallback_action(drone, state)
        if sim.get("crashed") or float(sim.get("battery_after", 0.0)) <= self.M1_MIN_BATTERY_AFTER:
            return self._m1_choose_return_action(drone, state) or self._m1_safe_fallback_action(drone, state)

        if atype == "IDLE" and current_hub is None:
            energy_hub, _ = self._m1_min_hub_energy(x, y, payload, drone, state)
            if float(sim.get("battery_after", 0.0)) + 1e-9 < energy_hub + self._reserve_margin(drone):
                return self._m1_choose_return_action(drone, state) or action
        if atype == "DELIVER" and current_hub is None:
            energy_hub, _ = self._m1_min_hub_energy(x, y, float(sim.get("payload_after", payload)), drone, state)
            if float(sim.get("battery_after", 0.0)) + 1e-9 < energy_hub + self._reserve_margin(drone):
                return self._m1_choose_return_action(drone, state) or action
        if atype == "IDLE" and in_nfz(x, y, padded_nfzs) and current_hub is None:
            return self._m1_choose_return_action(drone, state) or action
        if atype == "DELIVER" and in_nfz(x, y, padded_nfzs) and current_hub is None:
            return self._m1_choose_return_action(drone, state) or action
        return action

    def _m1_guard_action(self, drone: dict, action: dict | None, state: dict, claimed_orders: set[str]) -> dict | None:
        if not isinstance(action, dict):
            return None
        atype = str(action.get("type", "")).upper()
        hubs = state.get("hubs") or self.hub_list
        hub_map = {str(h.get("id")): h for h in hubs}
        orders_by_id = {str(o.get("id")): o for o in state.get("orders", [])}
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        cargo = [str(c) for c in drone.get("cargo", [])]

        if atype == "MOVE":
            tx = action.get("x")
            ty = action.get("y")
            if (
                isinstance(tx, bool)
                or isinstance(ty, bool)
                or not isinstance(tx, (int, float))
                or not isinstance(ty, (int, float))
            ):
                return None
            tx_f = float(tx)
            ty_f = float(ty)
            if not (math.isfinite(tx_f) and math.isfinite(ty_f)):
                return None
            if not (0.0 <= tx_f <= self.map_size and 0.0 <= ty_f <= self.map_size):
                return None
            return {"type": "MOVE", "x": tx_f, "y": ty_f}

        if atype == "IDLE":
            return {"type": "IDLE"}

        if atype == "LOAD":
            hub_id = str(action.get("hub_id", ""))
            hub = hub_map.get(hub_id)
            if hub is None:
                return None
            if distance(x, y, float(hub.get("x", 0.0)), float(hub.get("y", 0.0))) > HUB_DOCK_RADIUS - self.M1_RADIUS_EPS:
                return None
            raw_ids = action.get("order_ids")
            if not isinstance(raw_ids, list) or len(raw_ids) == 0:
                return None
            accepted: list[str] = []
            current_payload = float(drone.get("payload_weight", 0.0))
            max_payload = float(drone.get("max_payload", 0.0))
            for oid_raw in raw_ids:
                oid = str(oid_raw)
                if oid in accepted or oid in claimed_orders:
                    continue
                o = orders_by_id.get(oid)
                if o is None or o.get("status") != "AVAILABLE":
                    continue
                if str(o.get("hub_id")) != hub_id:
                    continue
                w = float(o.get("weight", 0.0))
                if current_payload + w > max_payload + 1e-9:
                    continue
                accepted.append(oid)
                current_payload += w
            if not accepted:
                return None
            return {"type": "LOAD", "hub_id": hub_id, "order_ids": accepted}

        if atype == "UNLOAD":
            hub_id = str(action.get("hub_id", ""))
            hub = hub_map.get(hub_id)
            if hub is None:
                return None
            if distance(x, y, float(hub.get("x", 0.0)), float(hub.get("y", 0.0))) > HUB_DOCK_RADIUS - self.M1_RADIUS_EPS:
                return None
            raw_ids = action.get("order_ids")
            if not isinstance(raw_ids, list) or len(raw_ids) == 0:
                return None
            accepted: list[str] = []
            for oid_raw in raw_ids:
                oid = str(oid_raw)
                o = orders_by_id.get(oid)
                if oid in cargo and o is not None and o.get("status") == "LOADED" and oid not in accepted:
                    accepted.append(oid)
            if not accepted:
                return None
            return {"type": "UNLOAD", "hub_id": hub_id, "order_ids": accepted}

        if atype == "DELIVER":
            oid = str(action.get("order_id", ""))
            o = orders_by_id.get(oid)
            if o is None or o.get("status") != "LOADED" or oid not in cargo:
                return None
            if distance(x, y, float(o.get("x", 0.0)), float(o.get("y", 0.0))) > DELIVERY_RADIUS - self.M1_RADIUS_EPS:
                return None
            return {"type": "DELIVER", "order_id": oid}

        if atype == "CHARGE":
            hub_id = str(action.get("hub_id", ""))
            hub = hub_map.get(hub_id)
            if hub is None:
                return None
            if distance(x, y, float(hub.get("x", 0.0)), float(hub.get("y", 0.0))) > HUB_DOCK_RADIUS - self.M1_RADIUS_EPS:
                return None
            if str(hub.get("power_status", "ONLINE")) == "OUTAGE":
                return None
            return {"type": "CHARGE", "hub_id": hub_id}

        return None

    def _m1_safe_fallback_action(self, drone: dict, state: dict) -> dict:
        hubs = state.get("hubs") or self.hub_list
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        if self._hub_at(x, y, hubs) is not None:
            return {"type": "IDLE"}
        act = self._m1_choose_return_action(drone, state)
        if act is not None:
            return act
        return {"type": "IDLE"}

    def _m1_last_resort_action(self, drone: dict, state: dict) -> dict:
        hubs = state.get("hubs") or self.hub_list
        x = float(drone.get("x", 0.0))
        y = float(drone.get("y", 0.0))
        battery = float(drone.get("battery", 0.0))
        padded_storms = self._m1_padded_storms(state)
        padded_nfzs = self._m1_padded_nfzs(state)
        if self._hub_at(x, y, hubs) is not None:
            return {"type": "IDLE"}
        target = None
        best_dist = None
        for h in sorted(hubs, key=lambda q: str(q.get("id", ""))):
            d = distance(x, y, float(h.get("x", 0.0)), float(h.get("y", 0.0)))
            if best_dist is None or d < best_dist - 1e-9:
                best_dist = d
                target = h
        options: list[dict] = []
        if target is not None:
            options.append({"type": "MOVE", "x": float(target.get("x", 0.0)), "y": float(target.get("y", 0.0))})
        options.append({"type": "IDLE"})
        for opt in options:
            sim = self._m1_simulate_action(drone, opt, state, padded_storms, padded_nfzs)
            if not sim.get("crashed") and float(sim.get("battery_after", 0.0)) > self.M1_MIN_BATTERY_AFTER:
                return opt
        return {"type": "IDLE"}
