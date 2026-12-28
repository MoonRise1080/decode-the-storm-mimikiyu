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
MAX_CANDIDATES = 4  # orders safety-checked per drone and tick (total across M3 preferred + greedy)


class SkyFleetController:
    """Greedy order choice behind forecast-driven safety checks."""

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
    # Q9: batching stays disabled until a batch-aware safety executor exists (M5).
    M3_MAX_BATCH = 1
    M3_BATCH_POOL = 3
    M3_PLAN_HORIZON = 80
    M3_CHARGE_THRESHOLD_FRACTION = 0.35
    # Q4: value-per-tick scoring constants.
    M3_TARGET_BONUS = 1.3
    M3_CYCLE_RETURN_WEIGHT = 0.5
    M3_CYCLE_RECHARGE_WEIGHT = 0.5
    # Docked drones below this battery fraction are left to the greedy charge-for-order
    # fallback (saves evaluating M3 candidates that would fail and parallelizes charging).
    M3_SKIP_LOW_BATTERY_FRACTION = 0.25

    # M4: adaptive fleet drafting constants (Q6/Q7).
    M4_CLASS_WEIGHT = {"SCOUT": 1.0, "RUNNER": 1.25, "HEAVY": 1.6}
    M4_HEAVY_ONE_BONUS = 0.65
    M4_HEAVY_EXTRA_PENALTY = 1.6
    M4_RECON_SCOUT_BONUS = 0.75
    M4_BALANCE_BONUS = 0.2
    M4_IMBALANCE_WEIGHT = 0.35
    M4_BUDGET_UTIL_WEIGHT = 0.35
    M4_HUB_CROWD_PENALTY = 0.35
    M4_HUB_UNUSED_BONUS = 2.0
    M4_PAD_WEIGHT = 0.45
    M4_BLACKOUT_PENALTY = 0.55

    # M5 advanced features (each one can be switched off for ablation runs).
    M5_ENDGAME_TICKS = 25  # final ticks in which a delivery may finish hovering instead of at a hub
    M5_BATCH = True
    M5_BATCH_POOL = 4  # second orders safety-checked per load
    M5_BATCH_GAIN = 1.3  # a pair must beat the single order's value per tick by this factor
    M5_RECON = True
    M5_RECON_LOOKAHEAD = 40  # start looking for a scout this many ticks before a zone opens
    M5_RECON_CAPTURE = 0.2  # expected share of the hidden value the fleet really collects
    M5_PAD_AWARE = False  # benchmarked: no gain

    def __init__(self, config: dict) -> None:
        self.hubs = {h["id"]: h for h in config.get("hubs", [])}
        self.hub_list = [dict(h) for h in config.get("hubs", [])]
        self.map_size = float(config.get("map_size", 1000.0))
        self.max_ticks = int(config.get("max_ticks", 240))
        self.initial_storms = [dict(s) for s in config.get("initial_storms", [])]
        self.initial_hub_blackouts = [dict(b) for b in config.get("initial_hub_blackouts", [])]
        self.initial_recon_zones = [dict(z) for z in config.get("initial_recon_zones", [])]
        self._surge_tracker: dict[str, dict] = {}
        self._route: dict[str, list[str]] = {}  # drone id -> planned drop order of a batch
        self._pad_wait: dict[str, int] = {}  # hub id -> estimated ticks until a pad frees up
        self._seek: dict[str, str] = {}  # drone id -> order id it is flying to pick up
        self._assignment: dict | None = None
        self._assignment_version = 0
        self._assignment_tick: int | None = None
        self._max_visible_orders = 0
        self._seen_order_ids: set[str] = set()

    # ------------------------------------------------------------------
    # M4: adaptive fleet drafting (pure / stateless, config-driven)
    # ------------------------------------------------------------------

    def _draft_specs(self, config: dict) -> dict[str, dict]:
        """Class costs from config['drone_specs'] with DRONE_SPECS fallback (no mutation)."""
        raw = config.get("drone_specs") if isinstance(config.get("drone_specs"), dict) else {}
        out: dict[str, dict] = {}
        for cls_name in ("SCOUT", "RUNNER", "HEAVY"):
            entry = raw.get(cls_name) if isinstance(raw.get(cls_name), dict) else {}
            base = DRONE_SPECS[cls_name]
            try:
                cost = int(entry.get("cost", base["cost"]))
            except Exception:
                cost = int(base["cost"])
            out[cls_name] = {"cost": max(0, cost)}
        return out

    def _draft_features(self, config: dict) -> dict | None:
        hubs_raw = config.get("hubs")
        if not isinstance(hubs_raw, list) or not hubs_raw:
            return None
        hubs = []
        for h in hubs_raw:
            if not isinstance(h, dict) or "id" not in h:
                return None
            try:
                hubs.append(
                    {
                        "id": str(h["id"]),
                        "x": float(h.get("x", 0.0)),
                        "y": float(h.get("y", 0.0)),
                        "charge_pads": max(0.0, float(h.get("charge_pads", 1))),
                    }
                )
            except Exception:
                return None
        hubs.sort(key=lambda h: h["id"])
        hub_ids = [h["id"] for h in hubs]
        map_size = float(config.get("map_size", 1000.0) or 1000.0)
        max_ticks = int(config.get("max_ticks", 240) or 240)

        # Spatial responsibility share: each sample point belongs to its nearest hub.
        samples = [
            (map_size * fx, map_size * fy)
            for fx in (0.1, 0.3, 0.5, 0.7, 0.9)
            for fy in (0.1, 0.3, 0.5, 0.7, 0.9)
        ]
        coverage = {hid: 0.0 for hid in hub_ids}
        for px, py in samples:
            best_key = None
            best_hid = None
            for h in hubs:
                d2 = (h["x"] - px) ** 2 + (h["y"] - py) ** 2
                key = (d2, h["id"])
                if best_key is None or key < best_key:
                    best_key = key
                    best_hid = h["id"]
            if best_hid is not None:
                coverage[best_hid] += 1.0 / len(samples)

        max_pads = max([h["charge_pads"] for h in hubs] + [1.0])
        blackout_penalty = {hid: 0.0 for hid in hub_ids}
        for b in config.get("initial_hub_blackouts", []) or []:
            if not isinstance(b, dict):
                continue
            hid = str(b.get("hub_id", ""))
            if hid not in blackout_penalty:
                continue
            try:
                start_tick = int(b.get("start_tick", 10**9))
            except Exception:
                start_tick = 10**9
            if start_tick <= max_ticks * 0.6:
                blackout_penalty[hid] = max(blackout_penalty[hid], self.M4_BLACKOUT_PENALTY)
            else:
                blackout_penalty[hid] = max(blackout_penalty[hid], self.M4_BLACKOUT_PENALTY * 0.4)
        hub_base = {}
        for h in hubs:
            hid = h["id"]
            pad_share = h["charge_pads"] / max_pads if max_pads > 0.0 else 0.0
            hub_base[hid] = 1.0 * coverage[hid] + self.M4_PAD_WEIGHT * pad_share - blackout_penalty[hid]

        zones = [z for z in (config.get("initial_recon_zones") or []) if isinstance(z, dict)]
        zones_sorted = sorted(
            zones,
            key=lambda z: (
                int(z.get("active_tick", 0)),
                -int(z.get("hidden_order_count", 0)),
                str(z.get("id", "")),
            ),
        )
        anchor_zone = zones_sorted[0] if zones_sorted else None
        specs = self._draft_specs(config)
        return {
            "hubs": hubs,
            "hub_ids": hub_ids,
            "hub_base": hub_base,
            "coverage": coverage,
            "pad_share": {h["id"]: (h["charge_pads"] / max_pads if max_pads > 0.0 else 0.0) for h in hubs},
            "has_recon": bool(zones_sorted),
            "recon_count": len(zones_sorted),
            "anchor_zone": anchor_zone,
            "specs": specs,
            "has_heavy_option": any(int(s["cost"]) > 0 for s in [specs["HEAVY"]]),
        }

    def _enumerate_draft_mixes(self, features: dict, budget: int, max_size: int) -> list[dict]:
        specs = features["specs"]
        c_s = int(specs["SCOUT"]["cost"])
        c_r = int(specs["RUNNER"]["cost"])
        c_h = int(specs["HEAVY"]["cost"])
        mixes: list[dict] = []
        for n_h in range(max_size + 1):
            for n_r in range(max_size - n_h + 1):
                for n_s in range(max_size - n_h - n_r + 1):
                    size = n_s + n_r + n_h
                    if size <= 0:
                        continue
                    spent = n_s * c_s + n_r * c_r + n_h * c_h
                    if spent > budget:
                        continue
                    mixes.append(
                        {
                            "SCOUT": n_s,
                            "RUNNER": n_r,
                            "HEAVY": n_h,
                            "size": size,
                            "cost": spent,
                        }
                    )
        return mixes

    def _score_draft_mix(self, mix: dict, features: dict, budget: int) -> float:
        weights = self.M4_CLASS_WEIGHT
        score = (
            mix["SCOUT"] * weights["SCOUT"]
            + mix["RUNNER"] * weights["RUNNER"]
            + mix["HEAVY"] * weights["HEAVY"]
        )
        if mix["HEAVY"] == 1:
            score += self.M4_HEAVY_ONE_BONUS
        elif mix["HEAVY"] >= 2:
            score -= self.M4_HEAVY_EXTRA_PENALTY * (mix["HEAVY"] - 1)
        if features.get("has_recon") and mix["SCOUT"] >= 1:
            score += self.M4_RECON_SCOUT_BONUS
        present = sum(1 for cls_name in ("SCOUT", "RUNNER", "HEAVY") if mix[cls_name] > 0)
        if present >= 3:
            score += self.M4_BALANCE_BONUS
        # Balance Runners and Scouts: penalize lopsided S/R mixes.
        score -= self.M4_IMBALANCE_WEIGHT * abs(mix["SCOUT"] - mix["RUNNER"])
        score += self.M4_BUDGET_UTIL_WEIGHT * (mix["cost"] / float(max(1, budget)))
        return score

    def _allocate_home_hubs(self, counts: dict[str, int], features: dict, config: dict) -> list[dict]:
        hubs = features["hubs"]
        hub_base = features["hub_base"]
        counts_by_hub = {hid: 0 for hid in features["hub_ids"]}
        draft: list[dict] = []
        n_s = int(counts.get("SCOUT", 0))
        n_r = int(counts.get("RUNNER", 0))
        n_h = int(counts.get("HEAVY", 0))

        # Place one SCOUT at the hub nearest the anchor recon zone (earliest opening, most hidden orders).
        anchor_zone = features.get("anchor_zone")
        if n_s > 0 and isinstance(anchor_zone, dict):
            try:
                zx = float(anchor_zone.get("x", 0.0))
                zy = float(anchor_zone.get("y", 0.0))
                anchor_hub = min(
                    hubs,
                    key=lambda h: ((h["x"] - zx) ** 2 + (h["y"] - zy) ** 2, h["id"]),
                )
                hid = anchor_hub["id"]
                counts_by_hub[hid] += 1
                draft.append({"drone_class": "SCOUT", "home_hub": hid})
                n_s -= 1
            except Exception:
                pass

        pending: list[tuple[str, int]] = [("HEAVY", n_h), ("RUNNER", n_r), ("SCOUT", n_s)]
        for cls_name, count in pending:
            for _ in range(max(0, count)):
                best_key = None
                best_hid = None
                for h in hubs:
                    hid = h["id"]
                    cnt = counts_by_hub[hid]
                    score = hub_base.get(hid, 0.0) - self.M4_HUB_CROWD_PENALTY * cnt
                    if cnt == 0:
                        score += self.M4_HUB_UNUSED_BONUS
                    key = (-score, hid)
                    if best_key is None or key < best_key:
                        best_key = key
                        best_hid = hid
                if best_hid is None:
                    break
                counts_by_hub[best_hid] += 1
                draft.append({"drone_class": cls_name, "home_hub": best_hid})
        return draft

    def _draft_fallback(self, config: dict) -> list[dict] | None:
        try:
            hubs = config.get("hubs")
            if not isinstance(hubs, list) or not hubs:
                return None
            budget = int(config.get("fleet_budget", 0))
            max_size = int(config.get("max_fleet_size", 0))
            if budget <= 0 or max_size <= 0:
                return None
            specs = self._draft_specs(config)
            cheapest = min(("SCOUT", "RUNNER", "HEAVY"), key=lambda c: (specs[c]["cost"], c))
            if specs[cheapest]["cost"] > budget:
                return None
            hub_id = str(hubs[0].get("id")) if isinstance(hubs[0], dict) else None
            if hub_id is None:
                return None
            return [{"drone_class": cheapest, "home_hub": hub_id}]
        except Exception:
            return None

    def select_fleet(self, config: dict) -> list[dict] | None:
        """Q6/Q7: enumerate feasible (S,R,H) mixes, score with config features, allocate hubs."""
        try:
            if not isinstance(config, dict):
                return None
            budget = int(config.get("fleet_budget", 0))
            max_size = int(config.get("max_fleet_size", 0))
            if budget <= 0 or max_size <= 0:
                return None
            features = self._draft_features(config)
            if features is None:
                return None
            mixes = self._enumerate_draft_mixes(features, budget, max_size)
            if not mixes:
                return None
            best_mix = None
            best_key = None
            for mix in mixes:
                score = self._score_draft_mix(mix, features, budget)
                key = (
                    -score,
                    -mix["cost"],
                    -mix["size"],
                    -mix["HEAVY"],
                    -mix["RUNNER"],
                    -mix["SCOUT"],
                )
                if best_key is None or key < best_key:
                    best_key = key
                    best_mix = mix
            if best_mix is None:
                return None
            counts = {
                "SCOUT": int(best_mix["SCOUT"]),
                "RUNNER": int(best_mix["RUNNER"]),
                "HEAVY": int(best_mix["HEAVY"]),
            }
            draft = self._allocate_home_hubs(counts, features, config)
            if not draft:
                return self._draft_fallback(config)
            # Final structural validation before returning (plain list of dicts, budget respected).
            specs = features["specs"]
            cost = 0
            valid_hubs = set(features["hub_ids"])
            for item in draft:
                cls_name = item.get("drone_class")
                hid = item.get("home_hub")
                if cls_name not in specs or hid not in valid_hubs:
                    return self._draft_fallback(config)
                cost += int(specs[cls_name]["cost"])
            if cost > budget or not (1 <= len(draft) <= max_size):
                return self._draft_fallback(config)
            return draft
        except Exception:
            return self._draft_fallback(config)

    def decide(self, state: dict) -> list[dict]:
        """Every-tick planner: M3 suggests orders, safety code flies and has the final say (Q3)."""
        tick = int(state["tick"])
        hazards = self.forecast_hazards(state, HAZARD_HORIZON)
        orders = {o["id"]: o for o in state["orders"]}
        available = [o for o in state["orders"] if o["status"] == "AVAILABLE"]
        available_ids = {o["id"] for o in available}
        alive_empty = {d["id"] for d in state["drones"] if not d["crashed"] and not d["cargo"]}
        # Current target memory only (bonus for the previous target); never a hard lock.
        self._seek = {did: oid for did, oid in self._seek.items() if did in alive_empty and oid in available_ids}

        # Fresh M3 assignment every tick; the safety executor below decides whether it is flyable.
        try:
            plan = self._plan_assignments(state, include_loaded_cargo=False, precomputed_hazards=hazards)
        except Exception:
            plan = {}
        ranked = plan.get("ranked_order_choices", {}) if isinstance(plan, dict) else {}
        # Orders assigned to one drone are hidden from every other drone for this whole tick.
        owner: dict[str, str] = {}
        if isinstance(plan, dict):
            for oid, did in sorted(plan.get("assigned_orders", {}).items()):
                owner[str(oid)] = str(did)

        self._pad_wait = self._pad_waits(state["drones"], hazards["hubs"]) if self.M5_PAD_AWARE else {}
        scouts = self._recon_moves(state, plan, tick, hazards) if self.M5_RECON else {}
        for oid in [oid for oid, did in owner.items() if did in scouts]:
            del owner[oid]  # a scouting drone gives its order back to the fleet

        actions: list[dict] = []
        for drone in state["drones"]:
            if drone["crashed"]:
                continue
            did = drone["id"]
            if did in scouts:
                self._seek.pop(did, None)
                actions.append(self._guard_action(scouts[did], drone, orders, hazards["hubs"]))
                continue
            if any(oid in orders for oid in drone["cargo"]):
                act = self._act_loaded(drone, orders, tick, hazards)
            else:
                pref_raw = ranked.get(did, []) if isinstance(ranked, dict) else []
                preferred_ids: list[str] = []
                for item in pref_raw:
                    if isinstance(item, (list, tuple)):
                        if len(item) == 1:
                            preferred_ids.append(str(item[0]))
                    else:
                        preferred_ids.append(str(item))
                act = self._act_empty(drone, available, owner, preferred_ids, tick, hazards)
            actions.append(self._guard_action(act, drone, orders, hazards["hubs"]))

        # Prune target memory for drones that no longer qualify.
        final_empty = {
            d["id"] for d in state["drones"] if not d["crashed"] and not d["cargo"]
        }
        self._seek = {did: oid for did, oid in self._seek.items() if did in final_empty and oid in available_ids}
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

    def _obstacles(self, body: dict, tx: float, ty: float, tick: int, hazards: dict, avoid_storms: bool, env: dict | None = None) -> list[tuple]:
        """Circles (x, y, radius) to route around, placed where they will be when the drone gets there."""
        x, y, speed = body["x"], body["y"], body["max_speed"]
        hypot = math.hypot
        out: list[tuple] = []
        target_d = hypot(tx - x, ty - y)
        for z in hazards["nfz_known"]:
            zs = int(z.get("start_tick", -10**9))
            ze = int(z.get("end_tick", 10**9))
            if ze < tick - 2 or zs > tick + 100:
                continue
            zx, zy, core = float(z["x"]), float(z["y"]), float(z["radius"])
            r = core + NFZ_MARGIN
            d = hypot(zx - x, zy - y)
            td = hypot(tx - zx, ty - zy)
            if d <= core:
                continue
            enter = tick + max(0.0, (d - r) / speed) - 2
            leave = tick + 1.5 * (d + r) / speed + 2
            if td <= r:
                leave = tick + 1.2 * target_d / speed + 1  # stops inside: only the arrival matters
            if zs > leave or ze < enter:
                continue
            if core < td <= r:
                r = max(core, td - 0.5)
            out.append((zx, zy, r if d > r else d * 0.9999, "nfz"))
        if avoid_storms:
            env_now = (env if env is not None else self._env_at(hazards, tick))["danger_storms"]
            start_tick = hazards.get("start_tick", tick)
            end_tick = hazards.get("end_tick", tick)
            by_tick = hazards["by_tick"]
            for k, now in enumerate(env_now):
                d = hypot(now["x"] - x, now["y"] - y)
                ft = tick + int(d / speed)
                if ft < start_tick:
                    ft = start_tick
                elif ft > end_tick:
                    ft = end_tick
                circles = [by_tick[ft]["danger_storms"][k]]
                if d <= now["radius"] + 2.0 * speed:
                    circles.append(now)
                for s in circles:
                    d_s = hypot(s["x"] - x, s["y"] - y)
                    target_d_s = hypot(tx - s["x"], ty - s["y"])
                    # A storm over the start or the target cannot be routed around.
                    if d_s <= s["radius"] or target_d_s <= s["radius"]:
                        continue
                    r = min(s["radius"] + STORM_MARGIN, d_s * 0.9999, target_d_s * 0.9999)
                    out.append((s["x"], s["y"], r, "storm"))
        return out

    def _pick_waypoint(self, x: float, y: float, tx: float, ty: float, speed: float, circles: list[tuple]) -> tuple | None:
        """Target itself if the line is clear, else the best clear tangent point; None if boxed in."""
        # Inlined allocation-free segment-circle tests for the direct line first.
        seg_x = tx - x
        seg_y = ty - y
        seg_sq = seg_x * seg_x + seg_y * seg_y
        blocked = False
        if seg_sq <= 1e-12:
            for c in circles:
                rr = c[2] - 0.01
                if rr < 0.0:
                    continue
                ddx = c[0] - x
                ddy = c[1] - y
                if ddx * ddx + ddy * ddy <= rr * rr:
                    blocked = True
                    break
        else:
            for c in circles:
                rr = c[2] - 0.01
                if rr < 0.0:
                    continue
                tt = ((c[0] - x) * seg_x + (c[1] - y) * seg_y) / seg_sq
                if tt < 0.0:
                    tt = 0.0
                elif tt > 1.0:
                    tt = 1.0
                ddx = c[0] - (x + tt * seg_x)
                ddy = c[1] - (y + tt * seg_y)
                if ddx * ddx + ddy * ddy <= rr * rr:
                    blocked = True
                    break
        if not blocked:
            return tx, ty
        best = None
        map_lo = 5.0
        map_hi = self.map_size - 5.0
        for cx, cy, r, _ in circles:
            d = math.hypot(cx - x, cy - y)
            base = math.atan2(cy - y, cx - x)
            half = math.asin(min(1.0, r / d))
            length = max(speed, math.sqrt(max(0.0, d * d - r * r)))
            for side in (-1.0, 1.0):
                wx = x + length * math.cos(base + side * half)
                wy = y + length * math.sin(base + side * half)
                if not (map_lo <= wx <= map_hi and map_lo <= wy <= map_hi):
                    continue
                cseg_x = wx - x
                cseg_y = wy - y
                cseg_sq = cseg_x * cseg_x + cseg_y * cseg_y
                clear = True
                if cseg_sq <= 1e-12:
                    for c in circles:
                        rr = c[2] - 0.01
                        if rr < 0.0:
                            continue
                        ddx = c[0] - x
                        ddy = c[1] - y
                        if ddx * ddx + ddy * ddy <= rr * rr:
                            clear = False
                            break
                else:
                    for c in circles:
                        rr = c[2] - 0.01
                        if rr < 0.0:
                            continue
                        tt = ((c[0] - x) * cseg_x + (c[1] - y) * cseg_y) / cseg_sq
                        if tt < 0.0:
                            tt = 0.0
                        elif tt > 1.0:
                            tt = 1.0
                        ddx = c[0] - (x + tt * cseg_x)
                        ddy = c[1] - (y + tt * cseg_y)
                        if ddx * ddx + ddy * ddy <= rr * rr:
                            clear = False
                            break
                if not clear:
                    continue
                cost = length + math.hypot(tx - wx, ty - wy)
                if best is None or cost < best[0] - 1e-9:
                    best = (cost, wx, wy)
        return (best[1], best[2]) if best is not None else None

    def _steer(self, body: dict, tx: float, ty: float, tick: int, hazards: dict, avoid_storms: bool, env: dict | None = None) -> tuple[float, float, bool]:
        """Wind-corrected MOVE target for this tick, and whether storms changed the route."""
        if env is None:
            env = self._env_at(hazards, tick)
        circles = self._obstacles(body, tx, ty, tick, hazards, avoid_storms, env=env)
        way = self._pick_waypoint(body["x"], body["y"], tx, ty, body["max_speed"], circles) if circles else (tx, ty)
        deflected = way != (tx, ty) and any(c[3] == "storm" for c in circles)
        if way is None:
            nfz_only = [c for c in circles if c[3] == "nfz"]
            way = self._pick_waypoint(body["x"], body["y"], tx, ty, body["max_speed"], nfz_only) or (tx, ty)
        speed = body["max_speed"]
        # Same radii as _simulate_move uses in _fly, so the heading matches the simulated speed.
        bx, by = body["x"], body["y"]
        for s in env["danger_storms"]:
            rr = float(s["radius"])
            ddx = float(s["x"]) - bx
            ddy = float(s["y"]) - by
            if ddx * ddx + ddy * ddy <= rr * rr:
                speed *= STORM_SPEED_MULT
                break
        for z in env["nfzs"]:
            if z.get("status", "ACTIVE") != "ACTIVE":
                continue
            rr = float(z["radius"])
            ddx = float(z["x"]) - bx
            ddy = float(z["y"]) - by
            if ddx * ddx + ddy * ddy <= rr * rr:
                speed *= NFZ_SPEED_MULT
                break
        ax, ay = self.wind_corrected_target(bx, by, way[0], way[1], speed, env["wind"])
        return ax, ay, deflected

    def _fly(self, body: dict, tx: float, ty: float, radius: float, tick: int, hazards: dict, reserve: float, avoid_storms: bool) -> dict:
        """Fly until within radius of the target. Fails on low battery, a new NFZ entry, or running out of ticks."""
        cur = dict(body)
        out = {"ok": False, "body": cur, "aim": None, "tick": tick, "nfz": 0, "deflected": False, "reason": "ticks"}
        for _ in range(MAX_FLIGHT_TICKS):
            if math.hypot(cur["x"] - tx, cur["y"] - ty) <= radius:
                out["ok"] = True
                out["reason"] = "ok"
                return out
            if out["tick"] >= self.max_ticks:
                return out
            env = self._env_at(hazards, out["tick"])
            ax, ay, deflected = self._steer(cur, tx, ty, out["tick"], hazards, avoid_storms, env=env)
            sim = self._simulate_move(cur, ax, ay, env["wind"], env["danger_storms"], env["nfzs"])
            if out["aim"] is None:
                out["aim"] = (ax, ay)
            out["deflected"] = out["deflected"] or deflected
            if sim["nfz_hit_id"] is not None:
                out["nfz"] += 1
                if not sim["nfz_start"]:
                    out["reason"] = "nfz"
                    return out
            cur["battery"] -= sim["drain"]
            if cur["battery"] < reserve:
                out["reason"] = "battery"
                return out
            cur["x"], cur["y"] = sim["new_x"], sim["new_y"]
            out["tick"] += 1
        return out

    def _flight(self, body: dict, tx: float, ty: float, radius: float, tick: int, hazards: dict, reserve: float) -> dict:
        """Best of routing around storms and flying through them (by battery left)."""
        # Cheap best-case straight-line lower bound: prune hopeless targets without simulating.
        straight = distance(body["x"], body["y"], tx, ty) - radius
        if straight > 1e-9:
            spec = DRONE_SPECS.get(body.get("drone_class", "SCOUT"), DRONE_SPECS["SCOUT"])
            best_speed = max(1.0, float(body.get("max_speed", spec["max_speed"])) + float(hazards.get("max_wind_drift", 15.0)))
            ticks_lb = max(1, int(math.ceil(straight / best_speed)))
            payload = float(body.get("payload_weight", 0.0))
            min_drain = ticks_lb * (float(spec["base_drain"]) + WEIGHT_DRAIN_COEFF * payload) + DIST_DRAIN_COEFF * straight
            if float(body.get("battery", 0.0)) - min_drain < reserve - 1e-9:
                return {"ok": False, "body": dict(body), "aim": None, "tick": tick, "nfz": 0, "deflected": False, "reason": "battery"}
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
        """Reachable hub with the fewest NFZ violations, then the soonest charge. With need_power, only hubs powered on arrival."""
        best = None
        for h in sorted(hazards["hubs"], key=lambda q: (distance(body["x"], body["y"], q["x"], q["y"]), q["id"])):
            if h["id"] == exclude:
                continue
            gap = max(0.0, distance(body["x"], body["y"], h["x"], h["y"]) - HUB_DOCK_RADIUS)
            if best is not None and best["nfz"] == 0 and tick + gap / (body["max_speed"] + 10.0) >= best["ready"]:
                continue
            flight = self._flight(body, h["x"], h["y"], HUB_DOCK_RADIUS - ARRIVAL_MARGIN, tick, hazards, reserve)
            if not flight["ok"]:
                continue
            ready = self._hub_ready_tick(h["id"], flight["tick"], hazards)
            powered = ready <= flight["tick"]
            ready = max(ready, tick + self._pad_wait.get(h["id"], 0))
            if need_power and not powered:
                continue
            if best is None or (flight["nfz"], ready) < (best["nfz"], best["ready"]):
                best = {**flight, "hub": h, "ready": ready}
        return best

    def _mission(self, body: dict, order: dict, tick: int, hazards: dict, launch: bool = True) -> dict:
        """Fly a loaded order to its drop, deliver before expiry, then reach a powered hub, all above reserve.

        Launching needs a bigger reserve than continuing: hazards can be announced mid-flight.
        """
        reserve = LAUNCH_RESERVE * body["max_battery"] if launch else self._reserve(body)
        flight = self._flight(body, order["x"], order["y"], DELIVERY_RADIUS - ARRIVAL_MARGIN, tick, hazards, reserve)
        out = {"ok": False, "aim": flight["aim"], "deliver_tick": flight["tick"], "nfz": flight["nfz"], "battery_fail": False}
        if not flight["ok"] and flight.get("reason") == "battery":
            out["battery_fail"] = True
        value = self.forecast_order_value(order, {"deliver_tick": flight["tick"]}, {})
        if not flight["ok"] or flight["tick"] >= self.max_ticks or value["classification"] == "missed":
            return out
        end = flight["body"]
        env = self._env_at(hazards, flight["tick"])
        drain, violation = self._stationary_drain(end["x"], end["y"], hazards["hubs"], env["danger_storms"], env["nfzs"], "deliver")
        end["battery"] -= drain
        end["payload_weight"] = max(0.0, end["payload_weight"] - order["weight"])
        if end["battery"] < reserve or violation:
            out["battery_fail"] = end["battery"] < reserve
            return out
        if flight["tick"] + 1 >= self.max_ticks:
            out["ok"] = True
            return out
        back = self._best_hub(end, flight["tick"] + 1, hazards, reserve)
        if back is not None:
            out["ok"] = True
            out["nfz"] += back["nfz"]
        elif self._can_finish_hovering(end, flight["tick"] + 1, hazards, reserve):
            out["ok"] = True
        else:
            out["battery_fail"] = True
        return out

    def _hover(self, body: dict, tick: int, until: int, hazards: dict, reserve: float) -> dict | None:
        """Body after hovering in place until tick `until`, or None if that is unsafe."""
        cur = dict(body)
        for ft in range(tick, until):
            env = self._env_at(hazards, ft)
            drain, violation = self._stationary_drain(cur["x"], cur["y"], hazards["hubs"], env["danger_storms"], env["nfzs"], "idle")
            cur["battery"] -= drain
            if violation or cur["battery"] < reserve:
                return None
        return cur

    def _can_finish_hovering(self, body: dict, tick: int, hazards: dict, reserve: float) -> bool:
        """Near the end of the run no trip home is needed if hovering to the last tick is safe."""
        if self.max_ticks - tick > self.M5_ENDGAME_TICKS:
            return False
        return self._hover(body, tick, self.max_ticks, hazards, reserve) is not None

    def _pad_waits(self, drones: list[dict], hubs: list[dict]) -> dict[str, int]:
        """Rough ticks until a pad is free at each hub, from the docked drones that still need charge."""
        waits: dict[str, int] = {}
        for h in hubs:
            need = sorted(
                self._charge_ticks(d) for d in drones
                if not d["crashed"] and d["battery"] < d["max_battery"] - 0.01 and self._dock(d, [h]) is not None
            )
            pads = max(1, int(h.get("charge_pads", 2)))
            if len(need) >= pads:
                waits[h["id"]] = need[len(need) - pads]
        return waits

    def _route_plan(self, body: dict, seq: list[dict], tick: int, hazards: dict) -> dict | None:
        """Fly a loaded batch: every drop in order, then a powered hub, all above the launch reserve."""
        reserve = LAUNCH_RESERVE * body["max_battery"]
        cur = dict(body)
        t = tick
        value = 0.0
        classes: dict[str, str] = {}
        for o in seq:
            flight = self._flight(cur, o["x"], o["y"], DELIVERY_RADIUS - ARRIVAL_MARGIN, t, hazards, reserve)
            if not flight["ok"] or flight["nfz"] or flight["tick"] >= self.max_ticks:
                return None
            val = self.forecast_order_value(o, {"deliver_tick": flight["tick"], "load_tick": tick - 1}, {})
            if val["classification"] == "missed":
                return None
            classes[o["id"]] = val["classification"]
            value += self._order_core_utility(val)
            cur = flight["body"]
            env = self._env_at(hazards, flight["tick"])
            drain, violation = self._stationary_drain(cur["x"], cur["y"], hazards["hubs"], env["danger_storms"], env["nfzs"], "deliver")
            cur["battery"] -= drain
            cur["payload_weight"] = max(0.0, cur["payload_weight"] - o["weight"])
            if violation or cur["battery"] < reserve:
                return None
            t = flight["tick"] + 1
        end_tick = t
        if t < self.max_ticks:
            back = self._best_hub(cur, t, hazards, reserve)
            if back is not None and back["nfz"] == 0:
                cur, end_tick = back["body"], back["tick"]
            elif not self._can_finish_hovering(cur, t, hazards, reserve):
                return None
        recharge = max(0.0, body["battery"] - cur["battery"]) / CHARGE_RATE_PER_TICK
        cycle = max(1.0, end_tick - tick + 1 + self.M3_CYCLE_RECHARGE_WEIGHT * recharge)
        return {"rate": value / cycle, "classes": classes}

    def _batch_partner(self, body: dict, first: dict, local: list[dict], tick: int, hazards: dict) -> list[dict] | None:
        """Best two-drop sequence that includes `first`, or None when flying it alone is better."""
        room = body["max_payload"] - first["weight"]
        hub = self.hubs[first["hub_id"]]
        single = distance(hub["x"], hub["y"], first["x"], first["y"])
        pool = []
        for o in local:
            if o["id"] == first["id"] or o["weight"] > room + 1e-9:
                continue
            gap = distance(first["x"], first["y"], o["x"], o["y"])
            home = distance(hub["x"], hub["y"], o["x"], o["y"])
            detour = max(0.0, gap + home - single)
            worth = o["base_reward"] * float(self.PRIORITY_WEIGHT.get(o["priority"], 1.0))
            pool.append((-worth / (100.0 + detour), o["id"], o))
        if not pool:
            return None
        pool.sort(key=lambda c: (c[0], c[1]))
        alone = self._route_plan({**body, "payload_weight": first["weight"]}, [first], tick, hazards)
        if alone is None:
            return None
        best = None
        best_rate = alone["rate"] * self.M5_BATCH_GAIN
        for _, _, o in pool[: self.M5_BATCH_POOL]:
            loaded = {**body, "payload_weight": first["weight"] + o["weight"]}
            for seq in ([first, o], [o, first]):
                plan = self._route_plan(loaded, seq, tick, hazards)
                if plan is None or plan["rate"] <= best_rate + 1e-9:
                    continue
                if alone["classes"][first["id"]] == "on_time" and plan["classes"][first["id"]] != "on_time":
                    continue  # the second order must not make the first one late
                best, best_rate = seq, plan["rate"]
        return best

    def _recon_moves(self, state: dict, plan: dict, tick: int, hazards: dict) -> dict[str, dict]:
        """At most one empty drone per zone, only when the hidden orders beat its best M3 job."""
        zones = [
            z for z in self._plan_zone_list(state, tick)[0]
            if int(z.get("active_tick", 0)) - tick <= self.M5_RECON_LOOKAHEAD and int(z.get("hidden_order_count", 0)) > 0
        ]
        empties = [d for d in state["drones"] if not d["crashed"] and not d["cargo"]]
        if not zones or not empties:
            return {}
        seen = [o["base_reward"] * float(self.PRIORITY_WEIGHT.get(o["priority"], 1.0)) for o in state["orders"]]
        if not seen:
            return {}
        mean_value = (1.0 + 250.0 / 450.0) * sum(seen) / len(seen)
        utilities = {did: float(t.get("expected_utility") or 0.0) for did, t in plan.get("tasks", {}).items()}
        moves: dict[str, dict] = {}
        for z in sorted(zones, key=lambda q: (int(q.get("active_tick", 0)), str(q["id"]))):
            zx, zy = float(z["x"]), float(z["y"])
            opens, closes = int(z.get("active_tick", 0)), int(z.get("expire_tick", -1))
            hidden = int(z["hidden_order_count"]) * mean_value * self.M5_RECON_CAPTURE
            # Hidden orders are only worth what can still be delivered before the run ends.
            hidden *= max(0.0, min(1.0, (self.max_ticks - max(tick, opens)) / 60.0))
            best = None
            for d in empties:
                if d["id"] in moves:
                    continue
                body = self._body(d)
                radius = max(1.0, float(d["sensor_radius"]) - 2.0)
                docked = self._dock(d, hazards["hubs"]) is not None
                flight = self._flight(body, zx, zy, radius, tick, hazards, self._reserve(body))
                if not flight["ok"] or flight["nfz"]:
                    continue
                arrive = flight["tick"]
                if arrive > closes or (docked and arrive < opens):
                    continue  # too late, or still early: keep working or charging at the hub
                end = self._hover(flight["body"], arrive, max(arrive, opens) + 1, hazards, self._reserve(body))
                if end is None:
                    continue
                scan = max(arrive, opens) + 1
                back = self._best_hub(end, scan, hazards, self._reserve(body))
                if back is None or back["nfz"]:
                    continue
                cost = utilities.get(d["id"], 0.0) * (back["tick"] - tick)
                key = (cost, scan, d["id"])
                if hidden > cost and (best is None or key < best[0]):
                    best = (key, d, flight["aim"])
            if best is not None:
                moves[best[1]["id"]] = self._move(best[1], best[2], f"recon_{z['id']}")
        return moves

    def _move(self, drone: dict, aim: tuple | None, label: str) -> dict:
        if aim is None:
            return {"type": "IDLE", "drone_id": drone["id"], "debug_label": label}
        return {"type": "MOVE", "drone_id": drone["id"], "x": aim[0], "y": aim[1], "debug_label": label}

    def _act_loaded(self, drone: dict, orders: dict, tick: int, hazards: dict) -> dict:
        did = drone["id"]
        cargo = sorted((orders[oid] for oid in drone["cargo"] if oid in orders), key=lambda o: (o["deadline_tick"], o["id"]))
        route = self._route.get(did, [])
        cargo.sort(key=lambda o: route.index(o["id"]) if o["id"] in route else len(route))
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

    def _act_empty(
        self,
        drone: dict,
        available: list[dict],
        owner: dict[str, str],
        preferred_ids: list[str],
        tick: int,
        hazards: dict,
    ) -> dict:
        did = drone["id"]
        here = self._dock(drone, hazards["hubs"])
        body = self._body(drone)
        full = self._body(drone, battery=drone["max_battery"])
        mine = self._seek.get(did)
        can_charge = drone["battery"] < drone["max_battery"] - 0.01
        by_id = {o["id"]: o for o in available}
        tried: set[str] = set()
        flights: dict[str, dict] = {}

        def usable(o: dict) -> bool:
            if o["weight"] > drone["max_payload"] + 1e-6:
                return False
            own = owner.get(o["id"])
            return own is None or own == did

        def try_order(o: dict, tag: str) -> dict | None:
            oid = o["id"]
            tried.add(oid)
            if not usable(o):
                return None
            # Local pickup at the hub we are docked at.
            if here is not None and o["hub_id"] == here["id"]:
                loaded = {"payload_weight": o["weight"]}
                mission = self._mission({**body, **loaded}, o, tick + 1, hazards)
                if mission["ok"] and mission["nfz"] == 0:
                    owner[oid] = did
                    self._seek[did] = oid
                    self._route[did] = [oid]
                    if self.M5_BATCH:
                        local_free = [q for q in available if q["hub_id"] == here["id"] and owner.get(q["id"]) is None]
                        pair = self._batch_partner({**body, "max_payload": drone["max_payload"]}, o, local_free, tick + 1, hazards)
                        if pair is not None:
                            ids = [q["id"] for q in pair]
                            for qid in ids:
                                owner[qid] = did
                            self._route[did] = ids
                            return {"type": "LOAD", "drone_id": did, "hub_id": here["id"], "order_ids": ids, "debug_label": f"{tag}_batch"}
                    return {
                        "type": "LOAD",
                        "drone_id": did,
                        "hub_id": here["id"],
                        "order_ids": [oid],
                        "debug_label": f"{tag}_load_{o['priority'][:4]}",
                    }
                if (
                    can_charge
                    and mission.get("battery_fail")
                    and self._mission({**full, **loaded}, o, tick + 1 + self._charge_ticks(drone), hazards)["ok"]
                ):
                    self._seek[did] = oid
                    return self._recharge(drone, here, tick, hazards)
                return None
            # Remote pickup: fly to the order's hub, then complete the whole trip safely.
            hub = self.hubs[o["hub_id"]]
            if hub["id"] not in flights:
                flights[hub["id"]] = self._flight(
                    body, hub["x"], hub["y"], HUB_DOCK_RADIUS - ARRIVAL_MARGIN, tick, hazards, self._reserve(body)
                )
            flight = flights[hub["id"]]
            if not flight["ok"] or (here is not None and flight["nfz"]):
                return None
            arrived = {**flight["body"], "payload_weight": o["weight"]}
            start = flight["tick"] + 1
            ok = self._mission(arrived, o, start, hazards)["ok"]
            if not ok and self._hub_ready_tick(hub["id"], flight["tick"], hazards) == flight["tick"]:
                start += self._charge_ticks(arrived)
                ok = self._mission({**arrived, "battery": drone["max_battery"]}, o, start, hazards)["ok"]
            if ok:
                owner[oid] = did
                self._seek[did] = oid
                return self._move(drone, flight["aim"], f"{tag}_seek_{hub['id']}")
            return None

        # 1. M3 ranked suggestions first (the chosen assignment is first in this list).
        for oid in preferred_ids:
            if len(tried) >= MAX_CANDIDATES:
                break
            o = by_id.get(oid)
            if o is None or oid in tried or not usable(o):
                continue
            act = try_order(o, "m3")
            if act is not None:
                return act

        # 2. Greedy fallback: local hub orders first, then remote hubs.
        local = [
            o for o in available
            if o["id"] not in tried and usable(o) and here is not None and o["hub_id"] == here["id"]
        ]
        local.sort(key=lambda o: (-self.PRIORITY_RANK.get(o["priority"], 1), -o["base_reward"], o["deadline_tick"], o["id"]))
        for o in local:
            if len(tried) >= MAX_CANDIDATES:
                break
            act = try_order(o, "gr")
            if act is not None:
                return act

        remote = [
            o for o in available
            if o["id"] not in tried and usable(o) and (here is None or o["hub_id"] != here["id"])
        ]
        remote.sort(
            key=lambda o: (
                o["id"] != mine,
                -self.PRIORITY_RANK.get(o["priority"], 1),
                -o["base_reward"],
                distance(drone["x"], drone["y"], self.hubs[o["hub_id"]]["x"], self.hubs[o["hub_id"]]["y"]),
                o["id"],
            )
        )
        for o in remote:
            if len(tried) >= MAX_CANDIDATES:
                break
            act = try_order(o, "gr")
            if act is not None:
                return act

        # 3. Nothing safe to do: charge, park, or head for a hub.
        self._seek.pop(did, None)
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
            if reserve < 1.0 and not cargo and self._can_finish_hovering(body, tick, hazards, 1.0):
                return self._move(drone, None, "end_hover")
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
        # Hover until a closing NFZ or passing storm opens a clean route, while the battery still covers it.
        for wait in range(2, 61, 3):
            later = self._hover(body, tick, tick + wait, expected, 1.0)
            if later is None:
                break
            hub = self._best_hub(later, tick + wait, expected, 1.0, False)
            if hub is not None and hub["nfz"] == 0:
                return self._move(drone, None, "wait_window")
        # An NFZ violation costs less than a crash.
        no_nfz = {**expected, "nfz_known": [], "by_tick": {ft: {**env, "nfzs": []} for ft, env in expected["by_tick"].items()}}
        toll = self._active_nfz_toll(hazards, tick)
        hub = self._best_hub({**body, "battery": max(0.0, body["battery"] - toll)}, tick, no_nfz, 0.05, False)
        if hub is not None:
            return self._move(drone, hub["aim"], f"escape_{hub['hub']['id']}")
        # Nothing is reachable in time: survive first (Q12). Hovering outside an active NFZ
        # drains far less than a doomed move toward a hub and can outlast the hazard window.
        survival = self._survival_action(drone, tick, hazards)
        if survival is not None:
            return survival
        # Fallback: take the route that gets closest to a hub.
        best = None
        for h in hazards["hubs"]:
            for avoid in (True, False):
                flight = self._fly(body, h["x"], h["y"], HUB_DOCK_RADIUS - ARRIVAL_MARGIN, tick, no_nfz, 0.05, avoid)
                left = distance(flight["body"]["x"], flight["body"]["y"], h["x"], h["y"])
                if best is None or left < best[0]:
                    best = (left, flight["aim"])
        return self._move(drone, best[1], "emergency")

    def _survival_action(self, drone: dict, tick: int, hazards: dict) -> dict | None:
        """Last-resort action that keeps an airborne drone alive without new NFZ violations."""
        env = self._env_at(hazards, tick)
        x = float(drone["x"])
        y = float(drone["y"])
        battery = float(drone["battery"])
        did = drone["id"]
        idle_drain, nfz_here = self._stationary_drain(
            x, y, hazards["hubs"], env["danger_storms"], env["nfzs"], "idle"
        )
        # Hovering outside an active NFZ costs only 0.6/tick (or storm-scaled), far less than moving.
        if not nfz_here and battery > idle_drain + 0.05:
            return {"type": "IDLE", "drone_id": did, "debug_label": "survive_hover"}
        # If inside an active NFZ (or hover would be fatal), try one-step safe escapes.
        speed = float(drone["max_speed"])
        candidates: list[tuple[float, float]] = []
        for z in env["nfzs"]:
            if z.get("status", "ACTIVE") != "ACTIVE":
                continue
            zx, zy, zr = float(z["x"]), float(z["y"]), float(z["radius"])
            d = math.hypot(x - zx, y - zy)
            if d <= zr + 1e-9:
                if d > 1e-6:
                    ux, uy = (x - zx) / d, (y - zy) / d
                else:
                    ux, uy = 1.0, 0.0
                reach = zr - d + speed + 12.0
                candidates.append((x + ux * reach, y + uy * reach))
        for k in range(8):
            ang = 2.0 * math.pi * k / 8.0
            candidates.append((x + math.cos(ang) * (speed + 12.0), y + math.sin(ang) * (speed + 12.0)))
        best = None
        best_key = None
        for tx, ty in candidates:
            tx = max(0.0, min(self.map_size, tx))
            ty = max(0.0, min(self.map_size, ty))
            sim = self._simulate_move(drone, tx, ty, env["wind"], env["danger_storms"], env["nfzs"])
            nb = battery - float(sim["drain"])
            if nb <= 0.05:
                continue
            nx, ny = sim["new_x"], sim["new_y"]
            nfz_after = in_nfz(nx, ny, env["nfzs"])
            storm_after = in_storm(nx, ny, env["danger_storms"])
            key = (
                1 if sim["nfz_hit_id"] is not None else 0,
                1 if nfz_after else 0,
                1 if storm_after else 0,
                -nb,
                tx,
                ty,
            )
            if best_key is None or key < best_key:
                best_key = key
                best = (tx, ty)
        if best is not None:
            return self._move(drone, best, "survive_escape")
        return None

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
        storm_start = False
        for s in storms:
            rr = float(s["radius"])
            ddx = float(s["x"]) - start_x
            ddy = float(s["y"]) - start_y
            if ddx * ddx + ddy * ddy <= rr * rr:
                storm_start = True
                break
        nfz_start = False
        for z in active_nfzs:
            if z.get("status", "ACTIVE") != "ACTIVE":
                continue
            rr = float(z["radius"])
            ddx = float(z["x"]) - start_x
            ddy = float(z["y"]) - start_y
            if ddx * ddx + ddy * ddy <= rr * rr:
                nfz_start = True
                break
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
        seg_x = nx - start_x
        seg_y = ny - start_y
        seg_sq = seg_x * seg_x + seg_y * seg_y
        # Inlined exact segment-circle tests (same math as helpers, avoids call overhead in hot loop).
        storm_hit = False
        for s in storms:
            rr = float(s["radius"])
            if seg_sq <= 1e-12:
                dx = float(s["x"]) - start_x
                dy = float(s["y"]) - start_y
                hit = dx * dx + dy * dy <= rr * rr
            else:
                tt = ((float(s["x"]) - start_x) * seg_x + (float(s["y"]) - start_y) * seg_y) / seg_sq
                if tt < 0.0:
                    tt = 0.0
                elif tt > 1.0:
                    tt = 1.0
                dx = float(s["x"]) - (start_x + tt * seg_x)
                dy = float(s["y"]) - (start_y + tt * seg_y)
                hit = dx * dx + dy * dy <= rr * rr
            if hit:
                storm_hit = True
                break
        nfz_hit = None
        for z in active_nfzs:
            if z.get("status", "ACTIVE") != "ACTIVE":
                continue
            rr = float(z["radius"])
            if seg_sq <= 1e-12:
                dx = float(z["x"]) - start_x
                dy = float(z["y"]) - start_y
                hit = dx * dx + dy * dy <= rr * rr
            else:
                tt = ((float(z["x"]) - start_x) * seg_x + (float(z["y"]) - start_y) * seg_y) / seg_sq
                if tt < 0.0:
                    tt = 0.0
                elif tt > 1.0:
                    tt = 1.0
                dx = float(z["x"]) - (start_x + tt * seg_x)
                dy = float(z["y"]) - (start_y + tt * seg_y)
                hit = dx * dx + dy * dy <= rr * rr
            if hit:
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
        max_wind_drift = 0.0
        for ft, storms in storms_fc["storms_by_tick"].items():
            wind_row = storms_fc["wind_by_tick"][ft]
            drift = WIND_DRIFT_FACTOR * math.hypot(float(wind_row.get("vx", 0.0)), float(wind_row.get("vy", 0.0)))
            if drift > max_wind_drift:
                max_wind_drift = drift
            by_tick[ft] = {
                "wind": wind_row,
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
            "max_wind_drift": max_wind_drift,
            # Raw forecast objects are reused by the M3 env builder in decide().
            "storms_forecast": storms_fc,
            "hub_power_forecast": power_fc,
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
        record_steps: bool = True,
        track_scans: bool = True,
        nfz_by_tick: dict | None = None,
    ) -> dict:
        """Simulate a candidate action sequence for one drone tick by tick.

        conservative=True uses the danger radius of every storm (for safety checks).
        charge_rivals: other pad requests ({drone_id, hub_id, battery, max_battery, arrival_tick});
        defaults to drones already charging or waiting at a hub in this state.
        record_steps=False / track_scans=False skip the per-tick trace / recon sweeps to save CPU.
        nfz_by_tick: precomputed active NFZs per tick, covering the whole plan.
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
        zones, scanned = self._plan_zone_list(state, t) if track_scans else ([], set())
        rivals: list[dict] = []
        if any(isinstance(a, dict) and a.get("type") == "CHARGE" for a in actions):
            rivals = self._charge_rivals(cur["id"], state, hubs) if charge_rivals is None else [dict(r) for r in charge_rivals]
        reserve = self._reserve(cur)
        steps: list[dict] = []
        steps_done = 0
        storm_exposure_ticks = 0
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
        plan_order_keys = sorted(plan_orders.keys())
        storms_by_tick = storms_fc["storms_by_tick"]
        wind_by_tick = storms_fc.get("wind_by_tick", {})

        for i in range(n):
            if cur["crashed"]:
                break
            tick = t + i
            storms = storms_by_tick[tick]
            if conservative:
                storms = self._danger_storms(storms)
            wind_row = wind_by_tick.get(tick)
            if wind_row is None:
                wx, wy = self.wind_at(state, tick)
            else:
                wx = float(wind_row.get("vx", 0.0))
                wy = float(wind_row.get("vy", 0.0))
            if nfz_by_tick is None:
                active_nfzs = self._active_nfzs_at(state, tick)
            else:
                active_nfzs = nfz_by_tick[tick]
            for oid in plan_order_keys:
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
            in_storm_now = in_storm(sx, sy, storms)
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
                in_storm_now = in_storm_now or sim["storm_hit"]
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
            storm_exposure_ticks += int(in_storm_now)
            steps_done += 1
            if record_steps:
                steps.append(self._snapshot_step(cur, info))

        final_tick = t + steps_done - 1 if steps_done else t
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
        """Value-per-tick decision utility (Q4): value numerator over full mission cycle time."""
        order_ids = [str(o) for o in task_eval.get("order_ids", [])]
        core = 0.0
        for oid in order_ids:
            val = order_evals.get(oid)
            if val is not None:
                core += self._order_core_utility(val)
        drone_id = str(task_eval.get("drone_id", ""))
        if drone_id and self._seek.get(drone_id) in order_ids:
            core *= self.M3_TARGET_BONUS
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

        precharge_ticks = float(task_eval.get("precharge_ticks", 0.0))
        return_ticks = task_eval.get("return_ticks")
        recharge_ticks = task_eval.get("recharge_ticks")
        if return_ticks is None:
            return_ticks = 0.0
        if recharge_ticks is None:
            recharge_ticks = float(math.ceil(max(0.0, battery_used) / CHARGE_RATE_PER_TICK))
        cycle_ticks = max(
            1.0,
            mission_ticks
            + precharge_ticks
            + self.M3_CYCLE_RETURN_WEIGHT * float(return_ticks)
            + self.M3_CYCLE_RECHARGE_WEIGHT * float(recharge_ticks),
        )
        numerator = (
            self.M3_CORE_WEIGHT * core
            + self.M3_USEFUL_WORK_WEIGHT * useful_work
            + coverage_bonus
            - risk_penalty
        )
        return numerator / cycle_ticks

    def _build_plan_env(self, state: dict, precomputed_hazards: dict | None = None) -> dict:
        t = int(state.get("tick", 0))
        max_ticks = int(state.get("max_ticks", self.max_ticks))
        horizon = max(0, min(self.M3_PLAN_HORIZON, max_ticks - 1 - t))
        storms_fc = None
        power_fc = None
        if isinstance(precomputed_hazards, dict):
            storms_fc = precomputed_hazards.get("storms_forecast")
            power_fc = precomputed_hazards.get("hub_power_forecast")
            if isinstance(storms_fc, dict) and storms_fc.get("start_tick") != t:
                storms_fc = None
            if isinstance(power_fc, dict) and power_fc.get("start_tick") != t:
                power_fc = None
        if storms_fc is None:
            storms_fc = self.forecast_storms(state, horizon)
        if power_fc is None:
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
        map_size = self.map_size
        storms_by_tick = env["storms_forecast"].get("storms_by_tick", {})
        wind_by_tick = env["storms_forecast"].get("wind_by_tick", {})
        nfz_by_tick = env.get("active_nfzs_by_tick", {})
        state_storms = state.get("storms", [])
        state_wind = state.get("wind")

        def append_move(tx: float, ty: float) -> None:
            nonlocal x, y
            cur_tick = t + len(actions)
            storms = storms_by_tick.get(cur_tick)
            if storms is None:
                storms = state_storms
            wdict = wind_by_tick.get(cur_tick)
            if wdict is None:
                wx, wy = self.wind_at(state, cur_tick)
                wvx, wvy = float(wx), float(wy)
            else:
                wvx, wvy = float(wdict.get("vx", 0.0)), float(wdict.get("vy", 0.0))
            if cur_tick == t and state_wind:
                wvx = float(state_wind.get("vx", wvx))
                wvy = float(state_wind.get("vy", wvy))
            active_nfzs = nfz_by_tick.get(cur_tick)
            if active_nfzs is None:
                active_nfzs = self._active_nfzs_at(state, cur_tick)
            storm_start = False
            for s in storms:
                rr = float(s["radius"])
                ddx = x - float(s["x"])
                ddy = y - float(s["y"])
                if ddx * ddx + ddy * ddy <= rr * rr:
                    storm_start = True
                    break
            nfz_start = False
            for z in active_nfzs:
                if z.get("status", "ACTIVE") != "ACTIVE":
                    continue
                rr = float(z["radius"])
                ddx = x - float(z["x"])
                ddy = y - float(z["y"])
                if ddx * ddx + ddy * ddy <= rr * rr:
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
                nx = x + ux * step + WIND_DRIFT_FACTOR * wvx
                ny = y + uy * step + WIND_DRIFT_FACTOR * wvy
            else:
                nx = x + WIND_DRIFT_FACTOR * wvx
                ny = y + WIND_DRIFT_FACTOR * wvy
            x = max(0.0, min(map_size, nx))
            y = max(0.0, min(map_size, ny))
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
            record_steps=False,
            track_scans=False,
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

        # Value-per-tick cycle cost (Q4): return-to-hub + recharge after the last drop.
        spec = DRONE_SPECS.get(str(drone.get("drone_class", "SCOUT")), DRONE_SPECS["SCOUT"])
        max_speed = max(1.0, float(drone.get("max_speed", spec["max_speed"])))
        return_ticks = 0
        delivered_orders = [o for o in order_list if str(o.get("id")) in deliver_ticks]
        if delivered_orders:
            last_o = max(delivered_orders, key=lambda o: (deliver_ticks[str(o.get("id"))], str(o.get("id"))))
            power_row = env.get("hub_power_forecast", {}).get("status_by_tick", {}).get(finish_tick, {})
            hubs_for_return = list(env.get("hubs", []))
            powered = [h for h in hubs_for_return if power_row.get(str(h.get("id")), "ONLINE") != "OUTAGE"]
            if powered:
                hubs_for_return = powered
            if hubs_for_return:
                d_back = min(
                    distance(
                        float(last_o.get("x", 0.0)),
                        float(last_o.get("y", 0.0)),
                        float(h.get("x", 0.0)),
                        float(h.get("y", 0.0)),
                    )
                    for h in hubs_for_return
                )
                return_ticks = int(math.ceil(max(0.0, d_back - HUB_DOCK_RADIUS) / max_speed))
        recharge_ticks = int(math.ceil(max(0.0, battery_used) / CHARGE_RATE_PER_TICK))
        precharge_ticks = 0
        if self._hub_at(float(drone.get("x", 0.0)), float(drone.get("y", 0.0)), env.get("hubs", [])) is not None:
            needed_energy = battery_used + reserve_margin
            precharge_ticks = int(
                math.ceil(max(0.0, needed_energy - float(drone.get("battery", 0.0))) / CHARGE_RATE_PER_TICK)
            )

        task_eval = {
            "drone_id": str(drone.get("id", "")),
            "order_ids": order_ids,
            "battery_used": battery_used,
            "mission_ticks": mission_ticks,
            "return_ticks": return_ticks,
            "recharge_ticks": recharge_ticks,
            "precharge_ticks": precharge_ticks,
            "finish_tick": finish_tick,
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
            "return_ticks": return_ticks,
            "recharge_ticks": recharge_ticks,
            "precharge_ticks": precharge_ticks,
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

    def _plan_assignments(
        self,
        state: dict,
        include_loaded_cargo: bool = True,
        precomputed_hazards: dict | None = None,
    ) -> dict:
        plan_tick = int(state.get("tick", 0))
        if self._assignment_tick is None or self._assignment_tick != plan_tick:
            self._assignment_version += 1
        env = self._build_plan_env(state, precomputed_hazards=precomputed_hazards)
        env["plan_version"] = self._assignment_version
        active_drones = env["active_drones"]
        candidates_by_drone: dict[str, list[dict]] = {}
        stats = {"generated": 0, "evaluated": 0, "feasible": 0}
        for drone in active_drones:
            did = str(drone.get("id"))
            cargo = [str(x) for x in drone.get("cargo", [])]
            if cargo:
                if not include_loaded_cargo:
                    # The safety executor finishes loaded cargo first; M3 only assigns empty drones.
                    candidates_by_drone[did] = []
                    continue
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
                max_b = float(drone.get("max_battery", 0.0))
                at_hub = self._hub_at(
                    float(drone.get("x", 0.0)), float(drone.get("y", 0.0)), env.get("hubs", [])
                ) is not None
                low_at_hub = (
                    at_hub
                    and max_b > 0.0
                    and float(drone.get("battery", 0.0)) / max_b < self.M3_SKIP_LOW_BATTERY_FRACTION
                )
                if low_at_hub:
                    candidates_by_drone[did] = []
                    continue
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
        ranked_order_choices: dict[str, list[list[str]]] = {}
        for did in sorted(candidates_by_drone.keys()):
            ordered = sorted(
                candidates_by_drone[did],
                key=lambda c: (-float(c.get("utility", 0.0)), tuple(str(x) for x in c.get("order_ids", []))),
            )
            choices: list[list[str]] = []
            seen_choice: set[tuple[str, ...]] = set()
            for cand in ordered:
                ids = [str(x) for x in cand.get("order_ids", [])]
                if not ids:
                    continue
                key = tuple(ids)
                if key in seen_choice:
                    continue
                seen_choice.add(key)
                choices.append(ids)
            ranked_order_choices[did] = choices
        plan = {
            "tick": int(env.get("tick", 0)),
            "plan_version": self._assignment_version,
            "tasks": tasks_sorted,
            "assigned_orders": assigned_sorted,
            "unassigned_orders": unassigned,
            "candidate_stats": stats,
            "ranked_order_choices": ranked_order_choices,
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

    def _m1_decide(self, state: dict) -> list[dict]:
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
