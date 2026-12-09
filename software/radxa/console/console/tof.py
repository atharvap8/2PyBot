"""Asynchronous depth telemetry and an opt-in forward-reference guard."""
import asyncio
import collections
import json
import math
import os
import statistics
import sys
import time
from pathlib import Path


class ToF:
    def __init__(self):
        self.process = None
        self.frame = {}
        self.received = None
        self.error = ""
        self.state = "starting"
        self.paused = False         # console power-down
        self.guard_enabled = False  # never persisted; explicit opt-in each startup
        self.stop_m = 0.20
        self.slow_m = 0.80
        self._was_connected = False
        self._sent_enabled = False
        self._hits = [0] * 64
        self._previous = [None] * 64
        self.half_width_m = 0.12  # wheel envelope plus a modest margin
        self.reaction_s = 0.18
        self.deceleration_mps2 = 0.7
        self.sensor_height_m = float(os.environ.get("BOT_TOF_HEIGHT_M", "0.20"))
        _r = int(os.environ.get("BOT_TOF_ROTATION", "0")) % 360
        self._rotation = _r if _r in (0, 90, 180, 270) else 0
        # Cliff stop (5.6.0): set by the server to a callable returning
        # (robot-frame cliff points (N,2) x-fwd/y-left, capture time). Cliffs in
        # the drive corridor cap the forward guard exactly like an obstacle at
        # that distance, so manual driving stops at a stair edge. The SLAM ToF
        # layer computes them with the learned mount tilt, which status() does
        # not know (projection here is uncalibrated for the mount).
        self.cliff_source = None
        self.cliff_stale_s = 0.5
        self.calibration_file = Path(os.environ.get("BOT_TOF_CALIBRATION", "/var/lib/2pybot/tof_calibration.json"))
        self.range_offset_m = 0.0
        self.range_calibrated = False
        self.calibration_error = ""
        self.history = collections.deque(maxlen=128)
        try:
            saved = json.loads(self.calibration_file.read_text())
            offset = float(saved["offset_m"])
            if not math.isfinite(offset) or abs(offset) > .10 or saved.get("source") != "measured-reference":
                raise ValueError("Invalid ToF reference calibration")
            self.range_offset_m, self.range_calibrated = offset, True
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.calibration_error = str(exc)

    @staticmethod
    def _rotate_zones(lst, rotation):
        """Remap a flat 64-element zone list for a physical sensor rotation.

        The VL53L5CX zone 0 is the top-left corner of the sensor face.  When
        the sensor is physically rotated around its optical axis (boresight),
        the zone-to-direction mapping shifts:

          0 deg  : no change
          90 deg : 90 deg clockwise  - top of sensor now points right
          180 deg: upside-down mount - top-left becomes bottom-right
          270 deg: 90 deg counter-clockwise - top of sensor now points left

        new[i] = old[map[i]] so the caller always indexes the returned list
        in the standard (un-rotated) zone layout.
        """
        if rotation == 0 or not lst:
            return lst
        a = list(lst)
        if rotation == 180:
            return a[::-1]
        if rotation == 90:                              # CW: (row,col)->(col, 7-row)
            return [a[(i % 8) * 8 + (7 - i // 8)] for i in range(64)]
        if rotation == 270:                             # CCW: (row,col)->(7-col, row)
            return [a[(7 - i % 8) * 8 + i // 8] for i in range(64)]
        return a

    def accept(self, frame):
        if frame.get("state") != "ranging":
            self.state = frame.get("state", "error")
            self.error = str(frame.get("message", ""))
            return
        fields = ("distance_mm", "status", "sigma_mm", "targets")
        if any(len(frame.get(k, [])) != 64 for k in fields):
            raise ValueError("Depth frame must contain 64 zones")
        if any(not isinstance(v, (int, float)) or not math.isfinite(v)
               for k in fields for v in frame[k]):
            raise ValueError("Invalid depth value")
        # Apply physical sensor rotation before any processing.  One remap here
        # fixes every downstream consumer: tof_layer (obstacle/cliff/voxels),
        # status() depth-cap geometry, and GotoPlanner route-blocking.
        if self._rotation:
            for key in ("distance_mm", "status", "sigma_mm", "targets",
                        "ambient_per_spad", "signal_per_spad", "reflectance"):
                if key in frame:
                    frame[key] = self._rotate_zones(frame[key], self._rotation)
        frame["valid"] = [
            frame["status"][i] in (5, 9) and frame["targets"][i] >= 1
            and 50 <= frame["distance_mm"][i] <= 4000
            and 0 <= frame["sigma_mm"][i] <= 20 for i in range(64)
        ]
        for name in ("ambient_per_spad", "signal_per_spad", "reflectance"):
            if name in frame and (len(frame[name]) != 64 or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in frame[name])):
                raise ValueError("Invalid optional depth metadata")
        continuous = self.state == "ranging" and self.received is not None and time.monotonic() - self.received < 0.5
        for i in range(64):
            distance = frame["distance_mm"][i]
            repeat = continuous and self._previous[i] is not None and abs(distance - self._previous[i]) <= max(100, distance * .1)
            self._hits[i] = min(5, self._hits[i] + 1) if frame["valid"][i] and repeat else int(frame["valid"][i])
            self._previous[i] = distance if frame["valid"][i] else None
        self.frame = frame
        self.received = time.monotonic()
        received_ns = time.monotonic_ns()
        frame["received_monotonic_ns"] = received_ns
        frame.setdefault("capture_monotonic_ns", received_ns)
        frame.setdefault("timestamp_source", "host_receive_fallback")
        self.history.append(frame)
        self.state, self.error = "ranging", ""

    def status(self, link=None):
        age = None if self.received is None else max(0, time.monotonic() - self.received)
        stale = self.state != "ranging" or age is None or age > 0.5
        valid = self.frame.get("valid", [False] * 64)
        distance = self.frame.get("distance_mm", [0] * 64)
        # Confidence/coverage is measured independently of collision geometry.
        roi = [r * 8 + c for r in range(2, 6) for c in range(1, 7)]
        coverage = sum(valid[i] for i in roi) / len(roi) if not stale else 0.0
        points, candidates = [], []
        speed = max(0.0, float(link.tel.get("v_ms", 0))) if link else 0.0
        debug = getattr(link, "debug", {}) if link else {}
        steps_m = getattr(link, "derived", {}).get("STEPSM", 0) if link else 0
        yaw_rate = 2 * float(debug.get("steer", 0)) / steps_m / .155 if steps_m > 0 else 0.0
        # Mounting handedness is uncalibrated: use a symmetric swept-turn envelope.
        curvature = min(2.0, abs(yaw_rate) / max(.15, speed))
        pitch = math.radians(float(link.tel.get("pitch", 0))) if link else 0.0
        if not stale:
            for i in range(64):
                if not valid[i]:
                    continue
                r, c = divmod(i, 8)
                d = max(.001, distance[i] / 1000 + self.range_offset_m)
                horizontal = math.radians((c - 3.5) * 45 / 8)
                vertical = math.radians((3.5 - r) * 45 / 8)
                x = d * math.tan(horizontal)
                y = d * math.cos(pitch) - d * math.tan(vertical) * math.sin(pitch)
                z = self.sensor_height_m + d * math.sin(pitch) + d * math.tan(vertical) * math.cos(pitch)
                adjacent = any(valid[j] and abs(distance[j] - distance[i]) <= max(100, distance[i] * .1)
                               for j in (i - 8, i + 8, i - 1, i + 1)
                               if 0 <= j < 64 and abs(j % 8 - c) <= 1)
                confirmed = adjacent or self._hits[i] >= 2 or d <= self.stop_m
                confidence = min(1.0, .4 + .15 * self._hits[i] + .2 * int(adjacent))
                if self.frame["status"][i] == 9:
                    confidence *= .8
                width = self.half_width_m + min(.30, .5 * curvature * y * y)
                # Include each zone's angular footprint instead of only its centre.
                in_path = y > 0 and abs(x) <= width + d * math.tan(math.radians(45 / 16))
                points.append({"zone": i, "x_m": round(x, 3), "y_m": round(y, 3),
                               "z_m": round(z, 3), "confidence": round(confidence, 2),
                               "confirmed": confirmed, "in_path": in_path})
                if in_path and confirmed:
                    candidates.append(y)
        nearest = min(candidates) if candidates else None
        # Cliff stop: a drop-off in the corridor is an obstacle at that distance.
        # The SLAM ToF layer supplies robot-frame cliff points (x fwd, y left),
        # computed with the learned mount tilt; the lidar cannot see a stair edge.
        cliff_m = None
        if self.cliff_source is not None and not stale:
            try:
                cpts, ct = self.cliff_source()
                if ct and time.monotonic() - ct <= self.cliff_stale_s:
                    for cx, cy in cpts:
                        # cx is the nearest the edge can be; 0 = already in the sensor's blind zone
                        if cx >= 0 and abs(cy) <= self.half_width_m + 0.03 and (cliff_m is None or cx < cliff_m):
                            cliff_m = float(cx)
            except Exception:  # noqa: BLE001 -- the guard must survive a SLAM hiccup
                cliff_m = None
        binding_cliff = cliff_m is not None and (nearest is None or cliff_m < nearest)
        if binding_cliff:
            nearest = cliff_m
        max_speed = link.params["DRIVEV"].value if link and "DRIVEV" in link.params else 0.7
        stopping_distance = self.stop_m + speed * self.reaction_s + speed * speed / (2 * self.deceleration_mps2)
        if stale:
            cap, reason = 0.0, "depth offline or stale"
        elif nearest is not None and nearest <= self.stop_m:
            cap, reason = 0.0, "cliff in stopping corridor" if binding_cliff else "obstacle in stopping corridor"
        else:
            # v*t + v²/(2a) <= measured clearance; balance recovery is independent.
            clearance = max(0.0, nearest - self.stop_m) if nearest is not None else 0.0
            braking_cap = math.sqrt((self.deceleration_mps2 * self.reaction_s) ** 2 +
                                    2 * self.deceleration_mps2 * clearance) - self.deceleration_mps2 * self.reaction_s
            cap = min(max_speed, braking_cap) if nearest is not None else max_speed
            if nearest is None:
                reason = "no confirmed obstacle — depth unknown"
            elif cap < max_speed:
                reason = "slowing for a drop-off ahead" if binding_cliff else "slowing for stopping clearance"
            elif coverage < .35:
                reason = "no close obstacle — partial coverage"
            else:
                reason = "clear observed corridor"
        supported = bool(link and link.derived.get("TOFGUARD", 0) == 1)
        active = bool(self.guard_enabled and supported and link.connected and not link.tel.get("stale", True))
        cap = math.floor(max(0.0, cap) * 1000) / 1000
        return {
            "state": self.state, "error": self.error, "hint": self.hint(self.error) if self.error else "",
            "bus": int(os.environ.get("BOT_TOF_BUS", "7")),
            "address": hex(int(os.environ.get("BOT_TOF_ADDRESS", "0x29"), 0)),
            "ranging_hz": int(os.environ.get("BOT_TOF_HZ", "10")),
            "integration_ms": int(os.environ.get("BOT_TOF_INTEGRATION_MS", "20")),
            "resolution": 8, "stale": stale,
            "age_ms": round(age * 1000) if age is not None else None,
            "distance_mm": distance, "valid": valid,
            "status": self.frame.get("status", []),
            "valid_count": sum(valid) if not stale else 0,
            "quality_note": ("All zones currently fail status/range/sigma checks; raw distances are shown. "
                             "No fixed creep cap is applied; collision range is unobserved."
                             if not stale and not any(valid) else ""),
            "sigma_mm": self.frame.get("sigma_mm", []),
            "targets": self.frame.get("targets", []),
            "ambient_per_spad": self.frame.get("ambient_per_spad", []),
            "signal_per_spad": self.frame.get("signal_per_spad", []),
            "reflectance": self.frame.get("reflectance", []),
            "sequence": self.frame.get("sequence"),
            "capture_monotonic_ns": self.frame.get("capture_monotonic_ns"),
            "received_monotonic_ns": self.frame.get("received_monotonic_ns"),
            "timestamp_source": self.frame.get("timestamp_source", "unavailable"),
            "timestamp_uncertainty_ms": self.frame.get("timestamp_uncertainty_ms"),
            "corrected_distance_mm": [round(max(0, d + self.range_offset_m * 1000)) for d in distance],
            "range_calibrated": self.range_calibrated,
            "range_offset_m": round(self.range_offset_m, 4),
            "calibration_ready": not stale and len(self._reference_ranges()) >= 3,
            "calibration_error": self.calibration_error,
            "guard_policy": "confirmed-obstacle braking; no fixed creep caps",
            "points": points, "coverage": round(coverage, 3),
            "corridor_half_width_m": self.half_width_m,
            "turn_envelope_curvature": round(curvature, 3),
            "stopping_distance_m": round(stopping_distance, 3),
            "reaction_s": self.reaction_s, "deceleration_mps2": self.deceleration_mps2,
            "projection_calibrated": False,
            "projection_note": f"Approximate 45° optics / {self.sensor_height_m:.2f} m mount; symmetric steering envelope until mounting calibration",
            "nearest_m": nearest, "cliff_m": cliff_m, "guard_enabled": self.guard_enabled,
            "guard_supported": supported, "guard_active": active,
            "guard_reason": reason if self.guard_enabled else "off",
            "forward_limit_mps": cap if self.guard_enabled else None,
            "stop_m": self.stop_m, "slow_m": self.slow_m,
        }

    def _reference_ranges(self):
        valid = self.frame.get("valid", [False] * 64)
        distance = self.frame.get("distance_mm", [0] * 64)
        return [distance[i] / 1000 for i in (27, 28, 35, 36) if valid[i] and self._hits[i] >= 3]

    def calibrate(self, reference_m):
        """An actual measured centre target is required; no inferred/fake auto calibration."""
        if not isinstance(reference_m, (int, float)) or not math.isfinite(reference_m) or not .20 <= reference_m <= 3.0:
            raise ValueError("Reference must be 0.20–3.00 metres from the ToF sensor face")
        if self.state != "ranging" or self.received is None or time.monotonic() - self.received > .5:
            raise ValueError("Depth sensor must be ranging with fresh measurements")
        ranges = self._reference_ranges()
        if len(ranges) < 3:
            raise ValueError("Need a stable flat target in at least three central zones")
        raw = statistics.median(ranges)
        if max(ranges) - min(ranges) > .08:
            raise ValueError("Central target ranges disagree; face the sensor towards a flat target")
        offset = round(reference_m - raw, 4)
        if abs(offset) > .10:
            raise ValueError("Bias exceeds 0.10 m; check the target/mounting instead of applying a large offset")
        saved = {"offset_m": offset, "reference_m": reference_m, "raw_median_m": raw,
                 "source": "measured-reference", "captured_wall_s": time.time()}
        self.calibration_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.calibration_file.with_suffix(".tmp")
        temporary.write_text(json.dumps(saved, indent=2) + "\n")
        os.replace(temporary, self.calibration_file)
        self.range_offset_m, self.range_calibrated, self.calibration_error = offset, True, ""

    @staticmethod
    def hint(error):
        """Plain-language next step for common worker failures."""
        text = error.lower()
        if any(code in text for code in ("errno 22", "errno 121", "errno 6", "errno 5", "no vl53l5cx")):
            return "Sensor is not answering on I2C: check 3.3 V, GND and that the SDA/SCL connector is fully seated."
        if "errno 2" in text or "no such file" in text:
            return "I2C bus device is missing: enable the TWI7 overlay."
        if "timed out" in text or "no fresh depth" in text:
            return "Sensor stopped streaming; it will be restarted automatically."
        return ""

    async def acquire(self):
        worker = str(Path(__file__).with_name("tof_worker.py"))
        failures = 0
        try:
            while True:
                if self.paused:
                    self.state, self.error = "sleeping", ""
                    await asyncio.sleep(1)
                    continue
                try:
                    self.state = "starting"
                    self.process = await asyncio.create_subprocess_exec(
                        sys.executable, "-u", worker, stdout=asyncio.subprocess.PIPE,
                        stderr=asyncio.subprocess.STDOUT, limit=16384)
                    while True:
                        timeout = 50 if self.state in ("starting", "initializing") else 4
                        raw = await asyncio.wait_for(self.process.stdout.readline(), timeout)
                        if not raw:
                            raise RuntimeError(f"Depth worker exited ({await self.process.wait()})")
                        text = raw.decode(errors="replace").strip()
                        if text.startswith("{"):
                            self.accept(json.loads(text))
                            if self.state == "error":
                                raise RuntimeError(self.error)
                        else:
                            self.error = text[-300:]
                except (OSError, RuntimeError, ValueError, asyncio.TimeoutError) as exc:  # noqa: UP041 (Python 3.9)
                    self.state, self.error = "error", str(exc) or "Depth worker timed out"
                finally:
                    await self.stop()
                if self.paused:
                    self.state, self.error, failures = "sleeping", "", 0
                    continue
                # Back off while the sensor is absent instead of hammering the
                # bus every 5 s; a session that reached ranging resets it.
                failures = 0 if self.received is not None and time.monotonic() - self.received < 10 else failures + 1
                await asyncio.sleep(min(30, 5 * 2 ** max(0, failures - 1)))
        finally:
            await self.stop()

    async def pause(self, paused):
        """Power-down: stop ranging (the worker stops the sensor on SIGTERM) and stay stopped."""
        self.paused = bool(paused)
        if self.paused:
            await self.stop()
            self.frame, self.received = {}, None
            self.state, self.error = "sleeping", ""
        elif self.state == "sleeping":
            self.state = "starting"

    async def stop(self):
        proc, self.process = self.process, None
        if proc and proc.returncode is None:
            proc.terminate()
            try:
                await asyncio.wait_for(proc.wait(), 3)
            except asyncio.TimeoutError:  # noqa: UP041 (Python 3.9)
                proc.kill()
                await proc.wait()

    async def publish(self, link):
        while True:
            info = self.status(link)
            if link.connected:
                if self.guard_enabled and info["guard_supported"]:
                    link.send(f"TG,1,{info['forward_limit_mps']:.3f}")
                    self._sent_enabled = True
                elif self._sent_enabled or not self._was_connected:
                    # Reset a previous session's guard on reconnect/startup.
                    link.send("TG,0,0")
                    self._sent_enabled = False
            self._was_connected = link.connected
            link._publish({"type": "tof", "tof": info})
            await asyncio.sleep(0.1)


tof = ToF()
