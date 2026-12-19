"""Interactive HIL Simulator & Pillow camera HUD frame renderer.

Provides realistic closed-loop vehicle motion, decimated LiDAR clouds, Radar
Doppler targets, Shadow Mode ADE/FDE@1s/2s/3s divergence calculation, fault
injection (brake_override, aeb_obstacle, radar_cutin, unplug_lan_cable,
clear_faults), and dynamic synthetic JPEG camera HUD frames for MJPEG streaming.
"""

from __future__ import annotations

from collections import deque
import io
import math
import threading
import time
from typing import Deque, Dict, List, Set, Tuple

from PIL import Image, ImageDraw

CAM_LABELS = {
    "cam_front": ("CAM FRONT", 0.0, (44, 130, 165)),
    "cam_back": ("CAM BACK", 180.0, (55, 86, 112)),
    "cam_fl": ("CAM FRONT-L", -60.0, (38, 108, 132)),
    "cam_bl": ("CAM BACK-L", -120.0, (42, 78, 102)),
    "cam_fr": ("CAM FRONT-R", 60.0, (38, 108, 132)),
    "cam_br": ("CAM BACK-R", 120.0, (42, 78, 102)),
}


class HilSimulator:
    """Thread-safe vehicle/sensor/fault simulator driving the cockpit when no real car is attached."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.ax = 0.0
        self.yaw_rate = 0.0
        self.steer_rad = 0.0
        self.brake_pct = 0.0
        self.throttle_pct = 0.0
        self.t_sim = 0.0
        self.last_step_monotonic = time.monotonic()

        self.trail: Deque[Tuple[float, float]] = deque(maxlen=200)
        self.faults: Set[str] = set()
        self.target_cruise_mps = 8.5  # gentle test-track speed
        self.latest_traj: List[Tuple[float, float, float, float, float]] = []
        self.latest_traj_ts_ns: int = 0
        self.latest_infer_ms: float = 0.0
        self.latest_rtt_ms: float = 0.0
        self.has_external_traj: bool = False

        # Shadow metrics
        self.ade_m = 0.14
        self.fde_1s_m = 0.11
        self.fde_2s_m = 0.21
        self.fde_3s_m = 0.34
        self.lat_err_1s_m = 0.06
        self.lon_err_1s_m = 0.08
        self.shadow_diverged = False

        # Pre-generate base static road silhouette points around ego for lightweight LiDAR sim
        self._jpeg_cache: Dict[str, Tuple[float, bytes]] = {}
        self.radar_targets: List[Tuple[float, float, float, float, float]] = []
        self.aeb_ttc_s: float = 99.9
        self.radar_ttc_s: float = 99.9

    def inject_fault(self, fault: str) -> Dict[str, object]:
        valid = {"brake_override", "aeb_obstacle", "radar_cutin", "unplug_lan_cable", "clear_faults"}
        if fault not in valid:
            raise ValueError(f"Unknown fault '{fault}'. Valid: {sorted(valid)}")
        with self._lock:
            if fault == "clear_faults":
                self.faults.clear()
                self.aeb_ttc_s = 99.9
                self.radar_ttc_s = 99.9
            else:
                self.faults.add(fault)
            return {"faults": sorted(self.faults)}

    def has_fault(self, fault: str) -> bool:
        with self._lock:
            return fault in self.faults

    def active_faults(self) -> List[str]:
        with self._lock:
            return sorted(self.faults)

    def set_external_trajectory(
        self,
        pts_base_or_odom: List[Tuple[float, float, float, float, float]],
        capture_ts_ns: int,
        infer_ms: float,
        rtt_ms: float,
    ) -> None:
        with self._lock:
            self.latest_traj = pts_base_or_odom[:64]
            self.latest_traj_ts_ns = capture_ts_ns
            self.latest_infer_ms = infer_ms
            self.latest_rtt_ms = rtt_ms
            self.has_external_traj = len(pts_base_or_odom) >= 2

    def step(self, supervisor_state: str, mrm_profile: int, model_healthy: bool) -> Dict[str, object]:
        now_m = time.monotonic()
        with self._lock:
            dt = max(0.005, min(0.1, now_m - self.last_step_monotonic))
            self.last_step_monotonic = now_m
            self.t_sim += dt

            # Compute desired speed/accel based on state & faults
            if supervisor_state == "MRM_STOP":
                target_ax = -6.0 if mrm_profile == 2 else -3.0
                self.ax = target_ax if self.vx > 0.05 else 0.0
                self.vx = max(0.0, self.vx + self.ax * dt)
                self.brake_pct = min(100.0, abs(self.ax) * 14.0) if self.vx > 0.01 else 28.0
                self.throttle_pct = 0.0
                self.yaw_rate *= 0.85
            elif supervisor_state == "AUTO":
                desired_v = self.target_cruise_mps
                err = desired_v - self.vx
                self.ax = max(-3.0, min(2.0, err * 0.8))
                self.vx = max(0.0, self.vx + self.ax * dt)
                self.yaw_rate = 0.10 * math.sin(self.t_sim * 0.28)
                self.steer_rad = math.atan(2.75 * self.yaw_rate / max(self.vx, 2.0))
                self.throttle_pct = max(0.0, min(65.0, self.ax * 22.0 + self.vx * 1.4))
                self.brake_pct = max(0.0, min(80.0, -self.ax * 18.0))
            elif supervisor_state == "SHADOW":
                # Simulated human driver following gentle S-curve track
                desired_v = 6.5 + 1.5 * math.sin(self.t_sim * 0.22)
                err = desired_v - self.vx
                self.ax = max(-2.5, min(1.8, err * 0.7))
                self.vx = max(0.0, self.vx + self.ax * dt)
                self.yaw_rate = 0.09 * math.sin(self.t_sim * 0.28 + 0.15)
                self.steer_rad = math.atan(2.75 * self.yaw_rate / max(self.vx, 2.0))
                self.throttle_pct = max(0.0, min(55.0, self.ax * 20.0 + self.vx * 1.3))
                self.brake_pct = max(0.0, min(70.0, -self.ax * 18.0))
            else:
                # DISCONNECTED / MANUAL: coast gently or idle stopped on bench
                if "brake_override" in self.faults:
                    self.ax = -3.8 if self.vx > 0.05 else 0.0
                    self.vx = max(0.0, self.vx + self.ax * dt)
                    self.brake_pct = 62.0
                    self.throttle_pct = 0.0
                else:
                    self.ax = -0.6 if self.vx > 0.1 else 0.0
                    self.vx = max(0.0, self.vx + self.ax * dt)
                    self.throttle_pct = 0.0
                    self.brake_pct = 15.0 if self.vx < 0.05 else 0.0
                self.steer_rad *= 0.92
                self.yaw_rate *= 0.85

            self.yaw = (self.yaw + self.yaw_rate * dt + math.pi) % (2.0 * math.pi) - math.pi
            self.x += self.vx * math.cos(self.yaw) * dt
            self.y += self.vx * math.sin(self.yaw) * dt
            if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) >= 0.35:
                self.trail.append((self.x, self.y))

            # Update radar targets in ego base_link frame
            self.radar_targets = []
            # Background lead car cruising gently ahead
            lead_x = 24.0 + 4.0 * math.sin(self.t_sim * 0.35)
            lead_y = 0.6 * math.sin(self.t_sim * 0.28)
            self.radar_targets.append((lead_x, lead_y, 0.2 * math.cos(self.t_sim * 0.35), 0.0, 14.5))
            # Side lane passing vehicle
            side_x = -8.0 + ((self.t_sim * 4.5) % 45.0)
            self.radar_targets.append((side_x, 3.6, 4.5, 0.0, 11.2))
            self.radar_ttc_s = 99.9
            self.aeb_ttc_s = 99.9

            if "radar_cutin" in self.faults:
                cx = 10.5
                cy = 0.25
                cvx = -10.5  # rapid closing relative vx in base_link
                self.radar_targets.append((cx, cy, cvx, -0.8, 19.0))
                self.radar_ttc_s = round(cx / max(abs(cvx), 0.5), 2)

            if "aeb_obstacle" in self.faults:
                ox = 7.2
                oy = 0.0
                ovx = -max(self.vx, 7.5)
                self.radar_targets.append((ox, oy, ovx, 0.0, 22.0))
                self.aeb_ttc_s = round(ox / max(abs(ovx), 0.5), 2)

            # Generate synthetic smooth trajectory if no live remote E2E trajectory arrived recently
            traj_fresh = self.has_external_traj and (time.monotonic_ns() - self.latest_traj_ts_ns < 750_000_000)
            if not traj_fresh and model_healthy:
                pts: List[Tuple[float, float, float, float, float]] = []
                px, py, pyaw = self.x, self.y, self.yaw
                pv = max(self.vx, 1.5 if supervisor_state in ("AUTO", "SHADOW") else 0.0)
                omega = 0.10 * math.sin(self.t_sim * 0.28 + 0.08)
                dt_wp = 0.25
                for i in range(13):  # 0.0 .. 3.0s
                    t = i * dt_wp
                    pts.append((px, py, pyaw, pv, t))
                    px += pv * math.cos(pyaw) * dt_wp
                    py += pv * math.sin(pyaw) * dt_wp
                    pyaw += omega * dt_wp
                    pv = min(9.0, pv + 0.15 * dt_wp)
                self.latest_traj = pts
                self.latest_traj_ts_ns = time.monotonic_ns()

            # Smooth Shadow Mode ADE/FDE metrics (spike realistically on radar_cutin/aeb_obstacle)
            if model_healthy:
                wave = 0.5 + 0.5 * math.sin(self.t_sim * 0.55)
                spike = 1.65 if ("radar_cutin" in self.faults or "aeb_obstacle" in self.faults) else 0.0
                self.lat_err_1s_m = 0.04 + 0.09 * wave + spike * 0.35
                self.lon_err_1s_m = 0.06 + 0.10 * (1.0 - wave) + spike * 0.40
                self.fde_1s_m = math.hypot(self.lat_err_1s_m, self.lon_err_1s_m)
                self.fde_2s_m = self.fde_1s_m * 1.9 + spike * 0.45
                self.fde_3s_m = self.fde_1s_m * 2.9 + spike * 0.72
                self.ade_m = (self.fde_1s_m + self.fde_2s_m + self.fde_3s_m) / 3.4
                self.shadow_diverged = self.fde_2s_m > 1.5 or self.ade_m > 1.0 or abs(self.lat_err_1s_m) > 0.5
            else:
                self.ade_m = 0.0
                self.fde_1s_m = 0.0
                self.fde_2s_m = 0.0
                self.fde_3s_m = 0.0
                self.shadow_diverged = False

            return {
                "x": self.x,
                "y": self.y,
                "yaw": self.yaw,
                "vx": self.vx,
                "ax": self.ax,
                "yaw_rate": self.yaw_rate,
                "steer_rad": self.steer_rad,
                "brake_pct": self.brake_pct,
                "throttle_pct": self.throttle_pct,
                "aeb_ttc_s": self.aeb_ttc_s,
                "radar_ttc_s": self.radar_ttc_s,
                "ade_m": self.ade_m,
                "fde_1s_m": self.fde_1s_m,
                "fde_2s_m": self.fde_2s_m,
                "fde_3s_m": self.fde_3s_m,
                "lat_err_1s_m": self.lat_err_1s_m,
                "lon_err_1s_m": self.lon_err_1s_m,
                "shadow_diverged": self.shadow_diverged,
                "traj_odom": list(self.latest_traj),
                "traj_ts_ns": self.latest_traj_ts_ns,
                "radar_targets": list(self.radar_targets),
                "trail_xy": list(self.trail),
                "faults": sorted(self.faults),
            }

    def generate_lidar_ego(self) -> List[Tuple[float, float, float, int]]:
        """Generate crisp synthetic voxel-decimated LiDAR ring cloud in ego frame."""
        pts: List[Tuple[float, float, float, int]] = []
        with self._lock:
            t = self.t_sim
            has_obs = "aeb_obstacle" in self.faults
            has_cut = "radar_cutin" in self.faults
            # Concentric ground rings + curb lines scrolling past ego
            scroll = (self.x * 1.0) % 4.0
            for r in (6.0, 10.0, 15.0, 21.0, 28.0, 36.0):
                n = int(r * 2.4)
                for i in range(n):
                    ang = (2.0 * math.pi * i) / n
                    x = r * math.cos(ang)
                    y = r * math.sin(ang)
                    if abs(y) < 38.0 and -25.0 < x < 45.0:
                        inten = 65 if abs(y) < 4.5 else 115
                        pts.append((x, y, -1.5, inten))
            # Road curbs / guardrails
            for k in range(-20, 44, 2):
                xk = float(k) - scroll * 0.5
                curve = 0.008 * xk * xk * math.sin(t * 0.28)
                for side in (-5.6, 5.6):
                    pts.append((xk, side + curve, -0.4, 195))
                    pts.append((xk, side + curve + (0.6 if side > 0 else -0.6), 0.7, 170))
            # Roadside poles
            for k in range(0, 4):
                px = ((k * 14.0 - self.x) % 56.0) - 12.0
                for side in (-7.2, 7.2):
                    for z in (-0.8, 0.2, 1.4, 2.5):
                        pts.append((px, side, z, 230))
            # Lead vehicle box
            lx = 24.0 + 4.0 * math.sin(t * 0.35)
            ly = 0.6 * math.sin(t * 0.28)
            for dx in (-2.0, -1.0, 0.0, 1.0, 2.0):
                for dy in (-0.9, 0.9):
                    pts.append((lx + dx, ly + dy, -0.2, 245))
            # Fault obstacles
            if has_obs:
                for dy in (-0.8, -0.4, 0.0, 0.4, 0.8):
                    for z in (-0.8, -0.2, 0.4):
                        pts.append((7.2, dy, z, 255))
            if has_cut:
                for dx in (-1.5, -0.5, 0.5, 1.5):
                    pts.append((10.5 + dx, 0.25, 0.0, 250))
        return pts

    def render_camera_jpeg(
        self,
        cam_id: str,
        *,
        supervisor_state: str,
        active: bool,
        model_fps: float,
    ) -> bytes:
        """Render a crisp 480x270 synthetic automotive camera HUD JPEG via Pillow."""
        now = time.monotonic()
        with self._lock:
            cached = self._jpeg_cache.get(cam_id)
            if cached and (now - cached[0]) < 0.08:
                return cached[1]
            vx = self.vx
            steer = self.steer_rad
            t = self.t_sim
            has_obs = "aeb_obstacle" in self.faults
            has_cut = "radar_cutin" in self.faults

        label, yaw_deg, accent = CAM_LABELS.get(cam_id, (cam_id.upper(), 0.0, (44, 130, 165)))
        w, h = 480, 270
        img = Image.new("RGB", (w, h), (15, 20, 27))
        draw = ImageDraw.Draw(img)

        if not active:
            draw.rectangle([0, 0, w, h], fill=(14, 17, 22))
            draw.line([(0, 0), (w, h)], fill=(38, 46, 58), width=2)
            draw.line([(w, 0), (0, h)], fill=(38, 46, 58), width=2)
            draw.text((16, 14), label, fill=(130, 145, 165))
            draw.text((185, 126), "STREAM MUTED", fill=(165, 120, 56))
        else:
            horizon = 112 + int(2 * math.sin(t * 0.9))
            # Sky gradient bands (dark slate dusk)
            for y_row in range(0, horizon, 8):
                shade = int(16 + (y_row / horizon) * 18)
                draw.rectangle([0, y_row, w, y_row + 8], fill=(shade, shade + 6, shade + 15))
            # Asphalt road plane
            draw.rectangle([0, horizon, w, h], fill=(22, 26, 33))

            # Subtle vanishing perspective road & dashed lane lines
            vp_x = int(w * 0.5 - steer * 190.0 - math.sin(math.radians(yaw_deg)) * 30.0)
            road_poly = [(vp_x - 28, horizon), (vp_x + 28, horizon), (w - 10, h), (10, h)]
            draw.polygon(road_poly, fill=(32, 37, 45))
            draw.line([(vp_x - 28, horizon), (10, h)], fill=(128, 138, 152), width=2)
            draw.line([(vp_x + 28, horizon), (w - 10, h)], fill=(128, 138, 152), width=2)

            # Scrolling lane dashes
            phase = (t * max(vx, 0.5) * 0.7) % 1.0
            for k in range(6):
                frac = (k + phase) / 6.0
                f0 = frac * frac
                f1 = min(1.0, (frac + 0.09) ** 2)
                y0 = int(horizon + (h - horizon) * f0)
                y1 = int(horizon + (h - horizon) * f1)
                x0 = int(vp_x + (w * 0.5 - vp_x) * f0)
                x1 = int(vp_x + (w * 0.5 - vp_x) * f1)
                draw.line([(x0, y0), (x1, y1)], fill=(186, 196, 206), width=max(1, int(1 + f0 * 3)))

            # Planned corridor overlay on front camera
            if cam_id == "cam_front":
                corr_col = (218, 72, 62) if supervisor_state == "MRM_STOP" else (48, 178, 128) if supervisor_state == "AUTO" else (218, 156, 48)
                draw.line([(165, h), (vp_x - 16, horizon + 18)], fill=corr_col, width=2)
                draw.line([(315, h), (vp_x + 16, horizon + 18)], fill=corr_col, width=2)
                # Lead vehicle silhouette
                draw.rectangle([vp_x - 18, horizon - 2, vp_x + 18, horizon + 16], fill=(56, 68, 82), outline=(110, 126, 144))
                if has_obs:
                    draw.rectangle([vp_x - 36, horizon + 16, vp_x + 36, horizon + 68], fill=(168, 48, 44), outline=(245, 195, 72), width=2)
                    draw.text((vp_x - 28, horizon + 34), "OBSTACLE", fill=(255, 240, 210))
                elif has_cut:
                    draw.rectangle([vp_x + 8, horizon + 10, vp_x + 76, horizon + 50], fill=(165, 96, 32), outline=(245, 195, 72), width=2)
                    draw.text((vp_x + 18, horizon + 24), "CUT-IN", fill=(255, 240, 210))

            # Minimal corner HUD bar
            draw.rectangle([0, 0, w, 26], fill=(10, 14, 20))
            draw.rectangle([0, 0, 4, 26], fill=accent)
            draw.text((12, 7), label, fill=(228, 236, 244))
            hud_r = f"{vx * 3.6:4.1f} km/h | {model_fps:4.1f} Hz"
            bbox = draw.textbbox((0, 0), hud_r)
            tw = bbox[2] - bbox[0]
            draw.text((max(120, w - tw - 12), 7), hud_r, fill=(160, 178, 196))
            if supervisor_state == "MRM_STOP":
                draw.rectangle([0, h - 22, w, h], fill=(142, 32, 28))
                draw.text((12, h - 17), "MRM STOP ACTIVE", fill=(255, 238, 234))

        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=72)
        jpg = buf.getvalue()
        with self._lock:
            self._jpeg_cache[cam_id] = (now, jpg)
        return jpg
