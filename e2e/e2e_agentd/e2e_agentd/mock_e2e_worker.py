#!/usr/bin/env python3
"""Subprocess E2E inference worker adapter (JSON-lines over stdin/stdout).

Generates smooth, kinematically consistent trajectories in base_link(t_capture)
and echoes capture_timestamp_ns verbatim so Host trajectory alignment is immune
to clock skew. Supports dual-rate vla_async backbone_age_ms simulation.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time


def _generate_waypoints(
    vx: float,
    yaw_rate: float,
    nav_command: int,
    horizon_s: float,
    dt_s: float,
) -> list[dict[str, float]]:
    speed = max(0.0, float(vx))
    if speed < 0.1:
        speed = 0.0

    # Gentle lateral bias for turn commands when moving.
    cmd_yaw_rate = float(yaw_rate)
    if abs(cmd_yaw_rate) < 1e-3 and speed > 0.5:
        if nav_command == 1:  # LEFT
            cmd_yaw_rate = 0.08
        elif nav_command == 2:  # RIGHT
            cmd_yaw_rate = -0.08
        elif nav_command == 4:  # CHANGE_LEFT
            cmd_yaw_rate = 0.04
        elif nav_command == 5:  # CHANGE_RIGHT
            cmd_yaw_rate = -0.04

    steps = max(2, int(round(horizon_s / dt_s)))
    x = 0.0
    y = 0.0
    yaw = 0.0
    points = [
        {"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": speed, "ax": 0.0, "time_from_start_s": 0.0}
    ]
    for k in range(1, steps + 1):
        t = round(k * dt_s, 4)
        mid_yaw = yaw + 0.5 * cmd_yaw_rate * dt_s
        x += speed * math.cos(mid_yaw) * dt_s
        y += speed * math.sin(mid_yaw) * dt_s
        yaw += cmd_yaw_rate * dt_s
        points.append(
            {
                "x": round(x, 5),
                "y": round(y, 5),
                "yaw": round(yaw, 5),
                "vx": round(speed, 4),
                "ax": 0.0,
                "time_from_start_s": t,
            }
        )
    return points


def main() -> int:
    parser = argparse.ArgumentParser(description="E2E mock inference worker")
    parser.add_argument("--model-id", default="mock_e2e")
    parser.add_argument("--runtime", default="tensorrt_cpp")
    parser.add_argument("--horizon-s", type=float, default=3.0)
    parser.add_argument("--dt-s", type=float, default=0.5)
    parser.add_argument("--vla-backbone-hz", type=float, default=0.0)
    args = parser.parse_args()

    sys.stderr.write(
        f"[worker] started model={args.model_id} runtime={args.runtime} "
        f"horizon={args.horizon_s}s dt={args.dt_s}s\n"
    )
    sys.stderr.flush()

    last_backbone_ns = time.monotonic_ns()
    backbone_period_ns = (
        int(1e9 / args.vla_backbone_hz) if args.vla_backbone_hz > 0.0 else 0
    )

    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        t0 = time.perf_counter()
        try:
            req = json.loads(line)
        except json.JSONDecodeError as exc:
            sys.stderr.write(f"[worker] bad json: {exc}\n")
            sys.stderr.flush()
            continue

        if req.get("cmd") == "shutdown":
            sys.stderr.write("[worker] shutdown requested\n")
            sys.stderr.flush()
            break

        capture_ts = int(req.get("capture_timestamp_ns", 0))
        frame_id = int(req.get("frame_id", 0))
        vx = float(req.get("vx", 0.0))
        yaw_rate = float(req.get("yaw_rate", 0.0))
        nav_command = int(req.get("nav_command", 3))
        is_warmup = bool(req.get("warmup", False))

        # Tiny deterministic compute cost to keep real p50/p99 measurements meaningful.
        acc = 0.0
        for i in range(600 if not is_warmup else 1200):
            acc += math.sin(i * 0.01) * 0.0001
        _ = acc

        now_ns = time.monotonic_ns()
        backbone_age_ms = 0.0
        if args.runtime == "vla_async" and backbone_period_ns > 0:
            if (now_ns - last_backbone_ns) >= backbone_period_ns:
                last_backbone_ns = now_ns
            backbone_age_ms = (now_ns - last_backbone_ns) * 1e-6

        points = _generate_waypoints(vx, yaw_rate, nav_command, args.horizon_s, args.dt_s)
        infer_ms = (time.perf_counter() - t0) * 1000.0
        resp = {
            "capture_timestamp_ns": capture_ts,
            "frame_id": frame_id,
            "infer_ms": round(infer_ms, 3),
            "backbone_age_ms": round(backbone_age_ms, 3),
            "points": points,
            "ok": True,
        }
        sys.stdout.write(json.dumps(resp) + "\n")
        sys.stdout.flush()
        if is_warmup:
            sys.stderr.write(f"[worker] warmup frame={frame_id} infer={infer_ms:.2f}ms\n")
            sys.stderr.flush()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
