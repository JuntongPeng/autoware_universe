"""Process group lifecycle, model registry, warmup, ring logs, and lease watchdog."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Any
import uuid

from .proto import fnv1a_64
from . import yaml_lite


def _probe_link_mbps() -> int:
    net_dir = Path("/sys/class/net")
    best = 0
    if net_dir.exists():
        for iface in sorted(net_dir.iterdir()):
            if iface.name == "lo":
                continue
            speed_file = iface / "speed"
            try:
                val = int(speed_file.read_text(encoding="utf-8").strip())
                if val > best:
                    best = val
            except (OSError, ValueError):
                continue
    return best if best > 0 else 1000


def _probe_ram_free_mb() -> int:
    try:
        for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
            if line.startswith("MemAvailable:"):
                kb = int(line.split()[1])
                return kb // 1024
    except (OSError, ValueError, IndexError):
        pass
    return 0


def _probe_gpu() -> dict[str, Any]:
    if shutil.which("nvidia-smi"):
        try:
            out = subprocess.check_output(
                [
                    "nvidia-smi",
                    "--query-gpu=name,memory.total,memory.used,utilization.gpu,temperature.gpu",
                    "--format=csv,noheader,nounits",
                ],
                timeout=1.5,
                text=True,
            ).strip()
            if out:
                parts = [p.strip() for p in out.splitlines()[0].split(",")]
                return {
                    "gpu_name": parts[0],
                    "vram_total_mb": int(float(parts[1])),
                    "vram_used_mb": int(float(parts[2])),
                    "gpu_util_pct": float(parts[3]),
                    "gpu_temp_c": float(parts[4]),
                }
        except (OSError, subprocess.SubprocessError, ValueError, IndexError):
            pass
    return {
        "gpu_name": "CPU-Mock-Compute",
        "vram_total_mb": 24576,
        "vram_used_mb": 0,
        "gpu_util_pct": 0.0,
        "gpu_temp_c": 42.0,
    }


def _percentile(values: list[float], p: float) -> float:
    if not values:
        return 0.0
    s = sorted(values)
    pos = max(0.0, min(1.0, p)) * (len(s) - 1)
    lo = int(pos)
    hi = min(len(s) - 1, lo + 1)
    frac = pos - lo
    return round(s[lo] + (s[hi] - s[lo]) * frac, 3)


def build_runtime_command(
    manifest: dict[str, Any],
    *,
    session_id: str,
    use_mock_worker: bool = False,
) -> tuple[list[str], bool]:
    """Build subprocess command for tensorrt_cpp / python_uv / docker / vla_async.

    Returns (argv, speaks_mock_stdio_json). Falls back to mock_e2e_worker.py when
    use_mock_worker is True or the declared real artifact/runtime is unavailable.
    """
    runtime = str(manifest.get("runtime", "tensorrt_cpp"))
    model_id = str(manifest.get("id", "unknown"))
    artifact = str(manifest.get("artifact_entry", ""))
    execution = manifest.get("execution", {}) or {}
    rargs = execution.get("runtime_args", {}) or {}
    traj = ((manifest.get("outputs", {}) or {}).get("trajectory", {}) or {})
    horizon_s = float(traj.get("horizon_s", 3.0))
    dt_s = float(traj.get("dt_s", 0.5))
    vla_hz = float(rargs.get("vla_backbone_hz") or 0.0)

    mock_script = str(Path(__file__).with_name("mock_e2e_worker.py"))
    mock_cmd = [
        sys.executable,
        "-u",
        mock_script,
        "--model-id",
        model_id,
        "--runtime",
        runtime,
        "--horizon-s",
        str(horizon_s),
        "--dt-s",
        str(dt_s),
        "--vla-backbone-hz",
        str(vla_hz),
    ]

    if use_mock_worker:
        return mock_cmd, True

    artifact_exists = bool(artifact) and Path(artifact).exists()
    if runtime == "tensorrt_cpp":
        runner = shutil.which("e2e_trt_runner")
        if runner and artifact_exists:
            cmd = [runner, "--engine", artifact, "--model-id", model_id]
            plugins = manifest.get("plugins_path")
            if plugins:
                cmd.extend(["--plugins", str(plugins)])
            return cmd, False
        return mock_cmd, True
    if runtime == "python_uv":
        if shutil.which("uv") and artifact_exists:
            return ["uv", "run", "--offline", "--no-sync", "python", "-u", artifact], False
        return mock_cmd, True
    if runtime == "docker":
        if shutil.which("docker") and artifact:
            return [
                "docker",
                "run",
                "--rm",
                "--init",
                "--gpus",
                "all",
                "--network",
                "none",
                "--ipc=private",
                "--name",
                f"e2e-{session_id}",
                artifact,
            ], False
        return mock_cmd, True
    if runtime == "vla_async":
        runner = shutil.which("e2e_vla_runner")
        if runner and artifact_exists:
            return [
                runner,
                "--checkpoint",
                artifact,
                "--backbone-hz",
                str(vla_hz or 3.0),
            ], False
        return mock_cmd, True

    return mock_cmd, True


@dataclass
class ManagedSession:
    session_id: str
    session_id_hash: int
    model_id: str
    runtime: str
    transport_profile: str
    command: list[str]
    uses_mock_stdio: bool
    lease_ttl_ms: int
    state: str = "SPINNING_UP"
    proc: subprocess.Popen[str] | None = None
    pgid: int | None = None
    started_at: float = field(default_factory=time.time)
    warmup_p50_ms: float = 0.0
    warmup_p99_ms: float = 0.0
    frames_inferred: int = 0
    last_infer_ms: float = 0.0
    lease_armed: bool = False
    last_lease_ping_ns: int = 0
    lease_pings_received: int = 0
    fault_reason: str = ""
    logs: deque[dict[str, Any]] = field(default_factory=lambda: deque(maxlen=2000))
    log_subscribers: list[Any] = field(default_factory=list)
    io_lock: threading.Lock = field(default_factory=threading.Lock)
    log_lock: threading.Lock = field(default_factory=threading.Lock)

    def append_log(self, stream: str, level: str, line: str) -> None:
        entry = {
            "ts_ns": time.monotonic_ns(),
            "session_id": self.session_id,
            "stream": stream,
            "level": level,
            "line": line.rstrip("\n"),
        }
        with self.log_lock:
            self.logs.append(entry)
            subs = list(self.log_subscribers)
        for loop, queue in subs:
            try:
                loop.call_soon_threadsafe(self._enqueue_nonblocking, queue, entry)
            except RuntimeError:
                pass

    @staticmethod
    def _enqueue_nonblocking(queue: Any, entry: dict[str, Any]) -> None:
        if queue.full():
            try:
                queue.get_nowait()
            except Exception:
                pass
        try:
            queue.put_nowait(entry)
        except Exception:
            pass

    def tail_logs(self, count: int = 500) -> list[dict[str, Any]]:
        with self.log_lock:
            items = list(self.logs)
        return items[-count:] if count > 0 else items

    def summary(self) -> dict[str, Any]:
        return {
            "session_id": self.session_id,
            "session_id_hash": self.session_id_hash,
            "model_id": self.model_id,
            "runtime": self.runtime,
            "transport_profile": self.transport_profile,
            "state": self.state,
            "pid": self.proc.pid if self.proc else None,
            "pgid": self.pgid,
            "command": self.command,
            "uses_mock_stdio": self.uses_mock_stdio,
            "lease_ttl_ms": self.lease_ttl_ms,
            "warmup_p50_ms": self.warmup_p50_ms,
            "warmup_p99_ms": self.warmup_p99_ms,
            "frames_inferred": self.frames_inferred,
            "last_infer_ms": self.last_infer_ms,
            "lease_armed": self.lease_armed,
            "lease_pings_received": self.lease_pings_received,
            "fault_reason": self.fault_reason,
            "log_lines": len(self.logs),
        }


class SessionManager:
    def __init__(
        self,
        *,
        models_dir: Path,
        http_port: int = 8420,
        data_port: int = 8421,
        discovery_port: int = 8419,
        device_id: str | None = None,
    ) -> None:
        self.models_dir = models_dir
        self.http_port = http_port
        self.data_port = data_port
        self.discovery_port = discovery_port
        self.hostname = socket.gethostname()
        self.device_id = device_id or f"agent-{self.hostname}"
        self._lock = threading.RLock()
        self._models: dict[str, dict[str, Any]] = {}
        self._sessions: dict[str, ManagedSession] = {}
        self._active_session_id: str | None = None
        self.drop_lease: bool = False
        self.reload_models()

    def reload_models(self) -> None:
        loaded: dict[str, dict[str, Any]] = {}
        if self.models_dir.exists():
            for manifest_path in sorted(self.models_dir.glob("*/model.yaml")):
                try:
                    data = yaml_lite.load_file(manifest_path)
                    if isinstance(data, dict) and data.get("id"):
                        data["_manifest_path"] = str(manifest_path)
                        loaded[str(data["id"])] = data
                except Exception as exc:
                    sys.stderr.write(f"[agentd] failed to load {manifest_path}: {exc}\n")
        with self._lock:
            self._models = loaded

    def list_models(self) -> list[dict[str, Any]]:
        with self._lock:
            out: list[dict[str, Any]] = []
            for model_id, m in self._models.items():
                artifact = str(m.get("artifact_entry", ""))
                cmd, is_mock = build_runtime_command(m, session_id="preview")
                item = dict(m)
                item["id"] = model_id
                item["artifact_present"] = bool(artifact) and Path(artifact).exists()
                item["runtime_command_preview"] = " ".join(cmd)
                item["would_use_mock_fallback"] = is_mock
                out.append(item)
            return out

    def get_model(self, model_id: str) -> dict[str, Any] | None:
        with self._lock:
            m = self._models.get(model_id)
            return dict(m) if m else None

    def get_active_session(self) -> ManagedSession | None:
        with self._lock:
            if not self._active_session_id:
                return None
            return self._sessions.get(self._active_session_id)

    def get_session(self, session_id: str) -> ManagedSession | None:
        with self._lock:
            return self._sessions.get(session_id)

    def device_status(self) -> dict[str, Any]:
        gpu = _probe_gpu()
        active = self.get_active_session()
        state = active.state if active else "IDLE"
        return {
            "device_id": self.device_id,
            "hostname": self.hostname,
            "http_port": self.http_port,
            "data_port": self.data_port,
            "discovery_port": self.discovery_port,
            "link_mbps": _probe_link_mbps(),
            "ptp_offset_ns": None,
            "ram_free_mb": _probe_ram_free_mb(),
            "state": state,
            "active_session_id": active.session_id if active else None,
            "drop_lease": self.drop_lease,
            "models_count": len(self._models),
            "lease_ttl_ms": active.lease_ttl_ms if active else 300,
            **gpu,
        }

    def discovery_payload(self) -> dict[str, Any]:
        gpu = _probe_gpu()
        return {
            "device_id": self.device_id,
            "hostname": self.hostname,
            "http_port": self.http_port,
            "data_port": self.data_port,
            "link_mbps": _probe_link_mbps(),
            "gpu_name": gpu["gpu_name"],
            "vram_total_mb": gpu["vram_total_mb"],
        }

    def preflight(
        self,
        model_id: str,
        transport_profile: str | None = None,
        active_modalities: list[str] | None = None,
    ) -> dict[str, Any]:
        manifest = self.get_model(model_id)
        if not manifest:
            return {
                "ok": False,
                "model_id": model_id,
                "estimated_vram_mb": 0,
                "checks": [{"name": "manifest", "ok": False, "detail": "Model not found"}],
                "warnings": [],
            }
        gpu = _probe_gpu()
        est_vram = int(manifest.get("estimated_vram_mb", 0))
        vram_free = max(0, int(gpu["vram_total_mb"]) - int(gpu["vram_used_mb"]))
        artifact = str(manifest.get("artifact_entry", ""))
        artifact_ok = bool(artifact) and Path(artifact).exists()
        checks: list[dict[str, Any]] = [
            {"name": "manifest", "ok": True, "detail": str(manifest.get("_manifest_path", ""))},
            {
                "name": "vram_headroom",
                "ok": vram_free >= est_vram,
                "detail": f"free={vram_free}MB required={est_vram}MB",
            },
            {
                "name": "runtime_adapter",
                "ok": manifest.get("runtime") in ("tensorrt_cpp", "python_uv", "docker", "vla_async"),
                "detail": f"runtime={manifest.get('runtime')}",
            },
            {
                "name": "artifact_present",
                "ok": artifact_ok,
                "detail": artifact or "(none)",
            },
        ]
        warnings: list[str] = []
        if not artifact_ok:
            warnings.append("Artifact missing on host; spinup will use mock_e2e_worker.py adapter.")
        if active_modalities is not None:
            req_mods = ((manifest.get("modalities", {}) or {}).get("required", {}) or {})
            for key in req_mods.keys():
                ok_mod = key in active_modalities
                checks.append(
                    {
                        "name": f"modality:{key}",
                        "ok": ok_mod,
                        "detail": "present" if ok_mod else "missing required modality",
                    }
                )
        if transport_profile:
            checks.append(
                {"name": "transport_profile", "ok": True, "detail": transport_profile}
            )
        hard_ok = all(c["ok"] for c in checks if c["name"] != "artifact_present")
        return {
            "ok": hard_ok,
            "model_id": model_id,
            "estimated_vram_mb": est_vram,
            "checks": checks,
            "warnings": warnings,
        }

    def _start_log_pump(self, session: ManagedSession, pipe: Any, stream_name: str) -> None:
        def pump() -> None:
            try:
                for line in iter(pipe.readline, ""):
                    if not line:
                        break
                    level = "WARN" if stream_name == "stderr" else "INFO"
                    session.append_log(stream_name, level, line)
            except (OSError, ValueError):
                pass

        t = threading.Thread(target=pump, daemon=True, name=f"log-{session.session_id}-{stream_name}")
        t.start()

    def spinup(
        self,
        model_id: str,
        *,
        session_id: str | None = None,
        transport_profile: str | None = None,
        use_mock_worker: bool = False,
        lease_ttl_ms: int = 300,
    ) -> ManagedSession:
        manifest = self.get_model(model_id)
        if not manifest:
            raise KeyError(f"Unknown model_id: {model_id}")

        with self._lock:
            if self._active_session_id:
                self.stop(self._active_session_id, reason="replaced_by_new_session")

            sid = session_id or f"sess-{uuid.uuid4().hex[:8]}"
            tprof = transport_profile or str(
                ((manifest.get("transport", {}) or {}).get("preferred_lan", "lan_nvjpeg_q90"))
            )
            cmd, is_mock = build_runtime_command(
                manifest, session_id=sid, use_mock_worker=use_mock_worker
            )
            sess = ManagedSession(
                session_id=sid,
                session_id_hash=fnv1a_64(sid),
                model_id=model_id,
                runtime=str(manifest.get("runtime", "tensorrt_cpp")),
                transport_profile=tprof,
                command=cmd,
                uses_mock_stdio=is_mock,
                lease_ttl_ms=max(150, int(lease_ttl_ms)),
                state="SPINNING_UP",
            )
            env = os.environ.copy()
            env["PYTHONDONTWRITEBYTECODE"] = "1"
            proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
                start_new_session=True,
                env=env,
            )
            sess.proc = proc
            sess.pgid = os.getpgid(proc.pid)
            sess.state = "WARMING_UP"
            sess.append_log("system", "INFO", f"Spawned pid={proc.pid} pgid={sess.pgid} cmd={' '.join(cmd)}")
            if proc.stderr is not None:
                self._start_log_pump(sess, proc.stderr, "stderr")

            self._sessions[sid] = sess
            self._active_session_id = sid
            return sess

    def infer_with_worker(
        self,
        session: ManagedSession,
        *,
        capture_timestamp_ns: int,
        frame_id: int,
        vx: float,
        yaw_rate: float,
        nav_command: int,
        warmup: bool = False,
    ) -> dict[str, Any]:
        if session.proc is None or session.proc.poll() is not None:
            raise RuntimeError(f"Worker process not running for session {session.session_id}")
        if not session.uses_mock_stdio or session.proc.stdin is None or session.proc.stdout is None:
            raise RuntimeError("Real non-stdio runtime adapter not attached in devbox environment")

        req = {
            "capture_timestamp_ns": int(capture_timestamp_ns),
            "frame_id": int(frame_id),
            "vx": float(vx),
            "yaw_rate": float(yaw_rate),
            "nav_command": int(nav_command),
            "warmup": warmup,
        }
        with session.io_lock:
            session.proc.stdin.write(json.dumps(req) + "\n")
            session.proc.stdin.flush()
            resp_line = session.proc.stdout.readline()
        if not resp_line:
            raise RuntimeError("Worker closed stdout unexpectedly")
        resp = json.loads(resp_line)
        session.frames_inferred += 1
        session.last_infer_ms = float(resp.get("infer_ms", 0.0))
        return resp

    def warmup(self, session_id: str | None = None, num_iters: int = 3) -> dict[str, Any]:
        with self._lock:
            sid = session_id or self._active_session_id
            if not sid or sid not in self._sessions:
                raise KeyError("No matching active session")
            sess = self._sessions[sid]

        iters = max(1, int(num_iters))
        latencies: list[float] = []
        sess.state = "WARMING_UP"
        sess.append_log("system", "INFO", f"Running {iters} synthetic warmup frames")
        for i in range(iters):
            t0 = time.perf_counter()
            resp = self.infer_with_worker(
                sess,
                capture_timestamp_ns=time.monotonic_ns(),
                frame_id=i,
                vx=5.0,
                yaw_rate=0.0,
                nav_command=3,
                warmup=True,
            )
            wall_ms = (time.perf_counter() - t0) * 1000.0
            latencies.append(round(max(float(resp.get("infer_ms", 0.0)), wall_ms), 3))

        sess.warmup_p50_ms = _percentile(latencies, 0.5)
        sess.warmup_p99_ms = _percentile(latencies, 0.99)
        sess.state = "HEALTHY"
        sess.append_log(
            "system",
            "INFO",
            f"Warmup complete: p50={sess.warmup_p50_ms:.2f}ms p99={sess.warmup_p99_ms:.2f}ms -> HEALTHY",
        )
        return {
            "session_id": sess.session_id,
            "state": sess.state,
            "ready": True,
            "iters": iters,
            "p50_ms": sess.warmup_p50_ms,
            "p99_ms": sess.warmup_p99_ms,
            "latencies_ms": latencies,
        }

    def _kill_process_group(self, sess: ManagedSession, grace_s: float = 0.5) -> None:
        proc = sess.proc
        if proc is None:
            return
        pgid = sess.pgid
        if proc.poll() is None and pgid is not None:
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            deadline = time.monotonic() + grace_s
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    break
                time.sleep(0.02)
            if proc.poll() is None:
                try:
                    os.killpg(pgid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    pass
        try:
            if proc.stdin:
                proc.stdin.close()
            if proc.stdout:
                proc.stdout.close()
            if proc.stderr:
                proc.stderr.close()
        except OSError:
            pass

    def stop(self, session_id: str | None = None, reason: str = "requested") -> dict[str, Any]:
        with self._lock:
            sid = session_id or self._active_session_id
            if not sid or sid not in self._sessions:
                return {"session_id": sid, "state": "IDLE", "stopped": False, "reason": "not_found"}
            sess = self._sessions[sid]
            self._kill_process_group(sess)
            if reason == "LEASE_EXPIRED":
                sess.state = "FAULT"
                sess.fault_reason = "LEASE_EXPIRED"
            else:
                sess.state = "IDLE"
                sess.fault_reason = reason
            sess.append_log("system", "WARN" if reason == "LEASE_EXPIRED" else "INFO", f"Stopped ({reason})")
            if self._active_session_id == sid:
                self._active_session_id = None
            return {
                "session_id": sid,
                "state": sess.state,
                "stopped": True,
                "reason": reason,
            }

    def record_lease_ping(self, session_id_hash: int) -> ManagedSession | None:
        if self.drop_lease:
            return None
        sess = self.get_active_session()
        if sess is None:
            return None
        if session_id_hash != 0 and sess.session_id_hash != session_id_hash:
            # Allow matching active session even if hash unset, otherwise ignore stale.
            return None
        sess.lease_armed = True
        sess.last_lease_ping_ns = time.monotonic_ns()
        sess.lease_pings_received += 1
        return sess

    def check_lease_expiry(self) -> str | None:
        sess = self.get_active_session()
        if sess is None or not sess.lease_armed:
            return None
        now_ns = time.monotonic_ns()
        ttl_ns = int(sess.lease_ttl_ms) * 1_000_000
        if (now_ns - sess.last_lease_ping_ns) > ttl_ns:
            sid = sess.session_id
            sess.append_log(
                "system",
                "ERROR",
                f"Lease expired (> {sess.lease_ttl_ms}ms without ping); killing worker pgid={sess.pgid}",
            )
            self.stop(sid, reason="LEASE_EXPIRED")
            return sid
        return None
