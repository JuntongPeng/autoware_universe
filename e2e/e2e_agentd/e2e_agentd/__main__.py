"""CLI entry point for e2e-agentd."""

from __future__ import annotations

import argparse
from pathlib import Path

import uvicorn

from .server import create_app


def main() -> int:
    parser = argparse.ArgumentParser(description="E2E remote inference daemon (e2e-agentd)")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--http-port", type=int, default=8420)
    parser.add_argument("--data-port", type=int, default=8421)
    parser.add_argument("--discovery-port", type=int, default=8419)
    parser.add_argument(
        "--models-dir",
        default=str(Path(__file__).resolve().parent.parent / "models"),
    )
    args = parser.parse_args()

    app = create_app(
        models_dir=args.models_dir,
        http_port=args.http_port,
        data_port=args.data_port,
        discovery_port=args.discovery_port,
        bind_host=args.host,
        enable_background_servers=True,
    )
    uvicorn.run(app, host=args.host, port=args.http_port, ws="wsproto", log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
