"""CLI entrypoint for e2e_orchestrator (uses uvicorn --ws wsproto)."""

from __future__ import annotations

import argparse
import uvicorn

from .server import create_app


def main() -> None:
    parser = argparse.ArgumentParser(description="E2E Driving Middleware Orchestrator & Cockpit Server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--agent-url", default="http://127.0.0.1:8420")
    parser.add_argument("--bag-dir", default="/tmp/e2e_bags")
    parser.add_argument("--safety-lib", default="/tmp/e2e_build/lib/libe2e_safety_supervisor.so")
    args = parser.parse_args()

    app = create_app(
        agent_url=args.agent_url,
        bag_dir=args.bag_dir,
        safety_lib_path=args.safety_lib,
    )
    uvicorn.run(app, host=args.host, port=args.port, ws="wsproto", log_level="info")


if __name__ == "__main__":
    main()
