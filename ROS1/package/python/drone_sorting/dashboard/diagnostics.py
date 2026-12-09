"""Low-volume dashboard diagnostics usable before ROS/aiohttp imports succeed.

The launcher and ROS node append independent JSON lines to one per-run report.
Reports live outside disposable camera-demo directories. No sensor data is saved.
"""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile
import time
from urllib.request import ProxyHandler, build_opener


SERVICE = "drone-sorting-dashboard"
HEALTH_URL = "http://127.0.0.1:10002/api/health"


def record(path, event, **fields):
    """Append one flushed event; keep observer logging failures visible/nonfatal."""
    entry = dict(time=datetime.now(timezone.utc).isoformat(), pid=os.getpid(),
                 event=event, **fields)
    payload = (json.dumps(entry, ensure_ascii=True) + "\n").encode()
    if not path:
        print(payload.decode().rstrip(), file=sys.stderr, flush=True)
        return
    try:
        # O_APPEND plus one write prevents launcher/node records overwriting one
        # another. There is no long-lived buffer to lose on abrupt termination.
        descriptor = os.open(path, os.O_WRONLY | os.O_APPEND)
        try:
            if os.write(descriptor, payload) != len(payload):
                raise OSError("Incomplete dashboard diagnostic write")
        finally:
            os.close(descriptor)
    except OSError as error:
        print(f"[WARN] Cannot write dashboard diagnostics {path}: {error}",
              file=sys.stderr, flush=True)
        print(payload.decode().rstrip(), file=sys.stderr, flush=True)


def runtime_details():
    return dict(python=sys.executable, python_version=platform.python_version(),
                uid=os.getuid(), platform=platform.platform())


def create_report(project):
    directory = Path(project) / "ROS1/build/dashboard-diagnostics"
    directory.mkdir(parents=True, exist_ok=True)
    descriptor, path = tempfile.mkstemp(prefix="dashboard-" +
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-"), suffix=".log", dir=directory)
    os.close(descriptor)
    revision = subprocess.run(["git", "-C", str(project), "rev-parse", "HEAD"],
                              capture_output=True, text=True, check=False)
    status = subprocess.run(["git", "-C", str(project), "status", "--porcelain"],
                            capture_output=True, text=True, check=False)
    record(path, "report_created", project=str(Path(project).resolve()),
           revision=revision.stdout.strip() or "unknown",
           dirty=bool(status.stdout.strip()) if status.returncode == 0 else None,
           **runtime_details())
    return path


def probe(url=HEALTH_URL):
    """Check the actual dashboard, bypassing proxies for the local service."""
    try:
        with build_opener(ProxyHandler({})).open(url, timeout=1.0) as response:
            payload = json.loads(response.read(4096))
            if response.status != 200 or payload != {"service": SERVICE, "ready": True}:
                raise ValueError("Listener did not return dashboard health identity")
            return True, "HTTP 200; dashboard ready"
    except (OSError, ValueError) as error:
        return False, f"{type(error).__name__}: {error}"


def wait_for_dashboard(path, timeout):
    deadline = time.monotonic() + timeout
    while True:
        ready, detail = probe()
        if ready or time.monotonic() >= deadline:
            record(path, "http_ready" if ready else "http_startup_failed",
                   url=HEALTH_URL, detail=detail, timeout_seconds=timeout)
            return ready
        time.sleep(.2)


def append_source_logs(path, run_directory):
    """Keep bounded raw launch errors even when the dashboard never executes."""
    for name in ("ros.log", "ros-supervisor.log"):
        source = Path(run_directory) / name
        try:
            with source.open("rb") as stream:
                size = stream.seek(0, os.SEEK_END)
                stream.seek(max(0, size - 32768))
                content = stream.read().decode(errors="replace")
            record(path, "source_log_excerpt", source=str(source),
                   truncated=size > 32768, content=content)
        except OSError as error:
            record(path, "source_log_unavailable", source=str(source), detail=str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", default="")
    commands = parser.add_subparsers(dest="command", required=True)
    create = commands.add_parser("create")
    create.add_argument("project")
    event = commands.add_parser("event")
    event.add_argument("name")
    event.add_argument("detail", nargs="?", default="")
    wait = commands.add_parser("wait")
    wait.add_argument("--timeout", type=float, default=15.0)
    check = commands.add_parser("check")
    check.add_argument("--previous", choices=("ready", "unavailable"), default="ready")
    sources = commands.add_parser("sources")
    sources.add_argument("run_directory")
    args = parser.parse_args()
    if args.command == "create":
        print(create_report(args.project))
    elif args.command == "event":
        record(args.log, args.name, detail=args.detail)
    elif args.command == "wait":
        return 0 if wait_for_dashboard(args.log, args.timeout) else 1
    elif args.command == "check":
        ready, detail = probe()
        state = "ready" if ready else "unavailable"
        if state != args.previous:
            record(args.log, "http_health_changed", state=state, url=HEALTH_URL, detail=detail)
            print(f"[DASHBOARD] {state}: {detail}. Diagnostic file: {args.log}", flush=True)
        return 0 if ready else 1
    elif args.command == "sources":
        append_source_logs(args.log, args.run_directory)
    return 0


if __name__ == "__main__":
    sys.exit(main())
