"""Check the handoff's word limit, directly or as a Codex Stop hook."""

import argparse
import json
from pathlib import Path
import sys


MAX_WORDS = 600
HANDOFF = Path(__file__).resolve().parents[1] / "docs" / "HANDOFF.md"


def violation(path):
    try:
        count = len(path.read_text(encoding="utf-8").split())
    except (OSError, UnicodeError) as error:
        return "Cannot check HANDOFF.md: {}".format(error)
    if count > MAX_WORDS:
        return "HANDOFF.md has {} words; the limit is {}.".format(count, MAX_WORDS)
    return None


def hook_result(event, path=HANDOFF):
    error = violation(path)
    if error is None:
        return {}
    if event.get("stop_hook_active"):
        return {
            "continue": False,
            "systemMessage": error + " Handoff check still fails; automatic retries stopped.",
        }
    return {
        "decision": "block",
        "reason": error + " Revise it to essential current-task context only. "
        "Replace superseded state, remove history and duplication, and preserve "
        "critical constraints. Do not create overflow documents, weaken the "
        "checker, or remove the handoff. Run python3 scripts/check_handoff.py.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", nargs="?", type=Path, default=HANDOFF)
    parser.add_argument("--hook", action="store_true", help="Read a Codex Stop event from stdin")
    args = parser.parse_args()
    if args.hook:
        print(json.dumps(hook_result(json.load(sys.stdin), args.path)))
        return 0
    error = violation(args.path)
    if error:
        print(error, file=sys.stderr)
        return 1
    print("HANDOFF.md is within the {}-word limit.".format(MAX_WORDS))
    return 0


if __name__ == "__main__":
    sys.exit(main())
