"""Run Claude Code agents in this terminal, one job file at a time, and show their stream.

Started in a terminal window by llm_client.AgentTerminal. Standard library only: some terminals
start it outside the ROS namespace. Closing the window ends the running agent.
"""

import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

POLL_S = 0.2
TOOL_RESULT_CHARS = 200
# Nothing else is inherited: no API keys, no settings of a surrounding Claude Code session.
ENV_KEEP = ("HOME", "USER", "LOGNAME", "LANG", "LC_ALL", "TERM", "CLAUDE_CONFIG_DIR",
            "HTTP_PROXY", "HTTPS_PROXY", "NO_PROXY", "http_proxy", "https_proxy", "no_proxy")


def agent_env(cli: str) -> dict:
    """Minimal environment, so only the claude.ai login can pay for the agent."""
    env = {key: os.environ[key] for key in ENV_KEEP if key in os.environ}
    env["PATH"] = os.pathsep.join([str(Path(cli).parent), "/usr/local/bin", "/usr/bin", "/bin"])
    return env


def billing_problem(event: dict) -> str | None:
    """Why an event shows billing outside the plan, or None."""
    if event.get("type") == "system" and event.get("subtype") == "init":
        source = event.get("apiKeySource")
        return None if source == "none" else f"an API key is in use (apiKeySource={source})"

    if event.get("type") == "rate_limit_event":
        info = event.get("rate_limit_info", {})

        if info.get("isUsingOverage"):
            return "the plan limit is used up and paid extra usage started"

        if info.get("status") == "rejected":
            return "the plan limit is used up"
    return None


def plan_utilization(event: dict) -> float | None:
    """Highest plan-window utilization (0..1) of a rate-limit event, else None."""
    if event.get("type") != "rate_limit_event":
        return None

    windows = event.get("rate_limit_info", {}).get("unifiedWindows", {})
    values = [w["utilization"] for w in windows.values() if "utilization" in w]
    return max(values) if values else None


def render(event: dict) -> str:
    """Readable text of one stream-json event ('' when there is nothing to show)."""
    kind = event.get("type")

    if kind == "system" and event.get("subtype") == "init":
        return f"[agent] {event.get('model')}, tools {event.get('tools')}\n"

    if kind == "stream_event":
        inner = event["event"]

        if inner["type"] == "content_block_start":
            block = inner["content_block"]
            return f"\n[{block.get('name') or block['type']}] "

        if inner["type"] == "content_block_delta":
            delta = inner["delta"]
            return delta.get("thinking") or delta.get("text") or delta.get("partial_json") or ""

        if inner["type"] == "content_block_stop":
            return "\n"

    if kind == "result":
        seconds = (event.get("duration_ms") or 0) / 1000
        return f"[done] {event.get('subtype')}, {seconds:.1f} s\n"
    return ""


def run_job(job: dict, out) -> dict:
    """Run one agent; returns {result, error, utilization, stderr, returncode}."""
    outcome: dict = {"result": None, "error": None, "utilization": None}
    out(job["header"])
    stderr_path = Path(job["stream_path"]).with_suffix(".stderr")

    with Path(job["stream_path"]).open("a") as raw, stderr_path.open("w") as err:
        process = subprocess.Popen(job["command"], cwd=job["cwd"], stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=err, text=True,
                                   env=agent_env(job["command"][0]))
        run_job.process = process
        timed_out = threading.Event()

        def expire() -> None:
            timed_out.set()
            process.kill()

        timer = threading.Timer(job["timeout_s"], expire)
        timer.start()

        try:
            try:
                process.stdin.write(job["stdin"])
                process.stdin.close()
            except BrokenPipeError:
                pass

            for line in process.stdout:
                raw.write(line)

                try:
                    event = json.loads(line)
                except json.JSONDecodeError:
                    continue

                out(render(event))
                problem = billing_problem(event)
                used = plan_utilization(event)
                outcome["utilization"] = used if used is not None else outcome["utilization"]

                if problem:
                    outcome["error"] = f"stopped to avoid extra billing: {problem}"
                    outcome["is_billing"] = True
                    process.kill()
                    break

                if event.get("type") == "result":
                    outcome["result"] = event

            process.wait()
        finally:
            timer.cancel()
            run_job.process = None

    if outcome["result"] is None and outcome["error"] is None:
        reason = "timed out" if timed_out.is_set() else f"exit {process.returncode}"
        outcome["error"] = (f"claude CLI ended without a result ({reason}): "
                            f"{stderr_path.read_text()[-1500:]}")

    if outcome["error"]:
        out(f"[error] {outcome['error']}\n")
    return outcome


run_job.process = None


def write_atomic(path: Path, data: dict) -> None:
    """Write JSON so that a reader never sees a partial file."""
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data))
    temporary.replace(path)


def is_alive(pid: int) -> bool:
    """True while the process runs (readable across user namespaces; a zombie is dead)."""
    try:
        stat = Path(f"/proc/{pid}/stat").read_text()
    except (FileNotFoundError, ProcessLookupError):
        return False
    return stat.rpartition(")")[2].split()[0] not in ("Z", "X")


def serve(spool: Path, owner_pid: int, log_path: Path) -> None:
    """Run spool/job_<n>.json in order until spool/stop exists or the mission process ends."""
    def out(text: str) -> None:
        sys.stdout.write(text)
        sys.stdout.flush()

        with log_path.open("a") as handle:
            handle.write(text)

    def end(*_) -> None:
        if run_job.process:
            run_job.process.kill()
        os._exit(0)

    for signum in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(signum, end)

    write_atomic(spool / "ready.json", {"pid": os.getpid()})
    out("UAV mission agent (Claude Code). Waiting for the first step ...\n")
    number = 1

    while not (spool / "stop").exists() and is_alive(owner_pid):
        job_path = spool / f"job_{number}.json"

        if not job_path.exists():
            time.sleep(POLL_S)
            continue

        outcome = run_job(json.loads(job_path.read_text()), out)
        write_atomic(spool / f"done_{number}.json", outcome)
        number += 1

    out("\nMission ended. Press Enter to close this window.\n")

    if sys.stdin.isatty():
        sys.stdin.readline()


if __name__ == "__main__":
    serve(Path(sys.argv[1]), int(sys.argv[2]), Path(sys.argv[3]))
