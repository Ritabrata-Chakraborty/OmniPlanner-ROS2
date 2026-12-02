"""LLM backends for the mission loop: one fresh Claude Code agent per step, or a script.

The agent backend starts `claude -p` once per planning step with no prior context, inside a
terminal window (agent_terminal.py). The agent gets the SPINE system prompt and one user
message (BEV image, text); it has no tools, files, settings, CLAUDE.md, skills or MCP servers,
and returns the action schema as structured output. It uses the claude.ai login, never an API
key, and the mission stops when the plan limit is (nearly) used up.
"""

import base64
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

from omniplanner_spine import agent_terminal as Terminal
from omniplanner_spine import prompts as Prompts

TERMINAL_TITLE = "UAV mission agent (Claude Code)"
TERMINALS = (("xterm", ["-T", TERMINAL_TITLE, "-fa", "Monospace", "-fs", "11", "-geometry",
                        "120x45", "-sl", "20000", "-e"]),
             ("gnome-terminal", ["--title", TERMINAL_TITLE, "--"]))
TERMINAL_START_S = 10.0

ACTIONS = ("goto_xy", "explore_area", "explore_full", "look_around", "answer", "clarify")
_NULLABLE_NUMBER = {"anyOf": [{"type": "number"}, {"type": "null"}]}
_NULLABLE_STRING = {"anyOf": [{"type": "string"}, {"type": "null"}]}

ACTION_SCHEMA = {
    "type": "object",
    "properties": {
        "reasoning": {"type": "string"},
        "action": {"type": "string", "enum": list(ACTIONS)},
        "x": _NULLABLE_NUMBER,
        "y": _NULLABLE_NUMBER,
        "rect_world_m": {"anyOf": [{"type": "array", "items": {"type": "number"}},
                                   {"type": "null"}]},
        "answer": _NULLABLE_STRING,
        "answer_nodes": {"type": "array", "items": {"type": "string"}},
        "answer_value": _NULLABLE_STRING,
        "question": _NULLABLE_STRING,
        "notes": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {"node": {"type": "string"}, "note": {"type": "string"}},
                "required": ["node", "note"],
                "additionalProperties": False,
            },
        },
    },
    "required": ["reasoning", "action", "x", "y", "rect_world_m", "answer", "answer_nodes",
                 "answer_value", "question", "notes"],
    "additionalProperties": False,
}


class LLMError(RuntimeError):
    """The model could not be reached or kept failing (not a bad answer)."""


class AgentUnavailableError(LLMError):
    """The claude CLI or its terminal is missing, or it has no claude.ai login."""


@dataclass
class Snapshot:
    """Everything one planning step sends to the model."""

    step: int
    max_steps: int
    mission: str
    memory: dict
    history: list
    pose: dict
    last_result: dict | None
    bev_png: bytes
    bev_path: str = ""


@dataclass
class Decision:
    """A parsed action (or why there is none) plus the log record of the call."""

    action: dict | None
    error: str | None = None
    record: dict = field(default_factory=dict)


class StepLogger:
    """Write results/<run>/llm/step_<k>.json (all attempts of a step) and step_<k>.png."""

    def __init__(self, directory: Path | None) -> None:
        self.directory = Path(directory) if directory else None
        self.attempts: dict[int, list] = {}

        if self.directory:
            self.directory.mkdir(parents=True, exist_ok=True)

    def save_png(self, step: int, png: bytes) -> str:
        """Store the step's BEV image and return its path ('' without a directory)."""
        if not self.directory:
            return ""

        path = self.directory / f"step_{step}.png"
        path.write_bytes(png)
        return str(path)

    def log(self, step: int, record: dict) -> None:
        """Append one attempt record to the step file."""
        self.attempts.setdefault(step, []).append(record)

        if self.directory:
            data = {"step": step, "attempts": self.attempts[step]}
            (self.directory / f"step_{step}.json").write_text(json.dumps(data, indent=2) + "\n")


def find_cli() -> str:
    """Path of the claude CLI: OMNIPLANNER_CLAUDE_BIN (set by with_jazzy.sh) or PATH."""
    return os.environ.get("OMNIPLANNER_CLAUDE_BIN") or shutil.which("claude") or ""


def check_agent_cli(cli: str | None = None) -> str:
    """Return the CLI path or raise AgentUnavailableError (missing, or no claude.ai login)."""
    cli = cli if cli is not None else find_cli()

    if not cli or not Path(cli).is_file():
        raise AgentUnavailableError(
            "claude CLI not found (install Claude Code, or run through scripts/with_jazzy.sh "
            "from a shell where `claude` is on PATH)")

    try:
        output = subprocess.run([cli, "auth", "status"], capture_output=True, text=True,
                                timeout=60, env=Terminal.agent_env(cli)).stdout
        status = json.loads(output)
    except (OSError, subprocess.TimeoutExpired, json.JSONDecodeError) as error:
        raise AgentUnavailableError(f"`claude auth status` failed: {error}") from error

    if status.get("loggedIn") is not True:
        raise AgentUnavailableError("claude CLI is not logged in: run `claude auth login`")

    if status.get("authMethod") != "claude.ai":
        raise AgentUnavailableError(
            f"claude CLI uses {status.get('authMethod')!r}, not a claude.ai plan; refusing to "
            "run because it could be billed separately")
    return cli


class AgentTerminal:
    """The terminal window that runs the agents; without a window they run in this process."""

    def __init__(self, spool: Path, log_path: Path, should_open: bool) -> None:
        self.spool = Path(spool)
        self.log_path = Path(log_path)
        self.spool.mkdir(parents=True, exist_ok=True)
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.count = 0
        self.pid: int | None = None

        if should_open:
            self.open()

    def open(self) -> None:
        """Open the first terminal in which the runner actually starts."""
        ready = self.spool / "ready.json"
        worker = ["/usr/bin/python3", "-u", str(Path(Terminal.__file__).resolve()),
                  str(self.spool), str(os.getpid()), str(self.log_path)]

        for name, args in TERMINALS:
            binary = shutil.which(name)

            if not binary:
                continue

            subprocess.Popen([binary, *args, *worker], stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
            deadline = time.monotonic() + TERMINAL_START_S

            while time.monotonic() < deadline:
                if ready.exists():
                    self.pid = json.loads(ready.read_text())["pid"]
                    return
                time.sleep(0.1)

        raise AgentUnavailableError("no terminal window could be opened for the agent (needs a "
                                    "display and xterm or gnome-terminal); set "
                                    "config.SHOULD_SHOW_AGENT_TERMINAL = False to run without")

    def run(self, job: dict) -> dict:
        """Run one agent job to its end and return its outcome."""
        self.count += 1

        if self.pid is None:
            def out(text: str) -> None:
                sys.stdout.write(text)
                with self.log_path.open("a") as handle:
                    handle.write(text)

            return Terminal.run_job(job, out)

        Terminal.write_atomic(self.spool / f"job_{self.count}.json", job)
        done = self.spool / f"done_{self.count}.json"

        while not done.exists():
            if not Terminal.is_alive(self.pid):
                return {"result": None, "error": "the agent terminal was closed",
                        "utilization": None}
            time.sleep(0.1)
        return json.loads(done.read_text())

    def close(self) -> None:
        """Tell the window that the mission ended (it stays open until Enter)."""
        (self.spool / "stop").touch()


class ClaudeCodeBackend:
    """One stateless `claude -p` agent per decision, run in the agent terminal."""

    def __init__(self, model: str, effort: str, timeout_s: float, max_utilization: float,
                 logger: StepLogger, work_root: Path, log_path: Path, should_open_terminal: bool,
                 cli: str | None = None) -> None:
        self.model = model
        self.effort = effort
        self.timeout_s = timeout_s
        self.max_utilization = max_utilization
        self.logger = logger
        self.work_root = Path(work_root)
        self.cli = check_agent_cli(cli)
        self.terminal = AgentTerminal(self.work_root / "spool", log_path, should_open_terminal)
        self.utilization: float | None = None
        self.call_count = 0

    def build_command(self) -> list:
        """CLI arguments of one fresh, isolated agent (the user message goes to stdin)."""
        return [self.cli, "-p",
                "--model", self.model, "--effort", self.effort,
                "--system-prompt", Prompts.SYSTEM_PROMPT,
                "--safe-mode", "--setting-sources", "", "--disable-slash-commands",
                "--strict-mcp-config", "--tools", "", "--permission-mode", "dontAsk",
                "--no-session-persistence",
                "--json-schema", json.dumps(ACTION_SCHEMA, separators=(",", ":")),
                "--input-format", "stream-json", "--output-format", "stream-json",
                "--verbose", "--include-partial-messages"]

    @staticmethod
    def build_message(png: bytes, text: str) -> str:
        """The single user message: BEV image block, then the text block."""
        image = {"type": "base64", "media_type": "image/png",
                 "data": base64.standard_b64encode(png).decode("ascii")}
        return json.dumps({"type": "user", "message": {"role": "user", "content": [
            {"type": "image", "source": image}, {"type": "text", "text": text}]}}) + "\n"

    def decide(self, snapshot: Snapshot, feedback: str | None = None, attempt: int = 1,
               max_attempts: int = 3) -> Decision:
        """Ask a fresh agent for one action; its structured output is the action."""
        if self.utilization is not None and self.utilization >= self.max_utilization:
            raise LLMError(f"plan usage {self.utilization:.0%} reached config."
                           f"LLM_MAX_PLAN_UTILIZATION ({self.max_utilization:.0%}); stopped "
                           "before paid extra usage")

        # An empty directory outside the repository: nothing of the project is near the agent.
        workdir = self.work_root / f"step_{snapshot.step}_attempt_{attempt}"
        workdir.mkdir(parents=True, exist_ok=True)
        text = Prompts.build_user_text(snapshot.mission, snapshot.memory, snapshot.history,
                                       snapshot.pose, snapshot.step, snapshot.max_steps,
                                       snapshot.last_result, feedback, attempt, max_attempts)
        command = self.build_command()
        stream_dir = self.logger.directory or workdir
        rule = "=" * 78
        job = {"command": command, "cwd": str(workdir), "timeout_s": self.timeout_s,
               "stdin": self.build_message(snapshot.bev_png, text),
               "stream_path": str(stream_dir / f"step_{snapshot.step}_{attempt}.stream.jsonl"),
               "header": (f"\n{rule}\nstep {snapshot.step}, attempt {attempt}/{max_attempts}  "
                          f"({time.strftime('%H:%M:%S')})\n{rule}\n"
                          f"[map image: {snapshot.bev_path}]\n{text}\n\n")}
        record = {"attempt": attempt, "backend": "claude_code", "model": self.model,
                  "effort": self.effort, "image_path": snapshot.bev_path, "prompt": text,
                  "command": ["<system prompt>" if a is Prompts.SYSTEM_PROMPT else a
                              for a in command]}
        started = time.monotonic()
        outcome = self.terminal.run(job)
        self.utilization = (outcome["utilization"] if outcome["utilization"] is not None
                            else self.utilization)
        record["plan_utilization"] = self.utilization

        if outcome["error"]:
            record["error"] = outcome["error"]
            self.logger.log(snapshot.step, record)
            raise LLMError(outcome["error"])

        result = outcome["result"]
        self.call_count += 1
        record["response"] = {
            "subtype": result.get("subtype"), "is_error": result.get("is_error"),
            "duration_s": round(time.monotonic() - started, 1), "usage": result.get("usage"),
            "models": sorted(result.get("modelUsage") or {}),
            "structured_output": result.get("structured_output"), "text": result.get("result")}
        decision = self.parse(result)
        decision.record = record
        record["error"] = decision.error
        self.logger.log(snapshot.step, record)
        return decision

    def close(self) -> None:
        """End of the mission."""
        self.terminal.close()

    @staticmethod
    def parse(result: dict) -> Decision:
        """Action dict from the result event, or why there is none."""
        if result.get("is_error") or result.get("subtype") != "success":
            return Decision(None, f"the agent run failed ({result.get('subtype')}): "
                                  f"{str(result.get('result'))[:300]}")

        action = result.get("structured_output")

        if not isinstance(action, dict):
            return Decision(None, "the agent returned no structured action")
        return Decision(action)


class ScriptedBackend:
    """Replay a JSON list of action dicts from a file, one per call (retries consume entries).

    Missing keys are filled with null/[]. In "answer" text, {color:<name>} is replaced by the
    "(x, y)" of the first memory object of that colour, or "not found".
    """

    def __init__(self, script_path: str | Path, logger: StepLogger | None = None) -> None:
        self.actions = json.loads(Path(script_path).read_text())

        if not isinstance(self.actions, list):
            raise ValueError(f"{script_path}: expected a JSON list of action dicts")

        self.logger = logger
        self.index = 0
        self.call_count = 0

    def decide(self, snapshot: Snapshot, feedback: str | None = None, attempt: int = 1,
               max_attempts: int = 3) -> Decision:
        """Return the next scripted action (a clarify when the script is exhausted)."""
        if self.index < len(self.actions):
            action = dict(self.actions[self.index])
        else:
            action = {"action": "clarify", "reasoning": "scripted backend exhausted",
                      "question": "The script has no further actions."}

        self.index += 1
        self.call_count += 1
        action = self.complete(action, snapshot.memory)
        record = {"attempt": attempt, "backend": "scripted", "script_index": self.index - 1,
                  "feedback_received": feedback, "response": {"text": json.dumps(action)}}

        if self.logger:
            self.logger.log(snapshot.step, record)
        return Decision(action, None, record)

    def close(self) -> None:
        """Nothing to end."""

    @staticmethod
    def complete(action: dict, memory: dict) -> dict:
        """Fill defaults and the {color:<name>} placeholders of an answer."""
        full = {"reasoning": "", "x": None, "y": None, "rect_world_m": None, "answer": None,
                "answer_nodes": [], "answer_value": None, "question": None, "notes": []}
        full.update(action)

        def position(match: re.Match) -> str:
            color = match.group(1)
            for obj in memory.get("objects", []):
                if obj.get("color") == color:
                    return f"({obj['coords'][0]:.2f}, {obj['coords'][1]:.2f})"
            return "not found"

        names = [next((o["name"] for o in memory.get("objects", []) if o.get("color") == color),
                      None) for color in re.findall(r"\{color:(\w+)\}", full["answer"] or "")]
        full["answer_nodes"] = full["answer_nodes"] or [n for n in names if n]

        if full["answer"]:
            full["answer"] = re.sub(r"\{color:(\w+)\}", position, full["answer"])
        return full


def make_backend(config, logger: StepLogger, root: Path, run_dir: Path | None = None):
    """Create the backend named by config.LLM_BACKEND ('claude_code' or 'scripted')."""
    if config.LLM_BACKEND == "scripted":
        return ScriptedBackend(root / config.LLM_SCRIPT_PATH, logger)

    if config.LLM_BACKEND == "claude_code":
        # Outside the repository, so no project file is near the agent's working directory.
        work_root = Path(tempfile.mkdtemp(prefix="uav_agent_"))
        return ClaudeCodeBackend(config.LLM_MODEL, config.LLM_EFFORT, config.LLM_TIMEOUT_S,
                                 config.LLM_MAX_PLAN_UTILIZATION, logger, work_root,
                                 (run_dir or work_root) / "llm" / "agent_live.log",
                                 config.SHOULD_SHOW_AGENT_TERMINAL)

    raise ValueError(f"config.LLM_BACKEND={config.LLM_BACKEND!r} must be 'claude_code' or "
                     "'scripted'")
