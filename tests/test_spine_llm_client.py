"""LLM client tests: schema, the Claude Code agent backend (fake CLI), scripted backend, leaks."""

import base64
import json
import os
import re
import stat
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

import config as Config
from omniplanner_spine import llm_client as Llm
from omniplanner_spine import prompts as Prompts

ROOT = Path(__file__).resolve().parents[1]
PNG = b"\x89PNG\r\n\x1a\nfake"
ACTION = {"reasoning": "go", "action": "goto_xy", "x": 1.0, "y": 2.0, "rect_world_m": None,
          "answer": None, "answer_nodes": [], "answer_value": None, "question": None, "notes": []}

# A stand-in for the claude CLI. MODE selects the behaviour; every -p call appends its argv,
# working directory and stdin prompt to calls.jsonl next to the script.
FAKE_CLI = """#!{python}
import json, os, sys, time
from pathlib import Path
here = Path(__file__).parent
mode = (here / "mode").read_text().strip()
if sys.argv[1:3] == ["auth", "status"]:
    print(json.dumps({{"loggedIn": mode != "logged_out",
                      "authMethod": "api_key" if mode == "api_key" else "claude.ai"}}))
    sys.exit(0)
prompt = sys.stdin.read()
with (here / "calls.jsonl").open("a") as f:
    f.write(json.dumps({{"argv": sys.argv[1:], "cwd": os.getcwd(), "prompt": prompt,
                        "env": dict(os.environ), "files": os.listdir(".")}}) + "\\n")
def emit(e):
    print(json.dumps(e), flush=True)
if mode == "hang":
    time.sleep(30)
if mode == "crash":
    sys.stderr.write("boom")
    sys.exit(3)
emit({{"type": "system", "subtype": "init", "tools": ["StructuredOutput"],
       "apiKeySource": "ANTHROPIC_API_KEY" if mode == "key_in_use" else "none"}})
emit({{"type": "rate_limit_event", "rate_limit_info": {{
       "status": "allowed", "isUsingOverage": mode == "overage",
       "unifiedWindows": {{"five_hour": {{"utilization": 0.95 if mode == "nearly_full" else 0.3}},
                          "seven_day": {{"utilization": 0.2}}}}}}}})
if mode in ("overage", "key_in_use"):
    time.sleep(30)
emit({{"type": "stream_event", "event": {{"type": "content_block_start", "index": 0,
       "content_block": {{"type": "thinking"}}}}}})
emit({{"type": "stream_event", "event": {{"type": "content_block_delta", "index": 0,
       "delta": {{"type": "thinking_delta", "thinking": "the purple box is east"}}}}}})
emit({{"type": "stream_event", "event": {{"type": "content_block_stop", "index": 0}}}})
action = {action}
if mode == "error":
    emit({{"type": "result", "subtype": "error_max_turns", "is_error": True, "result": "x"}})
else:
    emit({{"type": "result", "subtype": "success", "is_error": False, "num_turns": 2,
           "duration_ms": 1200, "total_cost_usd": 0.01, "session_id": "s1",
           "structured_output": None if mode == "no_output" else action, "result": "done"}})
"""


@pytest.fixture
def cli(tmp_path):
    """Path of a fake claude CLI; write its mode to cli.parent / 'mode'."""
    directory = tmp_path / "cli"
    directory.mkdir()
    path = directory / "claude"
    path.write_text(FAKE_CLI.format(python=sys.executable, action=repr(ACTION)))
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    (directory / "mode").write_text("ok")
    return path


def calls(cli) -> list:
    return [json.loads(line) for line in (cli.parent / "calls.jsonl").read_text().splitlines()]


def snapshot() -> Llm.Snapshot:
    memory = {"frame": "f", "robot": {"x": 0, "y": 0, "z": 1.5, "yaw": 0, "region": "r1"},
              "regions": [], "objects": [{"name": "purple_box_1", "color": "purple",
                                          "coords": [11.5, 0.1]}], "region_connections": [],
              "object_connections": [], "explored_areas": []}
    return Llm.Snapshot(step=3, max_steps=12, mission="Find the purple box.", memory=memory,
                        history=[{"step": 1}], pose={"x": 0.0, "y": 0.0, "z": 1.5, "yaw": 0.0},
                        last_result={"status": "reached"}, bev_png=PNG)


def backend(cli, tmp_path, timeout_s: float = 60.0, should_open: bool = False):
    return Llm.ClaudeCodeBackend("claude-sonnet-5-5", "medium", timeout_s, 0.9,
                                 Llm.StepLogger(tmp_path / "llm"), tmp_path / "work",
                                 tmp_path / "llm" / "agent_live.log", should_open, cli=str(cli))


def option(argv: list, name: str) -> str:
    return argv[argv.index(name) + 1]


def test_action_schema_is_strict():
    schema = Llm.ACTION_SCHEMA
    assert schema["additionalProperties"] is False
    assert set(schema["required"]) == set(schema["properties"])
    assert schema["properties"]["action"]["enum"] == list(Llm.ACTIONS)
    assert schema["properties"]["notes"]["items"]["additionalProperties"] is False
    assert set(schema["properties"]["notes"]["items"]["required"]) == {"node", "note"}


def test_agent_command_is_isolated_sonnet_medium(cli, tmp_path):
    argv = backend(cli, tmp_path).build_command()[1:]

    assert argv[0] == "-p"
    assert option(argv, "--model") == "claude-sonnet-5-5"
    assert option(argv, "--effort") == "medium"
    assert option(argv, "--system-prompt") == Prompts.SYSTEM_PROMPT
    assert {"--safe-mode", "--disable-slash-commands", "--strict-mcp-config",
            "--no-session-persistence"} <= set(argv)
    assert option(argv, "--tools") == "" and "--allowedTools" not in argv
    assert option(argv, "--setting-sources") == ""
    assert option(argv, "--input-format") == "stream-json"
    assert option(argv, "--permission-mode") == "dontAsk"
    assert json.loads(option(argv, "--json-schema")) == Llm.ACTION_SCHEMA
    assert option(argv, "--output-format") == "stream-json"
    assert not {"--continue", "-c", "--resume", "-r", "--bare"} & set(argv)


def test_decide_runs_one_fresh_agent_per_call(cli, tmp_path):
    be = backend(cli, tmp_path)
    first = be.decide(snapshot(), None, 1, 3)
    second = be.decide(snapshot(), "goal inside a wall", 2, 3)

    assert first.action == ACTION and first.error is None
    assert second.action == ACTION
    runs = calls(cli)
    assert len(runs) == 2 and be.call_count == 2

    for run in runs:
        (line,) = run["prompt"].splitlines()  # exactly one message: no prior context
        message = json.loads(line)["message"]
        assert message["role"] == "user"
        image, text = message["content"]
        assert base64.b64decode(image["source"]["data"]) == PNG
        assert "Find the purple box." in text["text"] and "purple_box_1" in text["text"]
        assert run["files"] == [] and not Path(run["cwd"]).is_relative_to(ROOT)

    assert runs[0]["cwd"] != runs[1]["cwd"]
    assert "goal inside a wall" in runs[1]["prompt"]
    assert "goal inside a wall" not in runs[0]["prompt"]

    log = json.loads((tmp_path / "llm" / "step_3.json").read_text())
    assert [a["attempt"] for a in log["attempts"]] == [1, 2]
    assert log["attempts"][0]["response"]["structured_output"] == ACTION
    assert "<system prompt>" in log["attempts"][0]["command"]
    assert (tmp_path / "llm" / "step_3_1.stream.jsonl").is_file()

    live = (tmp_path / "llm" / "agent_live.log").read_text()
    assert "step 3, attempt 1/3" in live
    assert "[thinking] the purple box is east" in live
    assert "[done] success" in live


def test_agent_failures(cli, tmp_path):
    be = backend(cli, tmp_path, timeout_s=3.0)
    mode = cli.parent / "mode"

    mode.write_text("no_output")
    assert "no structured action" in be.decide(snapshot()).error

    mode.write_text("error")
    assert "error_max_turns" in be.decide(snapshot()).error

    mode.write_text("crash")
    with pytest.raises(Llm.LLMError, match="exit 3"):
        be.decide(snapshot())

    mode.write_text("hang")
    with pytest.raises(Llm.LLMError, match="timed out"):
        be.decide(snapshot())


def test_agent_environment_has_no_keys_or_session_settings(cli, tmp_path, monkeypatch):
    for name in ("ANTHROPIC_API_KEY", "ANTHROPIC_AUTH_TOKEN", "ANTHROPIC_BASE_URL",
                 "CLAUDE_CODE_USE_BEDROCK", "CLAUDE_CODE_SESSION_ID", "CLAUDECODE"):
        monkeypatch.setenv(name, "x")

    backend(cli, tmp_path).decide(snapshot())
    (run,) = calls(cli)
    assert not [k for k in run["env"] if k.startswith(("ANTHROPIC", "CLAUDE"))]


@pytest.mark.parametrize("mode, text", [("overage", "extra usage"), ("key_in_use", "API key")])
def test_agent_is_killed_when_it_would_be_billed(cli, tmp_path, mode, text):
    be = backend(cli, tmp_path)
    (cli.parent / "mode").write_text(mode)

    with pytest.raises(Llm.LLMError, match=text):
        be.decide(snapshot())


def test_no_further_agent_near_the_plan_limit(cli, tmp_path):
    be = backend(cli, tmp_path)
    (cli.parent / "mode").write_text("nearly_full")
    assert be.decide(snapshot()).action == ACTION

    with pytest.raises(Llm.LLMError, match="LLM_MAX_PLAN_UTILIZATION"):
        be.decide(snapshot())
    assert len(calls(cli)) == 1


def test_terminal_window_runs_the_agent(cli, tmp_path, monkeypatch):
    fake = tmp_path / "bin" / "xterm"
    fake.parent.mkdir()
    fake.write_text('#!/bin/sh\nwhile [ "$1" != -e ]; do shift; done\nshift\nexec "$@"\n')
    fake.chmod(0o755)
    monkeypatch.setenv("PATH", f"{fake.parent}:/usr/bin:/bin")
    be = backend(cli, tmp_path, should_open=True)
    assert be.decide(snapshot()).action == ACTION
    be.close()

    other = backend(cli, tmp_path / "b", should_open=True)
    os.kill(other.terminal.pid, 15)

    with pytest.raises(Llm.LLMError, match="terminal was closed"):
        other.decide(snapshot())


def test_missing_or_logged_out_cli_fails_fast(cli, tmp_path):
    with pytest.raises(Llm.AgentUnavailableError, match="not found"):
        Llm.check_agent_cli(str(tmp_path / "missing"))

    (cli.parent / "mode").write_text("logged_out")
    with pytest.raises(Llm.AgentUnavailableError, match="not logged in"):
        backend(cli, tmp_path)

    (cli.parent / "mode").write_text("api_key")
    with pytest.raises(Llm.AgentUnavailableError, match="billed"):
        backend(cli, tmp_path)


def test_scripted_backend_is_deterministic_and_fills_answer(tmp_path):
    script = tmp_path / "script.json"
    script.write_text(json.dumps([
        {"action": "look_around"},
        {"action": "answer", "answer": "purple at {color:purple}, blue at {color:blue}"},
    ]))
    first, second = Llm.ScriptedBackend(script), Llm.ScriptedBackend(script)
    snap = snapshot()
    a = [first.decide(snap).action for _ in range(3)]
    b = [second.decide(snap).action for _ in range(3)]
    assert a == b
    assert a[0] == dict(Llm.ScriptedBackend.complete({"action": "look_around"}, {}))
    assert a[1]["answer"] == "purple at (11.50, 0.10), blue at not found"
    assert a[1]["answer_nodes"] == ["purple_box_1"]
    assert a[2]["action"] == "clarify"  # exhausted
    assert first.call_count == 3


def test_make_backend_selects_by_config(tmp_path):
    cfg = SimpleNamespace(LLM_BACKEND="scripted", LLM_SCRIPT_PATH=Config.LLM_SCRIPT_PATH)
    assert isinstance(Llm.make_backend(cfg, Llm.StepLogger(None), ROOT), Llm.ScriptedBackend)

    with pytest.raises(ValueError):
        Llm.make_backend(SimpleNamespace(LLM_BACKEND="x"), Llm.StepLogger(None), ROOT)

    for name in ("anthropic", "api"):
        with pytest.raises(ValueError, match="claude_code"):
            Llm.make_backend(SimpleNamespace(LLM_BACKEND=name), Llm.StepLogger(None), ROOT)


def test_prompt_never_contains_ground_truth():
    truth = json.loads((ROOT / Config.BOXES_JSON).read_text())["boxes"]
    memory = dict(snapshot().memory, objects=[])  # detections are legitimate; truth is not
    texts = [Prompts.SYSTEM_PROMPT,
             Prompts.build_user_text("Find the purple box.", memory, [], {
                 "x": 0.0, "y": 0.0, "z": 1.5, "yaw": 0.0}, 1, 12, None)]

    for text in texts:
        assert "boxes.json" not in text and "ground truth" not in text.lower()

        for box in truth:
            assert box["name"] not in text
            pair = re.compile(rf"\b{box['x']:g}\b.{{0,12}}\b{box['y']:g}\b")
            assert not pair.search(text), box["name"]


def test_package_never_reads_ground_truth():
    package = ROOT / "src/omniplanner_spine/omniplanner_spine"

    for path in package.glob("*.py"):
        source = path.read_text()
        assert "boxes.json" not in source and "BOXES_JSON" not in source, path.name
