#!/usr/bin/env python3
"""Local dashboard for the Bob v3 design loop.

Serves the page, starts and stops the loop, and streams agent-loop.log
so the page can show the work as it happens.
"""
import json
import os
import re
import signal
import subprocess
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

REPO = os.path.expanduser("~/Desktop/bob-v3-repo")
os.chdir(REPO)

LOG_PATH = os.path.join(REPO, "agent-loop.log")
PID_PATH = os.path.join(REPO, "tools/agent/loop.pid")
LIVE_PATH = os.path.join(REPO, "tools/agent/live.json")
FOCUS_PATH = os.path.join(REPO, "tools/agent/focus")
STATE_PATH = os.path.join(REPO, "tools/agent/state.json")
LOOK_DIR = os.path.join(REPO, "tools/agent/look")
MODES = {"all", "cad", "site", "docs", "sim", "bugs"}

_log_handle = None
_ollama = {"at": 0.0, "value": "unknown"}


def run(cmd, timeout=30):
    try:
        result = subprocess.run(
            cmd, shell=True, capture_output=True, text=True, timeout=timeout, cwd=REPO
        )
        return {"ok": result.returncode == 0, "out": result.stdout[-4000:], "err": result.stderr[-2000:]}
    except Exception as e:
        return {"ok": False, "out": "", "err": str(e)}


def alive(pid):
    if not pid or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def loop_pid():
    try:
        pid = int(open(PID_PATH).read().strip())
    except (OSError, ValueError):
        pid = None
    if alive(pid):
        return pid
    found = subprocess.run(["pgrep", "-f", "[a]gent-loop.sh"], capture_output=True, text=True)
    for part in found.stdout.split():
        try:
            pid = int(part)
        except ValueError:
            continue
        if alive(pid):
            return pid
    return None


def read_focus():
    try:
        name = open(FOCUS_PATH).read().strip().lower()
    except OSError:
        return "all"
    return name if name in MODES else "all"


def read_live():
    try:
        return json.loads(open(LIVE_PATH).read())
    except (OSError, json.JSONDecodeError):
        return {}


def read_findings():
    path = os.path.join(LOOK_DIR, "findings.json")
    try:
        return json.loads(open(path).read())
    except (OSError, json.JSONDecodeError):
        return {}


def read_last():
    try:
        hist = json.loads(open(STATE_PATH).read()).get("history") or []
    except (OSError, json.JSONDecodeError):
        return {}
    return hist[-1] if hist else {}


def ollama_state():
    if time.time() - _ollama["at"] < 15:
        return _ollama["value"]
    probe = subprocess.run(
        ["curl", "-sf", "--max-time", "1", "http://127.0.0.1:11434/api/version"],
        capture_output=True, text=True,
    )
    _ollama["value"] = "up" if probe.returncode == 0 else "down"
    _ollama["at"] = time.time()
    return _ollama["value"]


def log_slice(offset):
    """Return (text, next_offset). offset None means 'start at the tail'."""
    try:
        size = os.path.getsize(LOG_PATH)
    except OSError:
        return "", 0
    tail = offset is None
    if tail:
        offset = max(0, size - 48000)
    elif offset > size:
        offset = size
    elif offset < 0:
        offset = 0
    with open(LOG_PATH, "rb") as handle:
        handle.seek(offset)
        if tail and offset:
            handle.readline()
        data = handle.read(80000)
        nxt = handle.tell()
    return data.decode("utf-8", "replace"), nxt


def _short_cmd(cmd):
    if "aider" in cmd:
        kind = "whole file" if "--edit-format whole" in cmd else "diff"
        return f"Asking the model for a {kind} edit"
    if "export.py" in cmd:
        return "Exporting the CAD and running the fit checks"
    if "build_mjcf.py" in cmd:
        return "Rebuilding the MuJoCo model from the CAD"
    if "sim/check.py" in cmd or cmd.endswith("check.py"):
        return "Running the sim checks"
    if "make_docs.py" in cmd:
        return "Regenerating the BOM and the print sheet"
    if "git commit" in cmd:
        return "Committing the edit"
    if "git push" in cmd:
        return "Pushing the commit"
    if "py_compile" in cmd or "node" in cmd:
        return "Checking that the edit still parses"
    if "params.check" in cmd or "import params" in cmd:
        return "Checking the CAD parameters"
    return cmd[:140]


def activity(limit=36):
    """Readable steps from the loop log. Model chatter stays in the raw log."""
    try:
        size = os.path.getsize(LOG_PATH)
    except OSError:
        return []
    with open(LOG_PATH, "rb") as handle:
        handle.seek(max(0, size - 300000))
        if handle.tell():
            handle.readline()
        text = handle.read().decode("utf-8", "replace")
    when = ""
    steps = []

    def push(kind, text_line):
        if steps and steps[-1]["kind"] == kind == "idle":
            steps[-1]["n"] = steps[-1].get("n", 1) + 1
            steps[-1]["at"] = when
            steps[-1]["text"] = f"Still waiting. No failing check ({steps[-1]['n']} cycles)."
            return
        if steps and steps[-1]["kind"] == kind == "warn":
            steps[-1]["n"] = steps[-1].get("n", 1) + 1
            steps[-1]["text"] = f"Aider skipped {steps[-1]['n']} source files, so the model is guessing."
            return
        steps.append({"at": when, "kind": kind, "text": text_line})

    for raw in text.splitlines():
        line = raw.rstrip()
        if line.startswith("=== CYCLE "):
            when = line.strip("= ").replace("CYCLE ", "", 1).strip()
            push("cycle", "Cycle started")
        elif line.startswith("=== START "):
            push("start", line.strip("= "))
        elif line.startswith("focus="):
            parts = dict(piece.split("=", 1) for piece in line.split() if "=" in piece)
            model = parts.get("model", "").rsplit("/", 1)[-1]
            text_line = "Focus " + parts.get("focus", "?")
            if model:
                text_line += ", model " + model
            push("focus", text_line)
        elif line.startswith("cycle "):
            push("job", line[6:])
        elif line.startswith("no change:"):
            push("noop", "No edit kept. " + line[10:].strip()[:220])
        elif line.startswith("no open fast bug"):
            push("idle", "No failing check. This focus is waiting.")
        elif line.startswith("reverted:"):
            push("fail", line[:220])
        elif line.startswith("committed "):
            parts = line.split()
            push("kept", "Committed " + (parts[1] if len(parts) > 1 else "the edit"))
        elif line.startswith("skipped;"):
            push("skip", line[:220])
        elif line.startswith("diff format made no edit"):
            push("retry", "Diff edit was empty. Retrying as a whole file.")
        elif line.startswith("commit kept locally"):
            push("kept", "Commit kept on this machine")
        elif line.startswith("checks passed but"):
            push("warn", line[:220])
        elif "aiderignore" in line and "Skipping" in line:
            push("warn", "Aider skipped a source file, so the model is guessing.")
        elif line.startswith("+ "):
            push("run", _short_cmd(line[2:]))
    folded = []
    i = 0
    while i < len(steps):
        triple = steps[i:i + 3]
        if [item["kind"] for item in triple] == ["cycle", "focus", "idle"]:
            idle = triple[2]
            if folded and folded[-1]["kind"] == "idle":
                folded[-1]["n"] = folded[-1].get("n", 1) + idle.get("n", 1)
                folded[-1]["at"] = idle["at"]
                folded[-1]["text"] = f"Still waiting. No failing check ({folded[-1]['n']} cycles)."
            else:
                folded.append(idle)
            i += 3
            continue
        folded.append(steps[i])
        i += 1
    return folded[-limit:]


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        if path == "/":
            self.bytes(200, "text/html; charset=utf-8", open("tools/dashboard/index.html", "rb").read())
        elif path.startswith("/look/"):
            name = path.rsplit("/", 1)[-1]
            if not re.fullmatch(r"[a-z0-9_]+\.png", name):
                self.send_error(404)
                return
            file_path = os.path.join(LOOK_DIR, name)
            if not os.path.isfile(file_path):
                self.send_error(404)
                return
            self.bytes(200, "image/png", open(file_path, "rb").read())
        elif path == "/events":
            qs = parse_qs(parsed.query)
            raw = qs.get("offset", [None])[0]
            try:
                offset = int(raw) if raw not in (None, "") else None
            except ValueError:
                offset = None
            text, nxt = log_slice(offset)
            pid = loop_pid()
            findings = read_findings()
            views = []
            for name in findings.get("views") or []:
                if re.fullmatch(r"[a-z0-9_]+", str(name)) and os.path.isfile(os.path.join(LOOK_DIR, name + ".png")):
                    views.append({"name": name.replace("_", " "), "url": "/look/" + name + ".png"})
            issues = [
                {"id": item.get("id", ""), "title": item.get("title", ""), "severity": item.get("severity", 0)}
                for item in (findings.get("issues") or [])[:8]
            ]
            self.json({
                "loop": "running" if pid else "stopped",
                "pid": pid,
                "focus": read_focus(),
                "ollama": ollama_state(),
                "commit": run("git log -1 --oneline")["out"].strip(),
                "live": read_live(),
                "last": read_last(),
                "steps": activity(),
                "views": views,
                "issues": issues,
                "log": text,
                "offset": nxt,
            })
        elif path == "/status":
            pid = loop_pid()
            self.json({
                "loop": "running" if pid else "stopped",
                "pid": pid,
                "focus": read_focus(),
                "ollama": ollama_state(),
                "commit": run("git log -1 --oneline")["out"].strip(),
                "live": read_live(),
                "last_area": read_last().get("id", ""),
                "last_status": read_last().get("status", ""),
                "last_note": read_last().get("note", ""),
            })
        elif path == "/improvements":
            try:
                self.json({"content": open("IMPROVEMENTS.md").read()})
            except OSError:
                self.json({"content": ""})
        else:
            self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length).decode() if length else ""
        try:
            data = json.loads(body) if body else {}
        except json.JSONDecodeError:
            data = {}
        path = urlparse(self.path).path
        if path == "/start":
            self.json(self.start_area_loop("all"))
        elif path == "/stop":
            self.json(self.stop_loop())
        elif path == "/ollama-restart":
            self.json(run("brew services restart ollama"))
        elif path == "/rebuild":
            self.json(self.do_rebuild())
        elif path == "/start-loop":
            self.json(self.start_area_loop(data.get("mode", "all")))
        elif path == "/save-improvements":
            with open("IMPROVEMENTS.md", "w") as handle:
                handle.write(data.get("content", ""))
            self.json({"ok": True})
        else:
            self.json({"ok": False, "err": "unknown"})

    def start_area_loop(self, mode):
        global _log_handle
        if mode not in MODES:
            return {"ok": False, "err": "unknown mode", "loop": "stopped" if not loop_pid() else "running"}
        os.makedirs("tools/agent", exist_ok=True)
        with open(FOCUS_PATH, "w") as handle:
            handle.write(mode + "\n")
        existing = loop_pid()
        if existing:
            return {
                "ok": True, "started": False, "pid": existing, "loop": "running", "focus": mode,
                "note": "Already running. The next cycle uses this focus.",
            }
        os.chmod("agent-loop.sh", 0o755)
        _log_handle = open(LOG_PATH, "a", buffering=1)
        _log_handle.write(f"\n=== START {time.strftime('%Y-%m-%d %H:%M:%S')} focus={mode} ===\n")
        _log_handle.flush()
        proc = subprocess.Popen(
            ["./agent-loop.sh"],
            cwd=REPO,
            stdout=_log_handle,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )
        with open(PID_PATH, "w") as handle:
            handle.write(str(proc.pid))
        time.sleep(0.4)
        if proc.poll() is not None:
            return {
                "ok": False, "started": False, "loop": "stopped", "pid": proc.pid,
                "err": f"agent-loop.sh exited immediately ({proc.returncode})",
            }
        return {"ok": True, "started": True, "pid": proc.pid, "loop": "running", "focus": mode}

    def stop_loop(self):
        for pattern in ("[a]gent-loop.sh", "[t]ools/agent/cycle.py", "[a]ider"):
            subprocess.run(["pkill", "-f", pattern], capture_output=True)
        try:
            os.remove(PID_PATH)
        except OSError:
            pass
        return {"ok": True, "loop": "stopped"}

    def do_rebuild(self):
        steps = [
            "python cad/export.py",
            "python sim/build_mjcf.py",
            "python tools/make_docs.py",
            "git add -A && git commit -m 'Rebuild: CAD + docs' || true",
            "git push origin main || true",
        ]
        results = [run(step, timeout=180) for step in steps]
        return {"ok": all(item["ok"] for item in results), "steps": results}

    def bytes(self, code, content_type, payload):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def json(self, obj):
        self.bytes(200, "application/json", json.dumps(obj).encode())

    def log_message(self, fmt, *args):
        pass


if __name__ == "__main__":
    print("Dashboard: http://127.0.0.1:8765")
    ThreadingHTTPServer(("127.0.0.1", 8765), Handler).serve_forever()
