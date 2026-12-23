"""Minimal MCP stdio client for `solidcraft-cli mcp --headless` (JSON-RPC, one message per line)."""
from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path

DEFAULT_CLI = Path(os.environ.get(
    "SOLIDCRAFT_CLI",
    Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "SolidCraft" / "cli"
    / "solidcraft-cli-0.69.1-windows-x64" / "solidcraft-cli.exe"))


def cli_path() -> Path:
    return DEFAULT_CLI


class SolidCraft:
    def __init__(self, design: Path | None = None, allow: list[Path] | None = None, cli: Path = DEFAULT_CLI):
        args = [str(cli), "mcp", "--headless", "--structured"]
        if design:
            args += ["--in", str(design)]
        for a in allow or []:
            args += ["--allow-path", str(a)]
        self.p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, encoding="utf-8", bufsize=1)
        self._id = 0
        self.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                    "clientInfo": {"name": "hexaswarm-cad", "version": "0.1"}})
        self._send({"jsonrpc": "2.0", "method": "notifications/initialized"})

    def _send(self, msg):
        self.p.stdin.write(json.dumps(msg) + "\n")
        self.p.stdin.flush()

    def request(self, method, params):
        self._id += 1
        self._send({"jsonrpc": "2.0", "id": self._id, "method": method, "params": params})
        while True:
            line = self.p.stdout.readline()
            if not line:
                raise RuntimeError("solidcraft mcp closed")
            msg = json.loads(line)
            if msg.get("id") == self._id:
                if "error" in msg:
                    raise RuntimeError(msg["error"])
                return msg["result"]

    def tool(self, name, args):
        res = self.request("tools/call", {"name": name, "arguments": args})
        if "structuredContent" in res:
            return res["structuredContent"], res.get("isError", False)
        text = "".join(c.get("text", "") for c in res.get("content", []))
        try:
            return json.loads(text), res.get("isError", False)
        except json.JSONDecodeError:
            return text, res.get("isError", False)

    def call(self, command, params=None):
        return self.tool("call_command", {"command": command, "params": params or {}})

    def script(self, source, **kw):
        return self.tool("run_script", {"source": source, **kw})

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=10)
        except Exception:  # noqa: BLE001
            self.p.kill()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()
