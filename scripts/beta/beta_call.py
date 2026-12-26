#!/usr/bin/env python3
"""Call one tool on a running `tactics_beta_play --listen SOCKET` session.

  beta_call.py [--socket PATH] TOOL ['{"json": "args"}']
  beta_call.py [--socket PATH] --list

Prints the tool's JSON result on one line; exit status 1 when the result
has "ok": false. The session lives in the tactics_beta_play process, so
successive shell calls share one game (see docs/beta-tester.md).
"""
import argparse
import json
import os
import socket
import sys

DEFAULT_SOCKET = os.environ.get("BETA_SOCKET", "/tmp/tbgwaf-beta.sock")


def rpc(path, method, params=None, timeout=600):
    request = {"jsonrpc": "2.0", "id": 1, "method": method}
    if params is not None:
        request["params"] = params
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(timeout)
        s.connect(path)
        s.sendall((json.dumps(request) + "\n").encode())
        buf = b""
        while b"\n" not in buf:
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
    return json.loads(buf.decode())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--socket", default=DEFAULT_SOCKET)
    ap.add_argument("--list", action="store_true", help="list the tools")
    ap.add_argument("tool", nargs="?")
    ap.add_argument("args", nargs="?", default="{}")
    a = ap.parse_args(argv)
    if a.list:
        reply = rpc(a.socket, "tools/list")
        for tool in reply["result"]["tools"]:
            print(f"{tool['name']}: {tool['description']}")
        return 0
    if not a.tool:
        ap.error("TOOL required")
    reply = rpc(a.socket, "tools/call", {"name": a.tool, "arguments": json.loads(a.args)})
    if "error" in reply:
        print(json.dumps(reply["error"]))
        return 1
    text = reply["result"]["content"][0]["text"]
    print(text)
    return 1 if reply["result"].get("isError") else 0


if __name__ == "__main__":
    sys.exit(main())
