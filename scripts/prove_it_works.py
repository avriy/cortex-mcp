#!/usr/bin/env python3
"""Deterministic end-to-end verification against the real cortex-mcp release binary
and a connected Neural DSP Quad Cortex (when attached over USB).

Re-run at any time:
    python3 scripts/prove_it_works.py
"""
import json
import os
import subprocess
import sys
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BINARY = os.path.join(REPO_ROOT, "target", "release", "cortex-mcp")


def send(proc, msg):
    proc.stdin.write((json.dumps(msg) + "\n").encode("utf-8"))
    proc.stdin.flush()


def recv(proc, expected_id, timeout=15.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        line = proc.stdout.readline()
        if not line:
            raise RuntimeError("EOF from cortex-mcp stdout")
        obj = json.loads(line.decode("utf-8"))
        if obj.get("id") == expected_id:
            return obj
    raise TimeoutError(f"Timed out waiting for id={expected_id}")


def call_tool(proc, req_id, name, arguments, timeout=15.0):
    send(proc, {
        "jsonrpc": "2.0",
        "id": req_id,
        "method": "tools/call",
        "params": {"name": name, "arguments": arguments},
    })
    return recv(proc, req_id, timeout=timeout)


def main():
    assert os.path.isfile(BINARY), f"Release binary not found: {BINARY} (run `cargo build --release -p cortex-mcp`)"
    proc = subprocess.Popen(
        [BINARY],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        # 1. MCP initialize
        send(proc, {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "prove-it-works", "version": "1.0"},
            },
        })
        init_resp = recv(proc, 1)
        assert "result" in init_resp, f"initialize failed: {init_resp}"
        print("1. initialize OK:", init_resp["result"]["serverInfo"])
        send(proc, {"jsonrpc": "2.0", "method": "notifications/initialized"})

        # 2. tools/list -> exactly 6 consolidated tools
        send(proc, {"jsonrpc": "2.0", "id": 2, "method": "tools/list", "params": {}})
        tools = [t["name"] for t in recv(proc, 2)["result"]["tools"]]
        expected = ["cortex_device", "cortex_preset_nav", "cortex_preset", "cortex_catalog", "cortex_io", "cortex_audio"]
        assert sorted(tools) == sorted(expected), f"Unexpected tools: {tools}"
        print(f"2. tools/list OK ({len(tools)} tools): {tools}")

        # 3. cortex_catalog summary + search
        cat_resp = call_tool(proc, 3, "cortex_catalog", {"action": "summary"})
        assert not cat_resp["result"].get("isError"), f"cortex_catalog error: {cat_resp}"
        cat_data = json.loads(cat_resp["result"]["content"][0]["text"])
        mc = cat_data["models_catalog"]
        assert mc["total_models"] == 633 and mc["category_count"] == 32, f"Unexpected catalog: {mc}"
        search_resp = call_tool(proc, 4, "cortex_catalog", {"action": "search", "query": "Brit 2203"})
        search_data = json.loads(search_resp["result"]["content"][0]["text"])
        assert any(m["hash"] == 1001 for m in search_data["models"]), f"Brit 2203 missing: {search_data}"
        print(f"3. cortex_catalog OK: {mc['total_models']} models / {mc['category_count']} categories; Brit 2203 -> hash 1001")

        # 4. cortex_audio devices
        audio_resp = call_tool(proc, 5, "cortex_audio", {"action": "devices"})
        assert not audio_resp["result"].get("isError"), f"cortex_audio error: {audio_resp}"
        audio_data = json.loads(audio_resp["result"]["content"][0]["text"])
        dev_names = [d["name"] for d in audio_data["devices"]]
        cortex_audio_present = any("Quad Cortex" in n for n in dev_names)
        print(f"4. cortex_audio(devices) OK ({len(dev_names)} devices, Quad Cortex audio present={cortex_audio_present})")

        # 5. Live hardware check (read-only): connect -> status -> get_preset -> disconnect
        conn_resp = call_tool(proc, 6, "cortex_device", {"action": "connect"}, timeout=20.0)
        conn_text = conn_resp["result"]["content"][0]["text"]
        if not conn_resp["result"].get("isError"):
            conn_data = json.loads(conn_text)
            print("5a. Live cortex_device(connect) OK:", json.dumps(conn_data))

            status_resp = call_tool(proc, 7, "cortex_device", {"action": "status"}, timeout=15.0)
            assert not status_resp["result"].get("isError"), f"status failed: {status_resp}"
            st = json.loads(status_resp["result"]["content"][0]["text"])
            print(
                f"5b. Live cortex_device(status) OK: state={st['connection']['state']}, "
                f"firmware={st.get('device_info', {}).get('firmware')}, "
                f"tempo_present={st.get('tempo') is not None}"
            )

            preset_resp = call_tool(proc, 8, "cortex_preset", {"action": "get"}, timeout=15.0)
            assert not preset_resp["result"].get("isError"), f"cortex_preset(get) failed: {preset_resp}"
            pr = json.loads(preset_resp["result"]["content"][0]["text"])
            print(f"5c. Live cortex_preset(get) OK: name={pr.get('name')!r}, chains={len(pr.get('chains', []))}")

            disc_resp = call_tool(proc, 9, "cortex_device", {"action": "disconnect"}, timeout=10.0)
            assert not disc_resp["result"].get("isError"), f"disconnect failed: {disc_resp}"
            print("5d. Live cortex_device(disconnect) OK")
        else:
            print(f"5. Live cortex_device(connect) skipped/returned error: {conn_text}", file=sys.stderr)
            sys.exit(2)

        # 6. Check live RSS memory
        rss_kb = int(subprocess.check_output(["ps", "-o", "rss=", "-p", str(proc.pid)]).strip())
        print(f"6. Live RSS memory after live session: {rss_kb / 1024:.2f} MiB (PID {proc.pid})")
        assert rss_kb < 64 * 1024, f"RSS unexpectedly high: {rss_kb} KB"

        # 7. Clean EOF shutdown
        proc.stdin.close()
        rc = proc.wait(timeout=5.0)
        assert rc == 0, f"Non-zero exit code on EOF: {rc}, stderr={proc.stderr.read().decode()}"
        print(f"7. Clean EOF shutdown OK (exit code {rc})")
    finally:
        if proc.poll() is None:
            proc.kill()


if __name__ == "__main__":
    main()
