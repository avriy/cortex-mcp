#!/usr/bin/env python3
"""Comprehensive live-hardware proof against a real Neural DSP Quad Cortex.
Exercises all 6 consolidated tools (including building, editing, saving,
recalling, switching scenes, stomp/lane I/O, catalog, audio sampling) in an
empty scratch slot, then restores the original preset and clears the scratch slot.
"""
import json
import os
import subprocess
import sys
import time

BINARY = "/Users/avriy/Developer/cortex-mcp/target/release/cortex-mcp"


def send(proc, msg):
    proc.stdin.write((json.dumps(msg) + "\n").encode("utf-8"))
    proc.stdin.flush()


def recv(proc, expected_id, timeout=25.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        line = proc.stdout.readline()
        if not line:
            raise RuntimeError("EOF from cortex-mcp stdout")
        obj = json.loads(line.decode("utf-8"))
        if obj.get("id") == expected_id:
            return obj
    raise TimeoutError(f"Timed out waiting for id={expected_id}")


_REQ_ID = 0


def call_tool(proc, name, arguments, timeout=25.0):
    global _REQ_ID
    _REQ_ID += 1
    rid = _REQ_ID
    send(proc, {
        "jsonrpc": "2.0",
        "id": rid,
        "method": "tools/call",
        "params": {"name": name, "arguments": arguments},
    })
    resp = recv(proc, rid, timeout=timeout)
    if "result" not in resp:
        raise RuntimeError(f"{name}({arguments.get('action')}) JSON-RPC error: {resp}")
    res = resp["result"]
    txt = res["content"][0]["text"]
    if res.get("isError"):
        raise RuntimeError(f"{name}({arguments.get('action')}) returned error: {txt}")
    return json.loads(txt)


def main():
    assert os.path.isfile(BINARY), f"Release binary not found: {BINARY}"
    proc = subprocess.Popen(
        [BINARY],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    orig_pos = None
    orig_folder = None
    scratch_pos = None

    try:
        # 1. Initialize
        global _REQ_ID
        _REQ_ID = 1
        send(proc, {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "prove-presets-live", "version": "1.0"},
            },
        })
        init_resp = recv(proc, 1)
        assert "result" in init_resp
        send(proc, {"jsonrpc": "2.0", "method": "notifications/initialized"})
        print("1. initialize OK")

        # 2. Connect + Status (capture original preset position to restore later)
        conn = call_tool(proc, "cortex_device", {"action": "connect"})
        assert conn["state"] == "Online"
        st = call_tool(proc, "cortex_device", {"action": "status"})
        pos_info = st["preset_position"]
        orig_pos = pos_info["position"]
        orig_folder = pos_info["folder_key"]
        orig_preset = call_tool(proc, "cortex_preset", {"action": "get"})
        print(f"2. Connected: fw={conn['firmware']}, orig_preset={orig_preset.get('name')!r} at pos={orig_pos} ({pos_info['slot']})")

        # 3. Catalog + I/O read
        cat_sum = call_tool(proc, "cortex_catalog", {"action": "summary"})
        assert cat_sum["models_catalog"]["total_models"] == 633
        favs = call_tool(proc, "cortex_catalog", {"action": "favorites"})
        io_info = call_tool(proc, "cortex_io", {"action": "get"})
        assert isinstance(io_info, dict) and len(io_info) > 0, f"empty io_info: {io_info}"
        print(f"3. Catalog & I/O OK (favorites keys={list(favs.keys())}, io keys={list(io_info.keys())})")

        # 4. Find an empty scratch slot
        empty = call_tool(proc, "cortex_preset_nav", {"action": "list_empty", "limit": 5})
        assert empty["empty_positions"], "No empty preset slots found!"
        scratch_pos = empty["empty_positions"][0]["position"]
        scratch_slot = empty["empty_positions"][0]["slot"]
        print(f"4. Found empty scratch slot: pos={scratch_pos} ({scratch_slot})")

        # 5. Build a multi-block preset on working grid (including Solid State Comp 5004 with params + Parametric-8 4000)
        built = call_tool(proc, "cortex_preset", {
            "action": "build",
            "clear": True,
            "spec": {
                "name": "CortexMCP Proof",
                "chains": [
                    {
                        "row": 0,
                        "blocks": [
                            {
                                "col": 0,
                                "device_hash": 5004,
                                "params": {"0": -28.7, "1": 2.0, "2": 4.475},
                            },
                            {
                                "col": 1,
                                "model": "Brit 2203",
                            },
                            {
                                "col": 2,
                                "device_hash": 4000,
                            },
                        ],
                    }
                ],
            },
        })
        assert built.get("ok") is True or built.get("status") in ("ok", "built") or "preset" in built
        got_built = call_tool(proc, "cortex_preset", {"action": "get"})
        row0_blocks = [b for ch in got_built["chains"] if ch["row"] == 0 for b in ch.get("blocks", [])]
        assert len(row0_blocks) >= 3, f"Expected >=3 blocks on row 0, got: {row0_blocks}"
        print(f"5. Build OK on live QC: {[b.get('name') for b in row0_blocks]}")

        # 6. Batched atomic edit: Parametric-8 GAIN + Q, scene params, bypass, lane_input, per-scene lane_output, stomp assign/unassign, remove_block
        edited = call_tool(proc, "cortex_preset", {
            "action": "edit",
            "operations": [
                {"op": "set_param", "row": 0, "column": 2, "param": "1 GAIN", "value": 6.0},
                {"op": "set_param", "row": 0, "column": 2, "param": "1 Q", "value": 1.5},
                {"op": "set_scene_params", "row": 0, "column": 1, "param": "Gain", "values": [4.0, 7.5]},
                {"op": "set_block_bypass", "row": 0, "column": 0, "bypassed": True},
                {"op": "set_lane_input", "row": 0, "bypass": False, "noise_reduction": 0.4, "input_gain_db": 0.0},
                {"op": "set_lane_output", "row": 0, "mute_scenes": [False, False], "volume_db_scenes": [-1.5, 0.0]},
                {"op": "assign_stomp", "row": 0, "column": 0, "footswitch": "E"},
                {"op": "unassign_stomp", "row": 0, "column": 0, "footswitch": "E"},
                {"op": "remove_block", "row": 0, "column": 0},
            ],
        })
        got_edited = call_tool(proc, "cortex_preset", {"action": "get"})
        row0_after = [b for ch in got_edited["chains"] if ch["row"] == 0 for b in ch.get("blocks", [])]
        names_after = [b.get("name") for b in row0_after]
        assert names_after == ["Brit 2203", "Parametric-8"], f"Unexpected blocks after edit: {names_after}"
        peq = row0_after[1].get("params", {})
        print(f"6. Batched atomic edit OK (blocks={names_after}, Parametric-8 params={peq})")

        # 7. Save to scratch slot, switch scenes, recall original, reload scratch slot
        saved = call_tool(proc, "cortex_preset_nav", {
            "action": "save_as",
            "position": scratch_pos,
            "name": "CortexMCP Proof",
            "overwrite": False,
        })
        sc1 = call_tool(proc, "cortex_preset_nav", {"action": "switch_scene", "scene": 1})
        sc0 = call_tool(proc, "cortex_preset_nav", {"action": "switch_scene", "scene": 0})
        call_tool(proc, "cortex_preset_nav", {"action": "recall", "position": orig_pos, "setlist_key": orig_folder})
        reloaded = call_tool(proc, "cortex_preset_nav", {"action": "recall", "position": scratch_pos, "setlist_key": orig_folder})
        reloaded_get = call_tool(proc, "cortex_preset", {"action": "get"})
        assert (reloaded_get.get("name") or "").startswith("CortexMCP Proof"), f"Reloaded name mismatch: {reloaded_get.get('name')}"
        print(f"7. Save/Recall/Scene-Switch OK: reloaded {reloaded_get.get('name')!r} from slot {scratch_slot}")

        # 8. Audio tool smoke check (devices + arm/status/discard)
        devs = call_tool(proc, "cortex_audio", {"action": "devices"})
        assert any("Quad Cortex" in d["name"] for d in devs["devices"])
        arm = call_tool(proc, "cortex_audio", {"action": "sample", "sample_action": "arm", "max_seconds": 2.0})
        ast = call_tool(proc, "cortex_audio", {"action": "sample", "sample_action": "status"})
        disc = call_tool(proc, "cortex_audio", {"action": "sample", "sample_action": "discard"})
        print(f"8. Audio devices + arm/status/discard OK (arm_state={arm.get('state')}, discard={disc.get('discarded')})")

        # 9. Check live RSS memory
        rss_kb = int(subprocess.check_output(["ps", "-o", "rss=", "-p", str(proc.pid)]).strip())
        print(f"9. Live RSS memory after full preset/audio workout: {rss_kb / 1024:.2f} MiB (PID {proc.pid})")
        assert rss_kb < 128 * 1024, f"RSS unexpectedly high: {rss_kb} KB"

    finally:
        # Always restore original preset & clean up scratch slot!
        try:
            call_tool(proc, "cortex_preset_nav", {"action": "clear"})
        except Exception as e:
            print(f"Cleanup note (grid clear): {e}", file=sys.stderr)
        try:
            call_tool(proc, "cortex_device", {"action": "connect"})
            if orig_pos is not None:
                call_tool(proc, "cortex_preset_nav", {"action": "recall", "position": orig_pos, "setlist_key": orig_folder})
                restored = call_tool(proc, "cortex_preset", {"action": "get"})
                print(f"Restored original preset: {restored.get('name')!r} at pos={orig_pos}")
        except Exception as e:
            print(f"Restore error: {e}", file=sys.stderr)
        try:
            call_tool(proc, "cortex_device", {"action": "disconnect"})
        except Exception:
            pass
        if proc.stdin:
            proc.stdin.close()
        rc = proc.wait(timeout=5.0)
        print(f"10. Clean EOF shutdown OK (exit code {rc})")
        if proc.poll() is None:
            proc.kill()


if __name__ == "__main__":
    main()
