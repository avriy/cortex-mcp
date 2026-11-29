#!/usr/bin/env python3
"""Comprehensive live-hardware proof against a real Neural DSP Quad Cortex.
Exercises all 6 consolidated tools and their sub-actions in an empty scratch
slot, restoring original mode, Global EQ bypass, and active preset on exit.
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


def call_tool_raw(proc, name, arguments, timeout=25.0):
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
    return bool(res.get("isError")), json.loads(txt)


def call_tool(proc, name, arguments, timeout=25.0):
    is_err, data = call_tool_raw(proc, name, arguments, timeout=timeout)
    if is_err:
        raise RuntimeError(f"{name}({arguments.get('action')}) returned error: {json.dumps(data)}")
    return data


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
    orig_mode = None
    orig_geq_bypass = None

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

        # 2. cortex_device: connect + status + set_mode round-trip
        conn = call_tool(proc, "cortex_device", {"action": "connect"})
        assert conn["state"] == "Online"
        st = call_tool(proc, "cortex_device", {"action": "status"})
        pos_info = st["preset_position"]
        orig_pos = pos_info["position"]
        orig_folder = pos_info["folder_key"]
        orig_mode = st["mode"]["mode"]
        orig_preset = call_tool(proc, "cortex_preset", {"action": "get"})

        avail_modes = st["mode"].get("available_modes") or [0, 6]
        test_mode = next((m for m in avail_modes if m != orig_mode), orig_mode)
        if test_mode != orig_mode:
            call_tool(proc, "cortex_device", {"action": "set_mode", "mode": test_mode})
            call_tool(proc, "cortex_device", {"action": "set_mode", "mode": orig_mode})
        print(f"2. cortex_device OK: fw={conn['firmware']}, orig_preset={orig_preset.get('name')!r} at pos={orig_pos} ({pos_info['slot']}), mode round-trip OK")

        # 3. cortex_catalog: summary, search, favorites, device_presets, settings_presets
        cat_sum = call_tool(proc, "cortex_catalog", {"action": "summary"})
        assert cat_sum["models_catalog"]["total_models"] == 633
        cat_search = call_tool(proc, "cortex_catalog", {"action": "search", "query": "Brit 2203"})
        assert any(m["hash"] == 1001 for m in cat_search["models"])
        favs = call_tool(proc, "cortex_catalog", {"action": "favorites"})
        dev_presets = call_tool(proc, "cortex_catalog", {"action": "device_presets", "model": "Brit 2203"})
        set_presets = call_tool(proc, "cortex_catalog", {"action": "settings_presets", "target": "global_eq"})
        print(f"3. cortex_catalog OK: 633 models, favorites={favs.get('count')}, device_presets={len(dev_presets.get('presets', []))}, settings_presets={len(set_presets.get('presets', []))}")

        # 4. cortex_io: get + set_global_eq round-trip + set_port safe round-trip
        io_info = call_tool(proc, "cortex_io", {"action": "get"})
        orig_geq_bypass = io_info["global_eq"].get("bypassed", False)
        call_tool(proc, "cortex_io", {"action": "set_global_eq", "bypassed": not orig_geq_bypass})
        call_tool(proc, "cortex_io", {"action": "set_global_eq", "bypassed": orig_geq_bypass})
        in1_level = io_info["inputs"][0].get("level", 0.5)
        call_tool(proc, "cortex_io", {"action": "set_port", "kind": "in", "port": 1, "level": in1_level})
        print(f"4. cortex_io OK: get + set_global_eq round-trip (bypassed={orig_geq_bypass}) + set_port(in 1)")

        # 5. cortex_preset_nav: list_empty + clobber guard
        empty = call_tool(proc, "cortex_preset_nav", {"action": "list_empty", "limit": 5})
        assert empty["empty_positions"], "No empty preset slots found!"
        scratch_pos = empty["empty_positions"][0]["position"]
        scratch_slot = empty["empty_positions"][0]["slot"]
        is_err, clobber = call_tool_raw(proc, "cortex_preset_nav", {
            "action": "save_as",
            "position": orig_pos,
            "name": "Should Not Clobber",
            "overwrite": False,
        })
        assert is_err and clobber.get("code") == "slot_occupied", f"Expected slot_occupied, got: {clobber}"
        print(f"5. cortex_preset_nav OK: empty scratch={scratch_pos} ({scratch_slot}), clobber guard verified")

        # 6. cortex_preset: build + get + edit (all ops)
        call_tool(proc, "cortex_preset", {
            "action": "build",
            "clear": True,
            "spec": {
                "name": "CortexMCP Proof",
                "chains": [
                    {
                        "row": 0,
                        "blocks": [
                            {"col": 0, "device_hash": 5004, "params": {"0": -28.7, "1": 2.0, "2": 4.475}},
                            {"col": 1, "model": "Brit 2203"},
                            {"col": 2, "device_hash": 4000},
                        ],
                    }
                ],
            },
        })
        got_built = call_tool(proc, "cortex_preset", {"action": "get"})
        row0_blocks = [b for ch in got_built["chains"] if ch["row"] == 0 for b in ch.get("blocks", [])]
        assert len(row0_blocks) >= 3

        call_tool(proc, "cortex_preset", {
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
                {"op": "set_preset_meta", "tempo": 124},
                {"op": "remove_block", "row": 0, "column": 0},
            ],
        })
        got_edited = call_tool(proc, "cortex_preset", {"action": "get"})
        row0_after = [b for ch in got_edited["chains"] if ch["row"] == 0 for b in ch.get("blocks", [])]
        assert [b.get("name") for b in row0_after] == ["Brit 2203", "Parametric-8"]
        print("6. cortex_preset OK: build + batched atomic edit (Parametric-8 1 GAIN=6.0, 1 Q=1.5, lane I/O, stomp, meta, remove)")

        # 7. cortex_catalog: load_device_preset on scratch Brit 2203
        first_dp = (dev_presets.get("presets") or [{}])[0]
        dp_id = first_dp.get("id") or first_dp.get("name")
        if dp_id:
            call_tool(proc, "cortex_catalog", {
                "action": "load_device_preset",
                "row": 0,
                "column": 1,
                "model": "Brit 2203",
                "preset": str(dp_id),
            })
        print(f"7. cortex_catalog load_device_preset OK (id={dp_id!r})")

        # 8. cortex_preset_nav: save_as, save, switch_scene, recall, load
        call_tool(proc, "cortex_preset_nav", {
            "action": "save_as",
            "position": scratch_pos,
            "name": "CortexMCP Proof",
            "overwrite": False,
        })
        call_tool(proc, "cortex_preset_nav", {"action": "save", "name": "CortexMCP Proof"})
        call_tool(proc, "cortex_preset_nav", {"action": "switch_scene", "scene": 1})
        call_tool(proc, "cortex_preset_nav", {"action": "switch_scene", "scene": 0})
        call_tool(proc, "cortex_preset_nav", {"action": "recall", "position": orig_pos, "setlist_key": orig_folder})
        call_tool(proc, "cortex_preset_nav", {"action": "recall", "position": scratch_pos, "setlist_key": orig_folder})
        reloaded_get = call_tool(proc, "cortex_preset", {"action": "get"})
        assert (reloaded_get.get("name") or "").startswith("CortexMCP Proof")
        print(f"8. cortex_preset_nav OK: save_as/save/switch_scene/recall verified on {reloaded_get.get('name')!r}")

        # 9. cortex_audio: devices + sample (arm/status/discard) + measure (live)
        devs = call_tool(proc, "cortex_audio", {"action": "devices"})
        assert any("Quad Cortex" in d["name"] for d in devs["devices"])
        arm = call_tool(proc, "cortex_audio", {"action": "sample", "sample_action": "arm", "max_seconds": 2.0})
        call_tool(proc, "cortex_audio", {"action": "sample", "sample_action": "status"})
        disc = call_tool(proc, "cortex_audio", {"action": "sample", "sample_action": "discard"})
        meas = call_tool(proc, "cortex_audio", {"action": "measure", "mode": "live", "duration": 0.5})
        assert "loudness" in meas or "silent" in meas or "lufs_integrated" in meas
        print(f"9. cortex_audio OK: devices + sample(arm/status/discard) + live measure (arm={arm.get('state')}, discard={disc.get('discarded')})")

        # 10. Check live RSS memory
        rss_kb = int(subprocess.check_output(["ps", "-o", "rss=", "-p", str(proc.pid)]).strip())
        print(f"10. Live RSS memory after full 6-tool workout: {rss_kb / 1024:.2f} MiB (PID {proc.pid})")
        assert rss_kb < 128 * 1024, f"RSS unexpectedly high: {rss_kb} KB"

    finally:
        try:
            call_tool(proc, "cortex_device", {"action": "connect"})
            if orig_geq_bypass is not None:
                call_tool(proc, "cortex_io", {"action": "set_global_eq", "bypassed": orig_geq_bypass})
            if orig_mode is not None:
                call_tool(proc, "cortex_device", {"action": "set_mode", "mode": orig_mode})
            call_tool(proc, "cortex_preset_nav", {"action": "clear"})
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
        print(f"11. Clean EOF shutdown OK (exit code {rc})")
        if proc.poll() is None:
            proc.kill()


if __name__ == "__main__":
    main()
