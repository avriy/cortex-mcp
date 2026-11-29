# cortex-mcp

A resilient, low-memory Rust MCP (Model Context Protocol) server for controlling and metering the Neural DSP Quad Cortex over USB-HID, with formal TLA+ verification.

## Features

- **6 Consolidated Tools:**
  - `cortex_device`: `connect` (with liveness probe), `disconnect`, `status` (device info, CPU load, output meter, tempo, mode, preset position), `set_mode`, `set_volume`
  - `cortex_preset_nav`: `load`, `recall`, `save`, `save_as`, `switch_scene`, `list_empty`, `clear`
  - `cortex_preset`: `get`, `build`, `edit` (batched/atomic preset edits with snapshot rollback and per-scene lane input/output support)
  - `cortex_catalog`: `search`, `summary`, `favorites`, `device_presets`, `load_device_preset`, `save_device_preset`, `delete_device_preset`, `settings_presets`, `load_settings_preset`
  - `cortex_io`: `get`, `set_port`, `set_global_eq`
  - `cortex_audio`: `devices`, `sample`, `measure`, `compare`, `level` (CoreAudio via `cpal` + ITU-R BS.1770 LUFS via `ebur128`)
- **Bounded Memory & Self-Healing Transport:**
  - Fixed-capacity HID RX ring buffer (`RX_CAP = 512`) and bounded frame reassembler (`4 MiB` cap)
  - Supervised Tokio connection state machine (`Disconnected -> Connecting -> Online -> Reconnecting`) with automatic wedged-handle reset on timeout
- **Formal TLA+ Verification (`tla/`):**
  - `HidSession.tla` & `PresetEdit.tla` model-checked with TLC

## Build & Test

```bash
cargo test --workspace
cargo build --release -p cortex-mcp
```

The release binary is built at `target/release/cortex-mcp`.
