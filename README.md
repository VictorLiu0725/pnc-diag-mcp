# pnc-diag-mcp — Offline ROS 2 / Nav2 / Autoware Bag Inspector & MCP Server

[![PyPI version](https://img.shields.io/pypi/v/pnc-diag-mcp)](https://pypi.org/project/pnc-diag-mcp/)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![pnc-diag-mcp MCP server](https://glama.ai/mcp/servers/VictorLiu0725/pnc-diag-mcp/badges/score.svg)](https://glama.ai/mcp/servers/VictorLiu0725/pnc-diag-mcp)
[![Listed on mcpservers.org](https://mcpservers.org/badge.svg)](https://mcpservers.org/servers/victorliu0725/pnc-diag-mcp)

**Fast offline pre-triage & CI inspection for `.mcap`, `.db3`/`.sqlite3`, and ROS 1 `.bag` recordings — before you open PlotJuggler.**

`pnc-diag-mcp` inspects ROS 2 and ROS 1 bag files **100% locally offline with zero ROS 2 installation**:
- Audits topic rates, P95 period/jitter, gaps, monotonic regressions, and zero timestamps **without deserializing payloads**
- Maps Nav2, Autoware Universe, or custom robot topics into standard signal models via declarative YAML
- Exposes read-only CLI commands (`pnc-diag`) and a stdio MCP server (`pnc-diag-mcp`) for AI coding assistants (Claude Code, Codex, Cursor, etc.)
- Ships with `fault_sim_kit` to generate 10 reproducible synthetic `.mcap` test recordings locally

---

## Try It in 10 Seconds

No ROS 2 install, no Docker, no cloud uploads:

```bash
# Run the read-only stdio MCP server directly from PyPI
env -u PYTHONPATH uvx pnc-diag-mcp

# Or install the CLI + synthetic bag generator and run an offline scan
env -u PYTHONPATH pip install pnc-diag-mcp
env -u PYTHONPATH python -m fault_sim_kit.generator
env -u PYTHONPATH pnc-diag inspect data/golden/case_01_tf_jump
```

Example output (12,120 messages scanned without payload deserialization):

```text
Bag=data/golden/case_01_tf_jump format=mcap files=1 duration=59.98s messages=12120
Available roles: ['control_cmd', 'diagnostics', 'imu', 'laser_scan', 'local_plan', 'localization_pose', 'odom_pose', 'tf']
Missing roles: ['solver_status']
Clock comparability: unverified (open-source thin edition does not assume cross-topic sync)
  - /amcl_pose (role=localization_pose): count=600, rate=10.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=0.0ms
  - /cmd_vel (role=control_cmd): count=1500, rate=25.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=Nonems
  - /diagnostics (role=diagnostics): count=120, rate=2.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=0.0ms
  - /imu/data (role=imu): count=3000, rate=50.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=0.0ms
  - /odom (role=odom_pose): count=3000, rate=50.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=0.0ms
  - /plan (role=local_plan): count=300, rate=5.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=0.0ms
  - /scan (role=laser_scan): count=600, rate=10.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=0.0ms
  - /tf (role=tf): count=3000, rate=50.0Hz, p95_jitter=0.0ms, obs_hdr_minus_log=Nonems
```

> **Note for ROS 2 shells:** Prefix commands with `env -u PYTHONPATH` if `/opt/ros/<distro>/setup.bash` is sourced, so system ROS Python paths do not leak into your virtual environment.

---

## Why This Exists

When a robot misbehaves in the field and dumps a multi-GB `.mcap` or `.db3` recording, the first 10 minutes are usually repetitive boilerplate before you even know which 5-second window to plot in PlotJuggler:
- Which topics actually exist, and did any required sensor drop out or stall?
- Are timestamps monotonic, zeroed, or drifting relative to log time?
- How do you let a terminal workflow or coding agent inspect bounded slices of `/amcl_pose`, `/odom`, or `/cmd_vel` without installing ROS 2 on a laptop or blowing up context windows?

`pnc-diag-mcp` handles that fast, read-only offline pre-triage layer so you know exactly where to zoom in with PlotJuggler or Foxglove.

---

## What's Included (Apache-2.0 Open-Source Scope)

1. **Offline multi-format discovery and zero-deserialization timing scans** (`src/pnc_diag/readers/`, `src/pnc_diag/inspector.py`)
   - Detects `.mcap`, `.db3` / `.sqlite3`, ROS 1 `.bag`, and ROS 2 bag directories; validates relative paths in `metadata.yaml`.
   - Audits each topic in its original storage order: message count, duration, mean rate, median and P95 period, P95 jitter, gaps (`heuristic_large_gap`), timestamp regressions (`monotonic_violations`), and zero timestamps (`zero_timestamps`).
   - Uses bounded early-message sampling to check for `header.stamp`, count zero header stamps, and report the neutral `observed_header_minus_log_ms` observation without assuming cross-topic clock synchronization.
2. **Standard signal models and declarative YAML mapping** (`src/pnc_diag/models/`, `configs/`)
   - Bundled presets for Nav2 ([configs/topic_map.nav2.yaml](configs/topic_map.nav2.yaml)) and Autoware Universe ([configs/topic_map.autoware.yaml](configs/topic_map.autoware.yaml)), plus custom YAML support.
   - Extracts dot paths and array elements (for example, `pose.covariance[0]`), converts `FLU` / `FRD` frames and `rad` / `deg` units, and returns `PoseSample`, `TwistSample`, `ImuSample`, `PathSample`, `ControlCmdSample`, `LaserScanSample`, and `DiagnosticEvent` values.
3. **CLI and read-only stdio MCP server** (`src/pnc_diag/cli.py`, `src/pnc_diag/mcp_server.py`)
   - CLI commands: `pnc-diag inspect` and `pnc-diag preview` (with `--json` support for scripts and CI).
   - MCP stdio server exposing three bounded, read-only tools: `ping`, `inspect_bag_summary`, and `sample_mapped_signals`.
   - Includes the orchestration [SKILL.md](.agents/skills/pnc-slam-diag/SKILL.md) and [fault pattern reference](.agents/skills/pnc-slam-diag/references/fault_patterns.md).
4. **Reproducible synthetic examples** (`fault_sim_kit/`)
   - Generates one baseline recording and nine synthetic fault, missing-data, or zero-timestamp `.mcap` recordings under `data/golden/` for integration and regression exercises.

---

## Requirements and Installation

- **Python:** `>=3.10,<3.15` (verified on Python `3.10`, `3.11`, `3.12`, and `3.13`)
- **Package manager:** [`uv`](https://docs.astral.sh/uv/) is recommended; `uv.lock` is included.
- **ROS 2 runtime:** Not required.

> **Notes**
> 1. The default Nav2 and Autoware topic maps are bundled in the wheel under `pnc_diag._configs`. The default Nav2 map loads without `--map-config` whether you use `uv sync`, `pip install -e .`, or install the wheel from another directory. Use `--map-config autoware` for the bundled Autoware map, or pass a path to a custom YAML map.
> 2. In a source checkout, `python -m fault_sim_kit.generator` writes to `<repo>/data/golden/` by default. After a non-editable install, it writes to `./data/golden/` in the current working directory. Use `--out <directory>` to choose another location.

```bash
# Option 1: Install from PyPI
env -u PYTHONPATH pip install pnc-diag-mcp
pnc-diag --version

# Or run the stdio MCP server directly with uvx (no repo clone required)
env -u PYTHONPATH uvx pnc-diag-mcp

# Option 2: Run from a local source checkout
env -u PYTHONPATH uv sync
env -u PYTHONPATH uv run pnc-diag --version
```

---

## CLI Usage

```bash
# Inspect timing, topic-role coverage, and neutral header-time observations
env -u PYTHONPATH uv run pnc-diag inspect data/golden/case_01_tf_jump

# Inspect missing-sensor and zero-timestamp counterexamples
env -u PYTHONPATH uv run pnc-diag inspect data/golden/case_08_missing_imu_and_scan
env -u PYTHONPATH uv run pnc-diag inspect data/golden/case_09_invalid_zero_stamps --json

# Preview bounded samples of mapped standard signals
env -u PYTHONPATH uv run pnc-diag preview data/golden/nav_baseline --role odom_pose --limit 3
env -u PYTHONPATH uv run pnc-diag preview data/golden/case_01_tf_jump --topic /amcl_pose --t-start 44.5 --t-end 46.0 --json

# Inspect a recording with the bundled Autoware preset or a custom mapping file
env -u PYTHONPATH uv run pnc-diag inspect /path/to/autoware_bag --map-config autoware
env -u PYTHONPATH uv run pnc-diag inspect /path/to/autoware_bag --map-config configs/topic_map.autoware.yaml
```

---

## Synthetic Examples and Tests

The repository does not commit the ~47 MB of generated `.mcap` files. Run the tests or generate the examples locally:

```bash
# Lint and run all unit tests; pre-existing data/golden/ files are not required
env -u PYTHONPATH uv run ruff check .
env -u PYTHONPATH uv run pytest

# Generate all 10 synthetic MCAP examples under data/golden/
env -u PYTHONPATH uv run python -m fault_sim_kit.generator
```

---

## MCP Server and Agent Skill

### `pnc-diag-mcp` stdio tools

| Tool | Arguments | Returns |
|---|---|---|
| `ping` | None | Service status, `version`, and `edition` (`open-source-thin`) |
| `inspect_bag_summary` | `bag_path`, `map_config` | Storage format, duration, available and missing roles, `clock_comparability`, warnings, and per-topic timing statistics |
| `sample_mapped_signals` | `bag_path`, `topic`, `role`, `map_config`, `limit`, `t_start_s`, `t_end_s` | Bounded standardized signal samples (`limit`: `1..50`) |

### Example MCP Client Configuration

Using `uvx` (from PyPI):

```json
{
  "mcpServers": {
    "pnc-diag": {
      "command": "env",
      "args": [
        "-u",
        "PYTHONPATH",
        "uvx",
        "pnc-diag-mcp"
      ]
    }
  }
}
```

Or from a local source checkout:

```json
{
  "mcpServers": {
    "pnc-diag": {
      "command": "env",
      "args": [
        "-u",
        "PYTHONPATH",
        "uv",
        "--directory",
        "<PATH_TO_REPO>",
        "run",
        "pnc-diag-mcp"
      ]
    }
  }
}
```

The Agent Skill is in [.agents/skills/pnc-slam-diag/SKILL.md](.agents/skills/pnc-slam-diag/SKILL.md), with a [fault pattern reference](.agents/skills/pnc-slam-diag/references/fault_patterns.md).

---

## Data and Diagnostic Limitations

1. **Inspection foundation only:** This open-source edition provides timing inspection and bounded signal sampling — it does not compute quantitative localization/planning/control anomaly metrics or make a definitive multi-sensor root-cause determination.
2. **No clock synchronization inference:** `observed_header_minus_log_ms` records the difference between a message header timestamp and its recorded log timestamp. By itself, it cannot distinguish sensor clock drift from queueing or transport delay. This edition reports `clock_comparability="unverified"` by default.
3. **Synthetic examples are exercises, not a blind benchmark:** `fault_sim_kit` produces simplified closed-loop kinematic data, not representative sensor noise, vehicle dynamics, or real-vehicle acceptance data. The repository does not commit `golden_truth.json` or generated bag files, but it does publish the definitions of all 10 scenarios and the code that generates their ground truth. Use a separate, unpublished dataset for blind tests or benchmark evaluations.
4. **Read-only offline operation:** The tools do not send vehicle commands, change parameters, or operate ROS nodes.

---

## Feedback and Bug Reports

Start with the generated synthetic examples, then try `pnc-diag inspect <bag_path>` or `pnc-diag preview <bag_path>` on a recording you are authorized to analyze.

- **Reproducible bugs:** Open a [Bug report](https://github.com/VictorLiu0725/pnc-diag-mcp/issues/new?template=bug_report.md) with your Python version, OS, install method, bag format, command, and sanitized output.
- **Workflow feedback & feature ideas:** Start a [Discussion](https://github.com/VictorLiu0725/pnc-diag-mcp/discussions).

Do not upload raw customer recordings, proprietary bags, credentials, or identifying logs to public Issues or Discussions. Share a synthetic or anonymized minimal reproduction when possible.

---

## Optional Commercial Extension: PNC-Diag MCP Pro

Everything above is standalone and Apache-2.0.

If you also want automated cross-module root-cause adjudication (e.g., separating IMU-backed wheel slip vs. TF jumps, actuation lag via cross-correlation, FFT control oscillation, aligned 5-panel PNG evidence plots, and CI KPI gates), I maintain an optional compiled extension — **[PNC-Diag MCP Pro](https://gumroadalbert.gumroad.com/l/pnc-diag-pro)** (Linux `x86_64` wheels for Python 3.10–3.13, Launch Price: `$39` one-time). `pnc-diag-mcp` auto-discovers it when installed in the same environment with no MCP reconfiguration.

<details>
<summary>View Open-Source vs. Pro capability table & demo preview</summary>

<p align="center">
  <img src="https://raw.githubusercontent.com/VictorLiu0725/pnc-diag-mcp/main/docs/media/pnc_diag_pro_demo_preview.gif" alt="PNC-Diag Pro Live MCAP Bag Playback and 5-Panel Root-Cause Diagnosis Demo" width="820" />
</p>

| Capability | Open-Source (Apache-2.0, Free) | [PNC-Diag MCP Pro (`$39`)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
|---|---|---|
| Multi-format offline reader (`.mcap`, `.db3`/`.sqlite3`, `.bag`) | ✅ | ✅ (+ schema v1–v4+ SQLite3 recovery without `metadata.yaml`) |
| Zero-deserialization timing scan & header-time audit | ✅ (`inspect_bag_summary`) | ✅ (`inspect_bag_schema` + calibrated clock checks) |
| Bounded signal mapping (`nav2` / `autoware` / custom YAML) | ✅ (`sample_mapped_signals`) | ✅ |
| Full-bag Top-K streaming anomaly anchoring | — | ✅ (`detect_anomaly_windows`) |
| Localization jump vs. wheel-odometry slip arbitration (IMU) | — | ✅ (`analyze_localization_health`) |
| Planning trajectory jumps, curvature & LiDAR obstacle clearance | — | ✅ (`analyze_planning_health`) |
| Control CTE/HE, cross-correlation actuation lag & FFT oscillation | — | ✅ (`analyze_control_health`) |
| Cross-module First-Domino causal adjudication + 5-panel PNG plot | — | ✅ (`correlate_root_cause_and_plot`) |
| CI regression KPI gates (`--assert-healthy`, `--assert-kpi`) | — | ✅ (`pnc-diag-pro diagnose`) |
| Offline field operation (no ROS 2 runtime, no cloud upload) | ✅ | ✅ (up to 3 machines + 7-day air-gapped field grace) |

```bash
# Optional Pro wheel installation
env -u PYTHONPATH pip install ./wheels/pnc_diag_pro-0.1.0-cp312-cp312-linux_x86_64.whl
pnc-diag-pro activate "<YOUR-GUMROAD-LICENSE-KEY>"
```

</details>

### Related Autonomous Driving & Robotics Projects

- **[Autonomy Debug Agent Skill (`$0+` PWYW)](https://gumroadalbert.gumroad.com/l/autonomy-debug)** — 73-file evidence-gated ROS 2 / Nav2 / SLAM debugging protocol + 3 Python validators for Claude Code, Codex, and Cursor
- **[3D Spatiotemporal DP + Exact AL-iLQR Benchmarks](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark)** — Zero-solver C++17 + Pure NumPy + 0-Toolbox MATLAB hierarchical trajectory planner (`<= 0.5 mm` stop-line accuracy)
- **[GameCILQR C++17](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving)** — Zero-dependency continuous game-theoretic driving planner across 6 interactive scenes
- **[Autonomous Driving PNC Suite (2-in-1 Bundle, `$49`)](https://gumroadalbert.gumroad.com/l/pnc-suite)** — PNC-Diag MCP Pro + 3D STDP & AL-iLQR (3-Lang) bundled together

---

## License and Third-Party Notices

- **License:** This repository is released under the [Apache License 2.0](LICENSE); see [NOTICE](NOTICE). Subject to the license terms, others may use, modify, and redistribute the published code commercially. The private physical diagnostic core, calibrated rules, and enterprise gates are outside this repository.
- **Dependencies and provenance:** See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for dependency licenses and acknowledgments of upstream code and design references. The documented runtime and development dependencies use permissive MIT, BSD, or Apache-2.0 licenses; no GPL code is included in this repository.

<!-- mcp-name: io.github.VictorLiu0725/pnc-diag-mcp -->

---

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
