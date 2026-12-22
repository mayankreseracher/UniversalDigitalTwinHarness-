# Factory Line 7 — Universal Digital Twin Harness

A real-time WebGL + Rapier3D Digital Twin proving ground, **Model Context Protocol (MCP)** server, Symphonic Multi-Agent AI Orchestra, Engineering Bridge, Interactive Terminal, and Verification Test Harness for industrial robotics and autonomous machines.

---

## Key Capabilities

- **MCP Agent Integration Layer (`mcp_server/`)**:
  - Typed, JSON-Schema-validated **MCP Python SDK (`MCPServer`)** exposing `create_twin(spec)`, `get_state(twin_id)`, `run_simulation(twin_id, params, duration)`, `validate(twin_id, criteria)`, `teardown(twin_id)`, `replay_trace(trace)`, `list_backends()`, `orchestrate_twin(...)`, plus trace resource `twin://{twin_id}/trace`.
  - **Eclipse Ditto-style State & Policy Core**: Explicit separation of `reported` vs `desired` states, monotonic revisioning, and `TwinPolicy` (`allow_read` / `allow_write` / `allow_execute`) access control.
  - **Pluggable Simulation Backends (`BackendRegistry` & `SimulationBackend` Protocol)**: Ships with deterministic `analytical` and `kinematic_trajectory` adapters and supports registering external FMI, PySim, MuJoCo, or custom solvers without changing core validators.
  - **LangGraph-style Episode Checkpointing & SimTwin Drift**: Records immutable hashed checkpoints and portable JSON `EpisodeTrace` artifacts for deterministic replay testing.
- **5 Built-in Machine Digital Twins** (`harness/presets.py`):
  - **6-DoF Heavy Palletizer Arm** (`palletizer_6dof`) — conveyor-to-bin pick-and-place cell with gripper actuation
  - **3-Axis Precision CNC Gantry** (`gantry_cnc_3axis`) — Cartesian gantry with prismatic axes and high-speed spindle
  - **12-DoF Quadruped Walker** (`quadruped_walker`) — 4-leg articulated terrain walker
  - **4-DoF High-Speed SCARA Cell** (`scara_cell`) — rapid planar electronics pick-and-place cell
  - **6-Rotor Heavy-Lift Hexacopter** (`hexacopter_drone`) — autonomous industrial aerial inspection platform
- **AI Multi-Agent Orchestra (`harness/orchestra.py` + Orchestra View)**:
  - Coordinated 5-chair engineering ensemble (**Maestro Conductor**, **Genius Kitty CRI**, **Gazebo / Fury Core**, **Wazuh Guardian**, **ArtistKitty Toolchain**) with inter-agent cue bus and **`Auto-Heal`** repair mode.
- **Interactive Engineering & Harness Terminal (`harness/shell.py` + IDE Terminal Tab)**:
  - Safe whitelisted shell connecting every engineering tool with the Verification Harness — available both inside the **IDE & Terminal** dashboard tab (`POST /api/terminal/exec`) and CLI REPL (`python -m harness.shell`).
- **3D WebGL Cockpit & Engineering Bridge (`harness/engineering.py`, `app.js`, `index.html`, `ui_server.py`)**:
  - Live **ROS 2 Micro-DDS Topic Monitor**, **Rapier3D Kinematic Collider Sync**, workpiece pick-and-place physics, red emissive collision highlighting, **3D Corrugated Cable Harness Dress-Pack**, **SDG CSV Importer**, CAD Studio (`.glb`/`.gltf`/`.obj`/`.stl`), and URDF / SDFormat exporters.

---

## Architecture

See [PROPOSAL.md](PROPOSAL.md) for the complete architecture audit, coupling analysis, and reference comparison (Eclipse Ditto, OpenTwins, SimTwin, LangGraph, MCP).

```mermaid
flowchart TB
    HOST["AI Agent Hosts (Claude / Cursor / LangGraph)"] <-->|MCP stdio / HTTP| MCP["mcp_server/ (MCPServer + Pydantic JSON Schemas)"]
    MCP --> STORE["TwinStore (Ditto Reported/Desired + Policy + Checkpoints + Drift)"]
    STORE <--> BACKENDS["BackendRegistry (Analytical | Kinematic | FMI / MuJoCo / Custom)"]
    UI["3D WebGL Cockpit + Orchestra Stage + IDE Terminal"] -->|REST JSON| API["ui_server.py"]
    TERM["Interactive Shell (harness/shell.py)"] --> ORCH["harness/orchestra.py"]
    API --> ORCH
    API --> ENG["harness/engineering.py (ROS 2, URDF/SDF, Inertia)"]
    BACKENDS & ORCH & ENG --> VAL["harness/validators.py & harness/presets.py"]
```

---

## Quick Start

### 1. Install Dependencies

```bash
pip install -r requirements.txt
pip install -r requirements-dev.txt  # optional: pytest, hypothesis, mypy
```

### 2. Run the MCP Server

```bash
python -m mcp_server --transport stdio
# Or Streamable HTTP transport:
python -m mcp_server --transport streamable-http
```

### 3. Run Static Typing & Regression Test Suite

```bash
mypy --strict mcp_server harness
pytest -v
```

### 4. Run the Interactive Engineering CLI or Web Dashboard

```bash
# Interactive Engineering & Harness Terminal REPL
python -m harness.shell

# Batch verification across all 5 machine presets
python -m harness.runner --all --format markdown

# Full 3D WebGL Cockpit, Orchestra & Terminal UI
python ui_server.py
```

Open **`http://127.0.0.1:8088`** in your browser.

---

## Project Layout

```text
UniversalDigitalTwinHarness/
├── .github/workflows/ci.yml           # Automated CI: mypy --strict, pytest, CLI & Orchestra
├── mcp_server/                        # Typed MCP Agent Integration Layer
│   ├── __init__.py
│   ├── __main__.py                    # CLI launcher (`python -m mcp_server`)
│   ├── backends.py                    # Pluggable SimulationBackend protocol & registry
│   ├── models.py                      # Pydantic schemas (Ditto state, policy, traces, drift)
│   ├── server.py                      # MCPServer tools & twin://{id}/trace resource
│   └── store.py                       # Twin lifecycle, checkpoints & deterministic replay
├── harness/                           # Core Verification, Orchestra, Bridge & Shell
│   ├── engineering.py
│   ├── importers.py
│   ├── orchestra.py
│   ├── presets.py
│   ├── runner.py
│   ├── shell.py
│   └── validators.py
├── tests/
│   ├── test_harness.py                # Validator & SDG CSV unit tests
│   ├── test_mcp_regression.py         # pytest + hypothesis MCP determinism & trace replay
│   ├── test_orchestra_and_terminal.py # Engineering bridge, Orchestra & shell tests
│   └── test_server.py                 # HTTP API, AST sandbox, SSRF, upload & DOM checks
├── PROPOSAL.md                        # Systems Architecture Audit & Target Design Spec
├── app.js / index.html / styles.css   # Three.js cockpit, Orchestra view & Web Terminal
├── ui_server.py                       # Threaded Python HTTP server & security controls
├── requirements.txt
└── requirements-dev.txt
```

---

## License

Licensed under the [Apache License 2.0](LICENSE).
