# Factory Line 7 — Universal Digital Twin Harness

A real-time WebGL + Rapier3D Digital Twin proving ground, Symphonic Multi-Agent AI Orchestra, Engineering Bridge, Interactive Terminal, and Verification Test Harness for industrial robotics and autonomous machines.

---

## Key Capabilities

- **5 Built-in Machine Digital Twins** (`harness/presets.py`):
  - **6-DoF Heavy Palletizer Arm** (`palletizer_6dof`) — conveyor-to-bin pick-and-place cell with gripper actuation
  - **3-Axis Precision CNC Gantry** (`gantry_cnc_3axis`) — Cartesian gantry with prismatic axes and high-speed spindle
  - **12-DoF Quadruped Walker** (`quadruped_walker`) — 4-leg articulated terrain walker
  - **4-DoF High-Speed SCARA Cell** (`scara_cell`) — rapid planar electronics pick-and-place cell
  - **6-Rotor Heavy-Lift Hexacopter** (`hexacopter_drone`) — autonomous industrial aerial inspection platform
- **AI Multi-Agent Orchestra (`harness/orchestra.py` + Orchestra View)**:
  - Coordinated 5-chair engineering ensemble executing in sequenced movements with an inter-agent cue bus:
    1. **Maestro Conductor** — mission planning, movement gating & final harmony verdict (with optional Gemini Robotics ER 2 advisor hook)
    2. **Genius Kitty CRI** — kinematic DAG topology, Jacobian manipulability & 50 Hz C1/C2 trajectory path auditing
    3. **Gazebo / Fury Core** — rigid-body payload dynamics, damping & FEA torque saturation
    4. **Wazuh Guardian** — adversarial fault probes (2x overload, +15° travel breach, E-Stop 1-tick drop, sensor dropout)
    5. **ArtistKitty Toolchain** — inertia tensor calibration, URDF/SDF export verification & ROS 2 Micro-DDS topic sync
  - **Auto-Heal Mode (`orchestra heal`)**: Automatically clamps out-of-range joint targets within safe 14% margins, normalizes non-monotonic timestamps, derates overloaded payloads, recalculates inertia diagonals, and re-verifies `PASS (4/4)`.
- **Interactive Engineering & Harness Terminal (`harness/shell.py` + IDE Terminal Tab)**:
  - Safe whitelisted shell connecting every engineering tool with the Verification Harness — available both inside the **IDE & Terminal** dashboard tab (`POST /api/terminal/exec`) and natively in your OS shell (`python -m harness.shell`).
  - Supports command history (`ArrowUp`/`ArrowDown`), `Tab` autocomplete, quick-command chips, live 3D scene synchronization, physics overrides (`physics set`), joint commands (`joint set`), fault injection (`inject-fault`), harness-gated exports (`export urdf|sdf|json`), ROS 2 inspection (`ros topics`), and `orchestra run` / `orchestra heal`.
- **Engineering Bridge & 3D WebGL Cockpit (`harness/engineering.py`, `app.js`, `index.html`, `styles.css`)**:
  - Live **ROS 2 Micro-DDS Topic Monitor** (`GET /api/ros/topics`) publishing `/joint_states`, `/robot_description`, `/harness/verification_report`, `/orchestra/conductor_cue`, `/camera/depth/image_raw`, and `/wazuh/safety_interlock`.
  - **Rapier3D Kinematic Collider Sync**, workpiece pick-and-place physics (`IDLE_ON_CONVEYOR -> GRASPED -> FREE_FALL -> PLACED_IN_BIN`), red emissive collision highlighting, and dynamic **3D Corrugated Cable Harness Dress-Pack**.
  - **SDG CSV Trajectory Importer**, **CAD Studio** (`.glb`, `.gltf`, `.obj`, `.stl` hot-swapping), and **URDF / SDFormat / JSON / GLB / OBJ** exporters.
- **Security Hardening** (`ui_server.py`):
  - Localhost-first CORS policy (`CORS_ALLOW_ORIGINS` env configurable), RFC1918/link-local SSRF blocking, regex-validated `uploads/` confinement (25 MB limit), AST sandbox on Python IDE scripts (`audit_ide_script`), HTTP 403 block on `.factory_config.json`/`.env*`/`.git`, whitelisted non-shell terminal command parser, and DOM XSS escaping.

---

## Architecture

```mermaid
flowchart LR
    TERM["Interactive Terminal (Web UI / CLI Shell)"] --> API["ui_server.py + harness/shell.py"]
    ORCH["AI Agent Orchestra (5 Coordinated Agents)"] --> ENG["harness/engineering.py (ROS 2, URDF/SDF, Inertia, Health)"]
    ORCH --> VAL["harness/validators.py (DAG, 50Hz C1/C2, FEA, Fault Probes)"]
    API --> ORCH
    API --> VAL
    UI["3D Cockpit + Orchestra Stage + IDE Terminal"] -->|POST /api/terminal/exec & /api/orchestra/run| API
```

---

## Quick Start

### 1. Run the Interactive CLI Terminal Shell

Requires Python 3.10+ (standard library only — zero mandatory external packages):

```bash
# Start interactive engineering & harness REPL
python -m harness.shell

# Or run a single command directly
python -m harness.shell -c "orchestra run"
python -m harness.shell -c "orchestra heal"
```

### 2. Run the Batch Verification CLI

```bash
python -m harness.runner --all --format markdown
python -m harness.runner --preset palletizer_6dof --payload 12.0
```

### 3. Launch the Interactive 3D Web Dashboard & Orchestra UI

```bash
python ui_server.py
```

Open **`http://127.0.0.1:8088`** in your browser.
- Use the **Orchestra** sidebar tab to conduct multi-agent rehearsals, inject faults, and run **Conduct & Auto-Heal**.
- Use the **IDE** sidebar tab for the live interactive engineering command terminal (`twin@harness:~$`) alongside the Monaco Python editor.

Optional environment variables:
- `PORT` (default `8088`)
- `BIND_HOST` (default `127.0.0.1`)
- `CORS_ALLOW_ORIGINS` (comma-separated allowlist for cross-origin dashboards)

### 4. Run the Automated Test Suite

```bash
python -m unittest discover -s tests -v
```

---

## Project Layout

```text
UniversalDigitalTwinHarness/
├── .github/workflows/ci.yml           # Automated CI verification workflow
├── harness/
│   ├── __init__.py
│   ├── engineering.py                 # ROS 2 topics, kinematic health, inertia & URDF/SDF bridge
│   ├── importers.py                   # SDG CSV trajectory parser & JSON schema validator
│   ├── orchestra.py                   # 5-agent Orchestra Conductor & Auto-Heal engine
│   ├── presets.py                     # Canonical catalog of 5 digital twin machines
│   ├── runner.py                      # Batch CLI verification runner
│   ├── shell.py                       # Interactive Engineering & Harness Terminal shell
│   └── validators.py                  # Kinematic tree, 50Hz C1/C2, ISO safety & fault probes
├── tests/
│   ├── test_harness.py                # Unit & adversarial fault-injection tests
│   ├── test_orchestra_and_terminal.py # Engineering bridge, Orchestra Auto-Heal & shell tests
│   └── test_server.py                 # HTTP API, AST sandbox, SSRF, upload & DOM checks
├── app.js                             # Three.js scene, Rapier3D physics, Orchestra & Terminal UI
├── index.html                         # SCADA Digital Twin, Orchestra & Terminal cockpit
├── styles.css                         # Dark telemetry, Orchestra & Terminal theme
├── ui_server.py                       # Threaded Python HTTP server & security controls
├── requirements.txt                   # Zero-dependency runtime specification
├── LICENSE                            # Apache License 2.0
└── .gitignore                         # Excludes secrets (.factory_config.json, .env*) & artifacts
```

---

## License

Licensed under the [Apache License 2.0](LICENSE).
