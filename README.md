# Factory Line 7 — Universal Digital Twin Harness

A real-time WebGL + Rapier3D Digital Twin proving ground, AI kinematic orchestrator, and verification test harness for industrial robotics and autonomous machines.

---

## Key Capabilities

- **5 Built-in Machine Digital Twins** (`harness/presets.py`):
  - **6-DoF Heavy Palletizer Arm** (`palletizer_6dof`) — conveyor-to-bin pick-and-place cell with gripper actuation
  - **3-Axis Precision CNC Gantry** (`gantry_cnc_3axis`) — Cartesian gantry with prismatic axes and high-speed spindle
  - **12-DoF Quadruped Walker** (`quadruped_walker`) — 4-leg articulated terrain walker
  - **4-DoF High-Speed SCARA Cell** (`scara_cell`) — rapid planar electronics pick-and-place cell
  - **6-Rotor Heavy-Lift Hexacopter** (`hexacopter_drone`) — autonomous industrial aerial inspection platform
- **Kinematic, Dynamics & Fault-Injection Harness** (`harness/`):
  - **DAG Topology Verification**: Checks reachable kinematic trees, missing links, non-positive inertia/mass, cycles, and joint travel definitions.
  - **Trajectory Smoothness & Envelope Audit**: Evaluates monotonicity, hard/soft limits (12% buffer threshold), and 50 Hz interpolated C1 velocity / C2 acceleration spikes.
  - **ISO 10218-1 Dynamics & Torque Utilization**: Estimates gravitational and damping torques relative to rated actuator capacities and payload loads.
  - **Adversarial Fault Probes**: Injects 2x payload overloads, +15° joint travel breaches, Emergency Stop interlock response checks, and sensor dropout fallbacks.
- **3D WebGL Cockpit (`index.html`, `app.js`, `styles.css`)**:
  - **Rapier3D Kinematic Collider Sync** paired with workpiece pick-and-place physics (`IDLE_ON_CONVEYOR -> GRASPED -> FREE_FALL -> PLACED_IN_BIN`) and red emissive collision highlighting.
  - **Dynamic Corrugated Flex Cable Harness Dress-Pack** rendered along active robot links with `THREE.CatmullRomCurve3` and `TubeGeometry`.
  - **SDG CSV Trajectory Importer**: Parse Kimi K3 / telemetry CSV datasets directly into interactive timeline keyframes.
  - **CAD Studio & Exporters**: Hot-swap custom `.glb`, `.gltf`, `.obj`, and `.stl` meshes; export ROS/ROS 2 **URDF**, Gazebo **SDFormat**, JSON schema, GLB/OBJ binaries, and Wazuh-style SIEM CSV/JSON audit logs.
- **Security Hardening** (`ui_server.py`):
  - Localhost-first CORS policy (`CORS_ALLOW_ORIGINS` env configurable), RFC1918/link-local SSRF blocking on outbound probes, regex-validated `uploads/` path confinement (25 MB limit), AST sandbox on Web IDE scripts (`audit_ide_script`), HTTP 403 block on `.factory_config.json`/`.env*`/`.git`, and DOM XSS escaping across dynamic UI feeds.

---

## Architecture

```mermaid
flowchart LR
    UI["WebGL Cockpit (Three.js + Rapier3D)"] -->|POST /api/harness/run| API["ui_server.py (HTTP Orchestrator)"]
    UI -->|POST /api/harness/import-csv| API
    API --> PRESETS["harness/presets.py"]
    API --> VAL["harness/validators.py"]
    API --> IMP["harness/importers.py"]
    CLI["harness/runner.py (CLI)"] --> VAL
    API -->|AST Sandbox| IDE["POST /api/ide/execute"]
```

---

## Quick Start

### 1. Run the Verification Harness CLI

Requires Python 3.10+ (standard library only — zero mandatory external packages):

```bash
# Run verification & fault-injection suite across all 5 built-in presets
python -m harness.runner --all --format markdown

# Evaluate a specific preset with a custom payload (kg)
python -m harness.runner --preset palletizer_6dof --payload 12.0

# Evaluate a custom Digital Twin JSON specification
python -m harness.runner --file path/to/twin.json --format json
```

### 2. Launch the Interactive 3D Digital Twin Dashboard

```bash
python ui_server.py
```

Open **`http://127.0.0.1:8088`** in your browser.

Environment variables (optional):
- `PORT` (default `8088`)
- `BIND_HOST` (default `127.0.0.1`)
- `CORS_ALLOW_ORIGINS` (comma-separated allowlist for cross-origin dashboards)

### 3. Run the Automated Test Suite

```bash
python -m unittest discover -s tests -v
```

---

## Project Layout

```text
UniversalDigitalTwinHarness/
├── .github/workflows/ci.yml   # Automated CI verification workflow
├── harness/
│   ├── __init__.py
│   ├── importers.py           # SDG CSV trajectory parser & JSON schema validator
│   ├── presets.py             # Canonical catalog of 5 digital twin machines
│   ├── runner.py              # CLI verification runner
│   └── validators.py          # Kinematic tree, 50Hz C1/C2, ISO safety & fault probes
├── tests/
│   ├── test_harness.py        # Unit & adversarial fault-injection tests
│   └── test_server.py         # HTTP API, AST sandbox, SSRF & path-traversal tests
├── app.js                     # Three.js WebGL scene, Rapier3D physics & cable dress-pack
├── index.html                 # SCADA-style Digital Twin UI cockpit
├── styles.css                 # Dark telemetry theme & harness component styles
├── ui_server.py               # Threaded Python HTTP server & security controls
├── requirements.txt           # Zero-dependency runtime specification
├── LICENSE                    # Apache License 2.0
└── .gitignore                 # Excludes secrets (.factory_config.json, .env*) & artifacts
```

---

## License

Licensed under the [Apache License 2.0](LICENSE).
