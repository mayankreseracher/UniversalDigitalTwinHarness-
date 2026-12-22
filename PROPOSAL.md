# Architecture Audit & Next-Gen Proposal: Universal Digital Twin Harness

> Prepared for **UniversalDigitalTwinHarness** (`UniversalDigitalTwinHarness`) — evaluating current coupling, state management, simulation extensibility, and defining the **MCP Agent Integration Layer**, **Pluggable Simulation Backends**, **Ditto-style State Separation**, **LangGraph Checkpointing**, and **Deterministic Replay Harness**.

---

## 1. Architecture Audit

### 1.1 Current Module Structure & Dependency Graph

```text
UniversalDigitalTwinHarness/
├── ui_server.py                # ThreadingHTTPServer, REST APIs, Wazuh logs, AST IDE sandbox
├── app.js / index.html / styles.css  # Three.js WebGL scene, Rapier3D physics, Orchestra & Terminal UI
├── harness/
│   ├── presets.py              # Standalone canonical catalog (5 industrial twins)
│   ├── importers.py            # CSV trajectory parser & JSON schema validator
│   ├── validators.py           # Pure kinematic DAG, 50Hz C0/C1/C2, ISO dynamics & fault probes
│   ├── engineering.py          # Depends on validators.py -> health metrics, URDF/SDF, ROS 2 table
│   ├── orchestra.py            # Depends on engineering.py + validators.py -> 5-agent conductor & Auto-Heal
│   ├── shell.py                # Depends on engineering, orchestra, presets, validators -> REPL/CLI shell
│   └── runner.py               # Depends on presets, importers, validators -> batch CI runner
└── tests/
    ├── test_harness.py
    ├── test_orchestra_and_terminal.py
    └── test_server.py
```

### 1.2 Dependency Flow

```mermaid
flowchart TD
    UI["app.js / index.html"] -->|REST JSON| SRV["ui_server.py"]
    CLI["harness/runner.py & harness/shell.py"] --> ORCH["harness/orchestra.py"]
    CLI --> ENG["harness/engineering.py"]
    SRV --> ORCH
    SRV --> ENG
    SRV --> SH["harness/shell.py"]
    SH --> ORCH
    ORCH --> ENG
    ORCH --> VAL["harness/validators.py"]
    ENG --> VAL
    VAL -->|Reads dicts| PRE["harness/presets.py"]
    SRV --> IMP["harness/importers.py"]
```

### 1.3 Current vs. Target Twin Lifecycle

| Phase | Current Implementation (`harness/` + `ui_server.py`) | Target Lifecycle |
| :--- | :--- | :--- |
| **Create** | `get_preset(name)` or ad-hoc JSON via `/api/synthesize-machine` into single client `state.machineData` | `create_twin(spec)` assigns durable `twin_id`, registers reported/desired Ditto state, selects backend & ACL policy |
| **Sync** | Manual `physics set`, `joint set`, CSV trajectory import (`importers.py`), no differential physical-vs-twin drift | Explicit `reported` vs `desired` state separation, optimistic revision numbers, SimTwin drift computation |
| **Simulate** | Closed `evaluate_dynamics_and_safety()` in `validators.py` + Rapier3D hardcoded inside browser `app.js` | Pluggable `SimulationBackend` protocol (`analytical`, `fmi`, `pysim`, `mujoco`, custom) producing deterministic state transitions |
| **Validate** | `run_full_harness()` runs DAG, trajectory, analytical torques, and fault injection probes | Criteria-driven `validate(twin_id, criteria)` running harness + drift bounds + trace determinism checks |
| **Teardown** | Browser overwrite on `loadPreset()`; server keeps single `LIVE_ENGINEERING_STATE` dict forever | Explicit `teardown(twin_id)` flushing/closing backend handles, finalizing JSON episode trace, freeing memory |

### 1.4 Concrete Coupling Bottlenecks Blocking External Backends (FMI, PySim, MuJoCo, Custom)

1. **Direct solver lock-in in `harness/validators.py` & `harness/engineering.py`**:
   `evaluate_dynamics_and_safety()` hardcodes scalar gravity/lever-arm/damping equations directly over raw preset dicts rather than delegating step/episode execution to a `SimulationBackend` interface. Integrating `fmpy` (FMI/FMU), MuJoCo, PyBullet, or custom C++/gRPC solvers requires rewriting validators or duplicating evaluation pipelines.
2. **Browser/Server simulation split (`app.js` vs `ui_server.py`)**:
   Rapier3D collision/rigid-body steps execute solely client-side in `app.js`, so headless CI runs, Python agents, and REST `/api/harness/run` callers cannot step the same physics backend or reproduce browser episodes.
3. **Single-slot global mutable state (`ui_server.py:44` `LIVE_ENGINEERING_STATE`)**:
   The server cannot isolate concurrent twin sessions (`twin_id` A vs B), run A/B backend comparisons, or prevent cross-agent state clobbering.
4. **Blocking synchronous external I/O (`ui_server.py`)**:
   `urllib.request.urlopen()` runs synchronously inside `call_gemini_api`, `tripo_*`, and `forward_cad_to_ngrok`, incompatible with `async` MCP transports and non-blocking event loops.
5. **Volatile logs & no episode replay checkpoints**:
   `AUDIT_LOGS` is a 1000-item in-memory array without episode boundaries, deterministic PRNG/step trace serialization, or time-travel rollback.

---

## 2. Gaps vs. Best Practices & Reference Architectures

| Reference Architecture | Best-Practice Pattern | Gap in Current Codebase | Concrete Design Closure |
| :--- | :--- | :--- | :--- |
| **Eclipse Ditto** | Separate **`reported`** (sensor/sim telemetry) and **`desired`** (target setpoint) trees; revision tags; policy ACLs (`READ`/`WRITE`/`EXECUTE`) | Only mutable `machineData` + `jointValues` exist; no desired vs reported distinction or policy checks | `TwinStateModel` tracking `reported`, `desired`, `revision`, `policy`, and monotonic timestamps |
| **OpenTwins** | Compositional sub-twins, 3D scene binding, and hot-swappable external simulation engines (FMI, Kalman/ML) | One monolithic `machineData` per cockpit; hardcoded analytical/Rapier paths | Abstract `SimulationBackend` registry + backend selector in `spec["backend"]` + compositional `sub_twins` metadata |
| **SimTwin** | Continuous quantitative drift metrics between physical reference and virtual simulation | Zero drift computation between target command and simulated response | `DriftMetrics` (`max_joint_error`, `rms_joint_error`, `torque_residual_pct`) computed every episode & validated |
| **LangGraph** | Durable state store, per-step checkpoints, deterministic time-travel replay | `run_orchestra` runs synchronously once per request; no step checkpoint store or trace replay | `EpisodeTrace` & `CheckpointRecord` array saved as portable JSON (`replay_trace`) |
| **MCP (Python SDK)** | Standard JSON-Schema typed tools + resources consumable by Claude, Cursor, LangGraph, MS Agent Framework | Custom REST JSON endpoints (`/api/harness/*`, `/api/terminal/exec`) + custom Web UI only | Dedicated typed `async` MCP server package (`mcp_server/`) built on `mcp.server.fastmcp.FastMCP` |

---

## 3. Proposed Target Architecture & Agent Integration Layer

```mermaid
flowchart TB
    subgraph AGENTS["AI Agent Hosts & Orchestrators"]
        HOST["Claude / Cursor / LangGraph / Orchestra Agents"]
    end

    subgraph MCP["MCP Tool & Resource Layer (/mcp_server/)"]
        FAST["FastMCP Server (Typed Async Tools + JSON Schemas)"]
        T1["create_twin(spec)"]
        T2["get_state(twin_id)"]
        T3["run_simulation(twin_id, params, duration)"]
        T4["validate(twin_id, criteria)"]
        T5["teardown(twin_id)"]
        FAST --> T1 & T2 & T3 & T4 & T5
    end

    subgraph CORE["Pluggable Twin Core (mcp_server/store.py + mcp_server/backends.py)"]
        STORE["TwinRegistry (Ditto Reported/Desired + Policy + Checkpoints)"]
        DRIFT["SimTwin Drift Analyzer & JSON Trace Recorder"]
        REG["BackendRegistry (Protocol: SimulationBackend)"]
        B1["AnalyticalBackend (wraps harness.validators)"]
        B2["KinematicTrajectoryBackend (50Hz C0/C1/C2 interpolator)"]
        B3["External Plugin Stubs (FMI / PySim / MuJoCo)"]
        REG --> B1 & B2 & B3
    end

    subgraph LEGACY["Backward-Compatible Surface"]
        HARM["harness/ (presets, importers, validators, orchestra, shell)"]
        HTTP["ui_server.py & WebGL Cockpit"]
    end

    HOST <-->|stdio / Streamable HTTP MCP| FAST
    T1 & T2 & T3 & T4 & T5 --> STORE
    STORE <--> REG
    STORE --> DRIFT
    B1 & B2 --> HARM
    HTTP --> HARM
```

### 3.1 Core MCP Tool Surface (`/mcp_server/`)

All tools are strongly typed `async def` functions registered on `FastMCP("universal-digital-twin-harness")` using Pydantic v2 models for strict JSON-Schema validation and full `mypy --strict` compliance:

1. **`create_twin(spec: TwinSpecInput) -> CreateTwinResponse`**
   Validates declarative twin configuration (`preset` key or inline `machine_data`, `backend`, optional `desired_state`, `policy`, `seed`), initializes Ditto `reported`/`desired` state, runs schema validation, records initial checkpoint `step=0`, and returns `{twin_id, status, revision, backend, state}`.
2. **`get_state(twin_id: str) -> TwinStateResponse`**
   Returns full Ditto twin snapshot (`reported`, `desired`, `drift`, `revision`, `checkpoints_count`, `policy`, `status`).
3. **`run_simulation(twin_id: str, params: SimulationParamsInput, duration: float) -> SimulationEpisodeResponse`**
   Dispatches asynchronous simulation episode (`duration` seconds at deterministic `dt` on the configured `SimulationBackend`), advances `reported` state, computes `SimTwin` drift relative to `desired`, appends an immutable checkpoint & JSON trace event, and returns deterministic step telemetry.
4. **`validate(twin_id: str, criteria: ValidationCriteriaInput | None = None) -> ValidationResponse`**
   Runs `harness.validators.run_full_harness()` plus criteria checks (`max_peak_torque_pct`, `min_joint_margin_pct`, `max_drift_deg`, `require_zero_faults`, optional fault probe selection).
5. **`teardown(twin_id: str) -> TeardownResponse`**
   Cleanly calls `backend.close()`, snapshots/exports the final deterministic JSON trace if requested, removes active twin resources, and prevents stale access.
6. Additional helper resource & replay tool:
   - **`replay_trace(trace_json: dict | str)`** / MCP resource `twin://{twin_id}/trace` to deterministically verify exact replay against recorded traces.

---

## 4. Regression Harness & Verification Plan

- **Deterministic State Transitions**: Given fixed `(spec, params, duration, seed)`, repeated runs across isolated twin IDs yield bit-for-bit identical `reported` state trajectories, `drift` metrics, and `checkpoints` hashes.
- **Property-Based Fuzzing (`pytest` + `hypothesis`)**: Generates valid random joint targets, payloads, durations (`0.1s .. 10.0s`), and gravity/damping parameters to guarantee:
  - Determinism across repeated runs
  - `teardown(twin_id)` strictly releases resources (`get_state` raises missing-twin error afterward)
  - Monotonic revisions and checkpoints per episode
  - JSON trace export/replay equivalence.
- **Static & Runtime Gates**:
  - `mypy --strict mcp_server harness` (or clean typed check across `mcp_server/` and typed harness modules)
  - `pytest -v` (>= 5 regression + property + existing unit/HTTP tests)
  - Existing `python -m unittest discover -s tests -v` and `python -m harness.runner --all` remain 100% intact.
