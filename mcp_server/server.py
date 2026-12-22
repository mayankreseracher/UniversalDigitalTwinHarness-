"""
Model Context Protocol (MCP) Server for Universal Digital Twin Harness.
Exposes strongly-typed, schema-validated Digital Twin lifecycle and verification tools
using the official MCP Python SDK (`mcp.server.mcpserver.MCPServer`).
"""

from __future__ import annotations

from typing import Any, Awaitable, Dict, Optional, Tuple, TypeVar

from mcp.server.mcpserver import MCPServer
from mcp.server.mcpserver.exceptions import ToolError

from harness.orchestra import run_orchestra
from harness.presets import get_preset

from .models import (
    EpisodeTrace,
    SimulationParamsInput,
    TwinSpecInput,
    ValidationCriteriaInput,
)
from .store import TwinStore

R = TypeVar("R")


async def _safe_tool(coro: Awaitable[R]) -> R:
    """Map expected domain validation/permission/lookup errors cleanly to MCP ToolError."""
    try:
        return await coro
    except (KeyError, ValueError, PermissionError) as exc:
        raise ToolError(str(exc)) from exc


def create_mcp_server(store: Optional[TwinStore] = None) -> Tuple[MCPServer, TwinStore]:
    """Build an isolated MCPServer instance bound to a dedicated TwinStore."""
    active_store = store or TwinStore()
    server = MCPServer(
        name="universal-digital-twin-harness",
        title="Universal Digital Twin Harness MCP Server",
        description=(
            "Create, synchronize, simulate across pluggable backends, validate, "
            "orchestrate, replay, and tear down industrial digital twins."
        ),
        instructions=(
            "Use create_twin(spec) -> get_state(twin_id) -> run_simulation(twin_id, params, duration) "
            "-> validate(twin_id, criteria) -> teardown(twin_id). Inspect traces with twin://{twin_id}/trace."
        ),
    )

    @server.tool()
    async def create_twin(spec: TwinSpecInput) -> Dict[str, Any]:
        """Spin up a new Digital Twin from a declarative spec with Eclipse Ditto state & policy."""
        snapshot = await _safe_tool(active_store.create_twin(spec))
        return snapshot.model_dump(mode="json")

    @server.tool()
    async def get_state(twin_id: str) -> Dict[str, Any]:
        """Fetch current reported + desired state, SimTwin drift metrics, revision, and checkpoints."""
        snapshot = await _safe_tool(active_store.get_state(twin_id))
        return snapshot.model_dump(mode="json")

    @server.tool()
    async def run_simulation(
        twin_id: str,
        params: SimulationParamsInput,
        duration: float = 1.0,
    ) -> Dict[str, Any]:
        """Execute a deterministic simulation episode on the twin's configured backend."""
        result = await _safe_tool(active_store.run_simulation(twin_id, params, duration))
        return result.model_dump(mode="json")

    @server.tool()
    async def validate(
        twin_id: str,
        criteria: Optional[ValidationCriteriaInput] = None,
    ) -> Dict[str, Any]:
        """Run conformance, kinematics, dynamics, drift, and adversarial fault-injection checks."""
        result = await _safe_tool(active_store.validate(twin_id, criteria))
        return result.model_dump(mode="json")

    @server.tool()
    async def teardown(twin_id: str) -> Dict[str, Any]:
        """Release backend allocations for a twin and archive its deterministic JSON trace."""
        result = await _safe_tool(active_store.teardown(twin_id))
        return result.model_dump(mode="json")

    @server.tool()
    async def replay_trace(trace: EpisodeTrace) -> Dict[str, Any]:
        """Deterministically replay a recorded EpisodeTrace JSON object and verify state hashes."""
        result = await _safe_tool(active_store.replay_trace(trace))
        return result.model_dump(mode="json")

    @server.tool()
    async def list_backends() -> Dict[str, Any]:
        """List available pluggable simulation backends registered on this twin server."""
        return {"backends": active_store.registry.list_backends()}

    @server.tool()
    async def orchestrate_twin(
        twin_id: str,
        mission: str = "Verify twin kinematic envelope, dynamics, faults, and ROS 2 sync",
        mode: str = "rehearsal",
    ) -> Dict[str, Any]:
        """Conduct the 5-agent engineering Orchestra over an active twin (supports 'rehearsal' or 'auto_heal')."""
        snapshot = await _safe_tool(active_store.get_state(twin_id))
        trace = await _safe_tool(active_store.export_trace(twin_id))
        twin_data = trace.initial_spec.machine_data
        if twin_data is None:
            twin_data = get_preset(trace.initial_spec.preset)
        if twin_data is None:
            raise ToolError(f"Unable to resolve twin specification for '{twin_id}'.")
        return run_orchestra(
            twin_data,
            mission=mission,
            mode=mode,
            payload_kg=snapshot.reported.payload_kg,
            gravity=snapshot.desired.gravity,
            damping_scale=snapshot.desired.damping_scale,
            joint_values=snapshot.reported.joints,
        )

    @server.resource("twin://{twin_id}/trace", mime_type="application/json")
    async def read_twin_trace(twin_id: str) -> str:
        """Read full serialized deterministic JSON EpisodeTrace for replay."""
        trace = await active_store.export_trace(twin_id)
        return trace.model_dump_json(indent=2)

    return server, active_store


default_mcp, default_store = create_mcp_server()
