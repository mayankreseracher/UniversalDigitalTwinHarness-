"""CLI entrypoint to launch the Universal Digital Twin MCP Server."""

from __future__ import annotations

import argparse
from typing import Literal, cast

from .server import default_mcp


def main() -> int:
    parser = argparse.ArgumentParser(description="Universal Digital Twin Harness MCP Server")
    parser.add_argument(
        "--transport",
        choices=("stdio", "sse", "streamable-http"),
        default="stdio",
        help="MCP transport mechanism (default: stdio)",
    )
    args = parser.parse_args()
    transport = cast(Literal["stdio", "sse", "streamable-http"], args.transport)
    default_mcp.run(transport=transport)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
