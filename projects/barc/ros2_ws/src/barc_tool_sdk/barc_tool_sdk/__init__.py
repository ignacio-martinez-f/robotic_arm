# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""BARC's side of an external tool's node: subclass BarcTool, end main() with run()."""

from barc_tool_sdk.barc_tool import BarcTool, Goal, ToolError, run

__all__ = ["BarcTool", "Goal", "ToolError", "run"]
