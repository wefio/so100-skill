"""
Lightweight W3C Trace Context — traceparent format.

Provides distributed tracing across the SO100 bridge system:
  agent → so100_tools → sim_executor → bridge socket → bridge → motor

Usage:
    from trace_context import Span, child_span, current_traceparent

    # Root span (in agent.py task loop)
    with Span("task:pick_and_place") as root:
        agent_context["traceparent"] = root.traceparent
        run_agent(...)

    # Child span (in so100_tools.py)
    with child_span("execute") as span:
        span.attributes["joints"] = str(target_joints)
        sim.execute_plan(...)

    # Propagate (in sim_executor.py)
    tp = current_traceparent()
    if tp:
        sock.sendall(f"TRACEPARENT {tp}\\n".encode())

W3C Trace Context spec: https://www.w3.org/TR/trace-context/
traceparent format: {version}-{trace_id}-{span_id}-{flags}
  version:   00
  trace_id:  32 hex chars (16 bytes)
  span_id:   16 hex chars (8 bytes)
  flags:     02 hex chars (01=sampled, 00=not sampled)
"""

import contextvars
import os
import time

_current_span: contextvars.ContextVar = contextvars.ContextVar(
    "trace_context_span", default=None
)


def gen_trace_id() -> str:
    """Generate a 32-char hex trace ID (16 random bytes)."""
    return os.urandom(16).hex()


def gen_span_id() -> str:
    """Generate a 16-char hex span ID (8 random bytes)."""
    return os.urandom(8).hex()


def format_traceparent(trace_id: str, span_id: str, sampled: bool = True) -> str:
    """Format a W3C traceparent header string."""
    flags = "01" if sampled else "00"
    return f"00-{trace_id}-{span_id}-{flags}"


def parse_traceparent(header: str) -> dict | None:
    """Parse a W3C traceparent header. Returns dict or None if invalid."""
    parts = header.split("-")
    if len(parts) != 4:
        return None
    version, trace_id, span_id, flags = parts
    if version != "00":
        return None
    if len(trace_id) != 32 or len(span_id) != 16 or len(flags) != 2:
        return None
    try:
        int(trace_id, 16)
        int(span_id, 16)
        int(flags, 16)
    except ValueError:
        return None
    return {
        "version": version,
        "trace_id": trace_id,
        "span_id": span_id,
        "flags": flags,
    }


class Span:
    """A tracing span with W3C traceparent propagation.

    Usage:
        with Span("my_operation") as span:
            span.attributes["key"] = "value"
            # ... do work ...
        # span.duration_ms available after exit
    """

    def __init__(self, name: str, trace_id: str | None = None,
                 parent_span_id: str | None = None):
        self.trace_id = trace_id or gen_trace_id()
        self.span_id = gen_span_id()
        self.parent_span_id = parent_span_id
        self.name = name
        self.start = time.time()
        self.attributes: dict = {}
        self.duration_ms: float | None = None

    @property
    def traceparent(self) -> str:
        return format_traceparent(self.trace_id, self.span_id)

    def __enter__(self):
        self._token = _current_span.set(self)
        return self

    def __exit__(self, *args):
        self.duration_ms = (time.time() - self.start) * 1000
        _current_span.reset(self._token)

    def __repr__(self):
        return (f"Span(name={self.name!r}, trace_id={self.trace_id[:8]}..., "
                f"span_id={self.span_id[:8]}..., "
                f"duration={self.duration_ms:.1f}ms)" if self.duration_ms
                else f"Span(name={self.name!r}, trace_id={self.trace_id[:8]}..., active)")


def current_span() -> Span | None:
    """Get the current active span from context."""
    return _current_span.get(None)


def current_traceparent() -> str | None:
    """Get the current span's traceparent string (for propagation)."""
    s = current_span()
    return s.traceparent if s else None


def child_span(name: str) -> Span:
    """Create a child span inheriting the current trace_id.

    If no parent span exists, creates a new root trace.
    """
    parent = current_span()
    return Span(
        name,
        trace_id=parent.trace_id if parent else gen_trace_id(),
        parent_span_id=parent.span_id if parent else None,
    )
