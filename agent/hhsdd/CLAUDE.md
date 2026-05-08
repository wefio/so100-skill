# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

HHSDD is an autonomous AI agent framework built on the Anthropic Messages API. It uses a token-budget system as a hard constraint to manage recursive sub-agent spawning, adaptive context compression, and experience persistence. Domain tools are added via a plugin system.

## Commands

```bash
# Install (only dependency is the Anthropic SDK)
pip install anthropic

# Run with a task
python agent.py --task "your task description"

# Interactive mode (prompts for follow-up after completion)
python agent.py -i --task "your task description"

# Load plugins (comma-separated module names, importable via PYTHONPATH)
PLUGINS=example_plugin python agent.py --task "..."

# Use a specific skill
python agent.py --skill investigation-first --task "..."

# Resume from last saved state
python agent.py --resume

# Configure: copy .env.example to .env and edit
cp .env.example .env
```

There is no test suite, linter, or type checker configured in this project.

## Architecture

### Core loop

`Agent.run()` (`agent.py:3172`) is the main entry point. It:
1. Retrieves relevant past experiences via FTS5 search
2. Optionally generates a plan (backward-chaining subtask decomposition)
3. Executes each subtask in a loop, calling the LLM via `APIClient.call()`
4. The LLM responds with tool calls (`tool_use`) which `ToolExecutor.execute()` dispatches
5. After each step, context is compressed if needed, and energy is reclaimed if low
6. On completion, a terminal reward is granted and lessons are extracted to the experience store

### Energy system (the hard constraint)

All resources are measured in tokens. Core types:
- **`energy`** (soft): floating "cash" — can be pre-deducted, refunded, rewarded; allows temporary overdraft to -10%
- **`total_spent`** (hard): irreversible cumulative counter — agent stops when it hits the budget

Key parameters in `config.py`: `CONTEXT_BUDGET` (204800), `CONTEXT_RESERVE` (50000), `STEP_OVERHEAD` (1000), `TOKEN_COST_OUTPUT` (3.0, output is 3× more expensive than input).

The `BayesianEnergyManager` class (`agent.py:1447`) tracks energy, maintains Beta priors for task/subtask completion probability, and Gamma priors for command duration estimation. These Bayesian estimates feed into `should_stop()` and spawn decisions.

### Context management (stack model)

Message history is a stack of `StackFrame` objects (`agent.py:50`):
```
[0] constraint  — system prompt + skills (permanent, cache prefix)
[1] plan        — task plan (rarely modified after generation)
[2] step_detail / summary — execution trace (dynamically compressed)
[3] merge       — phase merge summaries
```

- **Compression**: When context exceeds `COMPRESSION_THRESHOLD` (90% of budget), `step_detail` frames are compressed to ≤100-char summaries via an LLM call
- **Reclamation**: When energy is too low for the next API call, frames are popped in priority order (empty results → summaries → step_details)
- **Cache optimization**: Three cache breakpoints are placed: after system blocks, after the plan, before the latest user message. Child agents inherit parent message prefixes for cache reuse.

### Sub-agent spawning

`spawn_agent` is a native tool (`ToolExecutor._spawn_agent`, line 1034). Key design:
- Parent withholds 15% of current energy as a safety reserve; child runs within the remaining 85%
- Child inherits parent's `system_blocks` + plan + completed steps (cache reuse)
- Child returns a compressed summary; parent decides whether to keep full text based on energy
- Investment model: `explore` mode returns principal + 50% ROI on success; `exploit` returns principal only on success, 50% on failure
- No parallel spawn — synchronous blocking calls only

### Plugin system

Loaded at import time in `agent.py:29-40` from `Config.PLUGINS` (comma-separated module names). Each plugin is a Python module that optionally implements:

| Function | Purpose |
|----------|---------|
| `get_tool_definitions()` | Anthropic tool_use schemas |
| `get_tool_handlers()` | `{name: (agent, params) -> str}` |
| `get_cache_rules()` | Tool name prefixes needing `cache_control` |
| `get_platform_prompt_fragments()` | Extra system prompt text |
| `on_agent_init(agent, bus)` | Event subscriptions, verifier registration |
| `on_run_start(agent, task)` | Trace spans, initialization |
| `on_tool_executed(agent, tool_name, result)` | Post-processing |
| `on_subtask_loop(agent, sub_idx)` | Feedback injection |

### Experience store (`experience_store.py`)

SQLite + FTS5 full-text search. Records are weighted: success ×1.2, failure ×0.8, global daily decay ×0.99. Lightweight metadata written immediately; LLM-extracted lessons only for failures or tasks with ≥3 steps.

### Pointer store (`pointer_store.py`)

Virtual-memory-style disk cache. When context is about to be evicted, content is persisted to `.md` files in `agent_state/archive/` and replaced in-context with a short summary pointer. Supports multi-level merging, LRU-K tracking, and energy-linked eviction.

### Task verification (`task_verifier.py`)

Dual-auth: LLM self-assessment + system verification. System verification dispatches based on tool call chain: file operations → file existence check, command execution → exit code check, domain plugins → registered verifiers, default → keyword signal detection.

### Key config (`config.py`)

Singleton `Config` class extracted from `agent.py` to break a circular import (`experience_store.py` needs Config, but importing `agent.py` would pull in everything). Loads `.env` at import time.

## Important patterns

- **No circular imports**: `config.py` is the single source of truth; all other modules import from it
- **Energy hooks**: Tool handlers use `@energy_hooks(deduct=..., settle=...)` decorators (`agent.py:394`) for declarative energy accounting
- **`agent_context` dict**: Passed through tool execution as a grab-bag of references (`em`, `stack`, `flowchart`, `pointer_store`, etc.) — see `execute_next_step()` around line 2640 for how it's constructed
- **State persistence**: `state.json` in `agent_state/` saves stack, step counter, subtask queue for `--resume`
- **Flowchart**: `FlowchartRecorder` writes a Mermaid diagram to `flowchart.md` in real-time, tracking spawn tree topology and tool call edges
