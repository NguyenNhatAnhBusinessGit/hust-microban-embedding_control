# Working agreement for Claude and Codex

[AGENTS.md](../AGENTS.md) and [CLAUDE.md](../CLAUDE.md) direct both tools here. Keep the rules in this directory. Read [DESIGN.md](DESIGN.md) for ownership, signal payloads and tick order. Use the [first-run guide](../README.md) to reproduce the team's starting point.

## Before editing

1. Check the current branch, local edits and the task scope. Protect the user's controller experiments and existing run folders. Read the modules involved and their nearest tests. Check the implementation if a comment and the code differ.
2. Identify the owner of each value you will change. For a new system, name its input, output, units, update rate or triggering signal, and who releases each resource. A short note in the change description is enough.
3. Look for an existing method, event or scheduler registration. A new reader of joint position normally needs `latest` or `sampled`. A new writer must replace or coordinate with the existing controller.

## Implement one behavior at a time

- Keep the core simulation offline. Use `SimTransport` and a controlled clock for tests. Keep synthetic readings separate from measurements and leave unavailable fields empty. Hardware activation and real calibration are separate work.
- Put executable systems in [Workspace/Systems](../Workspace/Systems). Use the [template](../Workspace/Systems/_template.py) for the smallest working pattern. Put independent demos in [Workspace/Examples](../Workspace/Examples).
- Use typed public APIs. Give new modules a short docstring stating their purpose, how they start, signals and payloads they consume or emit, and who ends their lifetime. Document units and coordinate frames where they matter.
- Preserve one source of truth. If the owner, callback order, event meaning or log format changes, update the relevant examples, tests and [design guide](DESIGN.md) in the same change. Keep the root README focused on the first experiment.

## Verify and hand off

Use the local interpreter from the checkout root. Install the optional developer tools once for typing and lint checks.

```powershell
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m unittest discover
.\.venv\Scripts\python.exe -m mypy
.\.venv\Scripts\python.exe -m ruff check
.\.venv\Scripts\python.exe -m ruff format --check
.\.venv\Scripts\python.exe main.py
git diff --check
```

| Change | Evidence to check |
| --- | --- |
| System or controller | Test the expected output, a boundary and a failure. Check the rate in `runtime.json` and command counts in `summary.json`. |
| Sensor or signal | Test first observation, invalid input, recovery and teardown. Explain whether an event repeats or fires on a transition. |
| Scheduling or writes | Exercise competing writers and a failed control tick. Confirm no pending commands were dispatched and each motor got a stop attempt. |
| Setup, docs or examples | Run the documented commands from a clean checkout. Check local links and confirm standalone scripts stay outside automatic discovery. |

Report changed behavior, tests run and any limits of the evidence. A completed simulation is evidence about the software only. Review the staged diff before publishing. Keep `runs/`, credentials, local environments and backups out of commits.
