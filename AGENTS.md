# Working on embedding_control

Read the [agent workflow](agents/README.md) and [architecture guide](agents/DESIGN.md) before designing or changing a system. Both Claude and Codex use these same instructions. The [project README](README.md) is the team's first-run guide.

Keep tests offline. Follow the existing object that owns a value, use its typed signals and let `RobotRuntime` schedule all workspace work. Each joint has one writer per tick. Preserve local experiments and the user's controller code unless the task calls for changing them.

Use the checks in the workflow and report what you actually ran. Keep shared policies in `agents/` so both tools pick up the same changes.
