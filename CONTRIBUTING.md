# Developer workflow

1. Build from a clean checkout or source archive, using docs/GETTING_STARTED.md.
2. Start a focused branch for each proposed change. Preserve previous release behavior.
3. Document public signatures, units, edge cases and ownership/lifetime rules.
4. Add a reproducible test (including expected numeric behavior). Add example code if the API changes.
5. Run tests and SDK example; when changing GPU/visual code, run relevant smoke checks and manually inspect the affected scene.
6. For performance changes, record compiler flags, hardware, workload, repetition count, numerical error and timing boundaries. Do not equate simulation throughput with FPS.
7. Update CHANGELOG.md and the affected documentation. Keep generated build outputs outside source control.

Report bugs with exact release/commit, operating system, compiler, GPU/driver, build command, test/scene, reproduction steps, expected versus actual result, and console output. Don't include personal data or secrets.

Aether is licensed under MIT; include the LICENSE notice where applicable. No public repository has been published by this workflow.
