# FlightSimulator engineering entry point

This Windows C++17, Qt 6, CMake and OpenGL project simulates A320, A380, Cirrus SR22, Harrier and Audi A8 vehicles. Treat its measurements as desktop simulation evidence. Never claim operational certification.

## Start here

1. Read [current handover](docs/SESSION_HANDOVER.md), [context](docs/PROJECT_CONTEXT.md), [roadmap](docs/DEVELOPMENT_ROADMAP.md), [issues](docs/KNOWN_ISSUES.md) and [decisions](docs/ENGINEERING_DECISIONS.md). Follow the user's actual scope. A roadmap entry does not authorise implementation.
2. Inspect `git status --short --branch`, `git diff`, `git diff --cached`, `git submodule status` and the SDK working tree. Record the starting revisions, local changes and toolchain. Preserve unrelated edits. Check [source map](docs/SOURCE_CODE_MAP.md) against current code.
3. Before physics work read [physics](docs/physics/PHYSICS_REFERENCE.md), [frames](docs/physics/COORDINATE_SYSTEMS.md), [accepted references](docs/calibration/ACCEPTED_BASELINES.md), [regression process](docs/calibration/REGRESSION_PROCEDURES.md) and the relevant specialist pages and stage brief in the [index](docs/README.md). Check actual reports, raw failures and rejected candidates.
4. Build using [build instructions](docs/BUILD_AND_TEST.md). Match validation to risk. Documentation needs path, consistency and whitespace checks. UI changes need live visual checks. Shared physics requires deterministic before/after and final binary regressions.

## Calibration storage

Keep the repository, builds, ordinary simulator and original assets on C:. For large calibration work verify D: is the TOSHIBA EXT USB volume, NTFS, writable and has sufficient space. Maintain at least 20 GB free on D: and 3 GB on C: throughout. Use D:\FlightSimulator\calibration-results for new timestamped results, telemetry, videos and ZIPs, D:\FlightSimulator\scratch for temporary calculations, D:\FlightSimulator\benchmarks for performance data and D:\FlightSimulator\handover for handover archives. Run large batches sequentially and verify compressed output before removing any new temporary copies. If the volume is unavailable, defer large writes. Ordinary execution must work without D:. Preserve unrelated contents and historical evidence on both drives. Use [storage guidance](docs/calibration/STORAGE_MANAGEMENT.md) and `python tools/calibration_root.py --output` before starting a new batch. The FLIGHTSIM_CALIBRATION_ROOT environment variable selects an explicit engineering root. The simulator does not read it. Retain the C: restore kit and independent backups. Old extracted paths may require restoration. Do not replay historical cleanup scripts. Storage is intentionally split. Consult the local restore manifest under build/storage-migration/20270101_092440_059. Keep the 279 local ZIP backups and all unmatched C: originals. Do not resume bulk copying without new scope.

## Preserve ownership

- Keep the SDK checkout and gitlink, other projects, original assets, user configuration and historical evidence intact. Avoid unrelated refactoring. Do not stage, commit or push without explicit instruction. Exclude generated evidence and binaries from source commits.
- Verify frames, units, force application arms, substep timing and energy before tuning. Respect existing guards, actuator and propulsion limits, calibrated geometry and coefficients. No hidden forces, state overrides or relaxed tests to improve results.
- Direct and manual engagement remain defaults. Keep diagnostics read-only, experimental modes opt-in and aircraft-specific state isolated. Preserve native recording compatibility and replay isolation. Preserve camera, cockpit, mouse and physical input paths.
- Use new timestamped result directories. Record executable SHA-256, parameters, matched failures, saturation and guard terminations. Separate observed results from hypotheses and scripted checks from human or hardware tests. Verify archives before reporting. Never infer recovery from completion.

## Finish each stage

Update SESSION_HANDOVER first. Reconcile DEVELOPMENT_ROADMAP, ENGINEERING_DECISIONS, KNOWN_ISSUES and calibration pages CALIBRATION_HISTORY, ACCEPTED_BASELINES, REJECTED_CANDIDATES and ARCHIVE_INDEX.csv in docs. Update affected specialist pages, source map, test inventory and next brief. Record what changed and why, alternatives rejected, preserved behaviour, passing and failing tests, exact executable and evidence locations, remaining uncertainty and next action. Leave unrelated history intact. Check links and defaults and review the final diff.
