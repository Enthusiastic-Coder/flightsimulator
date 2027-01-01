# FlightSimulator engineering entry point

## Testing efficiency

Choose by scope and risk. These durations guide planning and are never hard timeouts.

- **Light testing** targets 5–15 minutes for isolated fixes and small investigations.
- **Standard testing** targets 15–30 minutes for focused physics development and calibration. Default to Standard for Stage 4F-I including the fixed-timestep suspension comparison.
- **Comprehensive testing** targets 45–90 minutes or longer when justified for major architectural changes, integration milestones and release validation.

At every level compile affected targets, run all permanent CTests and relevant analytical physics checks and numerical regressions. Compare deterministic results where applicable. Preserve important failures, the repository and SDK state. Reuse verified evidence with matching executable, implementation, inputs and schedules. Avoid redundant telemetry, video and unrelated benchmark repeats. Record coverage and exclusions. Never relax physics gates to meet a time target.

This Windows C++17, Qt 6, CMake and OpenGL project simulates A320, A380, Cirrus SR22, Harrier and Audi A8 vehicles. Treat its measurements as desktop simulation evidence. Never claim operational certification.

## Mandatory FlightSimulator Engineering Storage Preflight

Before **each** new engineering task, in fresh and ongoing Codex conversations, run `.\tools\Storage.cmd preflight` from this repository on the Windows host. This includes implementation, compilation, calibration, benchmarking, tests, evidence generation and substantial investigation. For read-only, no-write or deliberately offline work use `.\tools\Storage.cmd preflight --dry-run` instead, adding `--offline` before preflight when deliberately disconnected. If a sandbox hides drives, check host visibility before concluding the Toshiba is absent. Never bypass an explicit restriction.

Report the selected root, verified transfers, pending jobs and warnings concisely at the outset. Routine verified one-way synchronisation of eligible completed FlightSimulator jobs to the already authorised recognised Toshiba needs no additional user confirmation. Wait for the result. Preserve originals, conflicts and incomplete evidence. Never include unrelated files or delete after sync. Respect pause and explicit policy. On absence use local AUTO storage and continue within capacity and baseline limits. After errors report the affected jobs, preserve recovery information and continue independent safe work where possible.

Finish managed jobs only after closing and verifying evidence. Report local pending count and bytes. The Windows task is deliberately disabled. Never enable or install it without explicit user instruction. No background polling. See [workflow](docs/calibration/CODEX_STORAGE_WORKFLOW.md).

## Start here

1. Read [current handover](docs/SESSION_HANDOVER.md), [context](docs/PROJECT_CONTEXT.md), [roadmap](docs/DEVELOPMENT_ROADMAP.md), [issues](docs/KNOWN_ISSUES.md) and [decisions](docs/ENGINEERING_DECISIONS.md). Follow the user's actual scope. A roadmap entry does not authorise implementation.
2. Inspect `git status --short --branch`, `git diff`, `git diff --cached`, `git submodule status` and the SDK working tree. Record the starting revisions, local changes and toolchain. Preserve unrelated edits. Check [source map](docs/SOURCE_CODE_MAP.md) against current code.
3. Before physics work read [physics](docs/physics/PHYSICS_REFERENCE.md), [frames](docs/physics/COORDINATE_SYSTEMS.md), [accepted references](docs/calibration/ACCEPTED_BASELINES.md), [regression process](docs/calibration/REGRESSION_PROCEDURES.md) and the relevant specialist pages and stage brief in the [index](docs/README.md). Check actual reports, raw failures and rejected candidates.
4. Build using [build instructions](docs/BUILD_AND_TEST.md). Match validation to risk. Documentation needs path, consistency and whitespace checks. UI changes need live visual checks. Shared physics requires deterministic before/after and final binary regressions.

## Calibration storage

Read [storage guidance](docs/calibration/STORAGE_MANAGEMENT.md).

Keep the repository, builds, simulator, SDK and original assets on C:. Follow the mandatory preflight policy and use the managed run or start/check/finish workflow for every new batch. AUTO prefers the identity-verified writable Toshiba, otherwise uses C:\Project\FlightSimulatorStorage. Continue offline when capacity and pinned references permit. Cache references with prepare, check --offline baselines, report missing comparisons individually. Budget scratch, raw, archives and temporary copies together. Keep 30 GiB preferred and 20 GiB hard free on C:, 50 GiB maximum workspace, 20 GiB free externally. Run large batches sequentially. Seal closed evidence, queue local jobs for verified one-way sync, keep originals. Preserve the split history, 279 local ZIP backups, unmatched originals and build/storage-migration/20270101_092440_059 restore kit. Never restart bulk migration or replay old cleanup scripts.

## Preserve ownership

- Keep the SDK checkout and gitlink, other projects, original assets, user configuration and historical evidence intact. Avoid unrelated refactoring. Do not stage, commit or push without explicit instruction. Exclude generated evidence and binaries from source commits.
- Verify frames, units, force application arms, substep timing and energy before tuning. Respect existing guards, actuator and propulsion limits, calibrated geometry and coefficients. No hidden forces, state overrides or relaxed tests to improve results.
- Direct and manual engagement remain defaults. Keep diagnostics read-only, experimental modes opt-in and aircraft-specific state isolated. Preserve native recording compatibility and replay isolation. Preserve camera, cockpit, mouse and physical input paths.
- Use new timestamped result directories. Record executable SHA-256, parameters, matched failures, saturation and guard terminations. Separate observed results from hypotheses and scripted checks from human or hardware tests. Verify archives before reporting. Never infer recovery from completion.

## Finish each stage

Update SESSION_HANDOVER first. Reconcile DEVELOPMENT_ROADMAP, ENGINEERING_DECISIONS, KNOWN_ISSUES and calibration pages CALIBRATION_HISTORY, ACCEPTED_BASELINES, REJECTED_CANDIDATES and ARCHIVE_INDEX.csv in docs. Update affected specialist pages, source map, test inventory and next brief. Record what changed and why, alternatives rejected, preserved behaviour, passing and failing tests, exact executable and evidence locations, remaining uncertainty and next action. Leave unrelated history intact. Check links and defaults and review the final diff.
