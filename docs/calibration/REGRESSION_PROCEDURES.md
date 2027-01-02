# Engineering validation protocol

## Stage 4G-B • 2027-01-02

Follow [4G-B](../systems/LONGITUDINAL_RECOVERY.md). Compare full input prefixes before branching. Apply tests/report_airbus_recovery.py and check guard, duration and achieved leaf rate separately. Always repeat 300 s successes to at least 600 s.


## Stage 4G experimental review

Run --measure-legacy or --measure-leaf followed by --autothrust-feedback and a fresh output directory. Repeat with --autothrust-sustained-d, --autothrust-recovery and --autothrust-phases. Preserve Commands.txt, guards and validity. Compare only common telemetry fields and exclude invalid initialization samples from physical conclusions. Additional selectors are --measure-branch, --measure-start, --measure-end and --measure-sensor.

## 4F-K1 comparisons

Start with K2 default, then --physics=K0 before the suite option, or after --monitor-limits. Use --production-test and --rotation-plan with archived Forward.txt and Reverse.txt. Compare per-key sample hashes. Replay Matched plans separately from trajectory comparisons. Check stored status and termination detail in addition to process exit. Never compare CPU columns as dynamics. Preserve fresh state and separate output folders. Historical --math=M2 is the H2 study path.

For [4F-J2](../physics/MECHANICAL_TRAVEL.md), rerun B0 and B2 on both principal masses, reverse rows, compare per-leaf reaction and archived CSV hashes. Preserve non-convergence and missed recontact. Do not compare asynchronous parent peaks as impulses.

1. Define the question, scope, safety guards, quantitative success screens, rejection conditions and exclusions before tuning. Record Git, SDK, compiler, build configuration, executable SHA-256 and asset versions. Preserve the installed baseline separately. A clean rebuild can differ in metadata.
2. Reproduce accepted and failed reference cases unchanged. Audit source and initial state, controller ownership, units, timebase, seeds, contact geometry and clearance. Log every mismatch. Classify invalid initial fixtures separately. Keep original guard outcomes.
3. Compare isolated candidates one change at a time. Match controls in physical seconds, actuator states, mass properties, weather and initial velocity frame. Use 30/60/120/240 Hz plus isolated 480 Hz where informative. Record leaf counts, first divergence, reversal and release. Reject adverse tradeoffs before combining candidates.
4. Build and hash the final image. Run CTest and the relevant deterministic matrix twice. Reverse case order where state leakage is possible. Hash numerical CSVs with SHA-256 per relative path. Require identical file sets. Separate timings, media and nonnumerical metadata explicitly. Review changed rows and first differing sample. An equivalent geometry permutation requires equal complete row multisets including duplicates. Never sort time histories to make them match.
5. Run historical controls on the final executable. Report intermediate-only coverage, missing files, retries and exclusions explicitly. Check disabled features, cross-vehicle results, loaded and unloaded contacts, extreme and nominal configurations. Record intentional differences with their cause. Preserve unexplained differences as open defects.
6. Launch the actual simulator. Check F11, settings, live response, camera, reset, switch, focus, pause, shutdown, recording library, forward/backward seeks and older files. Decode cockpit and external MP4 frames. Document scripted, human, hardware and inconclusive verification separately. Repeat matched performance without other calibration loads.
7. Save source patch, executable identities, manifests, metrics, raw evidence and logs including failed runs. Verify archives using [storage guidance](STORAGE_MANAGEMENT.md). Update the handover and decision records.

## 4F-C control totals

From EngineeringReport.md, RegressionReview.md and ExecutableIdentity.csv in VehicleWheelPhysicsStage4FC_20261231_151009_094. 26/26 CTests passed. 410 primary cases, 631 supplemental laboratory cases, 313 historical circular trajectories. Four extra A380 references were separate. 28/28 deterministic file pairs and 669/669 reversed grouped comparisons matched. Of 7,204 historical comparisons, 7,182 exact, 21 timing and one equivalent SR22 wing geometry row ordering. The 61-command final-image plan includes serial retries after disk exhaustion. LabFC was a separate supplemental binary. Never attribute its extra cases to the production executable. Byte-identical adverse cases remain adverse.

## Stage 4F-A • 2026-12-31

Freeze criteria before running. Verify 400 t launch at 177 kt and require the ground transmission gate. Compare all leaves, positive stop delivered velocity, signed work, torque before and after limiting, matched trajectories and guard censoring. Repeat in reverse policy order. The four-rate impulse and depression spread screen is (max − min)/max ≤ 10%. Inspect the failed 300 t D and P histories even when the 350 t screen improves. Recheck all disabled controls and keep timing and row permutations separate from byte matches.

## Stage 4F-D wheel results

Compare the first 10 seconds of radial error. Use the 16 second single-switch record for interpolation of speed down to 0.5 m/s from 2 s. Leave missing stops censored. Check dt and calls in Dynamics.csv. At 120 and 240 Hz the leaf interval is 1/240 s in both fixtures. Compare ordered work, peak utilisation, cumulative heat and actual spin balance. Hash per case before comparing reversed runs. Validate disk headroom before each batch.

## Migration-aware comparisons

Resolve the root with `python tools/calibration_root.py` from the repo. Use `python tools/calibration_root.py --verify VehicleStaticFrictionStage4FE_20261231_203237_075_Review.zip` to verify an archive by index path relative to the evidence root. Check exit status before reading. Prefer direct member reads. Resolve missing extracted telemetry via the [restore kit](STORAGE_MANAGEMENT.md) and verify before comparing. Reconstruct an entire run only in fresh space and only after sizing it. The D: archive can contain multiple historical names resolved to one verified payload. Compare actual hashes and case identifiers. Timing variability is not evidence of a numerical mismatch.

Archived scripts keep their original contents. Check for hard-coded roots, assumptions about adjacent runs and output paths before using a scratch copy. Existing comparator results and failure evidence are immutable. Keep CMake, CTest, F11 and ordinary application startup independent of external evidence.

## Managed offline runs and archive inventory

Run tools/Storage.cmd preflight before engineering work and report pending results after sealing. Use the [read-only preview](CODEX_STORAGE_WORKFLOW.md) when applicable. Follow [storage](STORAGE_MANAGEMENT.md). Check tools/Storage.cmd --offline baselines before travel. Verify archive revision and member hash using the [catalog](../../tools/offline_baselines.json). Search explicit baseline, cache, local retained history, then recognised external release. For uncached members of older releases verify the exact indexed archive with --local --verify or use the local restoration ledger. Log missing path, release, hash and skipped comparison, continue independent work. Use the managed run wrapper and its output and scratch paths. Seal only after all writers close. Keep regression failures.

For new engineering releases append [index](ARCHIVE_INDEX.csv) rows only after verification. Record stage, immutable timestamp, kind, actual original path, category-relative path, count, exact size, SHA-256, verification evidence, report member, comparison dependencies and extraction needs. Keep original paths as provenance when replicas are added. Use job receipts for replica locations. Legacy indexed_archive covers calibration-results ZIPs. Look up managed offline releases under their job record first. Smoke transfers and storage reports stay in the handover inventory. Never rewrite an accepted digest with a candidate. Add new catalog pins only from verified releases.

## 4F-D2 repeat procedure

Use the managed job process after preflight. Preserve Focus and Bias at 60 Hz, vary internal intervals independently, compare Reverse by case and OrderFocus by tolerance. Use [plan generator](../../tests/BrakePlans.py) and [analysis](../../tests/BrakeReport.py) with archived Plans and TestManifest.csv. Exclude timing only after comparing numerical fields. Keep early exits, censored stops and original contact IDs.

## 4F-F archive and offline checks

The managed 4F-F Review ZIP adds 13 pinned controls to the pre-stage 102. Verify with tools/Storage.cmd --offline baselines. Resolve by archive name, revision and member. Start with Intervals.csv, FirstContact.csv and FinalAir.csv for the pod, RigSummary.csv and FreeRotation.csv for conservation, and RoadSummary.csv, FullTrajectory.csv, Thresholds.csv and BrakeAudit.csv for the car. Compare like-for-like conditions. Do not treat Performance.csv or recorded wall times as deterministic. RegressionComparison.csv records the actual comparisons. The three changed atmosphere performance files differ only in quantiles of elapsed time.

For full extraction use a fresh workspace with sufficient space and the sibling verification receipt. Read back the ZIP, validate Manifest.csv and compare sizes and hashes. Preserve failed captures. Use ReleaseSHA.txt and CTestRelease.log for the final executable. FinalSHA.txt predates the diagnostic replay fix. Replaying the numerical study requires the full source, original assets and supported Qt configuration. Do not rewrite old recordings. The labelled +36 m replay videos are for visual context only.

## 4F-G matched runs

Run the normal managed preflight. Use the Full archive Plans/Matrix.csv with a new child output and the matching assets. Invoke the final binary with `--runtime-flow-test OUTPUT --circle Audi --heathrow --circle-run --tyre-study --brake-plan PLAN`. Compare repeated numerical files excluding Cost.csv. Compare BackG by case, then separately use Subset with --reverse-wheels. Keep the original group when matching names. Put 26-column Columns.txt and the matching headerless plan in Plans beside the run directory. Run `python tests/ABSReport.py ROOT Matrix` and `python tests/ABSExplorer.py ROOT` with matching Differential evidence. Preserve the full 2–stop window and original first ten seconds. Never substitute the latter for braking RMS.

## 4F-H deterministic reproduction

Plans/Columns.txt describes the Audi brake study only. For rotation, each whitespace-separated line in Plans/Rotation.txt uses case, torque law, method, Hz, steps, output stride, jitter, float rounding, mass, CG xyz, inertia xx yy zz xy xz yz, body rate xyz, quaternion wxyz, moment xyz, force xyz, arm xyz and velocity xyz. Use the saved Rotation and Reversed plans with --rotation-plan in fresh processes. Compare by case, method and Hz including every retained trace byte. Compare --rotation-glm with R0 and R4. Recompute the independent reference before changing tensor, torque history or sampling. Keep impulse windows, raw versus applied wrench and convergence diagnostics separate.

## H2 matched comparisons

Use --monitor-limits before --math=M0, M1 or M2 (include the --math= prefix each time) for instrumented vehicle batches. Use separate output files for each process. Compare integration keys by case, method and Hz in Forward and Reverse. Do not conflate the production archive hash check, migrated trajectory differences and frozen single-leaf agreement.


## Stage 4F-I update

Compare --joint-matrix against --spring-block and --spring-reverse. Use the [timing study](../physics/SUSPENSION_TIMING.md) command with --reverse-study. Match completed ticks and event times. Exclude timing columns only from deterministic comparisons.

## Stage 4F-J review

Preserve the 46.1333 s parent and distinguish the third leaf from the earlier branch point. Compare every rotation row before intervention. Match Stage I CSV hashes independently of runtime timings. Preserve eligibility, guard and iteration failures, solver order, actual h and work including bump storage. Use [handover](../SESSION_HANDOVER.md) for artifact provenance.
