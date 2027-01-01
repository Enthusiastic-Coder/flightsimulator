# SDK-M1 — Matrix inversion correction and dependency audit

## Stage 4F-K3 review

Independent consumer inspection can be prepared following review. Keep shared edits separate from [contact work](STAGE_4F_K3A_BRIEF.md) and preserve the intentional checkout mismatch.

## Scheduling following 4F-K2

Keep this lightweight shared Matrix3x3 inversion task immediately after K-series integration and before 4G. Confirm actual consumer usage in FlightSimulator, ADS-B Flight Tracker and London TfL Tracker. Limit regressions to affected paths. Preserve the independence of [GLM-M1](GLM_M1_BRIEF.md). Reconcile the existing SDK checkout and parent gitlink with the owner before a shared release.

Schedule immediately after [4F-K](STAGE_4F_K_BRIEF.md) and before 4G. Future separately authorised work. LIGHT testing by default.

The original SDK Matrix3x3::Inverse() compares the determinant with absolute float epsilon even in double precision. The admissible tensor diag(0.003, 0.004, 0.006) has determinant 7.2e-8 and condition number 2. The fallback gives the wrong inverse. The simulator-owned 4F-H2 M1 and M2 paths worked around this. The SDK itself still needs investigation.

Locate the original implementation in the SDK checkout. Record consumer revisions and trace direct calls, indirect calls through shared code and template instantiations. Check these repositories under C:\Project\GIT and discover other consumers.

- FlightSimulator including production, historical and diagnostic paths even if 4F-K migrates production.
- qml-qtatcx (ADS-B Flight Tracker).
- TFLTracker (London TfL Tracker). Check TFLTest separately for shared dependencies.

Implement scale-aware inversion with explicit singularity handling and preserve API compatibility where practical. Always run dedicated permanent SDK analytical tests for float and double independently. Check the tensor above against reciprocal diagonals, rotated SPD and general matrices against independent solves, scale invariance of the decision and inverse scaling, explicit singular failures and documented near-singular tolerances. Record residuals, rounding and failure handling. Run focused application regressions only where dependency evidence warrants them. Record why unaffected applications are excluded.
