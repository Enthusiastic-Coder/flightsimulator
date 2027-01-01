# SDK-M1 — Matrix inversion correction and dependency audit

## Published and adopted by FlightSimulator

SDK origin/master published [`21df28312e653a528f9aac5ddda1678b914eb5f9`](https://github.com/Enthusiastic-Coder/sdk/commit/21df28312e653a528f9aac5ddda1678b914eb5f9). FlightSimulator advances from `5ba6beab8067435905efbfacc5d00b39ad6fe8cd` through `7899ec2` to this revision. The table below records the original audit, before publication.

The intermediate commit adds optional CL-1 terrain lighting, a texture-unit 2 binding, a tileMask sampler rename and shader handle disposal after context loss. FlightSimulator does not select this SDK terrain path. Keep shader uniforms paired with the relevant SDK on other consumer upgrades. The SDK-M1 revision itself contains only the 3x3 header, documentation and two tests. Integration checks passed 4112 standalone cases and 54 CTests. [SDK-M2](SDK_M2_BRIEF.md) remains a separate post-4H proposal.

## Reviewed consumer locations and rollout

These independent repositories each use their own sdk submodule from https://github.com/Enthusiastic-Coder/sdk.git. Recheck HEAD and gitlinks on each visit.

| Consumer | Permanent repository root | SDK checkout / gitlink at audit |
|---|---|---|
| FlightSimulator | `C:\Project\GIT\FlightSimulator` | 7899ec2 / 5ba6bea |
| ADS-B Flight Tracker | `C:\Project\GIT\qml-qtatcx` | 7899ec2 / 7899ec2 |
| London TfL Tracker | `C:\Project\GIT\TFLTracker` | 5ba6bea / 5ba6bea |

Only FlightSimulator has adopted the published correction. Matrix3x3::TryInverse uses scaled pivoting and a condition screen. See MatrixInverse.md inside that SDK. Simulator M0 and F11 diagnostics call the SDK directly. M2 uses the separate checked simulator path. Both trackers produce 3x3 normals from a 4x4 inverse-transpose. No active tracker 3x3 inverse identified. SDK MassChannel::CalcInvMOI is a latent float caller.

For future tracker adoption test each consumer at the published commit and record individual gitlinks separately. Review intervening city-light changes on older pins. No tracker pointer edits in SDK-M1. Rebuild header dependents, including Android on rollout. Keep GLM-M1 separate.

## Original assignment and K3 review

Independent consumer inspection can be prepared following review. Keep shared edits separate from [contact work](STAGE_4F_K3A_BRIEF.md) and preserve the intentional checkout mismatch.

## Scheduling following 4F-K2

Keep this lightweight shared Matrix3x3 inversion task immediately after K-series integration and before 4G. Confirm actual consumer usage in FlightSimulator, ADS-B Flight Tracker and London TfL Tracker. Limit regressions to affected paths. Preserve the independence of [GLM-M1](GLM_M1_BRIEF.md). Reconcile the existing SDK checkout and parent gitlink with the owner before a shared release.

Schedule immediately after [4F-K](STAGE_4F_K_BRIEF.md) and before 4G. Future separately authorised work. LIGHT testing by default.

The original SDK Matrix3x3::Inverse() compares the determinant with absolute float epsilon even in double precision. The admissible tensor diag(0.003, 0.004, 0.006) has determinant 7.2e-8 and condition number 2. The fallback gives the wrong inverse. The simulator-owned 4F-H2 M1 and M2 paths worked around this. SDK-M1 results above supersede this original assignment.

Locate the original implementation in the SDK checkout. Record consumer revisions and trace direct calls, indirect calls through shared code and template instantiations. Check these repositories under C:\Project\GIT and discover other consumers.

- FlightSimulator including production, historical and diagnostic paths even if 4F-K migrates production.
- qml-qtatcx (ADS-B Flight Tracker).
- TFLTracker (London TfL Tracker). Check TFLTest separately for shared dependencies.

Implement scale-aware inversion with explicit singularity handling and preserve API compatibility where practical. Always run dedicated permanent SDK analytical tests for float and double independently. Check the tensor above against reciprocal diagonals, rotated SPD and general matrices against independent solves, scale invariance of the decision and inverse scaling, explicit singular failures and documented near-singular tolerances. Record residuals, rounding and failure handling. Run focused application regressions only where dependency evidence warrants them. Record why unaffected applications are excluded.
