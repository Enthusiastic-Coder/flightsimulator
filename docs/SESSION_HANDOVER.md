# FlightSimulator • current engineering handover

## Stage 4G-C2 • 2027-01-02

Keep K2/M2, R0/T0/F0 and manual defaults. No geometry or coefficient promotion. SR22 six-axis cruise bounded for 300 s. A320 revised F0 hit the guard at 131.73 s. A380 retrimmed G8 still climbed 6.87 m/s at 600 s. Start 4H independently after review. Final build fcfb184f19bf90bd98e216a4bf2d197e02f27f7eec7abb71441e65cbc07d15ce passed 60/60. Evidence in D:\FlightSimulator\calibration-results\AircraftAerodynamicCalibrationStage4GC2_20270102_121613_007 and sibling archives. See [equilibrium and laboratory guide](physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

Review [geometry and wind tunnel](physics/GEOMETRY_STUDY.md). Production remains K2/M2, simulator inversion, R0/T0/F0, Direct and manual engagement with existing guards. No offsets promoted. SDK-M1 retained, SDK-M2 diagnostic only. Final RelWithDebInfo b909335c7e5e6f32d80485185aa11f25ce284be0f67bd7f45da79c2ebb812232 passed 59/59. Read D:\FlightSimulator\calibration-results\AircraftAerodynamicGeometryStage4GC_20270102_112146_986 / EngineeringReport.md and sibling Review and Full archives. A320 F4 clearance at 102.67 s became 91.05 s with −2° wing. A380 nose first reproduced. SR22 bank departure unresolved. Preserve Stage 4H then K3B. No guidance calibration on unvalidated landing geometry.


## Stage 4G-B • 2027-01-02

**Decision C.** Keep K2, M2, simulator inversion, R0, T0, F0, Direct and manual startup with existing contact guards. No experimental recovery selection persists to preferences. Airbus F4 remains a measurement reference. The A320 G8 trial still hit the 30 m clearance guard at 150.17 s. The A380 G6 result passed at 300 s but failed at 600 s with +11.48 m/s climb. Do not promote either.

Read [controller evidence](systems/LONGITUDINAL_RECOVERY.md) and [4G-C](next-stage/STAGE_4G_C_BRIEF.md) before further work. Review original geometry independently before more recovery tuning. Preserve SDK-M1. SDK-M2 remains diagnostic only. Validation used master 7b6e1040 plus uncommitted 4G-B, SDK 21df2831 and RelWithDebInfo SHA-256 f69951d7caa36bdec6edceb1f6877d6c5a0f2fbf1a840028d5558dc85bd90f2b. All 58 CTests passed. Evidence root D:\FlightSimulator\calibration-results\AirbusLongitudinalRecoveryStage4GB_20270102_100259_263 with sibling Full, Review and verification files. Older handovers follow.


## Stage 4G experimental review

Decision C. Read [Stage 4G](physics/FORCE_MEASUREMENT.md) before continuing. Production stays K2 M2 corrected simulator inverse, R0/T0, historical contact safeguards, Direct manual F0, AP and autothrust off. No gain or geometry changes. F4 improves 25° turns but terminates the A320 300 s withdrawal at 102.67 s. Preserve the 30 m guard. Keep F5 experimental.

RelWithDebInfo 07ae4089491f4f4af196d0267e5a39e816dad02489fc27ba3e34bda1cc2d8af9 passed 57/57. SDK-M1 remains pinned at 21df28312e653a528f9aac5ddda1678b914eb5f9. See `D:\FlightSimulator\calibration-results\AirbusPhysicalFeedbackStage4G_20270102_085243_256\EngineeringReport.md` and sibling archives. Start future work with storage preflight. Compare the 4G-B withdrawal against both F0 and F4 with automatic trim and actual physical moments. Retain 4G-C, 4H and [4F-K3B](next-stage/STAGE_4F_K3B_BRIEF.md) before 5. SDK-M2 remains diagnostic only.

## 4F-K3A experimental review

Decision C. [Mechanical findings](physics/CONTACT_ARCHITECTURE.md). Production remains K2 M2 corrected local inverse, R0/T0 and legacy guards. SDK-M1 checkout and gitlink 21df28312e653a528f9aac5ddda1678b914eb5f9. Windows RelWithDebInfo 14c3a7b68134491e02f31fef5211645a1f18911402e81c4e51304fb43738ce16 passed 56/56 (baseline 54/54). Evidence in `D:\FlightSimulator\calibration-results\MechanicalContactCorrectionStage4FK3A_20270101_233107_577` and sibling Full and Review archives. Read EngineeringReport.md and the failed domain checks before resuming. Airborne 4G may proceed separately on the preserved baseline. Keep landing calibration gated. No automatic promotion or new stage. [SDK-M2](next-stage/SDK_M2_BRIEF.md) remains diagnostic only.

## SDK-M1 review

SDK-M1 published on SDK origin/master. FlightSimulator now pins `21df28312e653a528f9aac5ddda1678b914eb5f9`. [Consumer locations and deployment](next-stage/SDK_M1_BRIEF.md). The previous intentional SDK mismatch is resolved. Both tracker pointers remain unchanged. K2 M2/R0/T0 unchanged. K0 now follows the compiled SDK. The historical H2 column remains test-only. Final Windows RelWithDebInfo f2dee4036cd526592dcb7da6050491e2b331b1c2157fef34bcd880c9c8e81fe5 passed 54/54 after updating two defect-dependent tests. Standalone tests passed 4112/4112. Evidence in `D:\FlightSimulator\calibration-results\SDKMatrixInverseM1_20270101_230620_170` with sibling Review ZIP. [SDK-M2](next-stage/SDK_M2_BRIEF.md) is provisional after 4H. [K3A](next-stage/STAGE_4F_K3A_BRIEF.md) remains the next mechanical task.

### K3 Audi presentation addendum

Latest K3 display follow-up. Final RelWithDebInfo b46ffaae3b3a2d8bb405ef921e1a52e6aa6802055995048ede36e946b825ab22 passed 54/54. See [frame investigation](physics/SUSPENSION_TIMING.md). Use the consolidated FrameAudit Review and original mechanics Full plus FrameAudit Full. D:\FlightSimulator\calibration-results\MechanicalContactIntegrationStage4FK3_FrameAudit_20270101_222549_717 contains AudiStutter.md. The earlier hash below identifies the mechanics matrix.


## Stage 4F-K3 review

Decision C, 1 January 2027. Keep K2 profile M2/R0/T0 and production contact and guards. No production promotion. [K3 results](physics/CONTACT_ARCHITECTURE.md) and [focused follow-up](next-stage/STAGE_4F_K3A_BRIEF.md). RelWithDebInfo `0ae25d672adc0fcdf3e22b4f40733706147888ff6030bf8c3eb262ce97ac3680` passed 54/54 CTests. Evidence in `D:\FlightSimulator\calibration-results\MechanicalContactIntegrationStage4FK3_20270101_215341_000` with sibling Full, Review and _Verification.json. Use the storage resolver before reading. Compare Impact, Episodes, ContactLedger, Momentum and ComparisonAudit. SDK checkout 7899ec2e5344efb8aedc403d81d57963daa1da17 intentionally differs from gitlink 5ba6beab8067435905efbfacc5d00b39ad6fe8cd. Do not reset either.

B3 reduced the 62.5 t 960 Hz leaf peak to 9.59 g but increased 100 ms load to 7.08 g and required 276 mm of unverified extra deformation. R5 improved angular balance. Failed convergence, unresolved work and order sensitivity prohibit production rollout. Continue non-impact baselines only. Review before SDK-M1 and gate contact-dependent calibration separately.

## Stage 4F-K2 • timing review • 2027-01-01

Keep production on the K1 startup profile K2 (double M2, R0, T0), with historical safeguards and suspension. Stage numbers and startup profiles are independent. No automatic promotion. The RelWithDebInfo candidate `c5ad32904b17ab2d9149c918a2d474ede994395481302d4c95dd1603d090b0bc` passed 52/52 permanent CTests. Use [timing](physics/SUSPENSION_TIMING.md) for experimental options. Exit and relaunch without arguments to restore the default.

Read EngineeringReport.md, Parking.csv, ScheduleSummary.csv and RegressionComparison.csv in `D:\FlightSimulator\calibration-results\FixedTimestepSuspensionStage4FK2_20270101_204827_317`. Recheck managed storage before new physics work. Reconcile the existing SDK checkout difference with its owner before trying to reproduce a clean clone. This run used 7899ec2e, while the recorded gitlink remains 5ba6beab. Do not reset it. Preserve all previous work. Review K2 before [K3](next-stage/STAGE_4F_K3_BRIEF.md). The [camera](next-stage/GLOBAL_CAMERA_BRIEF.md), [lighting](next-stage/VEHICLE_LIGHTING_BRIEF.md) and [GLM-M1](next-stage/GLM_M1_BRIEF.md) programmes are future work only.

## 4F-K1 • Comprehensive • 2027-01-01

The revised default is K2 (M2/R0/T0). This supersedes earlier default statements below. Check [maths](physics/PHYSICS_MATHEMATICS.md) and [decisions](ENGINEERING_DECISIONS.md). Restart with `FlightSimulator.exe --physics=K0` for historical arithmetic including the bad small inverse. Restart without options to restore K2. Never change integration in flight. K3–K5 remain research profiles. Same calibration, clipping, contact, controls and recording layouts. 49/49 permanent tests on RelWithDebInfo `ff2e83a9f78f43d626cf7b4dce70dbfa0c93ffcfbc484f928b97dcd558b3cf51`.

Managed evidence `D:\FlightSimulator\calibration-results\ProductionPhysicsStage4FK1_20270101_191215_436`. Managed storage verified 7,019 files, 236/236 offline references and zero pending bytes. Read EngineeringReport, Status, Exceptions, CommonImpact, RoadSummary, Performance and Affinity before interpreting a difference. Keep the R0 asymmetric drift, clipped A380 impact and severe Audi landing visible. Review before [K2 timing](next-stage/STAGE_4F_K2_BRIEF.md), then [K3 compliance](next-stage/STAGE_4F_K3_BRIEF.md) and SDK-M1. The stage numbers K2 and K3 are independent of the startup profile names.

## Stage 4F-J2 • 2027-01-01 • Standard

Production stays M0/R0/T0. The historical 1.528 m A380 nose row is normal overlap. L3 stores elastic energy beyond the 0.410 m stroke even though the patch stops. B1 separates the mechanical impulse. B2 couples it with the active contacts and avoids a pod strike in the principal run, but exhausts iterations and leaves the A320 at 30.34 g versus production 21.17 g. No limiter removal or promotion. Keep the nose-first arrival separate from impact response.

RelWithDebInfo d6bae7b7c72857aa7914f2b19c4a66d918af10d14d8e5b64745378dec5d718c7, 42/42 CTests. Evidence under D:\FlightSimulator\calibration-results\MechanicalSuspensionStage4FJ2_20270101_182945_774. See [mechanical travel](physics/MECHANICAL_TRAVEL.md). Await owner review. [4F-K](next-stage/STAGE_4F_K_BRIEF.md) is conditional and Comprehensive. Immediately afterwards schedule [SDK-M1](next-stage/SDK_M1_BRIEF.md) before 4G. Earlier next steps below are historical.

Record 357 matching archived files including 14 pre-change checks and five additional timing files. Final same-order B2 repeats matched on both vehicles. Reversed contacts changed low-order results. Preserve A320 missing bounce/recontact at B1, B2 960 Hz and B2 T2. The 40 SR22 fitted holds stayed upright with ≤0.753 mm/min settled net drift but exhausted iterations. See archive inventory for the verified pair and sibling _Verification.json. Use the 17 additional Review references in the offline catalogue.

## Stage 4F-J • 2027-01-01 • Standard

The [structural investigation](physics/STRUCTURAL_CONTACT.md) keeps production M0/R0/T0 and all legacy safeguards. Experimental coupled impulses can bypass torque clipping, but contact-order sensitivity, iteration exhaustion and the guarded 300 t trajectory block adoption. Historical A380 nose-first contact precedes the pod strike. SR22 initial support balance matters. Await owner review. [4F-K](next-stage/STAGE_4F_K_BRIEF.md) remains conditional and Comprehensive.

RelWithDebInfo SHA-256 `da7ca33d39d6b8de552eb14d051c89966c2315a16aa38157d51325f4414fead0`. 41/41 CTests. Managed evidence in `D:\FlightSimulator\calibration-results\StructuralContactStage4FJ_20270101_174904_435\EngineeringReport.md` and adjacent archives. Use Verified for final executable results. Final contains the preceding build including the failed T2 audit. Run storage preflight before a new task.

## Stage 4F-I • 2027-01-01 • Standard

The [suspension study](physics/SUSPENSION_TIMING.md) keeps production M0/R0 and nested subdivisions. The opt-in 180 Hz clock removes presentation dependence from the controlled Audi case. Pairing brake and rolling constraints ends persistent parking exhaustion in the prescribed rig. Drop residuals and surface discontinuities remain. Preserve the failed SR22, A380 and Audi fixtures.

RelWithDebInfo SHA-256 `9e87ddc79bf4f1d36d35a3d5baffb88f09ae74d2e851aa3fee0fc321f73e1d68`. 40/40 CTests. Managed evidence in `D:\FlightSimulator\calibration-results\SuspensionFixedTimestepStage4FI_20270101_171710_904\EngineeringReport.md` and adjacent ZIPs. Check storage preflight before each task. Await review before [4F-J](next-stage/STAGE_4F_J_BRIEF.md). Conditional [4F-K](next-stage/STAGE_4F_K_BRIEF.md) requires Comprehensive testing before any production adoption. Keep 4G-C before ILS.

## Stage 4F-H2 • physics mathematics and legacy limits • 2027-01-01

Production remains M0 + R0. M1 fixes the scale defect in simulator-owned inertia operations. M2 uses that policy with GLM double state arithmetic at the rigid-body boundary. F11 offers a separate lab. The full A380 bounce is sensitive to small initial attitude changes despite agreement on 316 matched single steps. The 100 MN m limiter still clips the requested structural wrench. Do not promote a backend, alter the SDK or remove either guard on this evidence.

Build SHA-256 `793e4de736a61326c413bb75cd9bacfc419dc7b88d39b931566fc41d088b8638`. 38/38 CTests passed. All 2,829 backend/case traces matched on repeat and reversed order. See [mathematics policy](physics/PHYSICS_MATHEMATICS.md), `D:\FlightSimulator\calibration-results\PhysicsGLMMigrationStage4FH2_20270101_162022_040\EngineeringReport.md` and its adjacent archives. Use managed preflight. [4F-I](next-stage/STAGE_4F_I_BRIEF.md) retains the fixed-step study and must precede [4F-J](next-stage/STAGE_4F_J_BRIEF.md) impact decisions. Wait for authorisation. Use Standard testing for 4F-I including the fixed-step comparison. Stage 4G-C pitch-attitude calibration precedes Stage 5 ILS.

## Stage 4F-H • rotational integration • 2027-01-01

Production R0 stays selected. The C++ asymmetric top (10 s, 150 Hz) reproduced 0.55643% inertial momentum vector error and +1.2064% rotational energy. R3 coupled RK4 gives the best smooth attitude accuracy in the historical fixture. R4 implicit midpoint with a Cayley update preserves both free invariants but accumulates phase error. R5 transports applied world momentum well, including at the A380 peak, without repairing the limiter deficit. Do not promote these trials or retune aircraft. The custom inverse fails on small well-conditioned tensors. No SDK or GLM migration.

RelWithDebInfo SHA-256 `2d660b439e3317dec06fa9b0828971e4136187edbfe4b1946a65ca7dd8c53355`. 35/35 CTests passed. The Review and Full ZIPs passed read-back (314 and 6,076 entries). All 145 offline pins verified, including 17 added for rotation. All 1,867 case traces matched on repeat and reverse ordering. Review the failures in `D:\FlightSimulator\calibration-results\RigidBodyRotationStage4FH_20270101_151339_457\EngineeringReport.md` and the adjacent Review and Full archives through managed storage. [Next investigation](next-stage/STAGE_4F_I_BRIEF.md) can proceed with R0 as the paired control. Keep [impacts](next-stage/STAGE_4F_J_BRIEF.md) separate. See [rigid dynamics](physics/RIGID_BODY_DYNAMICS.md) for method selection.

## Experimental Audi ABS • 2027-01-01

Base db0fe837fb616410156f57464495f5d31058d4f9. RelWithDebInfo SHA-256 17ff89470a2fc2d5b14e661573c0bce6f0a1743ea9522f3caf0b3523a6743163. All 33 CTests passed. The 999 regression comparisons yielded 978 exact, 20 timing and one SR22 row permutation. Both archives passed complete read-back. Offline verification found 128/128 cached references after adding 13 from this Review. AUTO chose D:\FlightSimulator\calibration-results\VehicleABSStage4FG_20270101_140629_880. See EngineeringReport.md, MatrixSummary.csv, Explorer.html and the sibling Full and Review archives. Start with Storage.cmd preflight, leave scheduled sync disabled and preserve historical evidence.

[4F-G](next-stage/STAGE_4F_G_BRIEF.md) remains isolated. F11 → Ground Physics → Audi brake study → B6 or B7 → choose a distribution instead of historical bypass → ABS off, four channels or axle pairs → Start + record CSV. Reset restores B0. This launches an instrumented child and scrubs results after exit. Ordinary controls and BIN streams have no new ABS channels.

B7 fixed 65/35 with a finite actuator at 20 m/s on the central bank improved from 15.483 to zero locked wheel-seconds and from 24.259 to 7.742 m inward with independent modulation. E5 reduced departure to 0.318 m by reserving lateral capacity without cycling. Historical RMS 0.19965 m hides a braking RMS of 0.248 m. Retain split-grip, high-speed and sampling failures. No production promotion. Next independent research is [4F-H](next-stage/STAGE_4F_H_BRIEF.md), then [4F-I](next-stage/STAGE_4F_I_BRIEF.md) and [4F-J](next-stage/STAGE_4F_J_BRIEF.md). Historical handovers below describe their own next steps.

## Integrated contact • 2027-01-01

Base 47540a9c8f74a01dcf52994412789a399c64e6a6. Final RelWithDebInfo SHA-256 672162bd7560906078d2fd32973727c7ca8988fde04307fab732f4c98bb6322e. The initial matrix binary 98b402ec66ae69aaca65aff60f72fbea644a680ca4143761652c3b6b90e709c5 preceded a calibration replay fix. 32 CTests passed on both. AUTO selected D:\FlightSimulator\calibration-results\IntegratedContactStage4FF_20270101_122359_407. See EngineeringReport.md there and the sibling Full and _Review ZIPs. Run the existing storage preflight. Leave scheduled synchronisation disabled.

Storage receipt VERIFIED for 4690 files, including the 4986661540-byte Full archive and 35161038-byte Review archive. See [archive identities](calibration/ARCHIVE_INDEX.csv). The offline cache now verifies 115/115 references. Use ReleaseSHA.txt and CTestRelease.log for the final capture build. The A320 fixture carried an incorrect scene label. The new test path keeps the scene consistent. Labelled +36 m clips use derived display coordinates only. Ground clearance and flight guards remain in the numerical evidence.

**Experimental only.** Joint hard J and compliant S restored the angular impulse path on the sampled A380 strike but failed convergence. At 350 t 60 Hz the legacy, J and S peaks were 36.16, 35.21 and 18.53 g. S increased biased overlap and strike count. Audi proving mode 11 completes the original loop but the coarse ribbon still fails energy closure and 48 m/s still ends in a guard. Preserve these failures. [4F-G](next-stage/STAGE_4F_G_BRIEF.md) can investigate brakes independently. Keep [4G](next-stage/STAGE_4G_BRIEF.md) gated on physical contact, validated sensor timing and ground stability. No production selection changed.

## Storage policy • 2027-01-01

Run tools/Storage.cmd preflight before each new engineering request. For read-only work use preflight --dry-run. Follow the [workflow](calibration/CODEX_STORAGE_WORKFLOW.md). The Windows task is disabled in place. There is no recurring worker. Managed completion queues local jobs for the next connected preflight. Preserve local originals and manual controls.

Base 6d514ac23ef91582bf44090cd9cf3e8489c4d32a. No simulator changes. Two passes of 54 storage tests and 31 CTests passed. Offline startup was simulated. Real Toshiba transfer verified five files and repeated with zero bytes. 102/102 pins cached. Report under D:\FlightSimulator\handover\CodexStoragePreflight_20270101_121440_038 and adjacent _Review.zip. The scheduled checks below are historical.

## Stage 4F-D2 • 2027-01-01

Experimental, production unchanged. Base ba8d168a8b6ecc0f0688c16c2fcde1614e19e410, SDK 5ba6beab8067435905efbfacc5d00b39ad6fe8cd. RelWithDebInfo SHA-256 d32d774e94742cbc84b0ef70be383118d6d28c63645deddc1848c1e0707cc6cd. All 31 CTests passed. Managed AUTO output D:\FlightSimulator\calibration-results\VehicleBrakeDynamicsStage4FD2_20270101_111817_021 with adjacent .zip, _Review.zip and _Verification.json. Check [storage](calibration/STORAGE_MANAGEMENT.md) if the volume letter changes. No historical data removed.

Reproduced G at 58% and 65%. Plane rotation +177.248° to −0.0125°, ring +256.963° to +196.356°. Fixed bias alone fails banked path control. B6 (1.6 kg m², 65%) stops straight forward but rotates on reverse and banked maximum stops. B7 couples finite brake and static support, improves distance convergence but misses path and cost targets. Never promote these from a single stopping distance. [Results guide](next-stage/STAGE_4F_D2_BRIEF.md). The original inverted 15 m coast still works with revised inertia. Coarse 10 m overlapping surfaces still inject energy.

The next independent investigation is [4F-F](next-stage/STAGE_4F_F_BRIEF.md), subject to user scope. Preserve the case failures, tested references and legacy defaults. The [Meridian Gate Championship AR1–AR10](gameplay/AIR_RACING_CHAMPIONSHIP.md) is design only under GC9. No ABS, air-race gameplay, feedback migration or ILS work started.

Both releases passed complete CRC, size, entry and SHA-256 checks. Eleven compact 4F-D2 Review members were added to the managed cache. All 102 pins passed the offline check. See [archive inventory](calibration/ARCHIVE_INDEX.csv). Full telemetry requires Toshiba.

Use the verified timing addendum D:\FlightSimulator\benchmarks\VehicleBrakeDynamicsStage4FD2Timing_20270101_120802_535 for CPU and frame timing. The owner reported possible overlapping ADS-B testing in the original runs. Two subsequent matched batches after archive verification gave 35/35 identical non-timing comparisons. Paused frame pacing remained near 60 FPS. Physics median of six medians in microseconds was 17.6 production, 19.6 B6 and 39.25 B7. Do not infer causation or moving FPS.

## Earlier hybrid storage verification • 2027-01-01

Keep the repository, builds, simulator, SDK and original assets on C:. Follow the mandatory preflight policy and use the managed run or start/check/finish workflow for every new batch. AUTO prefers the identity-verified writable Toshiba, otherwise uses C:\Project\FlightSimulatorStorage. Continue offline when capacity and pinned references permit. Cache references with prepare, check --offline baselines, report missing comparisons individually. Budget scratch, raw, archives and temporary copies together. Keep 30 GiB preferred and 20 GiB hard free on C:, 50 GiB maximum workspace, 20 GiB free externally. Run large batches sequentially. Seal closed evidence, queue local jobs for verified one-way sync, keep originals. Preserve the split history, 279 local ZIP backups, unmatched originals and build/storage-migration/20270101_092440_059 restore kit. Never restart bulk migration or replay old cleanup scripts. See [operations](calibration/STORAGE_MANAGEMENT.md).

The logged-in user task was enabled at this earlier checkpoint. Offline AUTO demo HybridStorageDemo_20270101_105839_547 reproduced 780 Original and Loop rows twice, 30 CTests and the EGLL/LXGB, F11, native replay and launch checks passed. 178 files verified on Toshiba, repeat zero bytes. Separate scheduled probe passed. 38 storage tests passed twice. The storage-stage executable was 7a016b88712354ea6f2c407158b2ae12d15cf6a588d313be4562f389c74fe47c. Absence was simulated. Report under C:\Project\FlightSimulatorStorage\handover\HybridStorage_20270101_110810_326. All 91 pinned references cached here. Entire 4F-L releases still need Toshiba. 4F-D2 was still pending at that checkpoint. No physics change in storage work.

## Historical storage migration • 2027-01-01

The owner stopped the long bulk transfer and accepted split storage before 4F-D2. All 279 historical ZIPs remain on C: and have verified D: replicas. The [archive index](calibration/ARCHIVE_INDEX.csv) points to the Toshiba copies. Of 142,185 source files, 3,342 have direct copies and 49,891 more have exact-path members in those ZIPs. Removed 35,758 duplicate CSV/BIN extracts (93,900,694,000 bytes) only after both copies passed verification. 88,952 original paths are local-only. Within that set, 10,317 files (23,629,355,790 bytes) lack any verified external content match. Do not remove them. The D: tree is incomplete. Restore via the kit or read retained C: originals. Do not restart bulk migration without a new request. All 30 CTests, isolated normal launch, unavailable-root launch and EGLL/LXGB smoke tests passed. Physical disconnection was not tested.

Keep the migration records under D:\FlightSimulator\storage-migration\20270101_092440_059. Check historical paths against the restore manifest.

## Stage 4F-L • 2027-01-01

Base 0b0ae4eae0743dfdebb54b224c91f44eb3e5a806, SDK 5ba6beab8067435905efbfacc5d00b39ad6fe8cd. The previous 4F-E executable hash matched. RelWithDebInfo 7a016b88712354ea6f2c407158b2ae12d15cf6a588d313be4562f389c74fe47c passed 30/30 CTests. [Vehicle proving ground](gameplay/VEHICLE_PROVING_GROUND.md) is opt-in at EGLL. The original 15 m loop and 30 m control support full inversion without adhesion. Use 100.8 km/h and 136.8 km/h respectively for repeatable launch conditions with neutral inputs. Contact and impact response remain experimental. Do not carry this solver into ordinary driving or aircraft. Proceed to [4F-D2](next-stage/STAGE_4F_D2_BRIEF.md), then 4F-F.

Evidence in D:\FlightSimulator\calibration-results\VehicleLoopStage4FL_20270101_084147_425 with sibling Full and Review ZIPs. Read EngineeringReport.md, KnownLimitations.md and ArchiveVerification.json. Preserve failed and guarded runs.

### Storage

Follow the current hybrid procedure above.

## Stage 4F-E static support • 2026-12-31

Starting revision 4d56bb2bbb332ed87a5a5ffc59d6ae0277d08a4b includes 4F-A, 4F-D, gameplay and the W0 terrain reference. SDK unchanged at 5ba6beab8067435905efbfacc5d00b39ad6fe8cd. The prior cbac0efcb9b87dca87d443038c839149e35461887eb56bc87df383cab5f4403c passed 28 tests. Final RelWithDebInfo aebe226a8c8d5d1bd61b225e25a5e31d587db94ff1a0865cd5dd25287759c65e passed 29 including StaticSupport. Evidence at build/calibration-results/VehicleStaticFrictionStage4FE_20261231_203237_075 with verified sibling archives. Read EngineeringReport.md and KnownLimitations.md before reuse.

Keep production defaults. The opt-in leaf solver combines a 2D traction disk and bounded brake torque under prescribed normals. With idle engines the 62.5 t A320 moved about 0.11 mm horizontally from 20 to 320 s on a 5° cross-slope. Initial settling, A380 mass sensitivity, iteration limits and contact-order dependence preclude general acceptance. The SR22 can lose nose load before its initial static polygon limit. Harrier structural reactions remain. A wheel-only accelerating platform is a reduced diagnostic. It does not verify live deck contact.

Next investigate [4F-D2](next-stage/STAGE_4F_D2_BRIEF.md) after authorisation, then [4F-F](next-stage/STAGE_4F_F_BRIEF.md). The Audi's ideal 15° hold differs from the finite 58/42 vehicle, which moved at 14°. Do not tune coefficients, disable guards or replace terrain during these studies.

## Stage 4F-D wheel investigation • 2026-12-31

Base commit 1364d1ba170ebe31039fe2a8a66192979925caf2 plus preserved local Stage 4F-A changes. Original image 78f662f8d8b595302a3230d7511b53499e450cc7352911c637a1fb776926488c passed 27 CTests. The new RelWithDebInfo image cbac0efcb9b87dca87d443038c839149e35461887eb56bc87df383cab5f4403c passed 28, including WheelDynamics. No production tyre, brake, feedback or structural selection changed. Use build/calibration-results/VehicleWheelDynamicsStage4FD_20261231_191200_835 for measurements and the two sibling ZIPs. Use a fresh destination for further runs.

At 60 Hz the 15 m/s coast under G ended at 14.998774 m/s with no flagged tyre energy gains. The original gained +0.684107 J/kg. The 60 Hz G ring stop took 108.47 m with 7.515 m RMS and about 257° integrated body yaw rate. It failed both the 0.20 m braking screen and 2% distance convergence screen. In the separate Split65 sensitivity, flat-road rotation fell from 177.25° to about 0.01°. Banked instability remained. Read BrakeStability.md before using any stopping distances. These settings are not production candidates.

All 243 numerical groups matched for each of the two candidate-order comparisons. Across 20 targeted regressions 2544 historical CSVs matched, seven contained timing observations and one SR22 geometry export was a verified row permutation. See GeometryOrder.csv. Measured compatibility includes historical failures. The approved [challenge programme](gameplay/FLIGHT_CHALLENGES.md) is documented only. Investigate static support in isolated [4F-E](next-stage/STAGE_4F_E_BRIEF.md) fixtures after authorisation. Revisit directional stability before any road-model adoption. Joint contact remains [4F-F](next-stage/STAGE_4F_F_BRIEF.md).

## Stage 4F-A investigation • 2026-12-31

**Disposition: experimental only. Structural coupling remains unresolved.** The documentation baseline is committed at `1364d1ba170ebe31039fe2a8a66192979925caf2`. The stage changes are local. SDK HEAD and gitlink remain `5ba6beab8067435905efbfacc5d00b39ad6fe8cd`. Direct, manual engagement, legacy Airbus feedback, original tyres and the assigned-mass stop are unchanged in normal operation.

The revised MSVC 14.52.37025 x64 / Qt 6.11.3 Ninja RelWithDebInfo image is `C:\Project\GIT\FlightSimulator\build\perf-relwithdebinfo\FlightSimulator.exe`, SHA-256 `78f662f8d8b595302a3230d7511b53499e450cc7352911c637a1fb776926488c`. All 27 CTests passed. The earlier 4F-C executable is preserved as Accepted.exe in the new run directory. Read `C:\Project\GIT\FlightSimulator\build\calibration-results\StructuralContactStage4FA_20261231_171344_247\EngineeringReport.md`, ImpactTimeline.html, CandidateScreens.csv and ArchiveVerification.json. Full and Review ZIPs are siblings of the directory. Never rerun into that directory.

The 350 t reference reproduced the 46.15 s interval. The applied moment discrepancy is real. A fully delivered normal impulse closes the isolated point. Joint hard stops with the existing combined limiter (K) left up to 3.901 m/s inward. Splitting impact from continuous torque limiting (D) reduced the 350 t 60 Hz depression from .209 to .126 m and clusters from nine to five. Across rates impulse spread was 29.87%. D reached 110.47 g at 300 t and 120 Hz. Bounded recovery P reached 120.40 g at 300 t and 240 Hz. No production promotion. Corrected R/D/K/P runs observed 933,289 leaves and all 296 repeat CSVs matched. RejectedTrial used a wrong 400 t speed and admitted internal separator stops above the transmission gate. Do not use those runs as controls.

The final 61-job regression plan produced 6888 exact historical CSV matches, 21 timing files and one SR22 geometry row permutation across 6910 comparisons, plus 294 exact A/C/H control matches. See GeometryOrdering.csv for the retained 4D raw comparison and intermediate hash chain. All 50 ground comparisons matched, including the inherited Audi energy defect. The Windows test used scripted camera, recording and replay controls. The ten encoded clips show ride views. Strike/Measurement.png is a separate banked fixture, not a historical impact frame.

Next, seek explicit scope for [4F-D](next-stage/STAGE_4F_D_BRIEF.md) in isolated wheel fixtures. Do not depend on the experimental structural solver. Before combined production use, revisit compliant gear and structural coupling, severe light-mass strikes, moving support sign, work accounting and rate sensitivity. Feedback migration, recovery tuning and ILS remain deferred. Ground overlays are last-branch projections. Windows tests were scripted. Human and hardware validation remain separate.

## Archived 4F-C handover and pre-4F-A plan

The following records the state before the documentation commit and the 4F-A investigation. References to uncommitted documentation, the next task and the installed executable below are historical.

Updated 2026-12-31 16:40:26, development machine local time. Start here after [AGENTS.md](../AGENTS.md). This file is the first maintenance target at each engineering handoff. Check live Git state again before changing anything.

```text
Latest completed stage:
Stage 4F-C — Tyre-force consistency and passivity investigation.

Next stage:
Stage 4F-A — Coupled structural-contact impulse investigation.

Production tyre solver:
Existing implementation retained.

Experimental coupled tyre solver:
Diagnostic-only.

Production Airbus feedback:
Legacy-compatible measurement retained pending migration.

Stage 5 ILS:
Deferred pending core physics and recovery validation.
```

## Workspace and provenance

The Windows desktop project at `C:\Project\GIT\FlightSimulator` combines aircraft simulation and ground vehicle dynamics. Current vehicles are the Airbus A320, Airbus A380, Cirrus SR22, Harrier and Audi A8. Heathrow and Gibraltar are the two main airport fixtures. The banked circular runway is an experiment. Read [context](PROJECT_CONTEXT.md) for the scope of the evidence. All results describe the simulator.

The documentation pass started on master at `47a9da4f8410ef2634de9d61026cefb510b667ed` with no staged, unstaged or untracked changes reported. The preceding production commit was `9ffc7ea`. Together they separate the 4F-C diagnostic and experimental code from validation and reporting. Historical pre-commit reports describe the earlier worktree at test time. The SDK checkout at `C:\Project\GIT\FlightSimulator\sdk` was clean and matched the recorded gitlink `5ba6beab8067435905efbfacc5d00b39ad6fe8cd`. This handover adds uncommitted AGENTS.md and docs for continuity and ignored build\handover materials for independent review. There was no pre-existing user diff to reconcile. Preserve any later edits. An independent clone cannot see uncommitted documents or this machine's ignored evidence.

The latest checked RelWithDebInfo build is `C:\Project\GIT\FlightSimulator\build\perf-relwithdebinfo\FlightSimulator.exe`, C++17 with Visual Studio 18 Community MSVC 14.52.37025 x64, Qt 6.11.3 msvc2022_64, CMake and Ninja. Its independently read SHA-256 is `5a0aafdd7c987364b4f62d0e72ba49a13ca9eea985d112fadd08110643af9fb4`, matching 4F-C's final executable record. CTestFinal.log reports 26 of 26 passed in 6.43 seconds. These are prior build and test results. This documentation task ran no new physics or application tests. See [build instructions](BUILD_AND_TEST.md) and [test inventory](calibration/TEST_INVENTORY.md).

## Evidence to open first

The following are absolute local paths. Use the matching working directory for CSVs and the [archive index](calibration/ARCHIVE_INDEX.csv) to confirm paths and hashes before selective restoration. These paths are machine-local, so transfer the evidence separately if the next session runs elsewhere.

- `C:\Project\GIT\FlightSimulator\build\calibration-results\AirbusStage4EForceCacheMeasurement_20261231_120540_888\EngineeringReport.md`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\AirbusStage4EForceCacheMeasurement_20261231_120540_888.zip`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\AirbusStage4EForceCacheMeasurement_20261231_120540_888_Review.zip`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\AirbusStage4FStructuralContact_20261231_130331_050\EngineeringReport.md`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\AirbusStage4FStructuralContact_20261231_130331_050.zip`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\AirbusStage4FStructuralContact_20261231_130331_050_Review.zip`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\CircularRunwayStage4FB_20261231_135547_432\EngineeringReport.md`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\CircularRunwayStage4FB_20261231_135547_432.zip`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\CircularRunwayStage4FB_20261231_135547_432_Review.zip`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\VehicleWheelPhysicsStage4FC_20261231_151009_094\EngineeringReport.md`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\VehicleWheelPhysicsStage4FC_20261231_151009_094.zip`
- `C:\Project\GIT\FlightSimulator\build\calibration-results\VehicleWheelPhysicsStage4FC_20261231_151009_094_Review.zip`

The [calibration history](calibration/CALIBRATION_HISTORY.md) maps older runs to reports. Begin with ExecutiveSummary and EngineeringReport. For 4F read Impact.json and the angular balance, geometry audit and candidate comparison. For 4F-C inspect RegressionReview, ExecutableIdentity, EnergyAccounting, BrakingTimestepAnalysis, WheelExplorer and the retained failed attempts. Preserve CTestFinal.log, the reference launch inputs, raw per-leaf data and the original control files. Review ZIPs omit data. A missing extracted CSV is not evidence that a run never occurred.

## Current technical position

QtGameLoop and QtSimulatorWindow service input, simulation and rendering. Live controls reach vehicle-specific allocation, force generators and actual dynamics. A parent update can contain several integration leaves. Force stacks restore accumulated loads while state continues to advance. Recording occurs after the completed sample and before painting. Replay supplies historical state. Never allow live assistance to drive a replayed body. The [architecture](ARCHITECTURE.md) explains ownership and two prior lifetime failures. Check the [source map](SOURCE_CODE_MAP.md) against the current revision.

Keep body right/up/forward as +X/+Y/−Z. Transform vectors with the correct orientation at the sample time. Positions also need translation. Subtract CG once for an application arm. Earth-centred Y is not local vertical. Distinguish support normals from radial up. Use air-relative motion for aerodynamic forces and ground-relative motion for drift. Check [frames](physics/COORDINATE_SYSTEMS.md) and [integration](physics/RIGID_BODY_DYNAMICS.md) before interpreting the old A380 evidence.

The ordinary Airbus law defaults to Direct. Normal Law, automatic trim, flare, independent aileron allocation and automation require their own settings. Verify saved preferences on the actual vehicle. AP and A/THR have separate ownership. Keep Stage 4 FCU, advisory flight director and truthful annunciation intact. The 4B, 4C and 4D longitudinal experiments remain off in the baseline. Optional energy coordination, filtering and pressure reserve are not recovery guarantees. A deliberate AP disconnect leaves manual flight with independent thrust control. Under low dynamic pressure an unfavourable retained stabiliser and engine nose-up moment can defeat unloading. Neither type met the sustained recovery requirement. Do not automatically reconnect guidance or raise limits.

Stage 4E fixed reporting of the frame and timing of completed loads. Production Normal Law retains legacy feedback. At the historical A380 impact, legacy 36.160 g, corrected final branch 40.553 g and corrected interval end 15.128 g describe different readings of the same integration. A direct closed-loop replacement caused a severe 500 t bounce and an A320 clearance termination. Keep feedback migration and gain decisions out of the structural experiment.

## Findings from the last two stages

4F-B brought circular runway containment, diagonal and normal calculations into the same frame as the drawn mesh. The corrected central 54 m/s clockwise drive achieved 1.066 laps at .146 m radial RMS. The geometry improvement did not make a rectangular grip envelope passive. The aircraft ring tests are limited by ground behaviour, structural loads and spatial guards.

4F-C retained the ordinary Audi force and wheel update. A 60 Hz unpowered level coast added .684 J/kg in the expanded estimate. Diagnostic model 5 gave −.009 J/kg. Reference peak combined grip reached 141.42% compared with 100% in the trial. On the ring, 5394 positive contact updates fell to zero. The choice of energy boundary matters. The older 60 Hz body proxy showed +1.049 J/kg where the expanded estimate showed −1.018 J/kg. A 30 Hz gain remained. Inspect individual contact work even when a total is negative.

One historical 240 Hz braking anomaly had a separate input cause. Calling applyBrakes repeatedly cleared steering on every parent step. With one leaf there was no later evaluation to restore it. Keep that fixture as a negative control. Apply the persistent switch once at two seconds in the corrected trial. Reference radial RMS changed from 1.04127 to .04975 m. Model 5 delivered .28474 m against a .20 m screen and increased stopping distance from 77.26 to 103.58 m. Its ideal brake lock, estimated wheel inertia and local proxy mass do not resolve finite brake torque or full suspension work. Do not promote this model. See [wheel audit](physics/WHEEL_AND_SUSPENSION.md) and [energy ledger](physics/ENERGY_AND_MOMENTUM.md).

The aircraft tyre calculation is separate. Finite lateral slip produces support on a bank, explaining much of the conventional aircraft parking creep. A320 predicted .10824 m/s versus .10832 observed. Harrier underside support confounds this comparison. SR22 steep gradients can unload the nose. Use these as distinct regressions. Harrier Stage 5 remains the default assistance path. Stage 9 supplies the current ground reference. Full Harrier transitions remain unvalidated.

The final evidence includes 410 primary cases, 631 supplementary lab cases and 313 historical circular trajectories. All 28 deterministic pairs and 669 reversed-order comparisons matched. Among 7204 historical comparisons, 7182 were exact, 21 were timing outputs and one was equivalent SR22 geometry row ordering. The extra LabFC harness has its own binary. Final production regression used the identified simulator and a 61-command plan. Preserve this distinction. Scripted live and replay checks are separate from human driving, flight or physical joystick validation.

## What the next investigation must establish

Read the [4F-A brief](next-stage/STAGE_4F_A_BRIEF.md) before proposing any change. Wait for explicit implementation instructions. Stage 4F-A follows 4F-C despite the identifiers. Reproduce the 350 t engine_under_pod_1 event at 46.15 s and distinguish the measured normal closure from the plotted gap. The separator displacement and global height offset are separate from the actual rendered skin. Inspect all loaded structural and wheel contacts in the same leaf.

The off-centre reaction contributes a real linear impulse. The body solver caps the entire summed torque when any component crosses its threshold. The 19.448 MN m s raw angular impulse was reduced to about 1.207 MN m s applied. An isolated effective mass assumes the corresponding angular response is available. Replacing assigned mass alone worsened depression. Relaxing the stop further increased recurrent strikes. Neither candidate addresses the coupled residual. Compare per-contact and accumulated impulses, changing attitude, gyroscopic balance, support work and missing energy terms. Require timestep and ordering controls and keep unsuccessful trajectories. No solver is preselected.

## Preservation and continuation

The calibration directory has exceeded 60 GB. The inventory includes 100 ZIPs totalling nearly 48 GB. Twelve concurrent historical batches encountered storage exhaustion. Use serial jobs and stream hashes where possible. Preserve existing ZIPs and check extracted dependencies before any separately authorised cleanup. The [storage guide](calibration/STORAGE_MANAGEMENT.md) describes restoration and verification.

Follow the [roadmap](DEVELOPMENT_ROADMAP.md). Finite braking and wheel inertia follow structural investigation, then static support, corrected feedback, longitudinal recovery and presentation stalls. ILS and later automation, other aircraft, worldwide scenery and the future racing application stay separate. Do not change physical calibration, existing guards, user controls, recording compatibility, SDK or external assets incidentally. Do not stage, commit or push without instruction.

At completion refresh this file, [decisions](ENGINEERING_DECISIONS.md), [issues](KNOWN_ISSUES.md), baselines, history, archive index and affected specialist pages. Record failed and rejected work along with accepted behaviour and actual executable identity. A new session should be able to explain the next step without reconstructing a private conversation.

## Evidence gaps to keep visible

The A380 heavy parking investigation has Verification.md and local logs but no standalone paired ZIP in this inventory. Its 500 t flat-plane takeoff exceeded the old 45-second observation window. Do not treat that as an airport placement check. The trim-phase and flare validation sets have Review archives without corresponding Full ZIPs here. Keep those extracted working directories. Earlier reports do not always identify a final executable unambiguously. [Asset locations](ASSET_LOCATIONS.md) records the actual tracker path and an unresolved Folkestone scene. No new calibration or import is implied by this inventory.
