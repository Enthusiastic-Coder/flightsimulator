# Decision register

## Stage 4G-C2 • 2027-01-02

C overall. Accept isolated six-axis diagnostics with limitations. Reject production promotion of the combined profile. Two methods reproduce an A320 registration gap, but neither establishes a real wing angle. No visual mesh edits. See [equilibrium and laboratory guide](physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

Review [geometry and wind tunnel](physics/GEOMETRY_STUDY.md). Production remains K2/M2, simulator inversion, R0/T0/F0, Direct and manual engagement with existing guards. No offsets promoted. SDK-M1 retained, SDK-M2 diagnostic only. B for frozen diagnostics. C for physical calibration. D for permanent offsets based on pitch alone.


## Stage 4G-B • 2027-01-02

Withhold F4 controller promotion. Preserving every existing protection and a positive final VLS margin did not prevent large vertical excursions. Retain [G2–G8](systems/LONGITUDINAL_RECOVERY.md) for opt-in comparison. Require an extended holdout alongside the historical 30 s terminal band.


## Stage 4G experimental review

Retain F0 and unchanged gains. Compare F4 as a CG sensor reference. The A320 clearance guard and A380 negative terminal speed margin veto controller promotion. Do not use withheld contact signals to infer reduced impact. Defer physical clipping retirement to [4F-K3B](next-stage/STAGE_4F_K3B_BRIEF.md).

## 4F-K3A experimental review

[Mechanical findings](physics/CONTACT_ARCHITECTURE.md). Keep the Schur tyre/brake block and midpoint discrete gradient opt-in. Accept isolated work identities. Reject extrapolating B3/B4 demand to structural capacity. An identical prefix, not avoidance on a different trajectory, is required for the pod comparison. Retain safeguards.

## SDK-M1 review

Reject the absolute determinant cutoff. Use scaled pivoting, TryInverse and unchanged-on-failure output. Inverse returns zero on failure. Keep physical validity rules in the simulator. Adopt the published [SDK-M1](next-stage/SDK_M1_BRIEF.md) in FlightSimulator only. Review [SDK-M2](next-stage/SDK_M2_BRIEF.md) separately after 4H because rendering consumers use 4x4 inverses.

## Stage 4F-K3 review

Keep clipped production controls reproducible. Independent angular clipping removes 97.057% at the sampled pod peak. B3/B4 use the experimental split route only. Do not remove force, torque or angular-speed safeguards until invalid states fail safely and full energy, deformation, solver and flight screens pass. R5 remains a conservation reference.

## 4F-K2 • retain variable T0 in production

Independent integer credit and short-arc pose interpolation are useful opt-in experiments. The old 720000-unit laboratory base cannot exactly divide 165 FPS. Use cumulative nanosecond boundaries for schedule tests. The fixed 180 Hz reference matches the common 60 Hz parent subdivision count. It changes parent work cadence. The paired rolling and brake update cleared all 10980 limit hits on the 61 s joint parking rig but left normal and severe energy errors near −448 and −3343 J. Keep the existing rotational integrator, safeguards, contact and placement. See [timing](physics/SUSPENSION_TIMING.md).

## Stage 4F-K1 • promote checked GLM independently

Choose outcome B, M2/R0/T0. Double GLM with explicit adapters and checked inversion corrected the small-tensor trajectory from 155.334° error to 2.678° at 150 Hz. M1 also repairs the inverse. M0 remains rollback. One normalisation and Hamilton frame transforms preserve sensitive impact arithmetic better than the H2 GLM path. Keep R3 opt-in despite its smooth accuracy. The A380 peak changes from 36.16 to 24.99 g and Audi Sequence38 ends with up component 0.210 instead of 1.000. R4/R5 do not restore that landing. No hybrid, retune or limiter removal. See [K3](next-stage/STAGE_4F_K3_BRIEF.md).

## 4F-J2 decision

Accept bounded potential and isolated stop mechanics for research. Reject B1 and withhold B2 integration. Preserve all limiter and production paths. See [measured limits](physics/MECHANICAL_TRAVEL.md).

Read [history](calibration/CALIBRATION_HISTORY.md) for dated supporting reports and [rejections](calibration/REJECTED_CANDIDATES.md) before reopening an alternative.

|Scope|Disposition and reason|Revisit when|
|---|---|---|
|Flight dynamics|Keep production force generators, actuator limits and six DOF integration authoritative. Isolated trim and flow analysis use copies to protect live state.|Independent calibration demonstrates a specific defect.|
|Mass audit|Keep authored tensors and scalar loading references. Correct frame-consistent CG moment arm. Component estimates lack validation.|Independent payload and inertia evidence exists.|
|Airbus|Direct remains factory default. Single explicit AP and independent A/THR feed existing laws. Keep Stage 4 split layout, shared FCU/F11 and read-only FD.|After feedback and sustained recovery are resolved.|
|SR22|Preserve governor, reaction torque, axial wake and manual bias. Keep unsolved approach cases.|Stage 3 interaction work.|
|Harrier|Retain Stage 5 default with optional assistance. Accept 8B reference release and Stage 9 support revisions. Transition completion remains open.|Reproducible equilibrium-to-equilibrium demonstrations.|
|Wind and replay|Use world-position and simulation-time sampling. v8 stores CG wind. No decorative automation reconstruction.|Explicit schema migration with compatibility tests.|
|4B–D|Keep optional. Reduced peaks and better late throttle do not meet sustained recovery criteria.|4G-B after feedback testing.|
|4E|Publish corrected loads while preserving legacy controller input. Closed-loop changes introduced clearance and rebound failures.|4G after contact validation.|
|4F|Keep existing stop law and diagnostic comparators. Net torque clipping and simultaneous reactions break isolated mass reasoning.|4F-A tested below.|
|4F-A|Keep the production stop and guard. Accept the isolated response derivation and streamed audit. Reject K, D and P for production. K clips collision moment. D and P show large light-aircraft strikes and timestep sensitivity.|Require joint compliant support, complete work and improved rate convergence. Independent 4F-D studies may proceed separately.|
|4F-B|Accept mesh and normal alignment. Improved radial tracking does not clear tyre energy or aircraft operations.|Preserve ring as a control fixture.|
|4F-C|Accept diagnostics and one-shot brake protocol. Keep reference tyre in ordinary driving. Model 5 fails drift and lacks finite torque.|4F-D then 4F-E.|
|Performance|Keep cached display textures and on-demand owned GL queries. Paused timing cannot diagnose intermittent presentation stalls.|4H matched instrumentation.|

## Stage 4F-D wheel results

Keep the original wheels and 4F-A structural settings in ordinary operation. The opt-in Audi C/D proposals exceed the disk, E can still generate local work, and F/G lose the prescribed braking line. Accept the finite axle and local work checks as laboratory evidence. Keep 4F-E independent of any assumption that G is a validated road tyre. Reconcile suspension, wheel and body wrench in [4F-F](next-stage/STAGE_4F_F_BRIEF.md).

## 4F-E decision • bounded static support

Keep the established tyre paths, structure, torque limiter and controls. In calibration solve the accumulated longitudinal/lateral impulse in the actual tangent mass metric with a bounded brake coordinate, prescribed suspension normals and no chassis lock. A zero patch velocity does not imply zero wheel speed. Use the same coefficient on both sides of breakaway. The isolated equilibrium results are encouraging. Order, solver tolerance, transient work and nose unloading remain unresolved. Inspect [4F-D2](next-stage/STAGE_4F_D2_BRIEF.md) before 4F-F.

## 4F-L • oriented road contact

Preserve the authored RingRoad instead of fitting an ideal circle to its samples. Use identical planar strips for display and gated 3D contact. Query from each Audi suspension along its own axis. Allow detachment. The new jump, 30 m controls and unilateral penalty response remain diagnostic. Keep 4F-D and 4F-E opt-in and retain production ground, gravity and torque limiting. A clean loop does not validate impact handling.

## Offline calibration • 2027-01-01

Run foreground [Codex preflight](calibration/CODEX_STORAGE_WORKFLOW.md) for each engineering task. Leave Windows scheduling disabled to avoid recurring polling. Adopt [one-way verified replication](calibration/STORAGE_MANAGEMENT.md) for completed managed local jobs. Keep independent originals and a bounded revision-keyed comparison cache. A persistent job ledger allows retries without junctions, application hooks or a full historical mirror. Direct external jobs still require separate backups.

## 4F-D2 experimental decision

Keep legacy defaults. Adopt the finite spin balance for isolated research. Use 1.6 kg m² as a provisional Audi component estimate with 1.1–2.3 sensitivity. Reject half spring mass as measured spin inertia. Carry 65/35 as a forward plane comparator only. B7 improves distance convergence but misses the banked path and cost gates. See [results](next-stage/STAGE_4F_D2_BRIEF.md).

## 4F-F • Separate contact reactions

Accept the frozen impulse identities in [contact architecture](physics/CONTACT_ARCHITECTURE.md). Preserve the general torque limiter. Route only experimental contact angular impulse separately. Reject production activation while angular transport, penetration, simultaneous support and energy closure remain unresolved.

## 4F-G • reserve steering capacity separately

Keep the original wheel path and null controller. Select the finite actuator independently of modulation on B6/B7. Positive braking slip in either direction uses sign(V)(V−Rω)/max(1,|V|). Each wheel has finite torque and uses the original friction disk. No ideal peak can be inferred from the frozen impulse plateau. E5 manages the requested budget from geometry and a fixed prior. Its best observed central-lane result required no releases. Keep the 65/35 flat comparator, no global bias or production ABS selection. See [braking study](next-stage/STAGE_4F_G_BRIEF.md).

## 4F-H numerical decision

Retain R0. Compare R3 for smooth phase, R4 for free invariants and R5 for delivered world impulses. A single sampled moment cannot represent four force evaluations. R3 has no corresponding fourth-order guarantee across switching loads. Reject R7 as a cure for Euler energy growth. Retain custom types, test a scale-aware inverse separately before considering any GLM migration.

## 4F-H2 backend selection

Use M0/R0 for production compatibility. M1 and M2 share the scale-aware inversion policy. Reject unconditional GLM rollout while changes to pre-impact state alter A380 clip counts. No guard removal or rotation algorithm promotion. See [maths policy](physics/PHYSICS_MATHEMATICS.md).


## Stage 4F-I update

Carry T1 180 Hz forward as a matched reference. Retain T2 180/360 Hz and constrained brake pairing as experimental. Preserve production nesting and clipping. Neither higher rates nor better parking convergence remove the geometry energy jump.

## Stage 4F-J review

Validate impulse delivery separately from free rotation and geometric support. Accept isolated inertial kick tests. Keep L2, L3 and hard road stops experimental. Preserve M0/R0/T0 and all historical safeguards. A single frozen uncapped wrench over-rebounds, and reduction of pod penetration hides substantial gear compression. No promotion by peak g.

### K3 Audi presentation addendum

Correct Audi spin wrap and wheel pose alignment at draw time only. Preserve raw simulation and native data. Do not promote timing policy from a short arc.
