# Open issues by investigation order

## Stage 4G-C2 • 2027-01-02

A320 open trailing contour, A380 tail registration, unvalidated load distributions, SR22 slow spiral sensitivity and Airbus withdrawal failures remain. The section tab samples neutral geometry. Picking covers physical quads only. Selecting a live profile requires explicit rollback before ordinary flight. See [equilibrium and laboratory guide](physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

See [geometry and wind tunnel](physics/GEOMETRY_STUDY.md). A320 mesh chord sign differs from the physics. A380 registration differs by metres locally. SR22 reached nearly 60° bank and crossed the clearance guard in an open-loop cruise perturbation.


## Stage 4G-B • 2027-01-02

A320 meets clearance guard after recovery. A380 G6 can pass the final band then climb outside it. A commanded T1 rate does not establish independent leaves in the standalone 60 Hz withdrawal runner. Inspect actual last_dt and leaves. See [4G-B](systems/LONGITUDINAL_RECOVERY.md).


## Stage 4G experimental review

F4 improves banked tracking but fails sustained A320 withdrawal. F5 adds delay without curing the primary guard. A380 300 s F4 ends 0.645 kt below VLS. Flight control can lose measurement eligibility around contact. Investigate recovery separately from [contact transitions and MAX_FORCE](next-stage/STAGE_4F_K3B_BRIEF.md).

## 4F-K3A experimental review

[Mechanical findings](physics/CONTACT_ARCHITECTURE.md). Whole-flight energy remains open. First common pod solve already exceeds the provisional domain. SR22 near-null modes, Harrier body interference, asymmetric bump exhaustion and wrong-road contact remain unresolved. Do not infer safety from scripted completion.

## SDK-M1 review

FlightSimulator pins the published 3x3 correction. Older tracker gitlinks retain the original method. Singular fallback changes, poorly conditioned results can lose precision, [SDK-M2](next-stage/SDK_M2_BRIEF.md) will investigate the separate 4x4 absolute cutoff. No visual defect has been attributed to it. Android rollout unverified.

## Stage 4F-K3 review

K3 B3 350 t extra normal demand reaches 554 mm at 960 Hz. Neither material deformation nor damage capacity is known. The 180 Hz B3 path misses the later pod hit and reversing rows changes state. SR22 still exhausts 48 passes. Harrier tail support remains. See [follow-up](next-stage/STAGE_4F_K3A_BRIEF.md).

## 4F-K2 open risks

Fixed-rate tick identity applies to identical prescribed inputs. Device polling, immediate commands, pause boundaries, real-time weather, camera smoothing, omitted articulated pose channels and replay cadence need further tests. A 32-tick budget can build debt. F11 leaves aggregate multiple bodies. Never infer force convergence from identical tick count. Physical contact remains rate sensitive. SR22 fitted starts still exhaust the static solver. Harrier tail and rear-body support contaminates wheel-only interpretations. Keep K1 torque and force safeguards through [K3 review](next-stage/STAGE_4F_K3_BRIEF.md).

## 4F-K1 retained risks

R0 gains rotational energy. Switching to R3 alters clipped impacts and jump landing. K0 still has the SDK inverse defect. Checked inertia protects the pair, not arbitrary file loading. Crosswind Harrier contact divergence after landing changes peak attitude error by 0.026° without changing pass flags. Preserve legacy guards, failed flight cases and [K3 constraints](next-stage/STAGE_4F_K3_BRIEF.md).

## 4F-J2

High load after bottoming, 128-iteration exhaustion, surface replacement work and angular drift remain open. The 500 t B2 bounce reaches 52.61 g. Keep [finite travel](physics/MECHANICAL_TRAVEL.md) disabled in production.

|Priority and owner stage|Reproduction and risk|Evidence required for closure|
|---|---|---|
|Blocking 4F-A|350 t A380 off-centre pod impact at 46.15 s. Net torque clipping suppresses rotation while translation survives. Concurrent wheel and other anchors matter. Split trial D closed individual active stops but reached 110.47 g at 300 t / 120 Hz. Recovery P reached 120.40 g at 300 t / 240 Hz. The 350 t D normal impulse spread is 29.87%.|[Impulse brief](next-stage/STAGE_4F_A_BRIEF.md), bounded penetration, passivity, momentum and rate/order convergence.|
|High 4F-D|Audi square grip reaches 141.42%. Unpowered level coast gains .684 J/kg. Repeated brake activation also clears steering. Coupled trial drifts .285 m.|Finite torque and inertia, rolling and locked tests, full work ledger.|
|High 4F-E|Finite lateral slip causes parking creep. Harrier underside reactions and SR22 nose unloading invalidate tyre-only interpretation.|Static feasibility, release, incline and bank support checks.|
|Blocking 4G|Legacy load is frame-inconsistent. Closed-loop corrected variants can worsen 500 t bounce and A320 clearance.|Controlled migration with measured acquisition, filtering and protection authority.|
|Blocking 4G-B|Both Airbus types fail sustained recovery following deliberate withdrawal. Reserve cannot guarantee energy. A380 may remain near VLS.|Extended unassisted trajectories with final settled interval and no repeated departure.|
|4H|Presentation stalls and slow cockpit reports vary across setups.|Matched CPU, GPU, instrument and presentation traces.|
|Before automatic landing validation|Both scripted A380 Heathrow runs touched down nose gear first with the accepted gains. The nose loaded about 0.50 s before the mains with flare off and 0.52 s before them with flare on.|Investigate contact order using matched pilot inputs, terrain and gear support geometry before validating automatic landing.|
|Other vehicles|Harrier full transition unvalidated. SR22 low-speed trim incomplete. Moving support sign unverified.|Independent initial equilibrium, authority and contact tests.|
|Environment and evidence|Live METAR, human piloting, physical devices and broad airport placement are incompletely verified. Historical archives reside outside Git.|Separate scripted checks from device or user results. Restore evidence selectively.|
|Data provenance|Tracker path differs from supplied spelling. Folkestone asset unresolved. Commercial rights incomplete.|[Asset audit](ASSET_LOCATIONS.md) before import.|

Stage 5 ILS, automatic approach and landing are deferred. A working indication or retained failure trajectory does not clear those gates.

## A380 Heathrow flare evidence

See `build/calibration-results/A380FlareResponseRefinement_20261228_210713_242/EngineeringReport.md` and its 60 Hz wheel-load traces in `Visual/Heathrow/FlareOff_LiveContacts.csv` and `Visual/Heathrow/FlareOn_LiveContacts.csv`. The running simulator used Heathrow terrain and support geometry. Keep those observations separate from the isolated flat-runway comparisons, where contact order varied with the fixture and pilot inputs. The Heathrow pair alone cannot establish the cause.

## Stage 4F-D wheel results

The production Audi still gains 0.684 J/kg on the 60 Hz neutral coast. Experimental G removes that gain but at full circular braking records 7.515 m ten-second RMS and 4.66% stopping-distance spread. Other work remains unclosed. The provisional 2 kg m² inertia and 58/42 brake distribution lack vehicle-specific measurements. Existing aircraft creep, SR22 nose unloading, Harrier underside support and severe A380 dynamic strikes remain open. Do not merge this experiment with the split structural solver.

## 4F-E limits and W1 follow-up

The 48-pass experimental static solver often reaches its limit. Endpoint patch closure does not establish a static chassis. A380 settling, SR22 pitch guards, Harrier underside support and Audi longitudinal release below 15° need separate analysis. The carrier reports an angular term but its shown provider does not supply full translation. Structural and wheel consumers differ in their velocity signs. Midpoint brake work is a signed diagnostic, with one small negative Audi cycle integral. No production promotion.

Terrain W0 is complete. W1 must investigate leading void interpolation at column −1 and 1199 versus 1200 HGT intervals separately from the mathematical test slopes.

## 4F-L • laboratory boundaries

The coarse 10 m crossing can engage a later layer and trigger the penetration guard. The 50 m nominal run leaves an edge. Even a completed loop can be followed by departure from the narrow exit. Body points and per-leaf tests can miss fast edge strikes. Impact load, work residual and marginal detachment depend on step size. Free-view exports and the fixed views can lose sight of the car. Use Loop side for inversion. No deformable chassis or guarantee of continuous collision detection. Keep experiments isolated.

## Hybrid workspace

Simulated interruptions and real automatic upload passed. Physical removal and restart during writes remain unverified. Uncached 4F-L media and complete releases still require Toshiba. Eleven compact 4F-D2 references are pinned. Recheck before dependent comparisons. Check [recovery](calibration/STORAGE_MANAGEMENT.md) for interrupted jobs.

## 4F-D2 open defects

Bank lock and reverse yaw, B6 parking drift, B7 cost and residual path loss, unclosed carrier angular reaction, unknown assembly inertia and missing signed work remain open. F2_100 changes face and gains about 279 kJ even after the inertia change. A ramp landing can precede structural intervention or termination. Use [4F-F boundaries](next-stage/STAGE_4F_F_BRIEF.md).

## 4F-F • Open contact defects

Iterations can exhaust even in quiet redundant support. An abrupt support height step can insert elastic energy. A380 strike timing and severity vary by leaf schedule. The swept face filter reduces wrong-road energy but leaves a large residual. The 48 m/s sequence trips a guard. Keep SR22 nose unloading and Harrier underside interactions as failures. See [contact architecture](physics/CONTACT_ARCHITECTURE.md).

## 4F-G • unresolved braking risks

B7 four-channel control can remove lock while still losing the lane. Its fixed-split emergency bank stop spans 103.15–105.47 m in controlled leaf tests. E5 misses the full 0.20 m RMS target at 20 m/s and departs badly at 60 m/s. Some low-speed slope locks persist. Fastest-wheel estimation is unreliable under common slip, the deceleration bound can retain a stale sign, and the E5 prior is not general surface estimation. The flat numerical fixture may display the elevated ring overhead. The F11 study uses its own child, not real-time pedal control. No ABS fields in historical BIN. Retain partial energy and contact-order limits.

## 4F-H unresolved numerical effects

Body Euler rate integration adds 0.060591 J to a 5.0225 J free top in 10 s at 150 Hz. Normalisation does not prevent phase drift. The SDK inverse uses an absolute float-epsilon determinant branch even for doubles (diag 0.003, 0.004, 0.006 fails). The A380 stop loses angular impulse to the limiter. The world-momentum trial tracks the delivered impulse but cannot resolve the stop or recover discarded torque.

## 4F-H2 remaining issues

M0 retains the absolute determinant defect. M1/M2 correct it inside selected simulator operations. M2 differs in full bounce response. The component-triggered moment limit clips even in some Airbus calibration runs. ForceGenerator applies a const_cast to its argument. Caller aliasing and mutation need a separate compatibility audit. Zero hits on one batch do not prove a guard redundant.


## Stage 4F-I update

The 4F-I rig still caps once on each 180 Hz drop with paired constraints. Audi stop force scales with frequency. The SR22 nose unloads on positive grades before the initial geometry estimate. Preserve A380 torque saturation and guarded go-around cases.

## Stage 4F-J review

A380 300 t remains guarded. 350 t L3 has two capped solves, up to 1.528 m computed wheel depth versus 0.41 m authored stroke and strong schedule sensitivity. A320 62.5 t bounce increases from 21.17 to 55.75 g. SR22 placement affects tipping. Harrier hull support persists. The revised 48 m/s Audi landing still overturns. Do not remove production clipping.

### K3 Audi presentation addendum

Audi whole-car judder unresolved. K3 corrected a repeatable wheel phase defect. Historical recording playback retains the old phase. Both special recording-only probes timed out on close. Stock capture succeeded with transient debt. No device attribution.
