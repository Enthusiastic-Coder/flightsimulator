# SDK-M2 — Shared Matrix4x4 Inversion, Numerical Robustness and Consumer Compatibility

## 4F-K3A experimental review

Diagnostic only. Ordinary observed ADS-B aircraft and TfL bus rendering appears correct. No active failure from Matrix4x4 determinant policy has been established. First identify transformations actually affected, measure performance and test consumer compatibility. Do not automatically replace or modify Matrix4x4.

Provisional independent investigation after Stage 4H and before Stage 5 and major rendering-dependent work, subject to review. [SDK-M1](SDK_M1_BRIEF.md) corrected Matrix3x3 only. Keep this task independent of [GLM-M1](GLM_M1_BRIEF.md).

## Establish the baseline

At SDK commit `21df28312e653a528f9aac5ddda1678b914eb5f9`, inspect `include/jibbs/matrix/Matrix4x4.h` near line 100. Audit the determinant expansion, cofactor layout, division, scalar epsilon comparison and default return on failure. Uniform scaling multiplies a 4×4 determinant by the fourth power of the scale. A small absolute determinant alone cannot establish singularity. No visible application defect has been attributed to this test.

Trace float and double instantiations, storage, handedness, multiplication order, transpose and homogeneous divide conventions in each independently pinned consumer. Check direct calls and wrappers including normal matrices produced by truncating the inverse-transpose of a 4×4 model-view matrix. Record application and SDK revisions, enabled targets, shader interfaces and existing failure handling before changes.

## Numerical and performance investigation

1. Predeclare condition-aware tolerances for each scalar. Include general invertible, singular, nearly singular, nonfinite and extreme-scale cases. Compare both inverse products, relative error, conditioning and scaled backward error with independent analytical inverses and high-precision solves. Include seeded holdouts and repeatability checks.
2. Exercise rotation and translation, reflections, affine scale and shear, perspective and orthographic projection and complete model-view-projection chains. Reconstruct camera positions, unproject screen points, test picking rays and near/far depth limits, and check inverse-transpose normals under nonuniform scaling. Include geographic transforms, large world coordinates and small local offsets.
3. Evaluate a checked inversion API with explicit failure, output preservation and alias safety. Audit existing fallback dependencies, public signatures, object layout, API and ABI compatibility. Keep optimised operations where justified. Benchmark general inversion against rigid transpose plus inverse translation and specialised affine paths. Verify orthonormal and affine preconditions and fallback for arbitrary projective input. Measure median and tail costs in isolation and on representative frames.

## Consumer gates and rollback

Capture matched numerical and visual references with identical poses, resolutions, scenes and rendering settings. Check Windows and Android where supported. Record unavailable builds separately.

| Consumer | Compare before changing its pointer |
|---|---|
| FlightSimulator | Exterior and cockpit cameras, camera cuts, shadows, cloud and effect axes, normal lighting and large-coordinate rendering. Separate Stage 4H timing findings from geometric errors. |
| ADS-B Flight Tracker | Full and Lite configurations, radar and 3D camera transforms, replay, terrain, mesh lighting, screen picking and unprojection. |
| London TfL Tracker | Map pan, zoom, rotation and tilt, geographic alignment, road coverage, tile edges, ray construction and 3D rendering. |

Use the [consumer locations](SDK_M1_BRIEF.md). Publish a reviewed SDK revision first. For each application independently rebuild header dependents at the candidate pin, compare screenshots and numeric fixtures, and adopt only on acceptance. Record each previous known-good gitlink and build configuration. On regression restore that application's prior pin in a separate reviewed commit, rebuild and repeat its affected scene checks. Preserve other consumers and published history.
