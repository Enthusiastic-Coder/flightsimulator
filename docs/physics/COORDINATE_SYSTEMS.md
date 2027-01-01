# Coordinates and transforms

## 4F-K1 adapter check

Map SDK scalar n and vector to dquat(w,x,y,z) and e21 to GLM column zero row one. Use q (0,v) conjugate(q) for active body-to-world, right multiply body increments. Rotate the CG-relative arm and force consistently. Inertial angular momentum is R Ibody omegaBody. No memory reinterpretation across SDK, graphics or BIN.

- Body B is right handed. +X starboard, +Y up, −Z forward. Use CG-relative levers in dynamics. A model-space attachment is authored relative to the asset origin. Subtract CG exactly once. Check mesh scale, pivot and animation before transforming a vertex. A contact proxy need not touch the displayed surface.
- World W uses double precision Earth-centred positions. GPSLocation provides geographic conversion. Weather.cpp uses radial up, Y polar axis and east proportional to (z,0,−x). At equator and zero longitude the radial reference is +Z. Latitude north, longitude east, MSL height from radius minus model Earth radius. Convert degrees explicitly before trigonometry. A spherical model is an approximation. AGL is a terrain query.
- Local level axes are east, up, south. TRUE heading or track measured clockwise from north is wrap360(atan2(east,−south) in degrees), applied to projected forward axis or ground velocity respectively. Reject near-zero track. Positive right-handed body rotation about +X pitches up, +Y turns left, +Z raises the right wing. Positive right bank is about forward −Z. Do not equate Euler derivatives with body rates during combined rotation.
- For unit orientation q from B to W, `QVRotate(q,b)` gives world and `QVRotate(~q,w)` gives body. SDK spelling `QuarternionD`. Vectors use `^` for cross and `*` for dot in this math path. With column vectors the rightmost transform acts first, `Rwb Rbp p` maps panel to body to world. Tensor transforms as R I Rᵀ. Read e11 through e33 by row. Distinguish multiplication convention from graphics upload memory layout. Qt/OpenGL view uses inverse camera pose, projection × view × model. Subtract a nearby double precision origin before reduced-precision submission. Screen Y grows down.
- Panel frames use the local section orientation, chord, span, normal and hinge deflection. Transform velocity before computing alpha. Terrain and runway queries require the same local origin and orientation as the supporting triangle. Wheel contact uses normal pointing out of support, projected steered forward and right = forward × normal. Normal speed <0 means closing. Inspect legacy surface provider signs before adapting a moving platform.

## Worked unit checks

1. Level at longitude and latitude zero with nose north. W gravity (0,0,−9.80665) becomes B (0,−9.80665,0) m/s² by inverse rotation.
2. There B lift and drag (0,1000,100) N become W (0,−100,1000) N. Apply world lever and world force together. Return moment with the same inverse.
3. An engine 2 m below CG with B thrust (0,0,−100000) N adds +200000 N m about X. A lateral offset adds yaw too.
4. Right-rising 10° bank with forward −Z has local normal (−sin10°,cos10°,0). A 10 kN reaction has −1736 N lateral and 9848 N vertical. Project tangent speeds before applying friction.
5. For B ω=(0,0,1) rad/s and r=(2,0,0) m, point speed is 2 m/s up relative to CG. A 3 m/s descending CG then gives 1 m/s closure on static level support.
6. A stationary supported body has total W force zero including gravity. Inverse rotate F/m − g at sample attitude and divide B.y by 9.80665 to report +1 g. Free fall gives zero. Never inverse-rotate a body cache a second time. See [cache history](FORCE_MEASUREMENT.md).

## Ring-specific conversion from 4F-B

Body right/up/forward are +X/+Y/−Z. World positions are geocentric metres. Subtract the runway origin in double precision before applying the inverse local orientation. X east, Y up, Z south. The projection in XZ finds a triangle by barycentric containment. Its upward oriented unit normal dotted into the displacement from a vertex gives signed perpendicular separation in metres, positive above. The first containing face owns an exact edge. There is no normal-map input, Y-dependent containment or smoothing across creases. Return the normal through the origin frame and inverse local GPS frame at the query. Convert to float only at the height interface. The legacy height bias of 0.15 m is handled separately in the aircraft path. Audi placement includes the legacy offset.

With zero yaw, rotating up by Z angle b then X angle p gives (−sin b, cos b cos p, cos b sin p). Thus b=−atan2(nx,hypot(ny,nz)), p=atan2(nz,ny). The shared SDK helper instead normalised the pitch component as though the bank rotation had not already reduced the available YZ component. The new conversion applies only to this experiment and the isolated plane. SurfaceNormalComparison.csv contains original requested/returned normals from a separate compiled SDK probe at the measured datum and corrected angular errors from the final CTest at the zero-datum reference. The difference of origin heights should be considered when comparing the last digits.

The previous geographic altitude construction mixed ellipsoidal height and tangent-frame Y. GPS height minus local Y ranged from +0.18873 to +0.24313 m at the surveyed centroids. This is a coordinate discrepancy, not a tyre penetration measurement. The largest post-conversion point-to-plane gap was 1.808 µm. These CPU tests use the common procedural vertices and draw diagonal. They do not measure GPU depth precision or guarantee exact contact near a mesh edge, terrain intersection or texture seam.

## 4F-H quaternion checks

Hamilton q maps body to world. Scalar n precedes vector v in the custom constructor. Pass w,x,y,z explicitly to the GLM constructor and use GLM matrix columns (e11,e21,e31) etc. Body rate multiplies on the right. Compute world inertia R I Rᵀ and compare orientations by the smaller angle between rotations, independent of quaternion sign.

## H2 explicit conversions

PhysicsMath.h maps SDK rows to GLM columns and constructs dquat from scalar n followed by named vector components. No raw layout casts. Preserve SDK storage at camera, asset and replay boundaries.
