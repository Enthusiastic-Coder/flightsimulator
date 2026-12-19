# Global FlightSimulator shadow mapping repair — review package

Against original AeroControlSurface.zip source snapshot and supplied FlightSimulator_Shaders.zip.
Not a deployed Windows change. User controls all flight dynamics. No ADSB or SDK changes.

## Scope and findings

Both airports and every object using the common lighting renderer: A320/A380/SR22, Harrier, Audi,
airport structures, moving carrier and ground surfaces. Aircraft cast onto their own fuselage,
wings, engines and gear, other objects, runway/taxiway and deck. No new terrain-caster pass:
terrain still receives model shadows, but mountains do not newly cast onto other models.
Cockpit instruments and 2D UI are intentionally unaffected.

Original source issues:
* Near/far map selection falls through on XY only, before validating post-divide Z.
* Fixed 0.001 receiver bias across all extents; same reciprocal size for all cascades; direct
  light can exceed 1.0 after adding 0.05.
* Heathrow samples a single unfiltered comparison. Depth textures have linear raw depth
  filtering, which averages depths before the software comparison.
* Terrain receiver mutates shadow projection m34 after the depth pass, shifting its Z
  comparison from the exact caster matrix. Remove only the shadow projection mutation;
  retain existing main-camera terrain/stencil behavior.
* Existing middle shadow footprint (500 m) is smaller than first (600 m).
* Front-face culling in caster pass can drop parts of thin/single-sided geometry; depth pass
  treats transparent texture regions as opaque; raster state not restored reliably on error.

## Changes

- Keep one map at Heathrow, three at Gibraltar, same GPU storage resolution and native Qt
  texture/FBO path. Change widths to 600 / 1800 / 5000 m, camera-forward centres 100 / 350 /
  1200 m. Far range increased without an additional rendering pass. Coverage and matrix
  alignment need visual verification. These are overlapping light-space regions, not a fully
  frustum-split cascaded system.
- Stabilise projection translations by snapping a fixed geographic anchor in clip space to
  actual texture texels. This reduces translation shimmer; sun/camera rotation, LOD changes,
  and map switching can still change shadows. Use SDK matrices; verify m14/m24 semantics and
  orthographic top/bottom convention in native checkout, not included in source archive.
- Per-map reciprocal dimensions; nearest depth sampling; 3x3 PCF with bounded angle-dependent
  receiver bias based on map size/depth span. Validate full XYZ range and fade to coarser
  coverage at borders; farthest border fades to lit. Ambient lighting remains unchanged.
- Two-sided caster rendering with diffuse texture alpha cutoff 0.01, explicit fill/depth write,
  restored cull/blend/depth/scissor/stencil/wireframe and viewport state even on FBO error.
  The alpha cutoff is approximate, not transparent shadow transmission.
- GLSL changes shared by original desktop and mobile-named shader paths; keep old water
  renderer with corrected shadow lookups. Optional enhanced ocean fragment has matching
  shadow logic; do not replace any more recent ocean changes wholesale.
- No aircraft mesh, LOD thresholds, control surface animations, collision, recorder,
  SkyLive calculations, weather or dynamics changes. No new GPU allocations.
- Existing nighttime depth passes continue to run; sampling is bypassed when sunlight is
  negligible. Render-pass caching or skipping is a separate optimisation.

## Integration

Extract this directory into FlightSimulator. Review ShadowMapping.patch, port it against the
current checkout; it overlaps previous GibraltarOcean changes at QtSimulatorWindow.cpp and
MipMapTerrainMeshModelCollection.cpp. Preserve all recent scenery, SR22, Airbus and ocean
changes. Install shaders/ files into runtime shaders/ directory **together with C++ changes**
(because new uniforms are supplied by the C++ patch); shader files retain old names.
The optional-ocean/ pair is based on the previously prepared ocean package: if installed,
merge its new areaWeight/filteredShadow/lightMask and three per-map uniforms into the actual
gibraltarOcean.frag without reverting other changes. Its vertex file is unchanged and
included solely for independent test. No need to install optional shader if enhanced ocean
is not integrated. Keep existing shader asset packaging.

Do not install duplicate review sources into the active CMake target. On Windows build,
ensure QScopeGuard available, and check SDK clip-matrix fields as above. Bounds, draw order,
animated part transforms and LOD are reused; verify they match between shadow and normal pass.

## Verification here

- C++17 independent math tests (texel alignment, subtexel bounds, map order and bias).
- Actual compile/link on Mesa OpenGL 4.5 compatibility context with GLSL 1.20 and desktop
  precision preamble, five program pairs: desktop receiver, mobile receiver, caster,
  legacy water, optional enhanced ocean.
- Actual headless synthetic PCF draw shows expected four sample levels [0,85,170,255]
  across a depth discontinuity in an 8-bit result.
- Patch whitespace/reverse-apply check against original snapshot.
- No full Windows Qt build, native SDK, aircraft/pavement/carrier scene or performance test.
  GPU test is synthetic, not actual aircraft self-shadow verification.

Suggested live checks: sun high and low, A320 wing/fuselage/engine/gear shadows in all LODs,
A380 and SR22 wings, cockpit forward view (own exterior remains a caster), Harrier, Audi,
two aircraft interacting, tower/radar to terrain, aircraft resting on moving carrier deck,
camera movement and resizing, map transition, repeat airport switching, night and fog.
Check for acne, detached edges, flicker, clipping, CPU/GPU frame cost. Bias values are a
starting point; adjust only shadow settings based on live evidence.

Run portable tests:
    g++ -std=c++17 -Wall -Wextra -Werror test_reference.cpp -o test_reference
    ./test_reference
    python test_glsl.py

## Short Codex command
Integrate ShadowMappingReview/ as a global shadow mapping repair for aircraft self-shadowing,
vehicles, runway, scenery and carrier deck at both airports. Read README; adapt patch to current
code, keeping recent Gibraltar, SR22, Airbus and optional ocean changes. Install matching
receiver/caster shaders and merge optional ocean shadow code. No new aircraft physics, terrain
collision or SDK changes. Static checks only. Do not compile, commit or push; user tests.
