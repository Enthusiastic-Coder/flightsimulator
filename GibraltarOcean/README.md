# Gibraltar Ocean — FlightSimulator review package

Prepared against AeroControlSurface.zip (same source snapshot as the A320, SR22 and Gibraltar scenery review packages). Not installed into the Windows simulator. No SDK or ADSB Flight Tracker changes.

## What it does

- Reuses the existing Gibraltar sea mesh, land stencil, depth testing, planar model reflection and three shadow textures.
- Analytic five-wave slope field with wavelengths 54, 23, 8, 2.7 and 0.83 m. The phases loop continuously every 120 simulation seconds; wind strength/direction weight the waves. Screen-space derivatives suppress fine ripples as they become subpixel. No vertical vertex displacement or water force calculations.
- Fixed regional east/north coordinates from terrain UVs (undo the existing per-tile UV scale). No camera-relative swimming; adjacent n35w006/n36w006 tiles share the same approximate geographic phase frame.
- Schlick Fresnel water reflection, simplified sky gradient, sun and moon highlights, weather and visibility fade. The moon intensity is an artistic estimate, not a lunar phase calculation.
- Existing reflection framebuffer samples mirrored models via an alpha mask, with bounded ripple distortion. Clear alpha must be zero, rendered models must write usable opacity. The new shader supplies procedural sky colour, not an exact reflection of every static skybox or cloud. Reflection source shaders were not included in the C++ snapshot; inspect actual reflection fragment output at integration. If it cannot provide correct foreground alpha, adjust the reflection-only shader without changing the default renderer.
- Shadow map sampling is simplified (single depth tap, fixed bias, cascade fallback); visually tune bias and transitions if needed.
- Visual wake behind the moving carrier using ground velocity and approximate 150 m stern offset. Fades in with speed above 0.5 m/s and disappears at rest. Approximate instantaneous trail (not a persistent track during turns); no bow foam, no actual fluid simulation. Carrier deck and hydrodynamics untouched.

## Install only at final integration

Extract the ZIP at FlightSimulator root to create GibraltarOcean/. With the simulator's current branch inspected:
1. Review GibraltarOcean.patch. It adds OceanReference.h and updates QtSimulatorWindow.cpp/.h plus MipMapTerrainMeshModelCollection.cpp. The patch is against the original snapshot, not the newer GibraltarScenery patch. Both touch the carrier creation block; merge the new ownership-neutral carrier pointer into the existing Gibraltar roster without losing the tower or SR22. If the code has changed, port the relevant hunks by hand rather than reverting other work.
2. Copy GibraltarOcean/shaders/gibraltarOcean.vert and .frag into the existing runtime shaders folder and ensure normal asset deployment includes them. Leave water.vert/.frag and reflectionShader.* in place. The window loads the optional enhanced shader with native QOpenGLShaderProgram, falls back to original water on load/link failure. No new GPU buffer or texture objects.
3. Preserve the existing reflection/shadow framebuffer lifecycle, sea stencil, camera setup, and Qt wrapper choices. Only enhanced reflection clears alpha to zero; restore original GL clear colour. Confirm model alpha output. The main pass uses current GL viewport (including cockpit offset) to normalize reflection UV.
4. Ensure the carrier pointer is updated only after successful scene load and cleared before destruction; WorldSystem retains ownership. Do not change moving deck contact, ship forces, terrain collision or flight model. Keep ocean time simulation-driven and paused with physics; it is not stored in the flight recorder. Existing recordings are unchanged.
5. User compiles and runs Windows Qt. Check shore edges, cockpit and exterior views, window resizing, day/sunset/night, fog, wind, carrier stationary/moving, repeated airport switching, far-distance shimmer and fallback when shader is absent. Compare FPS at the same view and weather against legacy water; no full-simulator performance measured. If original shader or reflection output differs from our assumptions, keep legacy fallback working and report discrepancies.

## Verification performed here

- C++17 reference tests: coordinate continuity basics, wind direction, phase wrapping, clamped timestep, wake strength. 
- Actual GLSL 1.20 compile/link on Mesa OpenGL 4.5 compatibility context in a headless EGL pbuffer.
- Synthetic 64x64 draw checked opaque output, OpenGL error status, daytime brightness vs nighttime, animation changes output.
- Patch whitespace and reverse-apply checks against source snapshot. 
- No Windows Qt build, actual terrain, model reflections, shadow maps, wake appearance, or full scene testing performed. The shader test uses a synthetic plane, uniform inputs and dummy textures; it is not a screenshot of FlightSimulator.

Reproduce (Linux):
    g++ -std=c++17 -Wall -Wextra -Werror test_reference.cpp -o test_reference
    ./test_reference
    python test_glsl.py

## Final Codex addendum

Integrate GibraltarOcean/ alongside the three existing preparation packages. Read this README and inspect the supplied patch. Reuse the existing sea mesh and reflection pass with the optional enhanced shaders and legacy fallback. Preserve Heathrow, terrain collision, all aircraft aerodynamics, carrier physics, recorder compatibility and the SDK. Reconcile the carrier-creation hunk with the new Gibraltar tower and SR22. Static checks only; user performs native build and visual test.
