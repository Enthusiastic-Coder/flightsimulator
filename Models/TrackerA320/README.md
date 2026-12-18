# Tracker A320 exterior

The A320 starts with the Tracker British Airways exterior. With the A320
focused, **F10** switches between British Airways and Air France.

Press **Shift+F10** to show the active LOD and cycle through forced LOD 0–5
and automatic selection. Automatic selection uses the main view's projected
size, with a 15% margin on either side of each switching boundary. While a
new mesh loads, the display keeps the last ready exterior and shows the
requested LOD separately. If the first requested mesh is unavailable, the
renderer attempts another LOD of the selected livery.

This integration uses all six original OBJ/MTL pairs from ADSB Flight Tracker's
aircraft assets at `724a62e`. Livery folders contain the original `ba` and
`airfrance` overrides. Unpainted common parts resolve from the base aircraft's
textures and Tracker's `local_models/globalTextures` files at `70fb9da`.
The imported model is in metres, Y-up, and faces negative Z. The renderer uses
unit scale and a body-space translation of +0.05 m Y and +0.72 m Z.

The simulator rigid body supplies pose, suspension and contact geometry.
Centre of gravity and inertia are calibrated to the previous runtime binary
mesh and loaded independently of the exterior. The old text import produced
a different A320 inertia tensor. **G** toggles gear using Tracker's fold pivots and the original wheel
contacts at down-lock. The imported stabilizers and rudder follow the simulator
controls. The asset has no separate flap, aileron or gear-door meshes. LOD 5
has no tyre meshes, and LOD 4 simplifies the tyre shapes.

## Integration baseline

- FlightSimulator `f500f80`. Recorded SDK pin `52e461f`, local SDK checkout `b24fdfe`.
- ADSB Flight Tracker `70fb9da`. SDK `b24fdfe`, aircraft assets `724a62e`.
- Both checkout baselines use the Assimp fork at `775fc5e`.
