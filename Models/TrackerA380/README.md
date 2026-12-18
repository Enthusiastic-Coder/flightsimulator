# Tracker A380 exterior

The A380 starts with the Tracker British Airways exterior. With the A380
focused, **F10** switches between British Airways and Emirates.
**Shift+F10** cycles the LOD diagnostic and overrides, just as on the A320.
The assets are original OBJ/MTL pairs and livery files from Tracker's aircraft
asset revision `724a62e`. Common textures resolve from TrackerA320/shared.

The model uses unit scale with +0.05 m Y and −0.83 m Z translation. This
aligns the nose axle longitudinally. The imported wing and body bogies have
different positions from the simulator's simplified contact points.

**G** toggles the focused Airbus's gear. Retraction is inhibited at ground
contact. The existing wheel suspension is enabled at down-lock. The model
uses Tracker's Airbus fold pivots and an approximate A380 door sequence.
**F1/F2** move the A380's visual flap detents. Its aerodynamic model has no
matching flap channel. Existing recordings use gear down because they carry
no gear state.

Lights use LOD 0 strobe centers, position lights derived from the airframe,
and Tracker's aircraft-specific landing-light mounts and glow shader.
