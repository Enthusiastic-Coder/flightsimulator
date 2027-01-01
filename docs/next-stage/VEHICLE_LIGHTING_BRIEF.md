# Vehicle lights and ground illumination

Future design only. Inspect A320 and A380 emitters, shader paths and lighting controls for reuse. Use the existing lighting button. Add Audi A8 front headlights, Harrier forward landing and ground lights, and Cirrus SR22 landing and appropriate taxi lights.

Define the local origin, direction, beam shape, falloff and range for each lamp. Render visible emitters and illuminate road and runway receivers. Respect pitch, roll, steering and gear movement where mechanically relevant. Check near and distant LODs, occlusion and clipping in cockpit and exterior views. Use the [camera programme](GLOBAL_CAMERA_BRIEF.md) presentation timestamp for the emitter and receiver.

Verify daylight and darkness at both Heathrow and Gibraltar, banked and inverted Audi driving and Harrier vertical landing. Check recording compatibility, replay seeking, MP4 exports, shader support, frame-time distributions and graphics fallback. Never infer lighting states absent from historical recordings.
