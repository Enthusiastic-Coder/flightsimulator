# Global camera state and management

Future design only. Keep camera preferences independent of [physics timing](../physics/SUSPENSION_TIMING.md). Preserve current controls and views until separately reviewed.

Define one manager for cockpit, chase, exterior, orbit, free, driver, proving-ground and cinematic cameras. Store global field of view, mouse sensitivity, zoom, preferred distance, horizon stabilisation, free look, named presets and reset defaults. Store vehicle attachment frames locally with the model. Validate or fall back from invalid attachment IDs across vehicle and airport changes. Distinguish persistent preferences from transient position, orientation and smoothing history.

Compose position and quaternion from a single immutable presentation sample. Make smoothing independent of frame rate, allow optional transitions and invalidate both endpoints on cuts, reset or seek. Exercise aerobatics, inverted driving, airport changes, gameplay challenges, native replay and offline MP4 export with identical input histories. Verify that neither switching nor interpolation changes authoritative tick hashes or control inputs.
