# Native recording and MP4

Use Ctrl+R start/stop, confirm save and refresh the library, select the correct vehicle, play and seek in both directions. Check cancellation, reset and recording after playback. Inspect ReplayLibrary.cpp, FlightRecorder.cpp, DataRecorder.cpp, JSONRigidBody::onPlayRecording and vehicle channel registration. No geometry or controller inference should acquire ownership during playback.

DataRecorder.cpp recognizes unversioned legacy layout (version 0 path, float time) and FSIMREC headers versions 1 through 8, subject to vehicle schema, stride and payload checks. Versioned samples use double time. Header support alone cannot guarantee every vehicle/version pair. Match ordered schema digest, data integrity and discrete values before filling missing channels.

|Version|Interpretation|
|---|---|
|1|Early versioned base fields|
|2|Optional joystick state including availability and commands|
|3|Inside reader range. No separately verified new channel set here|
|4–5|A320 extensions. Version 5 includes discrete schema treatment|
|6|A380, Harrier and SR22 engine and high-lift extensions as applicable|
|7|Additional independent A380 ailerons. Earlier linked angles remain linked|
|8|Sampled CG atmosphere velocity and time. Older still-air estimate must be identified|

On Windows closing a temporary device alone could leave a native handle preventing publication by another rename. The accepted QTemporaryFile::rename path releases the handle and publishes without replacing an existing destination. Test duplicate names, failure cleanup and reopening immediately. Add future channels at the end with explicit sinceVersion, discrete bounds, defaults and availability. Test round trip, truncated and corrupt data, missing optional fields, old fixtures, forward/backward seek and replay-to-live reset before changing the writer.

QtSimulatorVideo.cpp and ReplayVideoExportDialog.cpp drive offscreen composition and FFmpeg. Preserve selected cockpit or exterior camera, overlay options, recorded physical and engine state. Historical AP, A/THR, FD and contact work are unavailable. Do not synthesize live modes. Decode and inspect representative frames and compare timestamps with BIN poses. Stage 4F-C ran scripted ride.bin checks on all five vehicles, seeking 4 s then .5 s and rendering 24 frames per camera. A320 Gibraltar exercised Ctrl+R and library. That did not exhaust all historical formats.
