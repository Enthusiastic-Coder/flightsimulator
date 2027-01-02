# Project context

## Stage 4G-C2 • 2027-01-02

The simulator has isolated six-axis trim and optional Airbus sensitivity profiles. Solver balance and physical validation remain separate. See [equilibrium and laboratory guide](physics/GEOMETRY_C2.md).

## Stage 4G experimental review

[4G measurement](physics/FORCE_MEASUREMENT.md) remains experimental. Use the current handover for the baseline. Preserve legacy feedback for production. Require [4F-K3B](next-stage/STAGE_4F_K3B_BRIEF.md) before contact-dependent landing validation.

## Production update • 4F-K1

Use [K2 profile](physics/PHYSICS_MATHEMATICS.md) M2/R0/T0 by default. SDK types still own stored state. K0 is historical compatibility. The K2 timing stage is future work. No change to physical coefficients, contact, recording or control laws.

FlightSimulator is a Windows desktop simulator in `C:\Project\GIT\FlightSimulator`. Its core asset is the shared physical response to commands, weather and contact. A believable instrument or a completed trajectory cannot establish physical correctness. Decisions rely on repeatable comparisons of commanded, available and delivered response. The project combines real-time manual flying, diagnostic automation, driving, replay, engineering experiments and video output. It has no certified flight, training or operational envelope.

The Airbus pair share control and avionics code across very different masses and tail effectiveness. The SR22 adds a piston propeller path. The Harrier adds powered lift and reaction control. The Audi provides a road vehicle comparator on the same terrain and solver. Heathrow and Gibraltar are established fixtures. The experimental circular runway exposes bank, seam and speed effects that level ground hides. Scenery coverage and navigation data remain local.

The accepted state includes intentionally retained failures. Contact impulse, tyre passivity and slow-flight recovery still constrain interpretation of landings. Follow the [roadmap](DEVELOPMENT_ROADMAP.md) before extending automation. Longer-term ambitions include helicopters, worldwide data, ground operations and a separate Formula racing application. Reuse validated components only after auditing ownership, commercial licences and suitability. See [assets](ASSET_LOCATIONS.md). Start a new session with [this handover](SESSION_HANDOVER.md).

The split cockpit layers cached instruments over the rendered scene. Input and world updates publish physical results to presentation. Calibration uses isolated force probes, trim, dynamic integration, historical comparisons, scripted runtime checks and matched performance. These mainly establish internal repeatability and selected external comparisons. Treat provisional model coefficients and diagnostic estimates separately from validated simulator behaviours. [Architecture](ARCHITECTURE.md) describes the execution boundary.

## Challenge planning

The approved [flight challenge programme](gameplay/FLIGHT_CHALLENGES.md) uses the shared simulator for airport approaches, low-level racing, bush flying, Harrier carrier operations and London air ambulance missions. Plan reproducible scenario versions and [physics-based scoring](gameplay/CHALLENGE_SCORING.md). The separate Formula simulator may reuse validated wheel mechanics. No challenge implementation is included in 4F-D.
