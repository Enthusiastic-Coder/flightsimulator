# Physical conventions and reading order

## Stage 4G-C • 2027-01-02

See [4G-C results](../physics/GEOMETRY_STUDY.md). Preserve the isolated preview and baseline. Separate moving FPS from tunnel sampling. No aerodynamic promotion.


Use SI for forces (N), moment about CG (N m), time (s), position (m), mass (kg), inertia (kg m²), acceleration (m/s²), pressure (Pa) and angular rates (rad/s unless marked degrees). Validate the interface at each boundary. Public aircraft configuration, controls, GPS and cockpit frequently use degrees, knots, feet and ft/min. A force sample has a frame, origin, interval and validity.

1. [Frames](COORDINATE_SYSTEMS.md), [mass properties](MASS_CG_INERTIA.md) and [integrator](RIGID_BODY_DYNAMICS.md) determine signs, arms and timing.
2. [Wind](ATMOSPHERE_AND_WIND.md) and [aerodynamics](AERODYNAMIC_MODEL.md) determine external air loads. Engines add real off-centre reactions. Gravity acts through mass.
3. [Wheel support](WHEEL_AND_SUSPENSION.md) and [structural contact](STRUCTURAL_CONTACT.md) share the rigid body. Do not add impulses on top of integrated stop forces.
4. [Force sampling](FORCE_MEASUREMENT.md) defines feedback. [Energy](ENERGY_AND_MOMENTUM.md) tests work and response. Record raw, applied and measured separately.

Keep three questions separate. Does an equation close numerically? Does it describe the intended simulator mechanism? Is that mechanism validated by external measurements? Repeatability answers only part of the first. Compare the same CG, tensor, actuator history, atmosphere and leaf dt before diagnosing controller gain. See [next investigation](../next-stage/STAGE_4F_A_BRIEF.md).

## 4F-F experimental model

Use the [contact architecture](CONTACT_ARCHITECTURE.md) for normal compliance, effective mass, spin coupling, torque routing and current restrictions.

## 4F-H research boundary

[Rotational dynamics](RIGID_BODY_DYNAMICS.md) records the accepted equations and experimental solvers. No aircraft control tuning, structural relaxation, recording change or SDK change accompanies this investigation.

## 4F-H2 experimental arithmetic

See [physics mathematics](PHYSICS_MATHEMATICS.md) for GLM integration, unit conventions and failure behaviour. Since 4F-K1 the production profile is K2 (M2/R0/T0). Restart with `--physics=K0` for historical M0/R0/T0.
