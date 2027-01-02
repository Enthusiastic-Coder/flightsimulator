# Aerodynamic force path

## Stage 4G-C2 • 2027-01-02

The optional main wing normal shift leaves boundaries and application points fixed. The A320 flap projection changes the attached increment and its moment together. The historical source already bypasses legacy flap ratio and hinge drag. See [equilibrium and laboratory guide](../physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

See [4G-C results](../physics/GEOMETRY_STUDY.md). Preserve the isolated preview and baseline. Separate moving FPS from tunnel sampling. No aerodynamic promotion.


Trace AeroForceGenerator through AeroSectionElementForceGenerator and AeroSectionSubElementForceGenerator. Sections, strips and subelements resolve loads at local points. For body offset r use vpoint = vCG + R(ωbody × r). Subtract sampled world wind once. Transform to body and then section, include the generator's actual induced airflow once and account for hinge deflection. Air travelling past the vehicle points opposite its relative velocity. For forward body flight use alpha = atan2(−vy,−vz), beta = asin(clamp(vx/TAS,−1,1)). Guard rearward flow and near-zero speeds. Panel-local angles need not match CG.

```text
q = ρ V² / 2      L = q S CL      D = q S CD      Msection = q S c Cm
Mtotal = Σ (r × F + Msection)
```

V is local relative magnitude. Apply lift perpendicular to flow in the section plane and drag against motion. Resolve fin and swept panel vectors before summation. Use local area and chord for local coefficients. A whole-aircraft reference area belongs to a stated reduction or explicit drag increment. Preserve separate intrinsic moments and force-arm moments.

AoaClData and aircraft tables supply angle-dependent sectional behaviour. Check each aircraft's correction flags before assuming a common polar. Profile drag includes base section resistance. The finite-wing scale CL²/(π e AR) explains the induced component where that model applies. Avoid adding it twice. Sweep and Mach corrections change attached slope. Separate post-stall table behaviour from validated attached lift. The early A380 audit found a legacy unswept amplification near 1.90 at Mach .85 and uncertain Airfoil Maker table provenance. Inspect SweptWingAerodynamics.h, A320CleanAerodynamics.h and A380CleanAerodynamics.h before extrapolating any coefficient.

High lift follows actual flap and slat deployment. Spoiler increments reduce lift and add drag through affected panels. Gear adds separate configuration drag. Wing wake modifies local tail flow. A380HighLiftWing accumulates area-weighted wake, including an additional component. SR22 axial wash is distinct. These sectional relations do not define a full 3D pressure or vorticity field. Compare [wind tunnel](../systems/WIND_TUNNEL.md) generator totals with trim residuals, then dynamic responses.

TAS is the magnitude through air. Ground speed is horizontal inertial speed. Mach = TAS/local sound speed. FlightEnvelope::calibratedKnots uses Mach and pressure for CAS. Treat IAS-like display values according to that instrument's calculation, with no assumed installation error model. Equivalent incompressible speed √(2q/ρ₀) is not interchangeable with compressible CAS. 1 kt = 1852/3600 m/s. Preserve table and configuration bounds. Empirical residual drag, hinge proportions and loading approximations are simulator assumptions. [History](../calibration/CALIBRATION_HISTORY.md) identifies reports and external sources.

## Historical citation trail

Distinct plain URLs from local ReferenceSources and early CalibrationReport files are listed by first source encountered. These are historical leads across the engineering programme. Refer to that report for the specific comparison and caveats. Availability and external claims were not revalidated during handover.

- A320GearDragCalibration_20261227_150324_115 — <https://raw.githubusercontent.com/junzis/openap/master/openap/data/dragpolar/a320.yml>
- A320GearDragCalibration_20261227_150324_115 — <https://www.mdpi.com/2226-4310/7/8/104>
- A320GearDragCalibration_20261227_150324_115 — <https://safetyfirst.airbus.com/control-your-speed-during-descent-approach-and-landing/>
- A320LateralStabilityCalibration_20261227_200736_874 — <https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2025-01/AC_A320_0624.pdf#page=40>
- A320LateralStabilityCalibration_20261227_200736_874 — <https://courses.cit.cornell.edu/mae5070/mae5070lecture.html>
- A380CleanAerodynamicsStage2_20261227_161624_886 — <https://ntrs.nasa.gov/api/citations/19790017847/downloads/19790017847.pdf#page=162>
- A380CleanAerodynamicsStage2_20261227_161624_886 — <https://raw.githubusercontent.com/junzis/openap/master/openap/data/aircraft/a388.yml>
- A380CleanWingCalibration_20261227_153937_607 — <https://www.airbus.com/sites/g/files/jlcbta136/files/2022-02/Airbus-A380-Facts-and-Figures-February-2022.pdf#page=3>
- A380CleanWingCalibration_20261227_153937_607 — <https://ntrs.nasa.gov/citations/19930084818>
- A380FlareResponseRefinement_20261228_210713_242 — <https://safetyfirst.airbus.com/a-focus-on-the-landing-flare/>
- A380FlareResponseRefinement_20261228_210713_242 — <https://studylib.net/doc/28002580/fctm-20110826>
- A380FlareResponseRefinement_20261228_210713_242 — <https://studylib.net/doc/27103287/a380-briefing-for-pilots-part-2>
- A380GearDragCalibration_20261227_172059_017 — <https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2025-12/AC_A380_20251201.pdf#page=288>
- A380GearDragCalibration_20261227_172059_017 — <https://ntrs.nasa.gov/citations/19930091559>
- A380GearDragCalibration_20261227_172059_017 — <https://ntrs.nasa.gov/api/citations/20230003601/downloads/NASA%20TP-20220000355%20appxA.pdf#page=117>
- A380HighLiftCalibration_20261227_164324_975 — <https://ntrs.nasa.gov/api/citations/19930092003/downloads/19930092003.pdf#page=9>
- A380HighLiftCalibration_20261227_164324_975 — <https://ntrs.nasa.gov/api/citations/20150006019/downloads/20150006019.pdf#page=4>
- A380HighLiftCalibration_20261227_164324_975 — <https://github.com/junzis/openap/blob/master/openap/drag.py>
- A380IndependentAileronScheduling_20261228_203254_111 — <https://safetyfirst.airbus.com/app/themes/mh_newsdesk/documents/archives/a380-development-of-the-flight-controls.pdf#page=2>
- A380IndependentAileronScheduling_20261228_203254_111 — <https://icas.org/icas_archive/ICAS2006/PAPERS/048.PDF>
- A380IndependentAileronScheduling_20261228_203254_111 — <https://www.aviationtoday.com/2001/10/01/a380-more-electric-aircraft/>
- A380LateralStabilityCalibration_20261227_194018_973 — <https://www.aircraft.airbus.com/sites/default/files/2025-12/AC_A380_20251201.pdf#page=34>
- A380SixSurfaceAileronCalibration_20261228_212935_871 — <https://icas.org/icas_archive/ICAS2006/PAPERS/048.PDF#page=1>
- A380SixSurfaceAileronCalibration_20261228_212935_871 — <https://aviation.stackexchange.com/questions/47197/what-is-the-length-of-an-a380-aileron>
- AerodynamicCalibration_20261227_141215_278 — <https://www.airbus.com/sites/g/files/jlcbta136/files/2025-01/airbus-a380-facts-and-figures-february-2022.pdf#page=3>
- AerodynamicCalibration_20261227_141215_278 — <https://cirrusaircraft.com/wp-content/uploads/2025/05/2025-Show-Brochure.pdf#page=2>
- AirbusAutomaticPitchTrim_20261228_185430_250 — <https://bea.aero/fileadmin/documents/docspa/2008/d-la081127e.en/pdf/d-la081127e.en.pdf#page=15>
- AirbusAutomaticPitchTrim_20261228_185430_250 — <https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2022-04/Airbus-FAST_Special_A380-Nov16.pdf#page=22>
- AirbusAutomaticPitchTrim_20261228_185430_250 — <https://www.fzt.haw-hamburg.de/pers/Scholz/dglr/hh/text_2007_09_27_A380_Flight_Controls.pdf#page=29>
- AirbusFBWStage1Refinement_20261228_155909_721 — <https://safetyfirst.airbus.com/high-altitude-manual-flying/>
- AirbusFBWStage1Refinement_20261228_155909_721 — <https://ntrs.nasa.gov/api/citations/20230009523/downloads/NASA-TM-20230009523.pdf#page=14>
- AirbusFlyByWireCalibration_20261228_143524_720 — <https://safetyfirst.airbus.com/app/themes/mh_newsdesk/pdf/safety_first_20.pdf#page=44>
- AirbusFlyByWireCalibration_20261228_143524_720 — <https://safetyfirst.airbus.com/app/themes/mh_newsdesk/pdf/safety_first_special_edition_-_control_your_speed.pdf#page=61>
- AirbusFlyByWireCalibration_20261228_143524_720 — <https://ntrs.nasa.gov/api/citations/20230009523/downloads/NASA-TM-20230009523.pdf>
- AirbusRuntimeAlphaProtectionFix_20261228_163823_659 — <https://safetyfirst.airbus.com/app/themes/mh_newsdesk/pdf/safety_first_special_edition_-_control_your_speed.pdf#page=35>
- AirbusRuntimeAlphaProtectionFix_20261228_163823_659 — <https://d10x.airbus.com/wp-content/uploads/2023/04/Airbus-Flight-Tests-Videos-Tuning-Low-Speed-Protections.pdf#page=1>
- AirbusSpoilerCalibration_20261227_215532_907 — <https://www.grc.nasa.gov/www/k-12/VirtualAero/BottleRocket/airplane/spoil.html>
- AirbusSpoilerCalibration_20261227_215532_907 — <https://www.holycows.net/datcom/Downloads/Section_6_High_Lift_%26_Control-2.pdf#page=16>
- AirbusSpoilerCalibration_20261227_215532_907 — <https://ntrs.nasa.gov/api/citations/19930086530/downloads/19930086530.pdf>
- AirbusSpoilerCalibration_20261227_215532_907 — <https://www.fzt.haw-hamburg.de/pers/Scholz/dglr/hh/text_2007_09_27_A380_Flight_Controls.pdf>
- AirbusSpoilerScheduling_20261227_231520_205 — <https://safetyfirst.airbus.com/app/themes/mh_newsdesk/documents/archives/a320-family-evolution-of-ground-spoiler-logic.pdf>
- AirbusSpoilerScheduling_20261227_231520_205 — <https://aaiu.ie/wp-content/uploads/2026/05/Report-2026-004.pdf>
- AirbusSpoilerScheduling_20261227_231520_205 — <https://studylib.net/doc/25803327/532278066-a380-general-familiarization-course--1->
- AircraftGroundPhysicsCalibration_20261228_104212_064 — <https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2024-06/AC_A320_0624.pdf#page=357>
- AircraftGroundPhysicsCalibration_20261228_104212_064 — <https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2023-12/ac_a380_1223.pdf#page=71>
- AircraftGroundPhysicsCalibration_20261228_104212_064 — <https://daedalusaviation.co.uk/wp-content/uploads/2018/07/POH.pdf#page=439>
- AircraftGroundPhysicsCalibration_20261228_104212_064 — <https://ntrs.nasa.gov/citations/19720016364>
- AircraftGroundPhysicsCalibration_20261228_104212_064 — <https://ntrs.nasa.gov/citations/19770013135>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2024-06/AC_A320_0624.pdf>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.easa.europa.eu/en/downloads/16507/en>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.easa.europa.eu/en/downloads/7797/en>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.easa.europa.eu/sites/default/files/dfu/TCDS_EASA_A_110_A380_Iss_16_0.pdf>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.easa.europa.eu/sites/default/files/dfu/TCDSN%20EASA.A.110%20Issue16.pdf>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2023-12/ac_a380_1223.pdf>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.easa.europa.eu/en/downloads/7779/en#page=9>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://drs.faa.gov/api/content/alf/0f0df675-6bb5-4f48-b9a4-357196605dcb#page=4>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://cfi.thomas-daniel.com/POH/pdf/SR22_G5_Perspective.2013-02-01.pdf#page=182>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://www.faa.gov/sites/faa.gov/files/2023-09/Weight_Balance_Handbook.pdf>
- AircraftMassCGInertiaCalibration_20261228_100345_987 — <https://society-of-flight-test-engineers.github.io/quarto-handbook/07-mass-properties.html>
- HarrierStage2ConventionalAerodynamics_20261229_104107_787 — <https://www.history.navy.mil/content/dam/nhhc/research/histories/naval-aviation/naval-aircraft/current-aircraft-inventory/pdf/av-8b.pdf#page=4>
- HarrierStage2ConventionalAerodynamics_20261229_104107_787 — <https://ntrs.nasa.gov/api/citations/19880003981/downloads/19880003981.pdf#page=4>
- HarrierStage2ConventionalAerodynamics_20261229_104107_787 — <https://eaglepubs.erau.edu/introductiontoaerospaceflightvehicles/chapter/finite-wing-characteristics/>
- HarrierStage2ConventionalAerodynamics_20261229_104107_787 — <https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/inclination-effects-on-drag/>
- HarrierStage3LateralEquilibrium_20261229_125055_260 — <https://ntrs.nasa.gov/api/citations/19770014156/downloads/19770014156.pdf#page=173>
- HarrierStage3LateralEquilibrium_20261229_125055_260 — <https://ntrs.nasa.gov/api/citations/19690003074/downloads/19690003074.pdf#page=159>
- HarrierStage4NozzleDynamics_20261229_132413_466 — <https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/vectored-thrust/>
- HarrierStage4NozzleDynamics_20261229_132413_466 — <https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/thrust-force/>
- HarrierStage5ReactionControl_20261229_140535_812 — <https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/torque-moment/>
- HarrierStage5ReactionControl_20261229_140535_812 — <https://www.nasa.gov/aeronautics/aeronautics-stem/bga/equilibrium/>
- HarrierStage6AttitudeStabilisation_20261229_165426_149 — <https://ntrs.nasa.gov/citations/19920046465>
- HarrierStage6AttitudeStabilisation_20261229_165426_149 — <https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/forces-in-a-climb/>
- HarrierStage9GroundEffectSuspension_20261230_001055_117 — <https://www.faa.gov/sites/faa.gov/files/pilots/pilot_handbook.pdf#page=110>
- HarrierStage9GroundEffectSuspension_20261230_001055_117 — <https://ntrs.nasa.gov/citations/19930081443>
- HarrierStage9GroundEffectSuspension_20261230_001055_117 — <https://ntrs.nasa.gov/citations/19860003831>
- HarrierStage9GroundEffectSuspension_20261230_001055_117 — <https://ntrs.nasa.gov/citations/20020057967>
- SharedAtmosphericWindCalibration_20261228_224736_252 — <https://aviationweather.gov/help/data/>
- SharedAtmosphericWindCalibration_20261228_224736_252 — <https://aviationweather.gov/data/api/>
- SharedAtmosphericWindCalibration_20261228_224736_252 — <https://ntrs.nasa.gov/citations/19980028448>
- SharedAtmosphericWindCalibration_20261228_224736_252 — <https://ntrs.nasa.gov/api/citations/20190000875/downloads/20190000875.pdf>
- SR22AerodynamicPropellerCalibration_20261227_233715_644 — <https://drs.faa.gov/api/content/alf/0f0df675-6bb5-4f48-b9a4-357196605dcb>
- SR22AerodynamicPropellerCalibration_20261227_233715_644 — <https://cfi.thomas-daniel.com/POH/pdf/SR22_G5_Perspective.2013-02-01.pdf>
- SR22AerodynamicPropellerCalibration_20261227_233715_644 — <https://www.jasonblair.net/wp-content/uploads/2015/06/Cirrus-SR22-POH.pdf>
- SR22AerodynamicPropellerCalibration_20261227_233715_644 — <https://m-selig.ae.illinois.edu/props/propDB.html>
- SR22AerodynamicPropellerCalibration_20261227_233715_644 — <https://ntrs.nasa.gov/api/citations/20050080791/downloads/20050080791.pdf>
- SR22Stage2Calibration_20261228_093247_996 — <https://www.faa.gov/sites/faa.gov/files/pilot_handbook_1.pdf>
