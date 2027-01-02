#pragma once

#include "A320DynamicValidation.h"

class GPSLocation;
class JSONRigidBody;
class WorldSystem;

namespace FlightCalibration
{
enum class Aircraft { A380, SR22, A320 };
struct Config { const char* label; double flap, slat; int lever; };
struct Profile
{
    const char* name;
    double referenceArea, runtimeMass, minimumMass, maximumMass;
    bool machCruise, independentTrim;
    std::vector<Config> configurations;
};
const Profile& profile(Aircraft type);

struct ProjectedMac
{
    double leadingEdgeZ, chord;
    double percentage(double cgZ) const { return 100*(cgZ-leadingEdgeZ)/chord; }
};
std::optional<ProjectedMac> projectedMac(JSONRigidBody& body);

struct Input
{
    Aircraft aircraft;
    A320TrimCase test;
    double massKg, altitudeFt, speed; // Mach or kt TAS in cruise, kt IAS in approach.
    int configuration;
    double approachFlightPathDeg = -3.0;
    std::optional<bool> gearDown;
};
std::vector<Input> presets(Aircraft type, A320TrimCase test);

struct Engine
{
    double throttle = 0, thrust = 0, pitch = 0;
    std::optional<double> commandedN1, n1, n2, n3, rpm, horsepower;
    std::optional<double> availableThrust;
    std::optional<double> shaftKw, availableKw, bladePitch, propTorque, advanceRatio, efficiency, windmillDrag, diskInflow;
};
struct Sample
{
    A320TrimPoint point;
    AerodynamicSnapshot loads;
    std::vector<Engine> engines;
    double cl = 0, cd = 0, cm = 0, wingCl = 0, wingCd = 0;
    double aeroPitchNm = 0;
    double profileDrag = 0, inducedDrag = 0, controlDrag = 0, gearDrag = 0;
    std::optional<double> highLiftDrag;
};
struct Sweep
{
    int configuration;
    std::vector<Sample> samples;
    std::optional<std::size_t> peak;
    std::optional<double> stallIas;
};
struct Result
{
    Input input;
    A320TrimCondition condition;
    A320TrimAttempt trim;
    std::optional<Sample> sample;
    std::vector<A320TrimDerivative> derivatives;
    std::vector<Sweep> sweeps;
    std::array<double, 2> wingPlanform{}, tailPlanform{};
    std::array<int, 2> wingStrips{}, tailStrips{};
    Vector3D inertiaDiagonal;
    unsigned limiterEvents = 0;
    double maxLimiterMoment = 0;
    bool nearStall = false;
    bool validLiftSlope = false;
    QString error, sr22Details;

    bool applicable() const { return error.isEmpty() && trim.converged && sample && validLiftSlope && !nearStall; }
};

Result run(const Input& input, bool trim, bool sweep);
A320DynamicResult dynamics(const Input& input, A320Disturbance disturbance, const QString& directory, bool recordReplay);
QString exportCsv(const Result& result, const QString& directory, QString& error);
bool apply(const Result& result, JSONRigidBody& body, WorldSystem& world, const GPSLocation& position, double heading);
int geometryStudy(const QString& directory);
int runAirbusAlphaSweep(const QString& directory);
int runAirbusFlightControlBatch(const QString& directory,bool refinement=false);
int runAirbusAutomaticPitchTrim(const QString& directory);
int runAirbusTrimPhases(const QString& directory,bool flareValidation=false,bool aileronValidation=false);
int runA380AileronCalibration(const QString& directory);
int runHarrierStage1(const QString& directory);
int runHarrierStage2(const QString& directory);
int runHarrierStage3(const QString& directory);
int testHarrierLateralEquilibrium();
int runHarrierStage4(const QString& directory);
int testHarrierPropulsion();
int runHarrierStage5(const QString& directory);
int testHarrierReactionControl();
int runHarrierStage6(const QString& directory);
int testHarrierAssistance();
int runHarrierHoverAuthority(const QString& directory);
int runHarrierStage7(const QString& directory);
int runHarrierStage8(const QString& directory, bool enabled);
int testHarrierTransition();
int timeHarrierTransition(const QString& directory);
int runHarrierStage8B(const QString& directory);
int testHarrierStage8BHandover();
int runHarrierStage9(const QString& directory,bool wingGroundEffect=false);
enum class GuidanceSuite { Matrix, Probe, Performance, Energy };
int runGuidance(const QString& directory,GuidanceSuite suite);
int testGuidance();
int runAutothrust(const QString& directory,QString suite);
int testAutothrust();
int runAutopilotStage1(const QString& directory);
int testAutopilotStage1(const QString& timingDirectory={});
int testHarrierStage9Ground();
int runHarrierStage9GroundEffect(const QString& directory);
int testHarrierStage9GroundEffect();
int testHarrierHover();
int testHarrierConventionalAerodynamics();
int runHarrierProfileDragTest(const QString& directory = {});
int runAtmosphereValidation(const QString& directory, bool fieldOnly);
int runA380FlareResponse(const QString& directory);
int runValidationBatch(const QString& directory);
int runGroundCalibration(const QString& directory,bool legacy=false,bool mathsOnly=false);
int runMassPropertiesBatch(const QString& directory, bool mathsOnly=false);
int runA320GearDragBatch(const QString& directory, bool sensitivityOnly);
int runA380CleanBatch(const QString& directory);
int runA380Stage2Batch(const QString& directory, bool sensitivityOnly);
int runA380HighLiftBatch(const QString& directory, bool baselineOnly);
int runA380GearBatch(const QString& directory, bool sensitivityOnly);
int runA320LateralBatch(const QString& directory, bool probesOnly, bool neutralOnly);
int runA320LongitudinalDisturbances(const QString& directory, bool legacyHinges);
int runAirbusSpoilerBatch(const QString& directory, bool legacy);
int runAirbusSpoilerScheduling(const QString& directory);
int runSR22Calibration(const QString& directory);
int runSR22EquilibriumFollowup(const QString& directory);
int runA380LateralBatch(const QString& directory, const QStringList& geometryFiles);
}
