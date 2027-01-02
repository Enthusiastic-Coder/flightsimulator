#include "stdafx.h"
#include "RotationStudy.h"
#include "PhysicsKernel.h"
#include "ImpactExperiment.h"
#include "SuspensionClock.h"
#include "FlightCalibration.h"
#include "AirbusAvionics.h"
#include "AircraftMassProperties.h"
#include "AirProperties.h"
#include "BA320RigidBody.h"
#include "BA380RigidBody.h"
#include "HarrierRigidBody.h"
#include "EnvironmentWeather.h"
#include "AeroSectionElementForceGenerator.h"
#include "A320HighLiftReference.h"
#include "LongitudinalTrim.h"
#include "MouseJoystickInput.h"
#include "ReplayLibrary.h"
#include "SR22RigidBody.h"
#include "WorldSystem.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QTextStream>
#include <QFileInfo>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <utility>
#include <type_traits>
#include <stdexcept>
#include <initializer_list>

using namespace FlightCalibration;

namespace
{
constexpr double knot = 0.514444, foot = 0.3048, gravity = 9.80665;
constexpr double radians = 0.017453292519943295;
// Loaded scenarios within the prepared IO-550-N model's 3,600 lb basis.
// The simulator retains its authored 32-degree FULL detent.
constexpr double sr22Light = 1250, sr22Heavy = 1600; // Representative loaded scenarios.
const GPSLocation testOrigin(51.464951, -0.434115);
const Profile a320{"A320", A320HighLiftReference::referenceAreaM2, 42800, 42800, 62500, true, true,
    {{"CLEAN",0,0,0},{"CONF 1",0,18,1},{"CONF 1+F",10,18,1},{"CONF 2",15,22,2},
     {"CONF 3",20,22,3},{"FULL",35,27,4}}};
const Profile a380{"A380", 845, 276800, 276800, 500000, true, true,
    {{"CLEAN",0,0,0},{"CONF 1",0,20,1},{"CONF 1+F",8,20,1},{"CONF 2",17,20,2},
     {"CONF 3",26,23,3},{"FULL",33,23,4}}};
const Profile sr22{"SR22", SR22Reference::area, 1400, sr22Light, SR22Reference::massMax, false, false,
    {{"UP",0,0,0},{"HALF",16,0,1},{"FULL",32,0,2}}};

struct Controls
{
    double trim=0,elevator=0,aileron=0,rudder=0;
    std::optional<double> rightAileron;
    std::optional<std::array<double,6>> individualAilerons;
};
struct Perturbation { double beta = 0; Vector3D rates; };
struct Surfaces { AeroControlSurface *elevatorL, *elevatorR, *aileronL, *aileronR, *rudder, *trimL, *trimR; };

bool finite(const Vector3D& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void setSurface(JSONRigidBody& body, AeroControlSurface* surface, double degrees, bool immediate)
{
    if (!surface)
        return;
    const float angle = static_cast<float>(degrees);
    body.hydraulics().setDeflection(surface, angle, 0);
    if (immediate && surface->getDeflection() != angle)
        surface->setDeflection(angle);
}

void command(JSONRigidBody& body, const Surfaces& surfaces, const Controls& controls, bool immediate)
{
    setSurface(body, surfaces.elevatorL, controls.elevator, immediate);
    setSurface(body, surfaces.elevatorR, controls.elevator, immediate);
    setSurface(body, surfaces.aileronL, controls.aileron, immediate);
    setSurface(body, surfaces.aileronR, controls.rightAileron.value_or(-controls.aileron), immediate);
    setSurface(body, surfaces.rudder, controls.rudder, immediate);
    setSurface(body, surfaces.trimL, controls.trim, immediate);
    setSurface(body, surfaces.trimR, controls.trim, immediate);
}

struct Planform { double area = 0; int strips = 0; };
Planform planform(const AeroForceGenerator& wing)
{
    Planform result;
    for (std::size_t i = 0; i < wing.size(); ++i)
    {
        const auto* section = wing.element(i);
        const auto origin = section->getBoundary(0).toDouble();
        const auto a = section->getBoundary(1).toDouble() - origin;
        const auto b = section->getBoundary(2).toDouble() - origin;
        const auto c = section->getBoundary(3).toDouble() - origin;
        result.area += (std::abs((a ^ b).y) + std::abs((b ^ c).y)) / 2;
        result.strips += static_cast<int>(section->size());
    }
    return result;
}

void setPose(JSONRigidBody& body, const A320TrimCondition& condition, const A320TrimPoint& point,
    const GPSLocation& position, double heading, const Vector3D& wind, Perturbation perturbation)
{
    body.setWorldFrame();
    body.setForce({});
    body.setTorque({});
    body.setMass(condition.massKg);
    body.setPosition(position);
    const auto yaw = MathSupport<double>::MakeQHeading(heading);
    body.setOrientation(position.makeQOrientation() * yaw * MathSupport<double>::MakeQ(point.pitchDeg, 0, 0));
    const double beta = perturbation.beta * radians, gamma = condition.flightPathDeg * radians;
    const double speed = condition.tasMps;
    const Vector3D velocity(speed * std::sin(beta), speed * std::cos(beta) * std::sin(gamma),
                           -speed * std::cos(beta) * std::cos(gamma));
    body.setVelocity(QVRotate(body.getQGps(), QVRotate(yaw, velocity)) + wind);
    body.setAngularVelocity(perturbation.rates.x, perturbation.rates.y, perturbation.rates.z);
    body.GSRigidBody::update(0.0);
}

const DiagnosticComponent& load(const AerodynamicSnapshot& snapshot, ForceGroup group)
{
    return snapshot.components[static_cast<std::size_t>(group)];
}

void readMotion(const JSONRigidBody& body, AerodynamicSnapshot& s)
{
    const auto wind = body.instrumentWindWorld().value_or(Vector3D{});
    const auto air = body.velocityBody() - body.toLocalFrame(wind);
    const auto ground = QVRotate(~body.getQGps(), body.velocity());
    s.altitude = body.Height();
    s.density = AirProperties::Density(s.altitude);
    s.tas = air.Magnitude();
    s.ias = AirProperties::Airspeed(s.tas / knot, s.altitude, 0) * knot;
    s.mach = s.tas / AirProperties::SpeedOfSound(s.altitude, 0);
    s.dynamicPressure = .5 * s.density * s.tas * s.tas;
    s.groundSpeed = std::hypot(ground.x, ground.z);
    s.verticalSpeedMps = ground.y;
    s.flightPathDeg = RadiansToDegrees(std::atan2(ground.y, s.groundSpeed));
    const auto& attitude = body.getEuler();
    s.attitudeDeg = {-attitude.x, attitude.z, attitude.y};
    if (s.tas > 1e-6)
    {
        s.aoa = RadiansToDegrees(std::atan2(-air.y, -air.z));
        s.sideslip = RadiansToDegrees(std::asin(std::clamp(air.x / s.tas, -1.0, 1.0)));
    }
    s.mass = body.getMass();
    s.cg = body.cg();
    s.rates = body.angularVelocity();
}
}

struct FlightCalibrationAccess
{
    static void setFlareParameters(TrackerAirbusRigidBody& body,const AirbusFlare::Parameters* parameters)
    {
        body._calibrationFlareParameters=parameters;
    }
    static void requestManualTrim(TrackerAirbusRigidBody& body,int direction,double dt)
    {
        if (direction)
            body.manualPitchTrimRequested();
        if (auto* a320=dynamic_cast<BAAirbus320JSONRigidBody*>(&body))
        {
            a320->_trimInput=direction;
            return;
        }
        if (direction)
        {
            const auto surfaces=body.controlledSurfaces();
            const auto trim=std::clamp(surfaces.stabiliser->getDeflection()+static_cast<float>(direction*dt),-10.f,10.f);
            body.hydraulics().setDeflection(surfaces.stabiliser,trim,0);
            body.hydraulics().setDeflection(surfaces.stabiliserR,trim,0);
        }
    }
    static void setSpoilerTest(TrackerAirbusRigidBody& body,std::size_t group,double fraction,bool immediate)
    {
        body.setSpoilerRequest(group,fraction);
        if (immediate)
            body._spoilerControls[group]->setDeflection(static_cast<float>(-body.spoilerTarget(group)));
    }
    static void setLegacySpoilerTest(TrackerAirbusRigidBody& body,bool legacy)
    {
        body._spoilerModel.enabled=!legacy;
        if (body._type==TrackerAircraftExterior::Type::A320)
            for (std::size_t i=0;i<body._spoilerCount;++i)
                body._spoilerControls[i]->useExternalAerodynamics(!legacy);
    }
    static void setSpoilerParameters(TrackerAirbusRigidBody& body,AirbusSpoilers::Parameters parameters)
    {
        body._spoilerModel=parameters;
    }
    static Surfaces surfaces(BAAirbus320JSONRigidBody& b)
    {
        return {b._left_tail_wing.element(0)->controlSurfaceN(0), b._right_tail_wing.element(0)->controlSurfaceN(0),
            b._left_wing.element(0)->controlSurfaceN(0), b._right_wing.element(0)->controlSurfaceN(0),
            b._vertical_tail.element(0)->controlSurfaceN(0), b._left_tail_wing.controlSurface0(), b._right_tail_wing.controlSurface0()};
    }
    static bool ready(BAAirbus320JSONRigidBody& b)
    {
        return b._left_wing.size() > 1 && b._right_wing.size() > 1 && b._left_tail_wing.size() &&
            b._right_tail_wing.size() && b._vertical_tail.size() && b._left_tail_wing.controlSurface0() &&
            b._right_tail_wing.controlSurface0() && b._left_wing.element(0)->controlSurfaceCount() >= 2 &&
            b._right_wing.element(0)->controlSurfaceCount() >= 2 && b._left_wing.element(1)->controlSurfaceCount() &&
            b._right_wing.element(1)->controlSurfaceCount() && b._left_tail_wing.element(0)->controlSurfaceCount() &&
            b._right_tail_wing.element(0)->controlSurfaceCount() && b._vertical_tail.element(0)->controlSurfaceCount();
    }
    static std::array<const AeroForceGenerator*,4> wings(const BAAirbus320JSONRigidBody& b)
    {
        return {&b._left_wing,&b._right_wing,&b._left_tail_wing,&b._right_tail_wing};
    }
    static Matrix3x3F inertia(const BAAirbus320JSONRigidBody& b)
    {
        return static_cast<const JSONRigidBody&>(b).physicalInertia();
    }
    static int engineIndex(const BAAirbus320JSONRigidBody& b, const GSForceGenerator& g)
    {
        return &g == &b._left_engine ? 0 : &g == &b._right_engine ? 1 : -1;
    }
    static ForceGroup group(const BAAirbus320JSONRigidBody& b, const GSForceGenerator& g)
    {
        if (&g == &b._vertical_tail) return ForceGroup::Fin;
        if (&g == &b._gravityFG) return ForceGroup::Gravity;
        if (&g == &b._left_engine) return ForceGroup::LeftEngine;
        if (&g == &b._right_engine) return ForceGroup::RightEngine;
        if (dynamic_cast<const SpringForceGenerator*>(&g)) return ForceGroup::Ground;
        return ForceGroup::Other;
    }
    static bool initialise(BAAirbus320JSONRigidBody& b, const A320TrimCondition& c, double throttle)
    {
        b._landingGear.reset();
        if (!c.gearDown && !b._landingGear.toggle(b))
            return false;
        b._landingGear.update(AircraftLandingGear::travelSeconds);
        b._highLift = {a320.configurations[c.configuration].lever,c.configuration,
            static_cast<float>(c.flapDeg),static_cast<float>(c.slatDeg),1};
        b.updateHighLift(0);
        b._left_engine.reset();
        b._right_engine.reset();
        b.setPower(static_cast<float>(throttle));
        b._left_engine.initialiseFlightSpools(b);
        b._right_engine.initialiseFlightSpools(b);
        return true;
    }
    static void settleEngineAtIdle(BAAirbus320JSONRigidBody& b,int index)
    {
        auto& engine=index==0 ? b._left_engine : b._right_engine;
        engine._thrust_percent=0;
        engine.initialiseFlightSpools(b);
    }
    static std::array<AeroControlSurface*,4> spoilers(BAAirbus320JSONRigidBody& b)
    {
        return {b._left_wing.element(0)->controlSurfaceN(2), b._left_wing.element(1)->controlSurfaceN(1),
            b._right_wing.element(0)->controlSurfaceN(2), b._right_wing.element(1)->controlSurfaceN(1)};
    }
    static void useA320LegacyRootHinges(BAAirbus320JSONRigidBody& b,bool keepNeutralNormals=true)
    {
        const auto controls=surfaces(b);
        for (auto* control : {controls.aileronL,controls.aileronR,controls.rudder})
        {
            control->useBoundaryHingeRotation(false);
            if (!keepNeutralNormals)
                control->preservePanelNeutralNormals(false);
        }
        for (auto* spoiler : spoilers(b))
        {
            spoiler->useBoundaryHingeRotation(false);
            if (!keepNeutralNormals)
                spoiler->preservePanelNeutralNormals(false);
        }
    }
    static void setElevatorCommand(BAAirbus320JSONRigidBody& b, double value)
    {
        b._elevatorCommand = static_cast<float>(value);
    }
    static void setGearDragForSensitivity(BAAirbus320JSONRigidBody& b, double deltaCd)
    {
        b.configureLandingGearDrag(deltaCd);
    }
    static double activeGearDragCoefficient()
    {
        return BAAirbus320JSONRigidBody::landingGearDragCoefficient();
    }
    static void advanceGearActuator(BAAirbus320JSONRigidBody& b, double dt)
    {
        b._landingGear.update(dt);
    }
    static std::array<Vector3D, 3> gearForcePoints(BAAirbus320JSONRigidBody& b)
    {
        return {b._front_wheel.getContactPoint(), b._left_wheel.getContactPoint(), b._right_wheel.getContactPoint()};
    }
    static void read(const BAAirbus320JSONRigidBody& b, AerodynamicSnapshot& s)
    {
        s.flapLever = b._highLift.lever;
        s.flapConfiguration = b._highLift.configuration;
        s.flap = b._highLift.flap;
        s.slat = b._highLift.slat;
        const auto gear = b._landingGear.state(false);
        s.gearExtension = gear.extension;
        s.gearCommandedDown = gear.commandedDown;
    }
    static std::vector<Engine> engines(const BAAirbus320JSONRigidBody& b, const AerodynamicSnapshot& s)
    {
        std::vector<Engine> result;
        for (int i=0;i<2;++i)
        {
            const auto e=b.engineState(i==0);
            result.push_back({e.throttlePercent,e.thrustNewtons,s.calibrationEngineWrenches[i].moment.x,
                              e.commandedN1,e.n1,e.n2,{},{},{},e.availableThrustNewtons});
        }
        return result;
    }
    static bool canPlace(BAAirbus380JSONRigidBody& b, const GPSLocation& position, const A320TrimPoint& point,
                         double heading, WorldSystem& world)
    {
        const auto orientation = MathSupport<double>::MakeQHeading(heading) * MathSupport<double>::MakeQ(point.pitchDeg,0,0);
        for (auto* wheel : {&b._front_wheel,&b._left_front_wheel,&b._right_front_wheel,&b._left_back_wheel,&b._right_back_wheel})
        {
            HeightData terrain;
            const auto contact = wheel->spring().equilibriumContactPosition(wheel->getContactPoint());
            const auto offset = QVRotate(orientation,contact-b.cg())+b.cg();
            const GPSLocation gps(position.position()+QVRotate(position.makeQOrientation(),offset));
            if (!world.getHeightFromPosition(gps,terrain) || !(terrain.Height()>30))
                return false;
        }
        return true;
    }
    static bool canPlace(const SR22RigidBody&, const GPSLocation&, const A320TrimPoint&, double, WorldSystem&)
    {
        return true; // Fixed gear; the aircraft origin must already clear the terrain by 30 m.
    }

    static Surfaces surfaces(BAAirbus380JSONRigidBody& b)
    {
        return {b._left_tail_wing.element(0)->controlSurfaceN(0), b._right_tail_wing.element(0)->controlSurfaceN(0),
            b._left_wing.element(0)->controlSurfaceN(0), b._right_wing.element(0)->controlSurfaceN(0),
            b._vertical_tail.element(0)->controlSurfaceN(0), b._left_tail_wing.controlSurface0(), b._right_tail_wing.controlSurface0()};
    }
    static Surfaces surfaces(SR22RigidBody& b)
    {
        return {b.pitchSurface(b._leftTail), b.pitchSurface(b._rightTail), b.rollSurface(b._leftWing),
            b.rollSurface(b._rightWing), b.pitchSurface(b._fin), nullptr, nullptr};
    }
    static Matrix3x3F inertia(const BAAirbus380JSONRigidBody& b)
    {
        return static_cast<const JSONRigidBody&>(b).physicalInertia();
    }
    static Matrix3x3F inertia(const SR22RigidBody& b) { return b.physicalInertia(); }

    static bool ready(BAAirbus380JSONRigidBody& b)
    {
        return b._left_wing.size() > 1 && b._right_wing.size() > 1 && b._left_tail_wing.size() &&
            b._right_tail_wing.size() && b._vertical_tail.size() && b._left_tail_wing.controlSurface0() &&
            b._right_tail_wing.controlSurface0() && b._left_wing.element(0)->controlSurfaceCount() &&
            b._right_wing.element(0)->controlSurfaceCount() && b._left_tail_wing.element(0)->controlSurfaceCount() &&
            b._right_tail_wing.element(0)->controlSurfaceCount() && b._vertical_tail.element(0)->controlSurfaceCount();
    }
    static bool ready(SR22RigidBody&) { return true; } // Constructor validates all loaded surfaces.

    static void configureA380Wing(JSONRigidBody& body, A380CleanAerodynamics::Stage stage)
    {
        static_cast<BAAirbus380JSONRigidBody&>(body).configureCleanAerodynamics(stage);
    }
    static void configureA380Effects(JSONRigidBody& body, A380CleanAerodynamics::AirframeEffects effects)
    {
        static_cast<BAAirbus380JSONRigidBody&>(body).configureAirframeEffects(effects);
    }
    static auto a380Gear(JSONRigidBody& body)
    {
        return static_cast<BAAirbus380JSONRigidBody&>(body).gearAssemblies();
    }
    static void advanceA380Gear(JSONRigidBody& body, double dt)
    {
        static_cast<BAAirbus380JSONRigidBody&>(body)._landingGear.update(dt);
    }
    static A380HighLiftAerodynamics::Increments a380Devices(JSONRigidBody& body, const SectionAerodynamicSample& panel,
                                                             double cleanCl)
    {
        return static_cast<BAAirbus380JSONRigidBody&>(body).calibratedDeviceIncrements(panel.aoa,panel.mach,*panel.panel,cleanCl);
    }
    static void advanceA380Devices(JSONRigidBody& body, double dt)
    {
        static_cast<BAAirbus380JSONRigidBody&>(body).advanceHighLiftActuators(dt);
    }
    static std::array<Vector3D,4> a380WakeParts(JSONRigidBody& body)
    {
        const auto& b=static_cast<BAAirbus380JSONRigidBody&>(body);
        const auto clean=[&](const A380HighLiftWing& wing) {
            if (b._airframeEffects.cleanTailWake) return wing.cleanWake();
            Vector3D sum;
            double area=0;
            for (std::size_t i=0;i<wing.size();++i)
                for (std::size_t j=0;j<wing.element(i)->size();++j)
                {
                    const auto* strip=wing.element(i)->element(j);
                    for (std::size_t k=0;k<strip->size();++k)
                    {
                        const auto* panel=strip->element(k);
                        const double weight=panel->getArea();
                        sum+=(panel->getDownWash()-panel->additionalDownwash())*weight;
                        area+=weight;
                    }
                }
            return area>0 ? sum/area : Vector3D{};
        };
        return {clean(b._left_wing),clean(b._right_wing),b._left_wing.additionalWake(),b._right_wing.additionalWake()};
    }

    static std::array<const AeroForceGenerator*, 4> wings(const BAAirbus380JSONRigidBody& b)
    {
        return {&b._left_wing, &b._right_wing, &b._left_tail_wing, &b._right_tail_wing};
    }
    static std::array<const AeroForceGenerator*, 4> wings(const SR22RigidBody& b)
    {
        return {&b._leftWing, &b._rightWing, &b._leftTail, &b._rightTail};
    }
    static ForceGroup group(const BAAirbus380JSONRigidBody& b, const GSForceGenerator& g)
    {
        if (&g == &b._custom_fg) return ForceGroup::Parasite; // Isolated airframes never receive custom debug forces.
        if (&g == &b._vertical_tail) return ForceGroup::Fin;
        if (&g == &b._gravityFG) return ForceGroup::Gravity;
        if (const int engine = engineIndex(b, g); engine >= 0)
            return engine < 2 ? ForceGroup::LeftEngine : ForceGroup::RightEngine;
        if (dynamic_cast<const SpringForceGenerator*>(&g)) return ForceGroup::Ground;
        return ForceGroup::Other;
    }
    static ForceGroup group(const SR22RigidBody& b, const GSForceGenerator& g)
    {
        return b.SR22RigidBody::aerodynamicGroup(g);
    }
    static int engineIndex(const BAAirbus380JSONRigidBody& b, const GSForceGenerator& g)
    {
        for (int i = 0; i < 4; ++i)
            if (&g == &b._engine[i]) return i;
        return -1;
    }
    static int engineIndex(const SR22RigidBody& b, const GSForceGenerator& g) { return &g == &b._propeller ? 0 : -1; }

    static bool initialise(BAAirbus380JSONRigidBody& b, const A320TrimCondition& c, double throttle)
    {
        b._landingGear.reset();
        if (!c.gearDown && !b._landingGear.toggle(b))
            return false;
        b._landingGear.update(AircraftLandingGear::travelSeconds);
        b._highLift = {a380.configurations[c.configuration].lever, c.configuration, c.flapDeg, c.slatDeg};
        b.setPower(static_cast<float>(throttle));
        for (auto& engine : b._engine)
        {
            engine.reset();
            engine.initialiseFlightSpools(b);
        }
        return true;
    }
    static bool initialise(SR22RigidBody& b, const A320TrimCondition& c, double throttle)
    {
        b._flapDetent = c.configuration;
        b._flapDegrees = c.flapDeg;
        b.setPower(static_cast<float>(throttle));
        b._propeller.settle(b);
        return true;
    }
    static void read(const BAAirbus380JSONRigidBody& b, AerodynamicSnapshot& s)
    {
        const auto& highLift = b.highLiftState();
        s.flapLever = highLift.lever;
        s.flapConfiguration = highLift.configuration;
        s.flap = highLift.flap;
        s.slat = highLift.slat;
        const auto gear = b._landingGear.state(false);
        s.gearExtension = gear.extension;
        s.gearCommandedDown = gear.commandedDown;
    }
    static void read(const SR22RigidBody& b, AerodynamicSnapshot& s)
    {
        s.flapLever = s.flapConfiguration = b._flapDetent;
        s.flap = b._flapDegrees;
        s.gearExtension = s.gearCommandedDown = 1;
        s.trimLeft=s.trimRight=b.manualTrim();
    }
    static std::vector<Engine> engines(const BAAirbus380JSONRigidBody& b, const AerodynamicSnapshot& s)
    {
        std::vector<Engine> data;
        for (int i = 0; i < 4; ++i)
        {
            const auto e = b.engineState(i, false);
            data.push_back({e.throttlePercent, e.thrustNewtons, s.calibrationEngineWrenches[i].moment.x,
                            e.commandedN1, e.n1, e.n2, e.n3, {}, {}, e.availableThrustNewtons});
        }
        return data;
    }
    static std::vector<Engine> engines(const SR22RigidBody& b, const AerodynamicSnapshot& s)
    {
        const auto& e = b._propeller;
        const auto& p=e.loads;
        const double hp=p.shaftPower/745.699872;
        return {{e.throttle,e.thrustNewtons,s.calibrationEngineWrenches[0].moment.x,{},{},{},{},e.rpm,hp,{},
                 p.shaftPower/1000,p.availablePower/1000,e.state.pitch,p.propTorque,p.advanceRatio,p.efficiency,
                 std::max(0.,-p.thrust),p.diskInflow}};
    }
    static void sr22Stage(SR22RigidBody& b,int stage)
    {
        b.configureCalibrationStage(static_cast<SR22RigidBody::CalibrationStage>(stage));
    }
    static void sr22Propeller(SR22RigidBody& b,SR22Propeller::EngineMode mode,bool isolated=false)
    {
        b._propeller.mode=mode;
        b._propeller.isolated=isolated;
    }
    static void precisionStudy(JSONRigidBody& body,bool enabled)
    {
        if (auto* sr=dynamic_cast<SR22RigidBody*>(&body))
            sr->_propeller.precisionBalance=enabled;
    }
    static void engineStudy(JSONRigidBody& body)
    {
        if (auto* a=dynamic_cast<BAAirbus320JSONRigidBody*>(&body))
            a->_left_engine.studyThroughCG=a->_right_engine.studyThroughCG=true;
        if (auto* b=dynamic_cast<BAAirbus380JSONRigidBody*>(&body))
            for (auto& engine:b->_engine) engine.studyThroughCG=true;
    }
    static void sr22PropellerAudit(SR22RigidBody& body, bool thrust, bool torque, bool wash)
    {
        body._propeller.isolated=!thrust;
        body._propeller.auditHousingTorque=torque;
        body._auditAxialWash=wash;
    }
    static void sr22WheelLoads(SR22RigidBody& b,QStringList& row)
    {
        const auto up=b.toLocalFrame(QVRotate(b.getQGps(),Vector3D(0,1,0)));
        for (auto& wheel : b._wheels)
            row << QString::number(wheel.spring().isGroundContact() ?
                    std::max(0.,wheel.spring().getBodyForce()*up) : 0.,'g',17);
    }
};

namespace
{
class IsolatedTerrain final : public WorldSystem
{
public:
    void setGroundSlope(double pitch, double bank) { _groundSlope = {pitch,0,bank}; }

    bool getHeightFromPosition(const GPSLocation& position, HeightData& data) const override
    {
        if (_groundSlope == Vector3D{})
            return WorldSystem::getHeightFromPosition(position,data);
        const auto rotation = MathSupport<double>::MakeQOrientation(_groundSlope);
        const auto normal = QVRotate(rotation,Vector3D(0,1,0));
        const auto offset = QVRotate(~testOrigin.makeQOrientation(),position.position()-testOrigin.position());
        data.setData(static_cast<float>(normal*offset),rotation.toFloat());
        return true;
    }

private:
    Vector3D _groundSlope;
};

class TestAirframe
{
public:
    virtual ~TestAirframe() = default;
    virtual bool ready() const = 0;
    virtual void setGroundSlope(double pitch,double bank) = 0;
    virtual Weather& testAtmosphere() = 0;
    virtual JSONRigidBody& body() = 0;
    virtual Surfaces surfaces() = 0;
    virtual std::array<const AeroForceGenerator*, 4> geometry() const = 0;
    virtual Vector3D inertia() const = 0;
    virtual bool configure(const A320TrimCondition& condition, double throttle) = 0;
    virtual void applyControls(const Controls& controls, bool immediate) = 0;
    virtual void step(double dt) = 0;
    virtual const AerodynamicSnapshot& snapshot() const = 0;
    virtual std::vector<Engine> engines() const = 0;
    virtual void record(double dt) = 0;
    virtual void captureSections(bool enabled) = 0;
    virtual const std::vector<SectionAerodynamicSample>& sections() const = 0;
};

template<class Body>
class IsolatedAircraft final : public Body, public TestAirframe
{
public:
    template<class... Args>
    explicit IsolatedAircraft(Args&&... args) : Body(std::forward<Args>(args)...)
    {
        if (!FlightCalibrationAccess::ready(*this))
            return;
        // Use the ordinary geometry and recorder setup without creating an OpenGL exterior.
        static_cast<JSONRigidBody&>(*this).initialiseGeometry();
        this->onInitialise(&_environment);
        if constexpr (std::is_base_of_v<TrackerAirbusRigidBody,Body>)
            this->setSpoilerSchedulingActive(false);
        _ready = true;
    }

    bool ready() const override { return _ready; }
    void setGroundSlope(double pitch,double bank) override { _environment.setGroundSlope(pitch,bank); }
    Weather& testAtmosphere() override { return _environment.atmosphere(); }
    JSONRigidBody& body() override { return *this; }
    Surfaces surfaces() override { return FlightCalibrationAccess::surfaces(*this); }
    std::array<const AeroForceGenerator*, 4> geometry() const override { return FlightCalibrationAccess::wings(*this); }
    Vector3D inertia() const override
    {
        const auto matrix = FlightCalibrationAccess::inertia(*this);
        return {matrix.e11, matrix.e22, matrix.e33};
    }
    bool configure(const A320TrimCondition& c, double throttle) override
    {
        return FlightCalibrationAccess::initialise(*this, c, throttle);
    }
    void applyControls(const Controls& controls, bool immediate) override
    {
        if constexpr (std::is_same_v<Body,BAAirbus320JSONRigidBody>)
            FlightCalibrationAccess::setElevatorCommand(*this, controls.elevator);
        if constexpr (std::is_same_v<Body,SR22RigidBody>)
        {
            auto bounded=controls;
            bounded.aileron=std::clamp(bounded.aileron,-double(Body::aileronTravel),double(Body::aileronTravel));
            bounded.rudder=std::clamp(bounded.rudder,-20.,20.);
            auto lateral=surfaces();
            lateral.elevatorL=lateral.elevatorR=nullptr;
            command(*this,lateral,bounded,immediate);
            this->setPitchCommands(static_cast<float>(controls.elevator),static_cast<float>(controls.trim),immediate);
        }
        else
        {
            command(*this,surfaces(),controls,immediate);
            if constexpr (std::is_same_v<Body,BAAirbus380JSONRigidBody>)
            {
                this->commandLinkedAilerons(static_cast<float>(controls.aileron),
                    static_cast<float>(controls.rightAileron.value_or(-controls.aileron)),0,immediate);
                if (controls.individualAilerons)
                    for (std::size_t i=0;i<controls.individualAilerons->size();++i)
                        setSurface(*this,this->aileron(i),(*controls.individualAilerons)[i],immediate);
            }
        }
    }
    void step(double dt) override
    {
        _environment.atmosphere().advance(dt);
        advanceIsolatedFlightStep(*this, dt);
    }
    const AerodynamicSnapshot& snapshot() const override { return _capture.snapshot; }
    std::vector<Engine> engines() const override { return FlightCalibrationAccess::engines(*this, snapshot()); }
    void record(double dt) override { this->recordCalibrationPose(dt); }
    void captureSections(bool enabled) override { _capture.collectSections = enabled; }
    const std::vector<SectionAerodynamicSample>& sections() const override { return _capture.sections; }

private:
    AerodynamicCapture* takeAerodynamicCapture() override { return &_capture; }
    ForceGroup aerodynamicGroup(const GSForceGenerator& generator) const override
    {
        const auto groups = {ForceGroup::LeftWing, ForceGroup::RightWing, ForceGroup::LeftTail, ForceGroup::RightTail};
        const auto wing = geometry();
        const auto match = std::find(wing.begin(), wing.end(), &generator);
        if (match != wing.end())
            return *(groups.begin() + std::distance(wing.begin(), match));
        return FlightCalibrationAccess::group(*this, generator);
    }
    int calibrationEngineIndex(const GSForceGenerator& generator) const override
    {
        return FlightCalibrationAccess::engineIndex(*this, generator);
    }
    void readAerodynamicState(AerodynamicCapture& capture, double) override
    {
        auto& s = capture.snapshot;
        readMotion(*this, s);
        FlightCalibrationAccess::read(*this, s);
        const auto c = surfaces();
        s.elevatorLeft = c.elevatorL->getDeflection();
        s.elevatorRight = c.elevatorR->getDeflection();
        s.elevatorCommand = this->hydraulics().getDeflection(c.elevatorL);
        s.calibrationAileron = c.aileronL->getDeflection();
        s.calibrationRudder = c.rudder->getDeflection();
        if (c.trimL)
        {
            s.trimLeft = c.trimL->getDeflection();
            s.trimRight = c.trimR->getDeflection();
        }
    }

    IsolatedTerrain _environment;
    AerodynamicCapture _capture;
    bool _ready = false;
};

std::unique_ptr<TestAirframe> create(Aircraft type, A380CleanAerodynamics::Stage stage = A380CleanAerodynamics::Stage::Final,
                                    A380CleanAerodynamics::AirframeEffects effects = A380CleanAerodynamics::productionEffects)
{
    auto study=[](std::unique_ptr<TestAirframe> a){
        if (a && a->ready())
        {
            auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(&a->body());
            int n=qEnvironmentVariableIntValue("FS_4GC2_RETRIM");
            if (jet && n>=1 && n<=3)
                jet->selectAeroStudy(static_cast<TrackerAirbusRigidBody::AeroStudy>(n));
        }
        return a;
    };
    if (type == Aircraft::A320)
        return study(std::make_unique<IsolatedAircraft<BAAirbus320JSONRigidBody>>("BAA320:A320_Trim"));
    if (type == Aircraft::SR22)
        return std::make_unique<IsolatedAircraft<SR22RigidBody>>(Airport::EGLL);
    for (const auto* name : {"Models/BAA380/BAAirbusA380.body", "Models/BAA380/A380.afl",
                              "Models/BAA380/NACA 0009 (symmetrical).afl"})
        if (!std::ifstream(name))
            return {};
    auto aircraft = std::make_unique<IsolatedAircraft<BAAirbus380JSONRigidBody>>("BAA380:A380_Trim");
    if (aircraft->ready())
    {
        if (stage != A380CleanAerodynamics::Stage::Final)
            FlightCalibrationAccess::configureA380Wing(aircraft->body(), stage);
        FlightCalibrationAccess::configureA380Effects(aircraft->body(),effects);
    }
    return study(std::move(aircraft));
}

void configureCondition(A320TrimCondition& c, Aircraft type, int index)
{
    c.configuration = index;
    const auto& config = profile(type).configurations[index];
    c.flapDeg = config.flap;
    c.slatDeg = config.slat;
}
std::optional<A320TrimCondition> conditionFor(const Input& input)
{
    const auto& model = profile(input.aircraft);
    const bool approach = input.test == A320TrimCase::Approach;
    if (!(input.massKg >= model.minimumMass && input.massKg <= model.maximumMass) ||
        !(input.altitudeFt >= (approach ? 100 : 300) && input.altitudeFt <= (model.machCruise ? 45000 : 17500)) ||
        !std::isfinite(input.speed) || input.configuration < 0 ||
        input.configuration >= static_cast<int>(model.configurations.size()))
        return {};
    A320TrimCondition c;
    c.massKg = input.massKg;
    c.altitudeM = input.altitudeFt * foot;
    const auto sound = AirProperties::SpeedOfSound(c.altitudeM, 0);
    c.tasMps = approach ? AirProperties::TAS(input.speed, c.altitudeM, 0) * knot
        : model.machCruise ? input.speed * sound : input.speed * knot;
    if (!(c.tasMps > 20 && c.tasMps < .95 * sound))
        return {};
    c.mach = c.tasMps / sound;
    c.iasKnots = approach ? input.speed : AirProperties::Airspeed(c.tasMps / knot, c.altitudeM, 0);
    if (approach && (!std::isfinite(input.approachFlightPathDeg) || input.approachFlightPathDeg >= 0 ||
                     input.approachFlightPathDeg < -8))
        return {};
    c.flightPathDeg = approach ? input.approachFlightPathDeg : 0;
    c.gearDown = !model.independentTrim || input.gearDown.value_or(approach);
    configureCondition(c, input.aircraft, approach ? input.configuration : 0);
    return c;
}

A320TrimPoint pointFor(const A320TrimCondition& c, const TrimCoordinates& x, Controls controls)
{
    A320TrimPoint p;
    p.aoaDeg = x[0];
    p.pitchDeg = x[0] + c.flightPathDeg;
    p.trimDeg = x[1]; // Root coordinate: stabiliser on A380, sustained elevator on SR22.
    p.elevatorDeg = controls.elevator;
    p.throttlePercent = x[2];
    return p;
}
Controls solutionControls(Aircraft type, const A320TrimPoint& p)
{
    return {type==Aircraft::SR22 || profile(type).independentTrim ? p.trimDeg : 0.0, p.elevatorDeg};
}

class Evaluation
{
public:
    Evaluation(Aircraft type, TestAirframe& aircraft) : model(profile(type)), airframe(aircraft) {}

    std::optional<Sample> sample(const A320TrimCondition& c, A320TrimPoint point, Controls controls,
                                 Perturbation perturbation = {}, bool forceOnly = false)
    {
        rejection.clear();
        auto& body = airframe.body();
        const GPSLocation position(testOrigin, static_cast<float>(c.altitudeM));
        setPose(body, c, point, position, 0, {}, perturbation);
        if (!airframe.configure(c, point.throttlePercent))
        {
            rejection = "Aircraft configuration unavailable";
            return {};
        }
        airframe.applyControls(controls, true);
        airframe.step(0);
        const auto& loads = airframe.snapshot();
        const double limiter = loads.integrationAdjustment.moment.Magnitude();
        if (std::isfinite(limiter) && limiter > 1)
        {
            ++limiterEvents;
            maxLimiter = std::max(maxLimiter, limiter);
        }
        const auto& wrench = forceOnly ? loads.beforeIntegration : loads.total;
        if (!finite(wrench.force) || !finite(wrench.moment) || !std::isfinite(limiter))
            rejection = "Non-finite accumulated wrench";
        else if (!std::isfinite(loads.aoa) || std::abs(loads.aoa-point.aoaDeg)>1e-4 ||
                 !std::isfinite(loads.sideslip) || std::abs(loads.sideslip-perturbation.beta)>1e-4)
            rejection = "Airflow angle differs from set point";
        else if (load(loads,ForceGroup::Ground).wrench.force.Magnitude()>1)
            rejection = "Resolved ground contact";
        else if (!forceOnly && limiter>1)
            rejection = "Post-accumulation torque limiter";
        if (!rejection.isEmpty()) return {};
        auto result=assemble(point);
        if (forceOnly)
        {
            result.loads.total=wrench;
            const auto alpha=loads.aoa*radians, beta=loads.sideslip*radians;
            result.point.alongN=wrench.force*Vector3D(std::sin(beta),-std::sin(alpha)*std::cos(beta),-std::cos(alpha)*std::cos(beta));
            result.point.normalN=wrench.force*Vector3D(0,std::cos(alpha),-std::sin(alpha));
            result.point.pitchNm=wrench.moment.x;
        }
        return result;
    }

    Sample assemble(A320TrimPoint point)
    {
        Sample result;
        result.loads = airframe.snapshot();
        result.engines = airframe.engines();
        const auto& s = result.loads;
        const double alpha = s.aoa * radians, beta = s.sideslip * radians;
        const Vector3D along(std::sin(beta), -std::sin(alpha) * std::cos(beta), -std::cos(alpha) * std::cos(beta));
        const Vector3D normal(0, std::cos(alpha), -std::sin(alpha));
        const double qS = s.dynamicPressure * model.referenceArea;
        const auto& left = load(s, ForceGroup::LeftWing);
        const auto& right = load(s, ForceGroup::RightWing);
        const auto& gear = load(s, ForceGroup::GearDrag);
        const auto wingForce = left.wrench.force + right.wrench.force;
        const auto& parasite=load(s,ForceGroup::Parasite).wrench;
        Vector3D aero = gear.wrench.force + parasite.force;
        double aeroMoment = gear.wrench.moment.x + parasite.moment.x;
        for (const auto group : {ForceGroup::LeftWing, ForceGroup::RightWing, ForceGroup::LeftTail,
                                 ForceGroup::RightTail, ForceGroup::Fin})
        {
            const auto& c = load(s, group);
            aero += c.wrench.force;
            aeroMoment += c.wrench.moment.x;
            // Panel drag vectors are accumulated in body axes by the solver.
            result.profileDrag -= c.profileDragForce * along;
            result.inducedDrag -= c.inducedDragForce * along;
            result.controlDrag -= c.controlDragForce * along;
        }
        result.gearDrag = -(gear.wrench.force * along);
        result.aeroPitchNm = aeroMoment;
        point.alongN = s.total.force * along;
        point.normalN = s.total.force * normal;
        point.pitchNm = s.total.moment.x;
        point.liftN = aero * normal;
        point.dragN = -(aero * along);
        point.wingPitchNm = {left.wrench.moment.x, right.wrench.moment.x};
        point.tailPitchNm = {load(s, ForceGroup::LeftTail).wrench.moment.x, load(s, ForceGroup::RightTail).wrench.moment.x};
        point.enginePitchNm = {load(s, ForceGroup::LeftEngine).wrench.moment.x, load(s, ForceGroup::RightEngine).wrench.moment.x};
        point.thrustN = 0;
        for (const auto& e : result.engines)
            point.thrustN += e.thrust;
        result.point = point;
        if (qS > 0)
        {
            result.cl = point.liftN / qS;
            result.cd = point.dragN / qS;
            result.cm = aeroMoment / (qS * std::sqrt(model.referenceArea)); // Explicit reference length.
            result.wingCl = (wingForce * normal) / qS;
            result.wingCd = -(wingForce * along) / qS;
        }
        return result;
    }
    QString rejection;

    const Profile& model;
    TestAirframe& airframe;
    unsigned limiterEvents = 0;
    double maxLimiter = 0;
};

A320TrimAttempt solve(Evaluation& eval, const A320TrimCondition& c, double heldElevator = 0,
                      std::optional<double> heldThrottle = {}, bool useCirrusTrim=true)
{
    const bool cirrus=&eval.model==&sr22;
    const bool independent=eval.model.independentTrim || (cirrus && useCirrusTrim);
    const double lower=cirrus ? (independent ? SR22RigidBody::trimDown : SR22RigidBody::noseDownTravel) : 10;
    const double upper=cirrus ? (independent ? SR22RigidBody::trimUp : SR22RigidBody::noseUpTravel) : 10;
    TrimSearchBounds bounds{{-8,-lower,0}, {23,upper,100}, {.05,.05,.2}};
    if (cirrus && !useCirrusTrim)
    {
        // A near-stop best effort cannot establish that the aircraft can
        // balance with sustained elevator. Require a finer authority probe.
        bounds.forceToleranceN=1;
        bounds.momentToleranceNm=1;
    }
    const std::vector<TrimCoordinates> starts{{2,0,40},{6,2,25},{0,-3,65},{10,-6,75},{-4,6,20},{15,0,90}};
    return solveLongitudinalTrim([&](const TrimCoordinates& x) -> std::optional<A320TrimPoint> {
        const Controls controls{independent ? x[1] : 0, independent ? heldElevator : x[1]};
        auto coordinates=x;
        if (heldThrottle)
            coordinates[2]=*heldThrottle;
        if (auto sample = eval.sample(c, pointFor(c, coordinates, controls), controls))
        {
            // In the fixed-throttle diagnostic, solve only normal load and pitch.
            // Use the unused coordinate as an independent equation, then resample
            // the result for the actual parallel residual.
            if (heldThrottle)
                sample->point.alongN = (x[2]-50)*c.massKg;
            return sample->point;
        }
        return {};
    }, c.massKg, bounds, starts);
}

void derivatives(Evaluation& eval, Result& r, double scale = 1.0)
{
    const auto& point = r.sample->point;
    const auto controls = solutionControls(r.input.aircraft, point);
    auto addPair = [&](const char* label, const char* units, const char* variable, double lo, double hi,
                       const std::optional<Sample>& a, const std::optional<Sample>& b, auto read) {
        A320TrimDerivative row{label, units, variable, lo, hi, {}};
        if (a && b && hi > lo + 1e-9)
            row.value = (read(*b) - read(*a)) / (hi - lo);
        r.derivatives.push_back(row);
    };
    const auto pitch = [](const Sample& s) { return s.point.pitchNm; };
    const auto roll = [](const Sample& s) { return s.loads.total.moment.z; };
    const auto yaw = [](const Sample& s) { return s.loads.total.moment.y; };
    auto low = point, high = point;
    const double alphaStep=.1*scale;
    low.aoaDeg -= alphaStep; low.pitchDeg -= alphaStep;
    high.aoaDeg += alphaStep; high.pitchDeg += alphaStep;
    const auto aoaLow = eval.sample(r.condition, low, controls);
    const auto aoaHigh = eval.sample(r.condition, high, controls);
    addPair("Pitch moment vs AoA","N m/deg","AoA",-alphaStep,alphaStep,aoaLow,aoaHigh,pitch);
    addPair("Lift vs AoA","N/deg","AoA",-alphaStep,alphaStep,aoaLow,aoaHigh,[](const Sample& s){return s.point.liftN;});
    auto rate = [&](const char* label, int axis, auto read) {
        Perturbation a, b;
        const double step=.01*scale;
        if (axis == 0) { a.rates.x = -step; b.rates.x = step; }
        if (axis == 1) { a.rates.y = -step; b.rates.y = step; }
        if (axis == 2) { a.rates.z = -step; b.rates.z = step; }
        addPair(label,"N m/(rad/s)","Body rate",-step,step,eval.sample(r.condition,point,controls,a),
                eval.sample(r.condition,point,controls,b),read);
    };
    rate("Pitch moment vs pitch rate",0,pitch);
    rate("Roll moment vs roll rate",2,roll);
    rate("Yaw moment vs yaw rate",1,yaw);
    auto control = [&](const char* label, const char* variable, double Controls::* field, double step, double limit, auto read) {
        auto a = controls, b = controls;
        const double base = controls.*field;
        a.*field = std::max(-limit, base - step*scale);
        b.*field = std::min(limit, base + step*scale);
        addPair(label,"N m/deg",variable,a.*field-base,b.*field-base,
                eval.sample(r.condition,point,a),eval.sample(r.condition,point,b),read);
    };
    control("Pitch moment vs elevator","Elevator",&Controls::elevator,.2,eval.model.independentTrim ? 35 : 20,pitch);
    if (eval.model.independentTrim)
        control("Pitch moment vs trim","Stabiliser",&Controls::trim,.1,10,pitch);
    else if (&eval.model==&sr22)
        control("Pitch moment vs trim","Manual pitch trim",&Controls::trim,.1,SR22RigidBody::trimUp,pitch);
    control("Roll moment vs aileron","Left aileron",&Controls::aileron,.2,20,roll);
    control("Yaw moment vs rudder","Rudder",&Controls::rudder,.2,25,yaw);
    const double betaStep=.25*scale;
    const auto betaLow = eval.sample(r.condition,point,controls,{-betaStep,{}});
    const auto betaHigh = eval.sample(r.condition,point,controls,{betaStep,{}});
    addPair("Side force vs sideslip","N/deg","Sideslip",-betaStep,betaStep,betaLow,betaHigh,
            [](const Sample& s){return s.loads.total.force.x;});
    addPair("Roll moment vs sideslip","N m/deg","Sideslip",-betaStep,betaStep,betaLow,betaHigh,roll);
    addPair("Yaw moment vs sideslip","N m/deg","Sideslip",-betaStep,betaStep,betaLow,betaHigh,yaw);
    low = high = point;
    low.throttlePercent = std::max(0.,point.throttlePercent-.2*scale);
    high.throttlePercent = std::min(100.,point.throttlePercent+.2*scale);
    const auto thrustLow = eval.sample(r.condition,low,controls), thrustHigh = eval.sample(r.condition,high,controls);
    addPair("Pitch moment vs thrust","N m/N","Combined thrust",
            thrustLow ? thrustLow->point.thrustN-point.thrustN : 0,
            thrustHigh ? thrustHigh->point.thrustN-point.thrustN : 0,thrustLow,thrustHigh,pitch);
    auto slower = r.condition, faster = r.condition;
    slower.tasMps -= scale; faster.tasMps += scale;
    const auto slow=eval.sample(slower,point,controls), fast=eval.sample(faster,point,controls);
    addPair("Drag vs true airspeed","N/(m/s)","TAS",-scale,scale,slow,fast,[](const Sample& s){return s.point.dragN;});
    addPair("Lift vs true airspeed","N/(m/s)","TAS",-scale,scale,slow,fast,[](const Sample& s){return s.point.liftN;});
    addPair("Pitch moment vs true airspeed","N m/(m/s)","TAS",-scale,scale,slow,fast,pitch);
}

void sweeps(Evaluation& eval, Result& r)
{
    auto c = r.condition;
    c.flightPathDeg = 0;
    std::array<std::optional<double>, 65> cleanDrag{};
    for (int configuration = 0; configuration < static_cast<int>(eval.model.configurations.size()); ++configuration)
    {
        Sweep sweep{configuration, {}, {}, {}};
        configureCondition(c, r.input.aircraft, configuration);
        for (int i = 0; i < static_cast<int>(cleanDrag.size()); ++i)
        {
            const double aoa = -8 + .5 * i;
            auto sample = eval.sample(c, pointFor(c, {aoa,0,0}, {}), {});
            if (!sample)
                continue;
            if (configuration == 0)
                cleanDrag[i] = sample->point.dragN;
            if (cleanDrag[i])
                sample->highLiftDrag = sample->point.dragN - *cleanDrag[i];
            if (sample->cl > 0 && (!sweep.peak || sample->cl > sweep.samples[*sweep.peak].cl))
                sweep.peak = sweep.samples.size();
            sweep.samples.push_back(std::move(*sample));
        }
        if (sweep.peak)
        {
            const double peak = sweep.samples[*sweep.peak].cl;
            const double tas = std::sqrt(2 * c.massKg * gravity / (AirProperties::Density(c.altitudeM) * eval.model.referenceArea * peak));
            sweep.stallIas = AirProperties::Airspeed(tas / knot, c.altitudeM, 0);
        }
        r.sweeps.push_back(std::move(sweep));
    }
}

QString stemFor(const Input& input, const QString& caseName)
{
    return QStringLiteral("%1_%2_%3kg_%4ft_%5%6_C%7_%8")
        .arg(QString::fromLatin1(profile(input.aircraft).name), caseName)
        .arg(input.massKg,0,'f',0).arg(input.altitudeFt,0,'f',0)
        .arg(input.speed,0,'f',profile(input.aircraft).machCruise && input.test == A320TrimCase::Cruise ? 3 : 0)
        .arg(input.test == A320TrimCase::Approach ? QStringLiteral("IAS") :
             profile(input.aircraft).machCruise ? QStringLiteral("Mach") : QStringLiteral("TAS"))
        .arg(input.configuration).arg(QDateTime::currentDateTimeUtc().toString(QStringLiteral("yyyyMMdd_HHmmss_zzz'Z'")));
}

QString caseName(const Input& input) { return input.test == A320TrimCase::Cruise ? QStringLiteral("Cruise") : QStringLiteral("Approach"); }

bool flush(QTextStream& stream, QFile& file)
{
    stream.flush();
    return stream.status() == QTextStream::Ok && file.flush();
}
} // namespace

std::optional<ProjectedMac> FlightCalibration::projectedMac(JSONRigidBody& body)
{
    double area=0, chordIntegral=0, leadingIntegral=0;
    const auto& map=body.forceGeneratorMap();
    for (const auto* key : {"left_wing","right_wing"})
    {
        const auto found=map.find(key);
        if (found==map.end()) return {};
        const auto* wing=dynamic_cast<const AeroForceGenerator*>(found->second);
        if (!wing) return {};
        for (std::size_t index=0;index<wing->size();++index)
        {
            const auto* section=wing->element(index);
            std::array<Vector3D,4> corners;
            for (int i=0;i<4;++i) corners[i]=section->getBoundary(i).toDouble();
            std::stable_sort(corners.begin(),corners.end(),[](const auto& a,const auto& b) {
                return std::abs(a.x)<std::abs(b.x);
            });
            const double width=.5*std::abs(corners[2].x+corners[3].x-corners[0].x-corners[1].x);
            const double c0=std::abs(corners[0].z-corners[1].z), c1=std::abs(corners[2].z-corners[3].z);
            const double le0=std::min(corners[0].z,corners[1].z), le1=std::min(corners[2].z,corners[3].z);
            area+=width*(c0+c1)/2;
            chordIntegral+=width*(c0*c0+c0*c1+c1*c1)/3;
            leadingIntegral+=width*(2*le0*c0+le0*c1+le1*c0+2*le1*c1)/6;
        }
    }
    return area>0 && chordIntegral>0 ? std::optional(ProjectedMac{leadingIntegral/area,chordIntegral/area}) : std::nullopt;
}

const Profile& FlightCalibration::profile(Aircraft type)
{
    if (type == Aircraft::A320) return a320;
    return type == Aircraft::A380 ? a380 : sr22;
}

std::vector<Input> FlightCalibration::presets(Aircraft type, A320TrimCase test)
{
    std::vector<Input> result;
    auto add = [&](double m,double ft,double speed,int config) { result.push_back({type,test,m,ft,speed,config}); };
    if (type == Aircraft::A380)
    {
        if (test == A320TrimCase::Cruise)
            for (double m : {276800.,400000.,500000.})
                for (double ft : {35000.,38000.}) add(m,ft,.85,0);
        else
            for (double m : {350000.,400000.})
                for (double speed : {140.,150.,160.})
                    for (int config : {4,5}) add(m,1000,speed,config);
    }
    else if (test == A320TrimCase::Cruise)
        for (double m : {sr22Light,1400.,sr22Heavy})
            for (double ft : {3000.,8000.})
                for (double speed : {140.,160.,175.}) add(m,ft,speed,0);
    else
        for (double m : {sr22Light,sr22Heavy})
            for (double speed : {75.,85.,95.})
                for (int config : {1,2}) add(m,1000,speed,config);
    return result;
}

namespace
{
QString sr22CalibrationDetails(Evaluation& eval,const Result& result);
}

Result FlightCalibration::run(const Input& input, bool trim, bool sweep)
{
    Result result{input};
    const auto c = conditionFor(input);
    if (!c)
    {
        result.error = QStringLiteral("Invalid mass, altitude, speed or configuration for this simulator model.");
        return result;
    }
    result.condition = *c;
    auto airframe = create(input.aircraft);
    if (!airframe || !airframe->ready())
    {
        result.error = QStringLiteral("Aircraft force geometry or aerofoil tables are unavailable.");
        return result;
    }
    result.inertiaDiagonal = airframe->inertia();
    const auto surfaces = airframe->geometry();
    for (int side = 0; side < 2; ++side)
    {
        const auto w = planform(*surfaces[side]), t = planform(*surfaces[side+2]);
        result.wingPlanform[side] = w.area;
        result.tailPlanform[side] = t.area;
        result.wingStrips[side] = w.strips;
        result.tailStrips[side] = t.strips;
    }
    Evaluation eval(input.aircraft,*airframe);
    if (trim)
    {
        result.trim = solve(eval,*c);
        if (const auto& point = result.trim.point)
        {
            result.sample = eval.sample(*c,*point,solutionControls(input.aircraft,*point));
            if (result.sample)
            {
                derivatives(eval,result);
                const auto liftSlope = result.derivatives[1].value;
                result.validLiftSlope = liftSlope && *liftSlope > 0;
                result.nearStall = liftSlope && *liftSlope <= 0;
            }
        }
    }
    if (sweep)
    {
        sweeps(eval,result);
        const auto& selected = result.sweeps[c->configuration];
        if (result.sample && selected.peak && result.sample->point.aoaDeg >= selected.samples[*selected.peak].point.aoaDeg-1)
            result.nearStall = true;
    }
    if (input.aircraft==Aircraft::SR22 && trim && sweep && result.sample)
        result.sr22Details=sr22CalibrationDetails(eval,result);
    result.limiterEvents = eval.limiterEvents;
    result.maxLimiterMoment = eval.maxLimiter;
    return result;
}

bool FlightCalibration::apply(const Result& r, JSONRigidBody& body, WorldSystem& world, const GPSLocation& position, double heading)
{
    if (!r.applicable() || body.getState() != JSONRigidBody::STATE::NORMAL)
        return false;
    HeightData ground;
    if (!world.getHeightFromPosition(position,ground) || !(ground.Height() > 30))
        return false;
    const auto& point = r.sample->point;
    const auto controls = solutionControls(r.input.aircraft,point);
    const auto setup = [&](auto& aircraft) {
        if (!FlightCalibrationAccess::ready(aircraft))
            return false;
        // Validate the authored replacement before touching replay or trim state.
        if(PhysicsMath::active()!=PhysicsMath::Backend::Legacy &&
           !PhysicsMath::invert(PhysicsMath::toGL(static_cast<JSONRigidBody&>(aircraft).physicalInertia().toDouble())).ok()){
            qWarning("Apply Trim rejected invalid authored inertia");
            return false;
        }
        const auto priorCg=aircraft.cg();
        const auto priorInertia=aircraft.inertiaMatrix();
        // The solver uses the authored CG and tensor. Replay can leave a
        // different recorded CG in the body, including during clearance checks.
        static_cast<JSONRigidBody&>(aircraft).initialiseGeometry();
        if (!FlightCalibrationAccess::canPlace(aircraft,position,point,heading,world))
        {
            aircraft.setCG(priorCg);
            aircraft.setInertiaMatrix(priorInertia);
            return false;
        }
        aircraft.reset();
        const auto wind = world.getWeather()->windVelocityWorld(position.position());
        const auto crab = Atmosphere::crabHeading(position, heading,
            r.condition.tasMps*std::cos(DegreesToRadians(r.condition.flightPathDeg)), wind);
        setPose(aircraft,r.condition,point,position,crab,wind,{});
        if (!FlightCalibrationAccess::initialise(aircraft,r.condition,point.throttlePercent))
            return false;
        auto surfaces=FlightCalibrationAccess::surfaces(aircraft);
        if constexpr (std::is_same_v<std::decay_t<decltype(aircraft)>,SR22RigidBody>)
        {
            surfaces.elevatorL=surfaces.elevatorR=nullptr;
            aircraft.setPitchCommands(static_cast<float>(controls.elevator),static_cast<float>(controls.trim),true);
        }
        command(aircraft,surfaces,controls,true);
        if constexpr (std::is_same_v<std::decay_t<decltype(aircraft)>,BAAirbus380JSONRigidBody>)
            aircraft.commandLinkedAilerons(static_cast<float>(controls.aileron),
                static_cast<float>(controls.rightAileron.value_or(-controls.aileron)),0,true);
        aircraft.setShowState(true);
        return true;
    };
    if (r.input.aircraft == Aircraft::A380)
    {
        if (auto* airbus = dynamic_cast<BAAirbus380JSONRigidBody*>(&body)) return setup(*airbus);
    }
    else if (auto* cirrus = dynamic_cast<SR22RigidBody*>(&body)) return setup(*cirrus);
    return false;
}

namespace
{
QString optionalValue(std::optional<double> value)
{
    return value ? QString::number(*value,'g',17) : QString();
}

void writeVector(QTextStream& csv, const Vector3D& v)
{
    csv << ',' << v.x << ',' << v.y << ',' << v.z;
}

void writeDynamicHeader(QTextStream& csv, const Profile& model)
{
    csv << "time_s,mass_kg,altitude_m,IAS_kt,TAS_kt,Mach,aoa_deg,beta_deg,flight_path_deg,vertical_speed_mps,"
           "pitch_deg,roll_deg,heading_deg,rate_x_rad_s,rate_y_rad_s,rate_z_rad_s,elevator_command_deg,"
           "elevator_left_deg,elevator_right_deg,aileron_left_deg,rudder_deg,flap_deg,gear_extension,CL,CD";
    if (model.independentTrim) csv << ",stabiliser_deg,slat_deg";
    for (const auto& name : {QStringLiteral("Net"),QStringLiteral("Reconciliation"),QStringLiteral("Limiter")})
        for (const auto* label : {"Fx_N","Fy_N","Fz_N","Mx_Nm","My_Nm","Mz_Nm"})
            csv << ',' << '"' << name << ' ' << label << '"';
    for (const auto* name : forceGroupNames)
        for (const auto* label : {"Fx_N","Fy_N","Fz_N","Mx_Nm","My_Nm","Mz_Nm"})
            csv << ',' << '"' << name << ' ' << label << '"';
    for (int i = 1; i <= (model.independentTrim ? 4 : 1); ++i)
    {
        const auto prefix = QStringLiteral(",engine_%1_").arg(i);
        csv << prefix << "throttle_pct" << prefix << "thrust_N" << prefix << "pitch_Nm";
        if (model.independentTrim)
            csv << prefix << "commanded_N1_pct" << prefix << "N1_pct" << prefix << "N2_pct" << prefix << "N3_pct";
        else
            csv << prefix << "RPM" << prefix << "estimated_shaft_hp";
    }
    csv << '\n';
}

void writeDynamicRow(QTextStream& csv, double seconds, const Sample& sample, const Profile& model)
{
    const auto& s = sample.loads;
    csv << seconds << ',' << s.mass << ',' << s.altitude << ',' << s.ias/knot << ',' << s.tas/knot << ',' << s.mach << ','
        << s.aoa << ',' << s.sideslip << ',' << s.flightPathDeg << ',' << s.verticalSpeedMps;
    writeVector(csv,s.attitudeDeg);
    writeVector(csv,s.rates);
    csv << ',' << s.elevatorCommand << ',' << s.elevatorLeft << ',' << s.elevatorRight << ','
        << s.calibrationAileron << ',' << s.calibrationRudder << ',' << optionalValue(s.flap) << ','
        << s.gearExtension << ',' << sample.cl << ',' << sample.cd;
    if (model.independentTrim)
        csv << ',' << s.trimLeft << ',' << optionalValue(s.slat);
    for (const auto* wrench : {&s.total,&s.residual,&s.integrationAdjustment})
    {
        writeVector(csv,wrench->force);
        writeVector(csv,wrench->moment);
    }
    for (const auto& c : s.components)
    {
        writeVector(csv,c.wrench.force);
        writeVector(csv,c.wrench.moment);
    }
    for (const auto& e : sample.engines)
    {
        csv << ',' << e.throttle << ',' << e.thrust << ',' << e.pitch;
        if (model.independentTrim)
            csv << ',' << optionalValue(e.commandedN1) << ',' << optionalValue(e.n1)
                << ',' << optionalValue(e.n2) << ',' << optionalValue(e.n3);
        else
            csv << ',' << optionalValue(e.rpm) << ',' << optionalValue(e.horsepower);
    }
    csv << '\n';
}
}

A320DynamicResult FlightCalibration::dynamics(const Input& input, A320Disturbance disturbance, const QString& directory, bool recordReplay)
{
    A320DynamicResult result;
    const auto c = conditionFor(input);
    if (!c)
    {
        result.error = QStringLiteral("Invalid dynamic test condition.");
        return result;
    }
    auto aircraft = create(input.aircraft);
    if (!aircraft || !aircraft->ready())
    {
        result.error = QStringLiteral("Aircraft geometry is unavailable.");
        return result;
    }
    Evaluation eval(input.aircraft,*aircraft);
    const auto trim = solve(eval,*c);
    if (!trim.converged || !trim.point)
    {
        result.error = QStringLiteral("The longitudinal trim did not converge. Dynamic integration was skipped.");
        return result;
    }
    const auto& point = *trim.point;
    const auto base = solutionControls(input.aircraft,point);
    auto less = point, more = point;
    less.aoaDeg -= .1; less.pitchDeg -= .1;
    more.aoaDeg += .1; more.pitchDeg += .1;
    const auto lowLift = eval.sample(*c,less,base), highLift = eval.sample(*c,more,base);
    if (!lowLift || !highLift || highLift->cl <= lowLift->cl)
    {
        result.error = QStringLiteral("Could not establish positive lift slope at trim. Dynamic integration was skipped.");
        return result;
    }

    auto& body = aircraft->body();
    const GPSLocation start(testOrigin, static_cast<float>(c->altitudeM));
    body.reset();
    setPose(body,*c,point,start,0,{},{});
    if (!aircraft->configure(*c,point.throttlePercent))
    {
        result.error = QStringLiteral("Could not initialise the flight controls or landing gear.");
        return result;
    }
    const auto surfaces = aircraft->surfaces();
    command(body,surfaces,base,true);
    if (disturbance == A320Disturbance::PositiveAoA || disturbance == A320Disturbance::NegativeAoA)
    {
        const double offset = disturbance == A320Disturbance::PositiveAoA ? 1 : -1;
        body.setOrientation(start.makeQOrientation() * MathSupport<double>::MakeQ(point.pitchDeg+offset,0,0));
    }
    if (disturbance == A320Disturbance::Roll)
        body.setOrientation(start.makeQOrientation() * MathSupport<double>::MakeQ(point.pitchDeg,0,5));
    if (disturbance == A320Disturbance::PitchRate)
        body.setAngularVelocity(radians,0,0);
    if (disturbance == A320Disturbance::Airspeed)
        body.setVelocity(body.velocity() * ((c->tasMps + 5*knot) / c->tasMps));
    body.GSRigidBody::update(0.0);
    if (recordReplay)
        body.getFlightRecorder().reset();

    if (!QDir().mkpath(directory))
    {
        result.error = QStringLiteral("Could not create the recordings folder.");
        return result;
    }
    QString name = QStringLiteral("Dynamics_") + caseName(input) + QLatin1Char('_') +
        QString::fromLatin1(a320DisturbanceName(disturbance));
    name.replace(QLatin1Char(' '),QLatin1Char('_'));
    const auto stem = ReplayLibrary::unusedStem(directory,stemFor(input,name));
    QFile csvFile(stem+QStringLiteral(".csv"));
    if (stem.isEmpty() || !csvFile.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text))
    {
        result.error = QStringLiteral("Could not create the dynamic CSV. %1").arg(csvFile.errorString());
        return result;
    }
    QTextStream csv(&csvFile);
    csv.setRealNumberPrecision(17);
    writeDynamicHeader(csv,eval.model);

    constexpr int stepsPerSecond = 60, sampleInterval = 3;
    constexpr double dt = 1.0/stepsPerSecond;
    const int duration = input.test == A320TrimCase::Cruise ? 180 : 60;
    unsigned limited = 0, commandLimited = 0, atTravelLimit = 0;
    double maxAdjustment = 0, elapsed = 0;
    QString stopped;
    std::vector<A320DynamicSample> samples;
    samples.reserve(duration*stepsPerSecond/sampleInterval+1);
    for (int i = 0; i <= duration*stepsPerSecond; ++i)
    {
        auto controls = base;
        if (i < stepsPerSecond/2 && disturbance == A320Disturbance::ElevatorPulse)
            controls.elevator += 2;
        if (i < stepsPerSecond/2 && disturbance == A320Disturbance::RudderPulse)
            controls.rudder += 3;
        const double elevatorLimit = eval.model.independentTrim ? 35 : 20;
        if (std::abs(controls.elevator) >= elevatorLimit || std::abs(controls.rudder) >= 25 ||
            (eval.model.independentTrim && std::abs(controls.trim) >= 10))
            ++commandLimited;
        controls.elevator = std::clamp(controls.elevator,-elevatorLimit,elevatorLimit);
        command(body,surfaces,controls,false);
        aircraft->step(i == 0 ? 0 : dt);
        const auto& state = aircraft->snapshot();
        const double altitude = body.Height(), speed = body.velocity().Magnitude();
        if (!(altitude > 30 && altitude < 20000) || !std::isfinite(speed) ||
            speed >= AirProperties::SpeedOfSound(altitude,0) || !finite(body.getEuler()) || !finite(body.angularVelocity()) ||
            !finite(state.total.force) || !finite(state.total.moment) ||
            load(state,ForceGroup::Ground).wrench.force.Magnitude() > 1)
        {
            stopped = QStringLiteral("Stopped before ground contact, outside the subsonic test envelope, or after invalid loads.");
            break;
        }
        const double adjustment = state.integrationAdjustment.moment.Magnitude();
        if (adjustment > 1)
        {
            ++limited;
            maxAdjustment = std::max(maxAdjustment,adjustment);
        }
        if (std::abs(state.elevatorLeft) >= elevatorLimit - .01 ||
            std::abs(state.elevatorRight) >= elevatorLimit - .01 ||
            std::abs(state.calibrationRudder) >= 24.99 ||
            (eval.model.independentTrim && std::abs(state.trimLeft) >= 9.99))
            ++atTravelLimit;
        elapsed = i*dt;
        if (i % sampleInterval == 0)
        {
            auto sample = eval.assemble(point);
            sample.loads.simulationSeconds = elapsed;
            writeDynamicRow(csv,elapsed,sample,eval.model);
            samples.push_back({elapsed,std::move(sample.loads)});
        }
        if (i && recordReplay)
            aircraft->record(dt); // Only accepted states reach the native recorder.
    }
    if (!flush(csv,csvFile))
    {
        result.error = QStringLiteral("Could not complete the dynamic CSV. It may be incomplete.");
        return result;
    }
    csvFile.close();
    result.csvPath = csvFile.fileName();
    result.summary = QStringLiteral("%1 simulated seconds. Limiter adjustments above 1 N m: %2 (max %3 N m). "
        "Steps at a control command limit: %4; actual surface travel limit: %5.\n%6")
        .arg(elapsed,0,'f',1).arg(limited).arg(maxAdjustment,0,'f',1).arg(commandLimited).arg(atTravelLimit)
        .arg(summariseCalibrationDynamics(*c,point,samples,elapsed));
    if (!stopped.isEmpty())
        result.summary += QLatin1Char('\n') + stopped;
    if (recordReplay)
    {
        const auto bin = stem+QStringLiteral(".bin");
        if (ReplayLibrary::save(body,bin,QStringLiteral("EGLL")))
            result.replayPath = bin;
        else
            result.error = QStringLiteral("CSV saved. Could not publish a native replay from this test.");
    }
    return result;
}

QString FlightCalibration::exportCsv(const Result& r, const QString& directory, QString& error)
{
    const auto stem = QDir().mkpath(directory) ? ReplayLibrary::unusedStem(directory,stemFor(r.input,caseName(r.input))) : QString();
    QFile file(stem+QStringLiteral(".csv"));
    if (stem.isEmpty() || !file.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text))
    {
        error = QStringLiteral("Could not create the calibration CSV. %1").arg(file.errorString());
        return {};
    }
    QTextStream csv(&file);
    csv.setRealNumberPrecision(17);
    csv << "section,configuration,aoa_deg,metric,value,unit,minus_offset,plus_offset\n";
    const auto field = [](QString s) {
        s.replace(QLatin1Char('"'),QStringLiteral("\"\""));
        return QLatin1Char('"') + s + QLatin1Char('"');
    };
    const auto metric = [&](const QString& section,int config,std::optional<double> aoa,const QString& label,
                            std::optional<double> value,const QString& units = {},
                            std::optional<double> lo = {},std::optional<double> hi = {}) {
        csv << field(section) << ',' << config << ',' << optionalValue(aoa) << ',' << field(label) << ','
            << optionalValue(value) << ',' << field(units) << ',' << optionalValue(lo) << ',' << optionalValue(hi) << '\n';
    };
    const int config = r.condition.configuration;
    const auto parameters = QStringLiteral("Condition");
    metric(parameters,config,{},QStringLiteral("Mass"),r.condition.massKg,QStringLiteral("kg"));
    metric(parameters,config,{},QStringLiteral("Altitude"),r.condition.altitudeM,QStringLiteral("m"));
    metric(parameters,config,{},QStringLiteral("IAS"),r.condition.iasKnots,QStringLiteral("kt"));
    metric(parameters,config,{},QStringLiteral("TAS"),r.condition.tasMps/knot,QStringLiteral("kt"));
    metric(parameters,config,{},QStringLiteral("Mach"),r.condition.mach);
    metric(parameters,config,{},QStringLiteral("Reference wing area"),profile(r.input.aircraft).referenceArea,QStringLiteral("m2"));
    metric(parameters,config,{},QStringLiteral("Pitch moment reference length"),std::sqrt(profile(r.input.aircraft).referenceArea),QStringLiteral("m"));
    metric(parameters,config,{},QStringLiteral("Flap"),r.condition.flapDeg,QStringLiteral("deg"));
    if (profile(r.input.aircraft).independentTrim)
        metric(parameters,config,{},QStringLiteral("Slat"),r.condition.slatDeg,QStringLiteral("deg"));
    metric(parameters,config,{},QStringLiteral("Gear down"),r.condition.gearDown);
    metric(parameters,config,{},QStringLiteral("Converged"),r.trim.converged);
    metric(parameters,config,{},QStringLiteral("Near stall"),r.nearStall);
    metric(parameters,config,{},QStringLiteral("Torque limiter rejections"),r.limiterEvents);
    metric(parameters,config,{},QStringLiteral("Largest torque adjustment"),r.maxLimiterMoment,QStringLiteral("N m"));
    metric(parameters,config,{},QStringLiteral("Ixx"),r.inertiaDiagonal.x,QStringLiteral("kg m2"));
    metric(parameters,config,{},QStringLiteral("Iyy"),r.inertiaDiagonal.y,QStringLiteral("kg m2"));
    metric(parameters,config,{},QStringLiteral("Izz"),r.inertiaDiagonal.z,QStringLiteral("kg m2"));
    for (int side=0;side<2;++side)
    {
        const auto name = side==0 ? QStringLiteral("Left ") : QStringLiteral("Right ");
        metric(parameters,config,{},name+QStringLiteral("wing planform"),r.wingPlanform[side],QStringLiteral("m2"));
        metric(parameters,config,{},name+QStringLiteral("tail planform"),r.tailPlanform[side],QStringLiteral("m2"));
        metric(parameters,config,{},name+QStringLiteral("wing strips"),r.wingStrips[side]);
        metric(parameters,config,{},name+QStringLiteral("tail strips"),r.tailStrips[side]);
    }
    if (!r.error.isEmpty())
        metric(parameters,config,{},r.error,{});

    const auto write = [&](const QString& section,int index,const Sample& sample) {
        const auto& p = sample.point;
        const auto m = [&](const char* label,std::optional<double> value,const char* units = "") {
            metric(section,index,p.aoaDeg,QString::fromLatin1(label),value,QString::fromLatin1(units));
        };
        m("CL",sample.cl); m("CD",sample.cd); m("Cm (aerodynamic)",sample.cm);
        m("Aerodynamic pitch moment",sample.aeroPitchNm,"N m");
        m("Wing CL",sample.wingCl); m("Wing CD",sample.wingCd);
        m("Profile drag",sample.profileDrag,"N"); m("Induced drag",sample.inducedDrag,"N");
        m("Control-deflection drag",sample.controlDrag,"N"); m("Gear drag force (separate generator)",sample.gearDrag,"N");
        m("High-lift drag increment (matched clean)",sample.highLiftDrag,"N");
        m("Pitch attitude",p.pitchDeg,"deg"); m("Elevator",p.elevatorDeg,"deg");
        if (profile(r.input.aircraft).independentTrim) m("Stabiliser",p.trimDeg,"deg");
        m("Throttle",p.throttlePercent,"%");
        m("Along-path residual",p.alongN,"N"); m("Normal residual",p.normalN,"N");
        m("Pitch equilibrium residual",p.pitchNm,"N m"); m("Combined thrust",p.thrustN,"N");
        m("Reconciliation force magnitude",sample.loads.residual.force.Magnitude(),"N");
        m("Reconciliation moment magnitude",sample.loads.residual.moment.Magnitude(),"N m");
        m("Left wing pitch moment",p.wingPitchNm[0],"N m"); m("Right wing pitch moment",p.wingPitchNm[1],"N m");
        m("Left tail pitch moment",p.tailPitchNm[0],"N m"); m("Right tail pitch moment",p.tailPitchNm[1],"N m");
        m("Intrinsic pitch moment",load(sample.loads,ForceGroup::LeftWing).intrinsicMoment.x +
           load(sample.loads,ForceGroup::RightWing).intrinsicMoment.x + load(sample.loads,ForceGroup::LeftTail).intrinsicMoment.x +
           load(sample.loads,ForceGroup::RightTail).intrinsicMoment.x + load(sample.loads,ForceGroup::Fin).intrinsicMoment.x,"N m");
        m("Body side force",sample.loads.total.force.x,"N");
        m("Body roll moment",sample.loads.total.moment.z,"N m"); m("Body yaw moment",sample.loads.total.moment.y,"N m");
        if (section == QStringLiteral("Trim"))
        {
            m("CG X",sample.loads.cg.x,"m"); m("CG Y",sample.loads.cg.y,"m"); m("CG Z",sample.loads.cg.z,"m");
            for (const auto group : {ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,ForceGroup::RightTail})
            {
                const auto& component = load(sample.loads,group);
                const auto name = QString::fromLatin1(forceGroupNames[static_cast<std::size_t>(group)]);
                metric(section,index,p.aoaDeg,name+QStringLiteral(" force X"),component.wrench.force.x,QStringLiteral("N"));
                metric(section,index,p.aoaDeg,name+QStringLiteral(" force Y"),component.wrench.force.y,QStringLiteral("N"));
                metric(section,index,p.aoaDeg,name+QStringLiteral(" force Z"),component.wrench.force.z,QStringLiteral("N"));
            }
            for (std::size_t i=0;i<sample.engines.size();++i)
            {
                const auto& e = sample.engines[i];
                const auto prefix = QStringLiteral("Engine %1 ").arg(i+1);
                const auto engine = [&](const char* label,std::optional<double> value,const char* units) {
                    if (value) metric(section,index,p.aoaDeg,prefix+QString::fromLatin1(label),value,QString::fromLatin1(units));
                };
                engine("thrust",e.thrust,"N"); engine("pitch moment",e.pitch,"N m");
                engine("commanded N1",e.commandedN1,"%"); engine("N1",e.n1,"%"); engine("N2",e.n2,"%"); engine("N3",e.n3,"%");
                engine("RPM",e.rpm,"rpm"); engine("estimated shaft horsepower",e.horsepower,"hp");
            }
        }
    };
    if (r.sample) write(QStringLiteral("Trim"),config,*r.sample);
    for (const auto& d : r.derivatives)
        metric(QStringLiteral("Derivative"),config,{},QString::fromLatin1(d.label),d.value,
               QString::fromLatin1(d.units),d.minusOffset,d.plusOffset);
    for (const auto& sweep : r.sweeps)
    {
        for (const auto& sample : sweep.samples) write(QStringLiteral("Fixed controls"),sweep.configuration,sample);
        if (sweep.peak)
        {
            const auto& peak = sweep.samples[*sweep.peak];
            metric(QStringLiteral("Sweep peak"),sweep.configuration,peak.point.aoaDeg,QStringLiteral("Sampled peak CL"),peak.cl);
            metric(QStringLiteral("Sweep peak"),sweep.configuration,peak.point.aoaDeg,QStringLiteral("Simulator-only 1g stall IAS"),sweep.stallIas,QStringLiteral("kt"));
        }
    }
    if (!flush(csv,file))
    {
        error = QStringLiteral("Could not complete the calibration CSV.");
        return {};
    }
    return file.fileName();
}
namespace
{
class ValidationTable
{
public:
    ValidationTable(const QDir& dir, const QString& name, const char* header)
        : _file(dir.filePath(name + QStringLiteral(".csv"))), _stream(&_file)
    {
        if (!_file.open(QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text))
            throw std::runtime_error((_file.fileName() + " " + _file.errorString()).toStdString());
        _stream << header << '\n';
    }
    void row(const QStringList& fields)
    {
        for (qsizetype i=0;i<fields.size();++i)
        {
            if (i) _stream << ',';
            auto field=fields[i];
            field.replace('"',QStringLiteral("\"\""));
            _stream << '"' << field << '"';
        }
        _stream << '\n';
    }
    void finish()
    {
        if (!flush(_stream,_file))
            throw std::runtime_error((_file.fileName() + " " + _file.errorString()).toStdString());
        _file.close();
    }
private:
    QFile _file;
    QTextStream _stream;
};

QString decimal(double value) { return std::isfinite(value) ? QString::number(value,'g',17) : QString(); }
QString decimal(std::optional<double> value) { return value ? decimal(*value) : QString(); }
void numbers(QStringList& row, std::initializer_list<double> values)
{
    for (double value : values) row << decimal(value);
}
void vectorFields(QStringList& row, const Vector3D& value) { numbers(row,{value.x,value.y,value.z}); }
Vector3D pathAlong(const AerodynamicSnapshot& s)
{
    const double a=s.aoa*radians,b=s.sideslip*radians;
    return {std::sin(b),-std::sin(a)*std::cos(b),-std::cos(a)*std::cos(b)};
}
Vector3D pathNormal(const AerodynamicSnapshot& s)
{
    return {0,std::cos(s.aoa*radians),-std::sin(s.aoa*radians)};
}
Vector3D propulsion(const AerodynamicSnapshot& s)
{
    return load(s,ForceGroup::LeftEngine).wrench.force + load(s,ForceGroup::RightEngine).wrench.force;
}

struct HighLiftLoads { double flapLift=0,slatLift=0,flapDrag=0,slatDrag=0,flapMoment=0,slatMoment=0; };

HighLiftLoads highLiftLoads(TestAirframe& aircraft, const AerodynamicSnapshot& state)
{
    HighLiftLoads loads;
    const auto n=pathNormal(state), a=pathAlong(state);
    for (const auto& panel:aircraft.sections())
    {
        if (panel.group!=ForceGroup::LeftWing && panel.group!=ForceGroup::RightWing) continue;
        const auto chord=panel.panel->getNormalFlow();
        const auto normal=panel.panel->getNormal().toDouble();
        const auto flow=panel.flow.Unit();
        const auto lift=(flow^normal)^flow;
        const double qS=panel.pressure*panel.panel->getArea();
        const double clean=SweptWingAerodynamics::liftCoefficient(A380CleanAerodynamics::liftModel,panel.rawCl,panel.mach);
        const auto terms=FlightCalibrationAccess::a380Devices(aircraft.body(),panel,clean);
        loads.flapLift+=terms.flapLift*qS*(lift*n);
        loads.slatLift+=terms.slatLift*qS*(lift*n);
        loads.flapDrag+=terms.flapDrag*qS*(flow*a);
        loads.slatDrag+=terms.slatDrag*qS*(flow*a);
        const double momentScale=qS*panel.panel->getChord()*(chord^normal).Unit().x;
        loads.flapMoment+=terms.flapMoment*momentScale;
        loads.slatMoment+=terms.slatMoment*momentScale;
    }
    return loads;
}

enum class ValidationMotion { Undisturbed, Elevator, Faster, Slower, NoseUp, NoseDown, Bank, Beta, Idle, RollCommand,
                              GearExtend, GearRetract, GearReverse };
struct ValidationCase { QString id, suite; Input input; };
struct ValidatedTrim
{
    A320TrimAttempt neutral;
    A320TrimAttempt sustained;
    std::optional<Sample> sample, idle, maximum, idleBalanced;
    QString status, mode, note;
    bool usable = false;
    double slope = std::numeric_limits<double>::quiet_NaN();
    std::optional<double> peakCl, peakAngle;
};

std::optional<Sample> samePose(Evaluation& eval, const Input& input, const A320TrimCondition& c,
                               A320TrimPoint point, double throttle)
{
    point.throttlePercent=throttle;
    return eval.sample(c,point,solutionControls(input.aircraft,point));
}

ValidatedTrim measureTrim(Evaluation& eval, const ValidationCase& test, const A320TrimCondition& c)
{
    ValidatedTrim out;
    out.neutral=solve(eval,c);
    const auto* selected=&out.neutral;
    out.mode=&eval.model==&sr22 ? "Manual trim; neutral pilot elevator" : "Neutral elevator";
    if (eval.model.independentTrim && test.suite=="Baseline" && !out.neutral.converged)
        for (double elevator : {2.,-2.,5.,-5.,10.,-10.,20.,-20.,35.,-35.})
        {
            out.sustained=solve(eval,c,elevator);
            if (out.sustained.converged)
            {
                out.mode="Sustained elevator fallback";
                selected=&out.sustained;
                break;
            }
        }
    if (!selected->point)
    {
        out.status="Numerically failed";
        out.note="No finite trim candidate accepted by the force and torque guards.";
        return out;
    }
    const auto& p=*selected->point;
    out.sample=samePose(eval,test.input,c,p,p.throttlePercent);
    if (!out.sample)
    {
        out.status="Numerically failed";
        out.note="Final candidate could not be resampled.";
        return out;
    }
    const auto controls=solutionControls(test.input.aircraft,p);
    auto lower=p,upper=p;
    lower.aoaDeg-=.1; lower.pitchDeg-=.1;
    upper.aoaDeg+=.1; upper.pitchDeg+=.1;
    const auto lo=eval.sample(c,lower,controls), hi=eval.sample(c,upper,controls);
    if (lo && hi)
        out.slope=(hi->cl-lo->cl)/.2;
    if (test.input.test==A320TrimCase::Approach || test.suite=="Low-speed clean")
    {
        for (double alpha=0;alpha<=24;alpha+=.5)
        {
            auto point=p;
            point.aoaDeg=alpha;
            point.pitchDeg=alpha+c.flightPathDeg;
            if (const auto s=eval.sample(c,point,controls); s && (!out.peakCl || s->cl>*out.peakCl))
            {
                out.peakCl=s->cl;
                out.peakAngle=alpha;
            }
        }
        out.idle=samePose(eval,test.input,c,p,0);
        out.maximum=samePose(eval,test.input,c,p,100);
        if (!selected->converged && p.throttlePercent<.01)
        {
            const auto idle=solve(eval,c,p.elevatorDeg,0.0);
            if (idle.converged)
            {
                out.idleBalanced=samePose(eval,test.input,c,*idle.point,0);
                if (out.idleBalanced)
                    out.maximum=samePose(eval,test.input,c,*idle.point,100);
            }
        }
    }
    if (std::isfinite(out.slope) && out.slope<=0)
    {
        out.status="Physically infeasible";
        out.note="Non-positive local lift slope at the candidate.";
    }
    else if (!std::isfinite(out.slope))
    {
        out.status="Numerically failed";
        out.note="Local lift slope could not be evaluated.";
    }
    else if (selected->converged)
    {
        out.status="Converged";
        out.usable=!out.peakAngle || p.aoaDeg<*out.peakAngle-1;
        if (selected->saturated) out.note="Solution is at or near a search bound.";
        if (!out.usable) out.note+=" Within one degree of the sampled lift peak; dynamic initialisation excluded.";
        if (!out.usable && test.suite=="Low-speed clean") out.status="Physically infeasible";
    }
    else if (out.idleBalanced && out.idleBalanced->point.alongN>25)
    {
        out.status="Throttle limited";
        out.note="Settled idle exceeds required propulsion at a matched normal and pitch balance.";
    }
    else if ((p.throttlePercent<.01 && p.alongN>25) || (p.throttlePercent>99.99 && p.alongN< -25))
    {
        out.status="Throttle limited";
        out.note="Best candidate has a thrust bound and a parallel residual; normal and pitch may still be unbalanced.";
    }
    else if (&eval.model==&sr22 &&
             (p.trimDeg>=SR22RigidBody::trimUp-.01 || p.trimDeg<=-SR22RigidBody::trimDown+.01))
    {
        out.status="Pitch trim limited";
        out.note="Neutral-pilot trim reached the spring-neutral bound. Check remaining pilot elevator and sampled stall margin.";
    }
    else if (std::abs(p.trimDeg) >= (eval.model.independentTrim ? 9.99 : 19.99) ||
             std::abs(p.elevatorDeg)>=34.99)
    {
        out.status="Actuator limited";
        out.note="Best candidate reached a longitudinal control search limit.";
    }
    else
    {
        out.status="Non-converged";
        out.note="Best candidate did not meet all three trim tolerances.";
    }
    return out;
}

QStringList caseFields(const ValidationCase& c)
{
    const auto& input=c.input;
    const auto& model=profile(input.aircraft);
    return {c.id,c.suite,QString::fromLatin1(model.name),decimal(input.massKg),decimal(input.altitudeFt),
        decimal(input.speed),input.test==A320TrimCase::Approach ? QStringLiteral("IAS proxy kt") :
            model.machCruise ? QStringLiteral("Mach") : QStringLiteral("TAS kt"),
        QString::fromLatin1(model.configurations[input.configuration].label),
        decimal(!model.independentTrim || input.gearDown.value_or(input.test==A320TrimCase::Approach)),
        decimal(input.test==A320TrimCase::Approach ? input.approachFlightPathDeg : 0)};
}

constexpr auto caseHeader="case_id,suite,aircraft,mass_kg,altitude_ft,speed,speed_units,configuration,gear_down,gamma_deg";
QStringList trimFields(const ValidationCase& test,const ValidatedTrim& trim)
{
    auto row=caseFields(test);
    row << trim.status << trim.mode << trim.note;
    numbers(row,{double(trim.neutral.iterations),double(trim.neutral.starts),trim.slope});
    if (trim.sample)
    {
        const auto& s=*trim.sample;
        const auto& p=s.point;
        numbers(row,{p.aoaDeg,p.pitchDeg,p.trimDeg,p.elevatorDeg,p.throttlePercent,p.thrustN,p.liftN,p.dragN,s.cl,s.cd,s.cm,
            p.alongN,p.normalN,p.pitchNm,s.loads.total.force.x,s.loads.total.moment.z,s.loads.total.moment.y,
            s.loads.tas/knot,s.loads.mach,s.loads.density,AirProperties::Pressure(s.loads.altitude),
            AirProperties::Temperature(s.loads.altitude),AirProperties::Temperature(std::min(s.loads.altitude,11000.0)),
            s.profileDrag,s.inducedDrag,s.controlDrag,s.gearDrag,s.loads.integrationAdjustment.moment.Magnitude()});
        row << decimal(s.loads.flap) << decimal(s.loads.slat);
        row << decimal(trim.peakCl) << decimal(trim.peakAngle)
            << decimal(trim.peakAngle ? std::optional<double>(*trim.peakAngle-p.aoaDeg) : std::nullopt);
    }
    return row;
}

void writeApproach(ValidationTable& table,const ValidationCase& test,const ValidatedTrim& result)
{
    auto row=caseFields(test);
    row << result.status;
    if (result.sample)
    {
        const auto& sample=result.idleBalanced ? *result.idleBalanced : *result.sample;
        const auto& p=sample.point;
        const auto& s=sample.loads;
        const auto along=pathAlong(s);
        const double thrustAlong=propulsion(s)*along;
        const double gravityAlong=load(s,ForceGroup::Gravity).wrench.force*along;
        const double demand=thrustAlong-p.alongN;
        const auto* idle=result.idleBalanced ? &*result.idleBalanced : result.idle ? &*result.idle : nullptr;
        const auto idleAlong=idle ? std::optional<double>(propulsion(idle->loads)*along) : std::nullopt;
        const auto maxAlong=result.maximum ? std::optional<double>(propulsion(result.maximum->loads)*along) : std::nullopt;
        row << (result.idleBalanced ? "Balanced at idle (normal/pitch only)" : result.usable ? "Equilibrium" : "Best candidate");
        const auto classification=result.usable && idleAlong && std::abs(demand-*idleAlong)<=25 ? "A At idle" :
            result.usable ? "B Above idle" :
            result.idleBalanced && p.alongN>25 ? "C Below available idle" :
            (result.status=="Physically infeasible" || (result.status=="Converged" && !result.usable))
                ? "E Outside attached-flow assumptions" : "D No valid equilibrium";
        row << classification;
        numbers(row,{demand,thrustAlong,gravityAlong,p.dragN,p.alongN,p.normalN,p.pitchNm,p.liftN,
            p.dragN>0 ? p.liftN/p.dragN : std::numeric_limits<double>::quiet_NaN(),p.pitchDeg,p.aoaDeg,p.trimDeg,p.elevatorDeg});
        row << decimal(idleAlong) << decimal(maxAlong) << decimal(idleAlong ? std::optional<double>(demand-*idleAlong) : std::nullopt)
            << decimal(idleAlong && std::abs(*idleAlong)>1e-6 ? std::optional<double>(demand / *idleAlong) : std::nullopt)
            << decimal(maxAlong ? std::optional<double>(*maxAlong-demand) : std::nullopt);
        numbers(row,{p.throttlePercent,p.thrustN});
        row << decimal(idle ? std::optional<double>(idle->point.thrustN) : std::nullopt)
            << decimal(result.maximum ? std::optional<double>(result.maximum->point.thrustN) : std::nullopt);
    }
    table.row(row);
}

void writeLoads(ValidationTable& force,ValidationTable& moment,ValidationTable& engines,
                const QString& id,const char* state,const Sample& sample,bool gearLegs=false)
{
    const auto& s=sample.loads;
    const auto along=pathAlong(s), normal=pathNormal(s);
    auto putWrench=[&](const QString& group,const DiagnosticWrench& wrench,const DiagnosticComponent* c)
    {
        QStringList row{id,QString::fromLatin1(state),group};
        vectorFields(row,wrench.force);
        numbers(row,{wrench.force*along,wrench.force*normal});
        if (c)
        {
            numbers(row,{-(c->profileDragForce*along),-(c->inducedDragForce*along),-(c->controlDragForce*along),
                c->area,static_cast<double>(c->panels)});
            if (c->area>0) vectorFields(row,c->wakeSum/c->area);
        }
        force.row(row);
        row={id,QString::fromLatin1(state),group};
        vectorFields(row,wrench.moment);
        if (c)
        {
            vectorFields(row,c->intrinsicMoment);
            vectorFields(row,wrench.moment-c->intrinsicMoment);
        }
        moment.row(row);
    };
    for (std::size_t i=0;i<s.components.size();++i)
        putWrench(QString::fromLatin1(forceGroupNames[i]),s.components[i].wrench,&s.components[i]);
    if (gearLegs)
    {
        constexpr std::array labels{"Nose gear drag","Left main gear drag","Right main gear drag"};
        for (std::size_t i=0;i<labels.size();++i)
            putWrench(QString::fromLatin1(labels[i]),s.gearLegWrenches[i],nullptr);
    }
    putWrench(QStringLiteral("Total"),s.total,nullptr);
    putWrench(QStringLiteral("Reconciliation residual"),s.residual,nullptr);
    putWrench(QStringLiteral("Integration adjustment"),s.integrationAdjustment,nullptr);
    for (std::size_t i=0;i<sample.engines.size();++i)
    {
        const auto& e=sample.engines[i];
        QStringList row{id,QString::fromLatin1(state),QString::number(i+1)};
        numbers(row,{e.throttle,e.thrust,e.pitch,s.calibrationEngineWrenches[i].force*along});
        row << decimal(e.commandedN1) << decimal(e.n1) << decimal(e.n2) << decimal(e.n3)
            << decimal(e.rpm) << decimal(e.horsepower) << decimal(e.availableThrust);
        engines.row(row);
    }
}
}
namespace
{
constexpr int validationHz=60;
constexpr double validationDt=1./validationHz;
constexpr double missing=std::numeric_limits<double>::quiet_NaN();
const std::array<const char*,8> responseLabels{"Undisturbed","ElevatorPulse","TASFaster5pct","TASSlower5pct",
    "PitchUp1deg","PitchDown1deg","Bank5deg","Sideslip2deg"};

struct MotionResult
{
    QString status="Completed", detail, dynamicsSummary;
    double seconds=0, targetTime=missing, initialRollAcceleration=missing;
    double peakRoll=0, maxBank=0, maxYaw=0, maxBeta=0, energyChange=missing;
    double finalIas=missing, finalTas=missing, finalGamma=missing, finalVertical=missing;
    double maxLimiter=0, targetLeft=0, actualLeft=0, actualRight=0;
    double initialForceError=missing, initialMomentError=missing;
    double initialAileron=missing, initialRudder=missing, initialElevator=missing;
};

struct LateralMotion
{
    double bank = 0, beta = 0, rollRate = 0, yawRate = 0;
    double aileronPulse = 0, rudderPulse = 0;
    double elevatorPulse = 2;
    int reducedEngine = -1;
    int duration = 180;
    double heldAileron = 0, heldRudder = 0;
    const Sample* verifySR22Launch = nullptr;
    bool recordEveryStep = false;
};

MotionResult validateMotion(const QDir& folder,const ValidationCase& test,const QString& id,const A320TrimCondition& c,
                            const ValidatedTrim& trim,ValidationMotion motion,double rawRoll=0,double processed=0,
                            bool gearDiagnostics=false, A380CleanAerodynamics::Stage a380Stage=A380CleanAerodynamics::Stage::Final,
                            A380CleanAerodynamics::AirframeEffects effects={}, bool a380Stage2=false, int flapLeverDelta=0,
                            const LateralMotion* lateral=nullptr, std::unique_ptr<TestAirframe> aircraft={})
{
    MotionResult result;
    if (!trim.usable || !trim.sample || trim.status!="Converged")
    {
        result.status="Skipped";
        result.detail="A usable equilibrium did not converge.";
        return result;
    }
    if (!aircraft)
        aircraft=create(test.input.aircraft,a380Stage,effects);
    if (!aircraft || !aircraft->ready())
    {
        result.status="Unsupported";
        result.detail="Isolated aircraft geometry is unavailable.";
        return result;
    }
    auto& body=aircraft->body();
    const auto& equilibrium=trim.sample->point;
    auto base=solutionControls(test.input.aircraft,equilibrium);
    if (lateral)
    {
        base.aileron=lateral->heldAileron;
        base.rudder=lateral->heldRudder;
    }
    const GPSLocation origin(testOrigin,static_cast<float>(c.altitudeM));
    body.reset();
    const Perturbation initial = lateral
        ? Perturbation{lateral->beta,{0,-lateral->yawRate*radians,-lateral->rollRate*radians}}
        : Perturbation{};
    setPose(body,c,equilibrium,origin,0,{},initial);
    if (!aircraft->configure(c,equilibrium.throttlePercent))
    {
        result.status="Numerically failed";
        result.detail="Could not initialise physical gear, flaps or engine.";
        return result;
    }
    aircraft->applyControls(base,true);
    if (lateral && lateral->bank != 0)
    {
        const auto velocity=body.velocityBody();
        const auto orientation=origin.makeQOrientation()*MathSupport<double>::MakeQ(equilibrium.pitchDeg,0,lateral->bank);
        body.setOrientation(orientation);
        body.setVelocity(QVRotate(orientation,velocity));
    }
    if (lateral && lateral->reducedEngine>=0)
    {
        if (test.input.aircraft==Aircraft::A320)
            FlightCalibrationAccess::settleEngineAtIdle(static_cast<BAAirbus320JSONRigidBody&>(body),lateral->reducedEngine);
        else
        {
            auto& engine=static_cast<BAAirbus380JSONRigidBody&>(body)._engine[lateral->reducedEngine];
            engine._thrust_percent=0;
            engine.initialiseFlightSpools(body);
        }
    }
    const bool rollTest=motion==ValidationMotion::RollCommand;
    const bool gearTransition=motion==ValidationMotion::GearExtend || motion==ValidationMotion::GearRetract ||
        motion==ValidationMotion::GearReverse;
    if (motion==ValidationMotion::Faster || motion==ValidationMotion::Slower)
        body.setVelocity(body.velocity()*(motion==ValidationMotion::Faster ? 1.05 : .95));
    if (motion==ValidationMotion::NoseUp || motion==ValidationMotion::NoseDown || motion==ValidationMotion::Bank)
    {
        const double pitch=motion==ValidationMotion::NoseUp ? 1 : motion==ValidationMotion::NoseDown ? -1 : 0;
        body.setOrientation(origin.makeQOrientation()*MathSupport<double>::MakeQ(equilibrium.pitchDeg+pitch,0,
            motion==ValidationMotion::Bank ? 5 : 0));
    }
    if (motion==ValidationMotion::Beta)
    {
        constexpr double beta=2*radians;
        const Vector3D forward(0,std::sin(c.flightPathDeg*radians),-std::cos(c.flightPathDeg*radians));
        body.setVelocity(QVRotate(origin.makeQOrientation(),
            c.tasMps*(std::cos(beta)*forward+Vector3D(std::sin(beta),0,0))));
    }
    body.GSRigidBody::update(0);
    const auto surfaces=aircraft->surfaces();
    if (lateral && lateral->verifySR22Launch)
    {
        aircraft->step(0);
        const auto& actual=aircraft->snapshot();
        const auto& expected=lateral->verifySR22Launch->loads;
        const auto difference=actual.beforeIntegration-expected.beforeIntegration;
        result.initialForceError=difference.force.Magnitude();
        result.initialMomentError=difference.moment.Magnitude();
        result.initialAileron=actual.calibrationAileron;
        result.initialRudder=actual.calibrationRudder;
        result.initialElevator=actual.elevatorLeft;
        if (!finite(difference.force) || !finite(difference.moment) ||
            result.initialForceError>.05 || result.initialMomentError>.05 ||
            std::abs(actual.sideslip-lateral->beta)>1e-5 ||
            std::abs(actual.calibrationAileron-base.aileron)>1e-5 ||
            std::abs(actual.calibrationRudder-base.rudder)>1e-5 ||
            std::abs(actual.elevatorLeft-expected.elevatorLeft)>1e-5)
        {
            result.status="Launch mismatch";
            result.detail="Applied state did not reproduce the solved pre-integration wrench and control angles.";
            return result;
        }
    }
    const double aileronLimit=test.input.aircraft==Aircraft::SR22 ? SR22RigidBody::aileronTravel : 25;
    const double elevatorLimit=test.input.aircraft==Aircraft::SR22 ? 20 : 35;
    result.targetLeft=aileronLimit*processed;
    const int duration=rollTest ? 4 : lateral ? lateral->duration : gearTransition ? 20 :
        motion==ValidationMotion::Idle ? 60 : test.input.test==A320TrimCase::Cruise ? 180 : 60;
    QString telemetryHeader=QString::fromLatin1(
        "case_id,parent_case_id,time_s,mass_kg,configuration,altitude_m,IAS_proxy_kt,TAS_kt,Mach,pitch_deg,bank_deg,heading_deg,AoA_deg,beta_deg,gamma_deg,vertical_mps,"
        "pitch_rate_rad_s,yaw_rate_rad_s,roll_rate_rad_s,raw_roll,processed_roll,aileron_left_target_deg,aileron_right_target_deg,aileron_left_deg,aileron_right_deg,"
        "elevator_target_deg,elevator_left_deg,elevator_right_deg,trim_left_deg,trim_right_deg,slat_deg,flap_deg,gear_fraction,"
        "left_wing_lift_N,right_wing_lift_N,left_tail_lift_N,right_tail_lift_N,drag_N,propulsion_along_N,gravity_along_N,parallel_residual_N,normal_residual_N,"
        "body_x_pitch_Nm,body_y_yaw_Nm,body_z_roll_Nm,limiter_Nm,parallel_acceleration_mps2,specific_energy_J_kg,"
        "engine1_throttle_pct,engine1_thrust_N,engine1_N1_pct,engine1_N2_pct,engine1_N3_pct,engine1_RPM,engine1_shaft_hp,"
        "engine2_throttle_pct,engine2_thrust_N,engine2_N1_pct,engine2_N2_pct,engine2_N3_pct,engine2_RPM,engine2_shaft_hp,"
        "engine3_throttle_pct,engine3_thrust_N,engine3_N1_pct,engine3_N2_pct,engine3_N3_pct,engine3_RPM,engine3_shaft_hp,"
        "engine4_throttle_pct,engine4_thrust_N,engine4_N1_pct,engine4_N2_pct,engine4_N3_pct,engine4_RPM,engine4_shaft_hp,"
        "left_wing_lift_change_N,right_wing_lift_change_N");
    for (const auto* group:forceGroupNames)
        for (const auto* axis:{"Fx_N","Fy_N","Fz_N","Mx_Nm","My_Nm","Mz_Nm"})
            telemetryHeader+=QStringLiteral(",%1_%2").arg(QString::fromLatin1(group),QString::fromLatin1(axis));
    if (gearDiagnostics)
        telemetryHeader+=QStringLiteral(",gear_command_down,gear_drag_N,nose_gear_drag_N,left_main_gear_drag_N,right_main_gear_drag_N");
    if (gearDiagnostics && test.input.aircraft==Aircraft::A380)
        telemetryHeader+=QStringLiteral(",left_body_gear_drag_N,right_body_gear_drag_N,gear_pitch_Nm,gear_yaw_Nm,gear_roll_Nm");
    if (a380Stage2)
        telemetryHeader+=QStringLiteral(",residual_parasite_N,L_tail_AoA_deg,L_tail_wake_x_mps,L_tail_wake_y_mps,L_tail_wake_z_mps,"
            "R_tail_AoA_deg,R_tail_wake_x_mps,R_tail_wake_y_mps,R_tail_wake_z_mps");
    if (lateral)
        telemetryHeader+=",rudder_target_deg,rudder_actual_deg";
    if (lateral && test.input.aircraft==Aircraft::A320)
        telemetryHeader+=",left_outer_spoiler_deg,left_inner_spoiler_deg,right_outer_spoiler_deg,right_inner_spoiler_deg";
    ValidationTable telemetry(folder,id,telemetryHeader.toLatin1().constData());
    Evaluation eval(test.input.aircraft,*aircraft);
    std::vector<A320DynamicSample> samples;
    const double initialRate=body.angularVelocity().z;
    double energy0=missing;
    for (int step=0;step<=duration*validationHz;++step)
    {
        auto controls=base;
        if (motion==ValidationMotion::Elevator && step<validationHz/2)
            controls.elevator=std::clamp(controls.elevator+(lateral ? lateral->elevatorPulse : 2.),-elevatorLimit,elevatorLimit);
        if (rollTest && step>0) controls.aileron=result.targetLeft;
        if (lateral && step>=validationHz && step<2*validationHz)
        {
            controls.aileron+=lateral->aileronPulse;
            controls.rudder+=lateral->rudderPulse;
        }
        if (motion==ValidationMotion::Idle && step==1) body.setPower(0);
        if (flapLeverDelta && step==2*validationHz)
            body.airFlapIncr(flapLeverDelta);
        if ((gearTransition && step==2*validationHz) || (motion==ValidationMotion::GearReverse && step==11*validationHz/2))
        {
            const auto toggle=[&] {
                if (auto* a380Body=dynamic_cast<BAAirbus380JSONRigidBody*>(&body)) return a380Body->toggleLandingGear();
                if (auto* a320Body=dynamic_cast<BAAirbus320JSONRigidBody*>(&body)) return a320Body->toggleLandingGear();
                return false;
            };
            if (!toggle())
            {
                result.status="Terminated";
                result.detail="The normal landing-gear command was rejected.";
                break;
            }
        }
        aircraft->applyControls(controls,false);
        aircraft->step(step ? validationDt : 0);
        const auto& s=aircraft->snapshot();
        const double alt=body.Height(), speed=body.velocity().Magnitude();
        if (!finite(s.total.force)||!finite(s.total.moment)||!finite(body.getEuler())||!finite(body.angularVelocity())||
            !std::isfinite(alt)||!std::isfinite(speed))
        {
            result.status="Numerically failed";
            result.detail="Non-finite kinematics or loads.";
            break;
        }
        if (alt<=30 || load(s,ForceGroup::Ground).wrench.force.Magnitude()>1)
        {
            result.status="Terminated";
            result.detail="Reached the 30 m empty-world ground buffer or encountered contact.";
            break;
        }
        if (speed>=AirProperties::SpeedOfSound(alt,0) || alt>20000 || speed<10 ||
            (rollTest && std::abs(s.attitudeDeg.y)>=65))
        {
            result.status="Terminated";
            result.detail="Exceeded speed, altitude or roll-test bank envelope.";
            break;
        }
        result.seconds=step*validationDt;
        result.actualLeft=surfaces.aileronL->getDeflection();
        result.actualRight=surfaces.aileronR->getDeflection();
        if (step==1) result.initialRollAcceleration=(body.angularVelocity().z-initialRate)/validationDt;
        if (rollTest && step>0 && !std::isfinite(result.targetTime) &&
            std::abs(result.actualLeft-result.targetLeft)<.01 && std::abs(result.actualRight+result.targetLeft)<.01)
            result.targetTime=result.seconds;
        result.peakRoll=std::max(result.peakRoll,std::abs(s.rates.z));
        result.maxBank=std::max(result.maxBank,std::abs(s.attitudeDeg.y));
        result.maxYaw=std::max(result.maxYaw,std::abs(std::remainder(s.attitudeDeg.z,360.0)));
        result.maxBeta=std::max(result.maxBeta,std::abs(s.sideslip));
        result.maxLimiter=std::max(result.maxLimiter,s.integrationAdjustment.moment.Magnitude());
        result.finalIas=s.ias/knot;
        result.finalTas=s.tas/knot;
        result.finalGamma=s.flightPathDeg;
        result.finalVertical=s.verticalSpeedMps;
        const double energy=gravity*s.altitude+.5*s.tas*s.tas;
        if (!std::isfinite(energy0)) energy0=energy;
        result.energyChange=energy-energy0;
        const int telemetryStride=lateral && lateral->recordEveryStep ? 1 :
            lateral && test.input.aircraft==Aircraft::A380 ? (step<=3*validationHz ? 1 : 12) : 3;
        if (!rollTest && step%telemetryStride!=0) continue;
        const auto sample=eval.assemble(equilibrium);
        const auto along=pathAlong(s), normal=pathNormal(s);
        QStringList row{id,test.id,decimal(result.seconds),decimal(s.mass),QString::number(s.flapConfiguration)};
        numbers(row,{s.altitude,s.ias/knot,s.tas/knot,s.mach,s.attitudeDeg.x,s.attitudeDeg.y,s.attitudeDeg.z,s.aoa,s.sideslip,
            s.flightPathDeg,s.verticalSpeedMps,s.rates.x,s.rates.y,s.rates.z,rawRoll,processed,controls.aileron,-controls.aileron,
            result.actualLeft,result.actualRight,controls.elevator,s.elevatorLeft,s.elevatorRight,s.trimLeft,s.trimRight});
        row << decimal(s.slat) << decimal(s.flap);
        numbers(row,{s.gearExtension,load(s,ForceGroup::LeftWing).wrench.force*normal,load(s,ForceGroup::RightWing).wrench.force*normal,
            load(s,ForceGroup::LeftTail).wrench.force*normal,load(s,ForceGroup::RightTail).wrench.force*normal,
            sample.point.dragN,propulsion(s)*along,load(s,ForceGroup::Gravity).wrench.force*along,s.total.force*along,s.total.force*normal,
            s.total.moment.x,s.total.moment.y,s.total.moment.z,s.integrationAdjustment.moment.Magnitude(),(s.total.force*along)/s.mass,energy});
        for (std::size_t i=0;i<4;++i)
            if (i<sample.engines.size())
            {
                const auto& e=sample.engines[i];
                numbers(row,{e.throttle,e.thrust});
                row << decimal(e.n1) << decimal(e.n2) << decimal(e.n3) << decimal(e.rpm) << decimal(e.horsepower);
            }
            else for (int field=0;field<7;++field) row << QString();
        const auto& initial=trim.sample->loads;
        numbers(row,{load(s,ForceGroup::LeftWing).wrench.force*normal-load(initial,ForceGroup::LeftWing).wrench.force*pathNormal(initial),
                     load(s,ForceGroup::RightWing).wrench.force*normal-load(initial,ForceGroup::RightWing).wrench.force*pathNormal(initial)});
        for (const auto& component:s.components)
        {
            vectorFields(row,component.wrench.force);
            vectorFields(row,component.wrench.moment);
        }
        if (gearDiagnostics)
        {
            numbers(row,{double(s.gearCommandedDown),sample.gearDrag});
            const bool a380Gear=test.input.aircraft==Aircraft::A380;
            for (std::size_t i=0;i<(a380Gear?5u:3u);++i)
                row<<decimal(-(s.gearLegWrenches[i].force*along));
            if (a380Gear) vectorFields(row,load(s,ForceGroup::GearDrag).wrench.moment);
        }
        if (a380Stage2)
        {
            row<<decimal(-(load(s,ForceGroup::Parasite).wrench.force*along));
            for (const auto group:{ForceGroup::LeftTail,ForceGroup::RightTail})
            {
                const auto& tail=load(s,group);
                row<<decimal(tail.area>0 ? tail.aoaSum/tail.area : missing);
                vectorFields(row,tail.area>0 ? tail.wakeSum/tail.area : Vector3D{});
            }
        }
        if (lateral)
            numbers(row,{controls.rudder,surfaces.rudder->getDeflection()});
        if (lateral && test.input.aircraft==Aircraft::A320)
            for (const auto* spoiler : FlightCalibrationAccess::spoilers(static_cast<BAAirbus320JSONRigidBody&>(body)))
                row<<decimal(spoiler->getDeflection());
        telemetry.row(row);
        if (!rollTest) samples.push_back({result.seconds,s});
    }
    telemetry.finish();
    if (!samples.empty()) result.dynamicsSummary=summariseCalibrationDynamics(c,equilibrium,samples,result.seconds);
    return result;
}

std::vector<ValidationCase> validationCases(Aircraft a)
{
    const QString prefix=QString::fromLatin1(profile(a).name);
    std::vector<ValidationCase> cases;
    auto push=[&](QString suffix,QString suite,A320TrimCase test,double mass,double alt,double speed,int config,bool gear,double gamma)
    {
        cases.push_back({prefix+QLatin1Char('_')+suffix,suite,{a,test,mass,alt,speed,config,gamma,gear}});
    };
    auto cruise=[&](const char* suffix,double mass,double alt,double speed)
    {
        push(QString::fromLatin1(suffix),"Baseline",A320TrimCase::Cruise,mass,alt,speed,0,a==Aircraft::SR22,0);
    };
    auto approach=[&](QString suffix,QString suite,double mass,double speed,int config,bool gear)
    {
        push(suffix,suite,A320TrimCase::Approach,mass,1000,speed,config,gear,-3);
    };
    if (a==Aircraft::A320)
    {
        cruise("BASE_A",42800,38000,.78); cruise("BASE_B",62500,38000,.78);
        approach("BASE_C","Baseline",42800,120,4,true); approach("BASE_D","Baseline",62500,135,4,true);
    }
    else if (a==Aircraft::A380)
    {
        cruise("BASE_A",400000,35000,.85); cruise("BASE_B",500000,38000,.85);
        approach("BASE_C","Baseline",400000,150,4,true); approach("BASE_D","Baseline",400000,150,5,true);
    }
    else
    {
        cruise("BASE_A",1400,3000,160); cruise("BASE_B",1600,8000,160);
        approach("BASE_C","Baseline",1600,85,2,true); approach("BASE_D","Baseline",1250,75,2,true);
    }
    const std::vector<double> masses=a==Aircraft::A320 ? std::vector<double>{42800,55000,62500} :
        a==Aircraft::A380 ? std::vector<double>{350000,400000} : std::vector<double>{1250,1400,1600};
    const std::vector<double> speeds=a==Aircraft::A320 ? std::vector<double>{120,130,135,145,160} :
        a==Aircraft::A380 ? std::vector<double>{135,150,165} : std::vector<double>{75,85,95};
    int index=0;
    for (double m:masses)
        for (double v:speeds)
            for (int c=0;c<3;++c)
                for (bool gear:{false,true})
                {
                    if (a==Aircraft::SR22 && !gear) continue;
                    approach(QStringLiteral("AP_%1").arg(++index,3,10,QLatin1Char('0')),"Approach matrix",m,v,
                             a==Aircraft::SR22 ? c : c+3,gear);
                }
    // Separate level, clean reference for the roll-authority tests.
    const double speed=a==Aircraft::A320 ? 180 : a==Aircraft::A380 ? 210 : 95;
    const double mass=a==Aircraft::A320 ? 55000 : a==Aircraft::A380 ? 400000 : 1400;
    const double speedInput=a==Aircraft::SR22 ? speed : AirProperties::TAS(speed,3000*foot,0)*knot/AirProperties::SpeedOfSound(3000*foot,0);
    push("ROLL_LOW","Roll reference",A320TrimCase::Cruise,mass,3000,speedInput,0,a==Aircraft::SR22,0);
    if (a==Aircraft::SR22)
        approach("REF_HALF","Half-flap roll reference",1400,85,1,true);
    return cases;
}
}
namespace
{
void writeSweep(const ValidationCase& seed, ValidationTable& sweep, ValidationTable& manifest)
{
    const auto condition=conditionFor(seed.input);
    for (std::size_t index=0;index<profile(seed.input.aircraft).configurations.size();++index)
    {
        ValidationCase test=seed;
        test.id+=QStringLiteral("_C%1").arg(index);
        test.suite="Polar sweep";
        test.input.configuration=static_cast<int>(index);
        int accepted=0;
        try
        {
            auto airframe=create(test.input.aircraft);
            if (!condition || !airframe || !airframe->ready())
            {
                manifest.row(caseFields(test)+QStringList{"Unsupported","Aircraft or test condition unavailable."});
                continue;
            }
            Evaluation eval(test.input.aircraft,*airframe);
            auto c=*condition;
            const auto& model=profile(test.input.aircraft);
            configureCondition(c,test.input.aircraft,static_cast<int>(index));
            c.flightPathDeg=0;
            const double span=test.input.aircraft==Aircraft::A320 ? 34.10 : test.input.aircraft==Aircraft::A380 ? 79.75 : 11.68;
            std::vector<std::optional<Sample>> values;
            std::size_t peak=0;
            for (int i=0;i<=64;++i)
            {
                const double alpha=-8+.5*i;
                const auto sample=eval.sample(c,pointFor(c,{alpha,0,0},{}),{});
                if (sample)
                {
                    ++accepted;
                    if (!values.size() || !values[peak] || sample->cl>values[peak]->cl) peak=values.size();
                }
                values.push_back(sample);
            }
            for (std::size_t i=0;i<values.size();++i)
            {
                QStringList row{test.id+QStringLiteral("_%1").arg(i,2,10,QLatin1Char('0')),test.id,
                    QString::fromLatin1(model.name),QString::fromLatin1(model.configurations[index].label)};
                numbers(row,{c.massKg,c.altitudeM,c.iasKnots,c.tasMps/knot,c.mach,double(c.gearDown),-8+.5*i,c.flapDeg,c.slatDeg});
                if (const auto& s=values[i])
                {
                    row << (i>peak ? "Post sampled peak" : i==peak ? "Sampled peak" : "Evaluated");
                    const double qS=s->loads.dynamicPressure*model.referenceArea;
                    const auto a=pathAlong(s->loads), n=pathNormal(s->loads);
                    const auto& l=load(s->loads,ForceGroup::LeftWing);
                    const auto& r=load(s->loads,ForceGroup::RightWing);
                    Vector3D aeroMoment;
                    for (const auto group : {ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,
                                             ForceGroup::RightTail,ForceGroup::Fin,ForceGroup::GearDrag})
                        aeroMoment+=load(s->loads,group).wrench.moment;
                    numbers(row,{s->cl,s->cd,s->cm,aeroMoment.z/(qS*span),aeroMoment.y/(qS*span),
                        s->cd>0?s->cl/s->cd:missing,s->aeroPitchNm,s->profileDrag,s->inducedDrag,s->controlDrag,s->gearDrag,
                        l.wrench.force*n,r.wrench.force*n,-l.wrench.force*a,-r.wrench.force*a,l.wrench.moment.z,r.wrench.moment.z});
                }
                else row<<"Numerically failed";
                sweep.row(row);
            }
            manifest.row(caseFields(test)+QStringList{accepted==65 ? "Completed" : accepted ? "Partial" : "Numerically failed",
                QStringLiteral("%1/65 samples. Flaps and slats fixed at supplied angles. Torque-limiter rejections: %2 (max %3 N m).")
                    .arg(accepted).arg(eval.limiterEvents).arg(eval.maxLimiter,0,'f',1)});
        }
        catch (const std::exception& e)
        {
            manifest.row(caseFields(test)+QStringList{"Numerically failed",QString::fromUtf8(e.what())});
        }
    }
}

bool idleSelection(const ValidationCase& test)
{
    const auto& i=test.input;
    if (test.suite!="Approach matrix" || !i.gearDown.value_or(false)) return false;
    if (i.aircraft==Aircraft::A320)
    {
        const double speed=i.massKg==42800 ? 120 : i.massKg==55000 ? 130 : 135;
        return i.speed==speed && (i.configuration==3||i.configuration==4||(i.configuration==5&&i.massKg==62500));
    }
    if (i.aircraft==Aircraft::A380)
        return i.speed==150 && (i.configuration==4||(i.configuration==5&&i.massKg==400000));
    return i.configuration==2 && ((i.massKg==1250&&i.speed==75)||(i.massKg==1600&&i.speed==85));
}

void writeVisualFixture(Aircraft a,const QDir& dir,ValidationTable& manifest,const ValidationCase& reference)
{
    auto fields=caseFields(reference);
    fields[0]+="_VISUAL_FIXTURE";
    fields[1]="Visual replay fixture";
    try
    {
        auto aircraft=create(a);
        const auto source=conditionFor(reference.input);
        if (!source || !aircraft || !aircraft->ready())
        {
            manifest.row(fields+QStringList{"Unsupported","Aircraft or scenario unavailable."});
            return;
        }
        auto condition=*source;
        condition.gearDown=true;
        auto& body=aircraft->body();
        const GPSLocation position(36.1498,-5.3506,95);
        A320TrimPoint point;
        setPose(body,condition,point,position,90,{},{});
        body.setVelocity({});
        body.GSRigidBody::update(0);
        if (!aircraft->configure(condition,0))
        {
            manifest.row(fields+QStringList{"Unsupported","Could not configure the visual fixture."});
            return;
        }
        body.getFlightRecorder().reset();
        const std::array<Controls,6> stages{{{},{0,0,20},{0,0,-20},{0,15,0},{8,0,0},{8,-15,0}}};
        for (const auto& controls:stages)
        {
            aircraft->applyControls(controls,true);
            for (int frame=0;frame<80;++frame) aircraft->record(.05);
        }
        const auto file=dir.filePath(QString::fromLatin1(profile(a).name)+QStringLiteral("_LXGB_VisualControlFixture.bin"));
        if (!ReplayLibrary::save(body,file,QStringLiteral("LXGB")))
            throw std::runtime_error("Could not publish the visual fixture BIN.");
        manifest.row(fields+QStringList{"Completed","Synthetic held actuator poses for renderer inspection only. Six four-second stages."});
    }
    catch (const std::exception& e)
    {
        manifest.row(fields+QStringList{"Numerically failed",QString::fromUtf8(e.what())});
    }
}

std::vector<ValidationCase> a380CleanCases()
{
    auto cases=validationCases(Aircraft::A380);
    int index=0;
    for (double mass:{350000.,400000.,450000.,500000.})
        for (double altitude:{30000.,35000.,38000.})
            for (double mach:{.78,.82,.85})
                cases.push_back({QStringLiteral("A380_CLEAN_%1").arg(++index,2,10,QLatin1Char('0')),
                    "Clean cruise matrix",{Aircraft::A380,A320TrimCase::Cruise,mass,altitude,mach,0,0,false}});
    index=0;
    for (double mass:{350000.,400000.,450000.})
        for (double speed:{180.,200.,220.,240.})
        {
            const double mach=AirProperties::TAS(speed,3000*foot,0)*knot/AirProperties::SpeedOfSound(3000*foot,0);
            cases.push_back({QStringLiteral("A380_LOW_%1").arg(++index,2,10,QLatin1Char('0')),
                "Low-speed clean",{Aircraft::A380,A320TrimCase::Cruise,mass,3000,mach,0,0,false}});
        }
    return cases;
}

std::vector<ValidationCase> a380HighLiftCases()
{
    auto cases=a380CleanCases();
    int added=0;
    for (const double mass:{300000.,350000.,390000.,400000.})
        for (const double speed:{135.,145.,150.,165.})
            for (const int config:{3,4,5})
                for (const bool gear:{false,true})
                {
                    if ((mass==350000 || mass==400000) && speed!=145) continue;
                    cases.push_back({QStringLiteral("A380_HL_AP_%1").arg(++added,3,10,QLatin1Char('0')),"Approach matrix",
                        {Aircraft::A380,A320TrimCase::Approach,mass,1000,speed,config,-3,gear}});
                }
    return cases;
}

void validateAircraft(Aircraft a,const QDir& dir,ValidationTable& manifest,ValidationTable& summary,
                      std::optional<A380CleanAerodynamics::Stage> cleanStage = {},
                      A380CleanAerodynamics::AirframeEffects effects={}, bool a380Stage2=false, bool a380HighLift=false)
{
    const auto trimHeader=QString::fromLatin1(caseHeader)+
        ",status,mode,detail,primary_iterations,primary_starts,CL_AoA_per_deg,aoa_deg,pitch_deg,trim_deg,elevator_deg,throttle_pct,thrust_N,lift_N,drag_N,CL,CD,Cm,"
        "parallel_residual_N,normal_residual_N,pitch_residual_Nm,side_N,roll_Nm,yaw_Nm,TAS_kt,Mach,density_kg_m3,pressure_Pa,temperature_lapse_K,temperature_turbofan_K,profile_N,induced_N,control_N,gear_N,limiter_Nm,actual_flap_deg,actual_slat_deg,local_sampled_peak_CL,local_sampled_peak_AoA_deg,margin_to_sampled_peak_deg";
    ValidationTable baseline(dir,"BaselineTrim",trimHeader.toLatin1().constData());
    ValidationTable matrix(dir,"ApproachMatrix",trimHeader.toLatin1().constData());
    ValidationTable approach(dir,"ApproachIdleThrust",(QString::fromLatin1(caseHeader)+
        ",status,sample_basis,classification,required_propulsive_along_N,actual_propulsive_along_N,gravity_along_N,aero_drag_N,parallel_residual_N,normal_residual_N,pitch_residual_Nm,"
        "lift_N,L_D,pitch_deg,AoA_deg,trim_deg,elevator_deg,idle_along_N,max_along_N,required_minus_idle_N,required_to_idle_ratio,max_margin_N,throttle_pct,thrust_N,idle_thrust_N,max_thrust_N").toLatin1().constData());
    ValidationTable force(dir,"ForceBreakdown",
        "case_id,state,component,body_Fx_N,body_Fy_N,body_Fz_N,parallel_N,normal_N,profile_drag_along_N,induced_drag_along_N,control_drag_along_N,area_m2,panels,avg_wake_x_mps,avg_wake_y_mps,avg_wake_z_mps");
    ValidationTable moment(dir,"MomentBreakdown",
        "case_id,state,component,pitch_Mx_Nm,yaw_My_Nm,roll_Mz_Nm,intrinsic_Mx_Nm,intrinsic_My_Nm,intrinsic_Mz_Nm,force_arm_Mx_Nm,force_arm_My_Nm,force_arm_Mz_Nm");
    ValidationTable engines(dir,"Engines",
        "case_id,state,engine,throttle_pct,thrust_N,pitch_Nm,parallel_N,commanded_N1_pct,N1_pct,N2_pct,N3_pct,RPM,estimated_shaft_hp,available_thrust_N");
    ValidationTable derivativesFile(dir,"StabilityDerivatives",
        "case_id,quantity,units,input,perturbation_scale,minus_offset,plus_offset,value,status");
    ValidationTable sweep(dir,"AerodynamicSweeps",
        "case_id,parent_case_id,aircraft,config,mass_kg,altitude_m,IAS_proxy_kt,TAS_kt,Mach,gear_down,AoA_deg,flap_deg,slat_deg,status,CL,CD,Cm,Cl_roll,Cn_yaw,L_D,pitch_Nm,profile_N,induced_N,control_N,gear_N,left_wing_lift_N,right_wing_lift_N,left_wing_drag_N,right_wing_drag_N,left_wing_roll_Nm,right_wing_roll_Nm");
    ValidationTable dynamicsFile(dir,"DynamicTestSummary",
        "case_id,parent_case_id,disturbance,status,seconds,detail,final_IAS_kt,final_TAS_kt,final_gamma_deg,final_vertical_mps,peak_roll_rad_s,max_bank_deg,max_heading_deviation_deg,max_beta_deg,max_limiter_Nm,energy_change_J_kg,oscillation_and_deviation_summary");
    ValidationTable rollFile(dir,"RollAuthority",
        "case_id,parent_case_id,status,detail,raw_mouse_fraction,processed_roll_fraction,left_target_deg,right_target_deg,final_left_actual_deg,final_right_actual_deg,seconds,seconds_to_target,first_step_roll_acceleration_rad_s2,peak_roll_rad_s,max_bank_deg,max_heading_deviation_deg,max_beta_deg,max_limiter_Nm");
    ValidationTable parameters(dir,"ModelParameters","case_id,left_wing_planform_m2,right_wing_planform_m2,left_tail_planform_m2,right_tail_planform_m2,left_wing_strips,right_wing_strips,left_tail_strips,right_tail_strips,Ixx_kg_m2,Iyy_kg_m2,Izz_kg_m2,CGx_m,CGy_m,CGz_m");
    std::unique_ptr<ValidationTable> cruiseMatrix, lowSpeed, propulsionMargin;
    std::unique_ptr<ValidationTable> tailWake;
    std::unique_ptr<ValidationTable> deviceDrag;
    std::unique_ptr<ValidationTable> gearLoads;
    if (a380HighLift && effects.gearCd>=0)
        gearLoads=std::make_unique<ValidationTable>(dir,"GearForceMomentBreakdown",
            "case_id,assembly,status,drag_along_N,Fx_N,Fy_N,Fz_N,pitch_Nm,yaw_Nm,roll_Nm,arm_x_m,arm_y_m,arm_z_m");
    if (a380HighLift && effects.devices!=A380HighLiftAerodynamics::Calibration::Stage2)
        deviceDrag=std::make_unique<ValidationTable>(dir,"HighLiftDragBreakdown",
            "case_id,status,clean_profile_N,flap_profile_N,slat_profile_N,induced_N,control_N,parasite_N,gear_N,total_drag_N,"
            "flap_lift_N,slat_lift_N,flap_intrinsic_pitch_Nm,slat_intrinsic_pitch_Nm,gravity_along_N");
    if (a380Stage2)
        tailWake=std::make_unique<ValidationTable>(dir,"TailWakeDiagnostics",
            "case_id,surface,tail_AoA_deg,tail_area_m2,mean_tail_q_Pa,normal_lift_N,profile_drag_N,induced_drag_N,pitch_Nm,"
            "wake_x_mps,wake_y_mps,wake_z_mps,parasite_N,parasite_Fx_N,parasite_Fy_N,parasite_Fz_N,parasite_pitch_Nm,parasite_yaw_Nm,parasite_roll_Nm,CGx_m,CGy_m,CGz_m");
    if (cleanStage)
    {
        cruiseMatrix=std::make_unique<ValidationTable>(dir,"CleanCruiseMatrix",trimHeader.toLatin1().constData());
        lowSpeed=std::make_unique<ValidationTable>(dir,"LowSpeedCleanMatrix",(trimHeader+",IAS_proxy_kt").toLatin1().constData());
        propulsionMargin=std::make_unique<ValidationTable>(dir,"TrimThrustMargin",
            "case_id,status,actual_thrust_N,available_thrust_N,required_along_N,maximum_along_N,margin_along_N");
    }
    const auto wingStage=cleanStage.value_or(A380CleanAerodynamics::Stage::Final);
    const auto cases=a380HighLift ? a380HighLiftCases() : cleanStage ? a380CleanCases() : validationCases(a);
    if (a!=Aircraft::SR22 && !cleanStage)
        writeVisualFixture(a,dir,manifest,cases[2]);
    std::vector<std::pair<ValidationCase,ValidatedTrim>> assessed;

    for (const auto& test:cases)
    {
        ValidatedTrim trim;
        try
        {
            const auto c=conditionFor(test.input);
            auto airframe=create(a,wingStage,effects);
            if (!c||!airframe||!airframe->ready())
            {
                trim.status="Unsupported";
                trim.note="Scenario or aircraft model unavailable.";
            }
            else
            {
                Evaluation eval(a,*airframe);
                trim=measureTrim(eval,test,*c);
                if (gearLoads && trim.sample)
                {
                    const auto& s=trim.sample->loads;
                    const auto wheels=FlightCalibrationAccess::a380Gear(airframe->body());
                    for (std::size_t i=0;i<wheels.size();++i)
                    {
                        const auto& leg=s.gearLegWrenches[i];
                        QStringList row{test.id,QString::fromLatin1(A380GearAerodynamics::assemblies[i].name),trim.status};
                        row<<decimal(-(leg.force*pathAlong(s)));
                        vectorFields(row,leg.force);
                        vectorFields(row,leg.moment);
                        vectorFields(row,wheels[i]->getContactPoint()-s.cg);
                        gearLoads->row(row);
                    }
                }
                if (deviceDrag && trim.sample)
                {
                    const auto& sample=*trim.sample;
                    const auto& s=sample.loads;
                    airframe->captureSections(true);
                    const auto measured=samePose(eval,test.input,*c,sample.point,sample.point.throttlePercent);
                    QStringList row{test.id,measured ? trim.status : eval.rejection};
                    if (measured)
                    {
                        const auto device=highLiftLoads(*airframe,s);
                        numbers(row,{sample.profileDrag-device.flapDrag-device.slatDrag,device.flapDrag,device.slatDrag,sample.inducedDrag,
                            sample.controlDrag,-(load(s,ForceGroup::Parasite).wrench.force*pathAlong(s)),sample.gearDrag,sample.point.dragN,
                            device.flapLift,device.slatLift,device.flapMoment,device.slatMoment,load(s,ForceGroup::Gravity).wrench.force*pathAlong(s)});
                    }
                    deviceDrag->row(row);
                    airframe->captureSections(false);
                }
                if (tailWake && trim.sample)
                {
                    const auto& state=trim.sample->loads;
                    const auto along=pathAlong(state), normal=pathNormal(state);
                    const auto& parasite=load(state,ForceGroup::Parasite).wrench;
                    for (const auto group:{ForceGroup::LeftTail,ForceGroup::RightTail})
                    {
                        const auto& tail=load(state,group);
                        QStringList row{test.id,QString::fromLatin1(forceGroupNames[static_cast<std::size_t>(group)])};
                        numbers(row,{tail.area>0 ? tail.aoaSum/tail.area : missing,tail.area,
                            tail.area>0 ? tail.dynamicPressureArea/tail.area : missing,tail.wrench.force*normal,
                            -(tail.profileDragForce*along),-(tail.inducedDragForce*along),tail.wrench.moment.x});
                        vectorFields(row,tail.area>0 ? tail.wakeSum/tail.area : Vector3D{});
                        row<<decimal(-(parasite.force*along));
                        vectorFields(row,parasite.force);
                        vectorFields(row,parasite.moment);
                        vectorFields(row,state.cg);
                        tailWake->row(row);
                    }
                }
                if (cleanStage && trim.sample)
                {
                    const auto maximum=samePose(eval,test.input,*c,trim.sample->point,100);
                    const auto along=pathAlong(trim.sample->loads);
                    const double required=propulsion(trim.sample->loads)*along-trim.sample->point.alongN;
                    const double maxAlong=maximum ? propulsion(maximum->loads)*along : missing;
                    QStringList row{test.id,trim.status};
                    numbers(row,{trim.sample->point.thrustN,maximum ? maximum->point.thrustN : missing,
                        required,maxAlong,maxAlong-required});
                    propulsionMargin->row(row);
                }
                if (trim.sample)
                {
                    writeLoads(force,moment,engines,test.id,trim.usable ? "Equilibrium" : "Candidate",*trim.sample);
                    if (trim.idle) writeLoads(force,moment,engines,test.id,"Settled idle",*trim.idle);
                    if (trim.maximum) writeLoads(force,moment,engines,test.id,"Settled maximum",*trim.maximum);
                    if (trim.idleBalanced) writeLoads(force,moment,engines,test.id,"Idle normal-pitch equilibrium",*trim.idleBalanced);
                }
                if ((test.suite=="Baseline" || (cleanStage && test.suite=="Low-speed clean" && trim.usable)) && trim.sample)
                {
                    QStringList meta{test.id};
                    const auto wings=airframe->geometry();
                    std::array<Planform,4> geometry;
                    for (std::size_t i=0;i<geometry.size();++i) geometry[i]=planform(*wings[i]);
                    for (const auto& item:geometry) meta<<decimal(item.area);
                    for (const auto& item:geometry) meta<<QString::number(item.strips);
                    vectorFields(meta,airframe->inertia());
                    vectorFields(meta,trim.sample->loads.cg);
                    parameters.row(meta);
                    for (double scale : {1.,2.})
                    {
                        Result r{test.input};
                        r.condition=*c; r.sample=trim.sample;
                        derivatives(eval,r,scale);
                        for (const auto& d:r.derivatives)
                            derivativesFile.row({test.id,QString::fromLatin1(d.label),QString::fromLatin1(d.units),
                                QString::fromLatin1(d.input),decimal(scale),decimal(d.minusOffset),decimal(d.plusOffset),
                                decimal(d.value),d.value ? (trim.usable ? "Equilibrium" : "Candidate") : "Unsupported"});
                    }
                    auto derivativeCase=caseFields(test);
                    derivativeCase[0]=test.id+"_DERIVATIVES";
                    derivativeCase[1]="Stability derivatives";
                    manifest.row(derivativeCase+QStringList{"Completed",trim.usable ? "Equilibrium; 1x and 2x perturbations." : "Candidate only; 1x and 2x perturbations."});
                }
                else if (test.suite=="Baseline")
                {
                    auto derivativeCase=caseFields(test);
                    derivativeCase[0]=test.id+"_DERIVATIVES";
                    derivativeCase[1]="Stability derivatives";
                    manifest.row(derivativeCase+QStringList{"Skipped","No finite reference sample."});
                }
            }
        }
        catch (const std::exception& e)
        {
            trim.status="Numerically failed";
            trim.note=QString::fromUtf8(e.what());
            trim.usable=false;
        }
        manifest.row(caseFields(test)+QStringList{trim.status,trim.note});
        summary.row(trimFields(test,trim));
        if (test.suite=="Baseline") baseline.row(trimFields(test,trim));
        if (test.suite=="Approach matrix") matrix.row(trimFields(test,trim));
        if (cleanStage && test.suite=="Clean cruise matrix") cruiseMatrix->row(trimFields(test,trim));
        if (cleanStage && test.suite=="Low-speed clean")
        {
            auto row=trimFields(test,trim);
            while (row.size()<trimHeader.count(',')+1) row<<QString();
            const auto c=conditionFor(test.input);
            row<<decimal(c ? c->iasKnots : missing);
            lowSpeed->row(row);
        }
        if (test.input.test==A320TrimCase::Approach) writeApproach(approach,test,trim);
        assessed.emplace_back(test,std::move(trim));
    }
    if (a==Aircraft::A320)
    {
        ValidationTable crossCheck(dir,"ExistingA320SolverCrossCheck",
            "case_id,reference_case_id,status,existing_pitch_deg,existing_AoA_deg,existing_trim_deg,existing_throttle_pct,existing_thrust_N,batch_minus_existing_pitch_deg,batch_minus_existing_throttle_pct,batch_minus_existing_thrust_N,error");
        for (std::size_t i=0;i<4;++i)
        {
            const auto& [test,batch]=assessed[i];
            const QString id=test.id+"_EXISTING_SOLVER";
            auto fields=caseFields(test);
            fields[0]=id;
            fields[1]="Existing A320 solver cross-check";
            try
            {
                A320TrimSolver solver;
                const auto& input=test.input;
                const auto result=input.test==A320TrimCase::Approach ?
                    solver.solveApproachAt(input.massKg,input.speed,input.altitudeFt*foot,input.approachFlightPathDeg) :
                    solver.solve(input.test,input.massKg);
                const auto& attempt=result.neutral.converged ? result.neutral : result.sustained;
                QStringList row{id,test.id,attempt.converged ? "Converged" : "Non-converged"};
                if (attempt.point && batch.sample)
                {
                    const auto& p=*attempt.point;
                    const auto& q=batch.sample->point;
                    numbers(row,{p.pitchDeg,p.aoaDeg,p.trimDeg,p.throttlePercent,p.thrustN,
                        q.pitchDeg-p.pitchDeg,q.throttlePercent-p.throttlePercent,q.thrustN-p.thrustN});
                    row<<QString::fromStdString(result.error);
                }
                crossCheck.row(row);
                manifest.row(fields+QStringList{row[2],QString::fromStdString(result.error)});
            }
            catch (const std::exception& e)
            {
                crossCheck.row({id,test.id,"Numerically failed"});
                manifest.row(fields+QStringList{"Numerically failed",QString::fromUtf8(e.what())});
            }
        }
        crossCheck.finish();
    }
    std::fprintf(stdout,"%s trim complete. Running polars and dynamics.\n",profile(a).name);
    std::fflush(stdout);
    if (!cleanStage) for (int ref:{0,2})
    {
        auto input=cases[ref];
        input.id+=QStringLiteral("_POLAR");
        writeSweep(input,sweep,manifest);
    }
    for (const auto& [test,trim]:assessed)
    {
        if (a380HighLift) break;
        const auto c=conditionFor(test.input);
        auto motion=[&](QString suffix,ValidationMotion mode,double raw=0,double processed=0)
        {
            const auto id=test.id+"_"+suffix;
            MotionResult r;
            try
            {
                if (c) r=validateMotion(dir,test,id,*c,trim,mode,raw,processed,false,wingStage,effects,a380Stage2);
                else { r.status="Unsupported"; r.detail="Scenario outside the model input range."; }
            }
            catch (const std::exception& e)
            {
                r.status="Numerically failed"; r.detail=QString::fromUtf8(e.what());
            }
            auto fields=caseFields(test);
            fields[0]=id; fields[1]=mode==ValidationMotion::RollCommand ? "Roll authority" :
                mode==ValidationMotion::Idle ? "Idle dynamics" : "Baseline dynamics";
            manifest.row(fields+QStringList{r.status,r.detail});
            if (mode==ValidationMotion::RollCommand)
            {
                QStringList row{id,test.id,r.status,r.detail};
                numbers(row,{raw,processed,r.targetLeft,-r.targetLeft,r.actualLeft,r.actualRight,r.seconds,r.targetTime,
                    r.initialRollAcceleration,r.peakRoll,r.maxBank,r.maxYaw,r.maxBeta,r.maxLimiter});
                // Empty motion fields on a test that never established a reference state.
                if (r.status=="Skipped"||r.status=="Unsupported")
                    while (row.size()>6) row.removeLast();
                rollFile.row(row);
            }
            else
            {
                QStringList row{id,test.id,suffix,r.status,decimal(r.seconds),r.detail};
                numbers(row,{r.finalIas,r.finalTas,r.finalGamma,r.finalVertical,r.peakRoll,r.maxBank,r.maxYaw,r.maxBeta,r.maxLimiter,r.energyChange});
                row<<r.dynamicsSummary;
                dynamicsFile.row(row);
            }
        };
        if (test.suite=="Baseline")
            for (std::size_t i=0;i<responseLabels.size();++i)
            {
                if (cleanStage && test.input.test==A320TrimCase::Approach && i>1) break;
                motion(QString::fromLatin1(responseLabels[i]),static_cast<ValidationMotion>(i));
            }
        if (!cleanStage && idleSelection(test))
            motion("ThrottleToIdle",ValidationMotion::Idle);
        if (test.id.endsWith("_BASE_A")||test.id.endsWith("_BASE_C")||test.id.endsWith("_ROLL_LOW")||
            (a==Aircraft::SR22 && (test.id.endsWith("_BASE_B") || test.id.endsWith("_BASE_D") || test.id.endsWith("_REF_HALF"))))
        {
            const auto settings=MouseJoystickSettings::defaultsFor(a==Aircraft::A320 ? MouseJoystickProfile::A320 :
                a==Aircraft::A380 ? MouseJoystickProfile::A380 : MouseJoystickProfile::SR22);
            for (int direction:{-1,1})
                for (int percentage:{10,25,50,75,100})
                {
                    if (cleanStage && (percentage==10 || percentage==75)) continue;
                    const double target=percentage/100.;
                    double lo=0,hi=1;
                    for (int i=0;i<52;++i)
                    {
                        const double midpoint=(lo+hi)/2;
                        if (settings.map({midpoint,0}).roll<target) lo=midpoint;
                        else hi=midpoint;
                    }
                    const double raw=direction*(target==1 ? 1 : hi);
                    motion(QStringLiteral("Roll_%1%2").arg(direction<0 ? "L" : "R").arg(percentage),
                        ValidationMotion::RollCommand,raw,settings.map({raw,0}).roll);
                }
        }
    }
    for (auto* f:{&baseline,&matrix,&approach,&force,&moment,&engines,&derivativesFile,&sweep,&dynamicsFile,&rollFile,&parameters})
        f->finish();
    if (cleanStage)
        for (auto* f:{cruiseMatrix.get(),lowSpeed.get(),propulsionMargin.get()}) f->finish();
    if (tailWake) tailWake->finish();
    if (deviceDrag) deviceDrag->finish();
    if (gearLoads) gearLoads->finish();
    std::fprintf(stdout,"%s validation complete.\n",profile(a).name);
    std::fflush(stdout);
}
}

int FlightCalibration::runValidationBatch(const QString& directory)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("Could not create a unique calibration results directory.");
        if (!QFileInfo::exists(QStringLiteral("Models/BAA320/BAAirbusA320.body")))
            throw std::runtime_error("Start the calibration executable from the simulator asset directory.");
        const QDir out(directory);
        ValidationTable manifest(out,"TestManifest",
            (QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
        ValidationTable summary(out,"Summary",
            (QString::fromLatin1(caseHeader)+",status,mode,detail,primary_iterations,primary_starts,CL_AoA_per_deg,aoa_deg,pitch_deg,trim_deg,elevator_deg,throttle_pct,thrust_N,lift_N,drag_N,CL,CD,Cm,parallel_residual_N,normal_residual_N,pitch_residual_Nm,side_N,roll_Nm,yaw_Nm,TAS_kt,Mach,density_kg_m3,pressure_Pa,temperature_lapse_K,temperature_turbofan_K,profile_N,induced_N,control_N,gear_N,limiter_Nm,actual_flap_deg,actual_slat_deg,local_sampled_peak_CL,local_sampled_peak_AoA_deg,margin_to_sampled_peak_deg").toLatin1().constData());
        for (const auto aircraft:{Aircraft::A320,Aircraft::A380,Aircraft::SR22})
        {
            const auto folder=QString::fromLatin1(profile(aircraft).name);
            if (!out.mkdir(folder)) throw std::runtime_error("Could not create aircraft result directory.");
            try { validateAircraft(aircraft,QDir(out.filePath(folder)),manifest,summary); }
            catch (const std::exception& e)
            {
                std::fprintf(stderr,"%s output failure: %s\n",profile(aircraft).name,e.what());
                for (const auto& test:validationCases(aircraft))
                {
                    auto row=caseFields(test);
                    row[0]+="_OUTPUT_FAILURE";
                    manifest.row(row+QStringList{"Partial",QString::fromUtf8(e.what())});
                }
            }
        }
        summary.finish();
        manifest.finish();
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr,"Calibration batch failed: %s\n",e.what());
        return 2;
    }
}
namespace
{
constexpr auto gearTrimColumns=
    ",status,mode,detail,primary_iterations,primary_starts,CL_AoA_per_deg,aoa_deg,pitch_deg,trim_deg,elevator_deg,throttle_pct,thrust_N,lift_N,drag_N,CL,CD,Cm,"
    "parallel_residual_N,normal_residual_N,pitch_residual_Nm,side_N,roll_Nm,yaw_Nm,TAS_kt,Mach,density_kg_m3,pressure_Pa,temperature_lapse_K,temperature_turbofan_K,profile_N,induced_N,control_N,gear_N,limiter_Nm,actual_flap_deg,actual_slat_deg,local_sampled_peak_CL,local_sampled_peak_AoA_deg,margin_to_sampled_peak_deg";

void gearSensitivity(const QDir& dir, ValidationTable& manifest)
{
    ValidationTable table(dir,"GearDragSensitivity",
        "case_id,reference_case_id,mass_kg,IAS_proxy_kt,altitude_ft,configuration,delta_CD_commanded,status,gear_drag_N,nose_drag_N,left_main_drag_N,right_main_drag_N,"
        "total_drag_N,required_along_N,throttle_pct,left_N1_pct,right_N1_pct,left_N2_pct,right_N2_pct,pitch_deg,AoA_deg,trim_deg,elevator_deg,"
        "gear_pitch_Nm,gear_roll_Nm,gear_yaw_Nm,idle_along_N,margin_above_idle_N,parallel_residual_N,normal_residual_N,pitch_residual_Nm");
    const auto cases=validationCases(Aircraft::A320);
    constexpr std::array candidates{0.30/A320HighLiftReference::referenceAreaM2,0.010,0.014,0.017,0.020};
    for (int ref:{2,3})
        for (std::size_t i=0;i<candidates.size();++i)
        {
            auto test=cases[ref];
            test.id+=QStringLiteral("_GEAR_CD_%1").arg(i);
            test.suite="Gear sensitivity";
            const auto c=conditionFor(test.input);
            QStringList row{test.id,cases[ref].id,decimal(test.input.massKg),decimal(test.input.speed),
                decimal(test.input.altitudeFt),QStringLiteral("CONF 3"),decimal(candidates[i])};
            QString status,detail;
            try
            {
                auto aircraft=create(test.input.aircraft);
                if (!c || !aircraft || !aircraft->ready())
                    throw std::runtime_error("A320 geometry or approach inputs unavailable.");
                auto& body=static_cast<BAAirbus320JSONRigidBody&>(aircraft->body());
                FlightCalibrationAccess::setGearDragForSensitivity(body,candidates[i]);
                Evaluation eval(test.input.aircraft,*aircraft);
                const auto result=measureTrim(eval,test,*c);
                status=result.status;
                detail=result.note;
                row<<status;
                if (result.sample)
                {
                    const auto& s=*result.sample;
                    const auto& p=s.point;
                    const auto along=pathAlong(s.loads);
                    const auto& gear=load(s.loads,ForceGroup::GearDrag).wrench;
                    const double required=propulsion(s.loads)*along-p.alongN;
                    numbers(row,{s.gearDrag});
                    for (std::size_t leg=0;leg<3;++leg) row<<decimal(-(s.loads.gearLegWrenches[leg].force*along));
                    numbers(row,{p.dragN,required,p.throttlePercent});
                    row<<decimal(s.engines[0].n1)<<decimal(s.engines[1].n1)<<decimal(s.engines[0].n2)<<decimal(s.engines[1].n2);
                    numbers(row,{p.pitchDeg,p.aoaDeg,p.trimDeg,p.elevatorDeg,gear.moment.x,gear.moment.z,gear.moment.y});
                    if (result.idle)
                    {
                        const double idle=propulsion(result.idle->loads)*along;
                        numbers(row,{idle,required-idle,p.alongN,p.normalN,p.pitchNm});
                    }
                }
            }
            catch (const std::exception& e)
            {
                status="Numerically failed";
                detail=QString::fromUtf8(e.what());
                if (row.size()==7) row<<status;
            }
            table.row(row);
            manifest.row(caseFields(test)+QStringList{status,detail});
        }
    table.finish();
}

bool gearFixedStates(const QDir& dir, ValidationTable& manifest)
{
    ValidationTable table(dir,"GearDragFixedStateTests",
        "case_id,group_id,direction,IAS_proxy_kt,TAS_kt,altitude_m,density_kg_m3,q_Pa,extension,exposure,expected_projected_drag_N,"
        "measured_gear_drag_N,effective_delta_CD,nose_N,left_main_N,right_main_N,Fx_N,Fy_N,Fz_N,pitch_Nm,yaw_Nm,roll_Nm,"
        "incremental_force_error_N,incremental_moment_error_Nm,per_leg_moment_arm_error_Nm,opposition_error_N,"
        "symmetry_plane_yaw_Nm,symmetry_plane_roll_Nm,status");
    bool passed=true;
    constexpr int increments=28;
    for (double speed:{0.,100.,120.,135.,160.,180.,200.})
    {
        DiagnosticWrench retracted;
        std::array<double,increments+1> extending{};
        for (bool retract:{false,true})
        {
            const auto direction=retract?QStringLiteral("Retract"):QStringLiteral("Extend");
            const ValidationCase test{QStringLiteral("A320_FIXED_%1_%2").arg(speed).arg(direction),
                "Gear fixed state",{Aircraft::A320,A320TrimCase::Approach,55000,1000,speed,4,-3.,retract}};
            auto aircraft=create(Aircraft::A320);
            if (!aircraft || !aircraft->ready())
            {
                manifest.row(caseFields(test)+QStringList{"Unsupported","A320 force geometry unavailable."});
                passed=false;
                continue;
            }
            auto& body=static_cast<BAAirbus320JSONRigidBody&>(aircraft->body());
            const GPSLocation origin(testOrigin,1000*foot);
            A320TrimCondition c;
            c.massKg=test.input.massKg;
            c.altitudeM=1000*foot;
            c.iasKnots=speed;
            c.tasMps=AirProperties::TAS(speed,c.altitudeM,0)*knot;
            c.flightPathDeg=-3;
            c.gearDown=retract;
            configureCondition(c,Aircraft::A320,4);
            A320TrimPoint point;
            point.aoaDeg=5;
            point.pitchDeg=2;
            setPose(body,c,point,origin,0,{},{});
            if (!aircraft->configure(c,0) || !body.toggleLandingGear())
            {
                manifest.row(caseFields(test)+QStringList{"Numerically failed","Unable to initialise the normal gear actuator."});
                passed=false;
                continue;
            }
            aircraft->applyControls({},true);
            bool success=true;
            const auto forcePoints=FlightCalibrationAccess::gearForcePoints(body);
            std::array<double,increments+1> measured{};
            for (int step=0;step<=increments;++step)
            {
                aircraft->step(0);
                const auto& state=aircraft->snapshot();
                const auto& gear=load(state,ForceGroup::GearDrag).wrench;
                if (!retract && step==0) retracted=state.total;
                const Vector3D along=pathAlong(state);
                const double drag=-(gear.force*along);
                const double q=state.dynamicPressure;
                const double extension=state.gearExtension;
                const double exposure=extension*extension*(3-2*extension);
                Vector3D moment, legForce;
                for (std::size_t i=0;i<forcePoints.size();++i)
                {
                    legForce+=state.gearLegWrenches[i].force;
                    moment+=(forcePoints[i]-state.cg)^state.gearLegWrenches[i].force;
                }
                const double armError=(gear.moment-moment).Magnitude();
                const double opposition=(gear.force+along*drag).Magnitude();
                const auto incremental=state.total-retracted;
                const auto forceError=(incremental.force-gear.force).Magnitude();
                const auto momentError=(incremental.moment-gear.moment).Magnitude();
                const auto centrelineMoment=gear.moment+(state.cg^gear.force);
                const double coefficient=q>0 ? drag/(q*A320HighLiftReference::referenceAreaM2) : missing;
                const double expectedFraction=double(retract ? increments-step : step)/increments;
                const double prediction=q*A320HighLiftReference::referenceAreaM2*
                    FlightCalibrationAccess::activeGearDragCoefficient()*exposure;
                measured[step]=drag;
                const bool valid=std::abs(extension-expectedFraction)<1e-12 && std::abs(drag-prediction)<1e-6 && armError<1e-6 &&
                    opposition<1e-6 && (gear.force-legForce).Magnitude()<1e-6 && forceError<1e-5 && momentError<1e-4 &&
                    (step==0 || (retract ? drag<=measured[step-1]+1e-8 : drag>=measured[step-1]-1e-8)) &&
                    std::abs(centrelineMoment.y)<1e-6 && std::abs(centrelineMoment.z)<1e-6 &&
                    (drag<=1e-8 ? gear.force.Magnitude()<1e-8 : gear.moment.x<0) &&
                    (!retract || std::abs(drag-extending[increments-step])<1e-6);
                success=success && valid;
                const auto id=test.id+QStringLiteral("_%1").arg(step,2,10,QLatin1Char('0'));
                QStringList row{id,test.id,direction};
                numbers(row,{speed,state.tas/knot,state.altitude,state.density,q,extension,exposure});
                // Write predicted q S delta-CD at the active source coefficient.
                row<<decimal(prediction);
                numbers(row,{drag,coefficient});
                for (std::size_t leg=0;leg<3;++leg) row<<decimal(-(state.gearLegWrenches[leg].force*along));
                vectorFields(row,gear.force);
                vectorFields(row,gear.moment);
                numbers(row,{forceError,momentError,armError,opposition,centrelineMoment.y,centrelineMoment.z});
                row<<(valid ? "Passed" : "Failed");
                table.row(row);
                FlightCalibrationAccess::advanceGearActuator(body,AircraftLandingGear::travelSeconds/increments);
            }
            if (!retract) extending=measured;
            manifest.row(caseFields(test)+QStringList{success ? "Passed" : "Failed",
                "29 samples at identical pose and speed. Checks include normal actuator reversal and individual moment arms."});
            passed=passed && success;
        }
    }
    table.finish();
    return passed;
}
}
int FlightCalibration::runA320GearDragBatch(const QString& directory, bool sensitivityOnly)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("Could not create a unique gear calibration results directory.");
        if (!QFileInfo::exists(QStringLiteral("Models/BAA320/BAAirbusA320.body")))
            throw std::runtime_error("Start the calibration executable from the simulator asset directory.");
        const QDir dir(directory);
        ValidationTable manifest(dir,"TestManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
        gearSensitivity(dir,manifest);
        if (sensitivityOnly)
        {
            manifest.finish();
            return 0;
        }
        const bool fixedPassed=gearFixedStates(dir,manifest);
        const auto trimHeader=(QString::fromLatin1(caseHeader)+QString::fromLatin1(gearTrimColumns)).toLatin1();
        ValidationTable summary(dir,"Summary",trimHeader.constData());
        ValidationTable baseline(dir,"BaselineTrim",trimHeader.constData());
        ValidationTable matrix(dir,"ApproachMatrix",trimHeader.constData());
        ValidationTable other(dir,"OtherAircraftRuns",trimHeader.constData());
        ValidationTable approach(dir,"ApproachIdleThrust",(QString::fromLatin1(caseHeader)+
            ",status,sample_basis,classification,required_propulsive_along_N,actual_propulsive_along_N,gravity_along_N,aero_drag_N,parallel_residual_N,normal_residual_N,pitch_residual_Nm,"
            "lift_N,L_D,pitch_deg,AoA_deg,trim_deg,elevator_deg,idle_along_N,max_along_N,required_minus_idle_N,required_to_idle_ratio,max_margin_N,throttle_pct,thrust_N,idle_thrust_N,max_thrust_N").toLatin1().constData());
        ValidationTable force(dir,"ForceBreakdown",
            "case_id,state,component,body_Fx_N,body_Fy_N,body_Fz_N,parallel_N,normal_N,profile_drag_along_N,induced_drag_along_N,control_drag_along_N,area_m2,panels,avg_wake_x_mps,avg_wake_y_mps,avg_wake_z_mps");
        ValidationTable moment(dir,"MomentBreakdown",
            "case_id,state,component,pitch_Mx_Nm,yaw_My_Nm,roll_Mz_Nm,intrinsic_Mx_Nm,intrinsic_My_Nm,intrinsic_Mz_Nm,force_arm_Mx_Nm,force_arm_My_Nm,force_arm_Mz_Nm");
        ValidationTable engines(dir,"Engines",
            "case_id,state,engine,throttle_pct,thrust_N,pitch_Nm,parallel_N,commanded_N1_pct,N1_pct,N2_pct,N3_pct,RPM,estimated_shaft_hp,available_thrust_N");
        constexpr auto trajectoryHeader="case_id,parent_case_id,disturbance,status,seconds,detail,final_IAS_kt,final_TAS_kt,final_gamma_deg,"
            "final_vertical_mps,peak_roll_rad_s,max_bank_deg,max_heading_deviation_deg,max_beta_deg,max_limiter_Nm,energy_change_J_kg,oscillation_and_deviation_summary";
        ValidationTable dynamics(dir,"DynamicTestSummary",trajectoryHeader);
        ValidationTable transition(dir,"GearTransitionSummary",trajectoryHeader);
        auto cases=validationCases(Aircraft::A320);
        cases.pop_back(); // The preceding batch's extra roll-authority reference.
        for (auto a:{Aircraft::A380,Aircraft::SR22})
        {
            const auto references=validationCases(a);
            for (int index:{0,2})
            {
                auto item=references[index];
                item.suite="Other aircraft regression";
                cases.push_back(std::move(item));
            }
        }
        for (const auto& test:cases)
        {
            const auto c=conditionFor(test.input);
            ValidatedTrim trim;
            try
            {
                auto aircraft=create(test.input.aircraft);
                if (!c || !aircraft || !aircraft->ready())
                {
                    trim.status="Unsupported";
                    trim.note="Scenario or aircraft force geometry unavailable.";
                }
                else
                {
                    Evaluation eval(test.input.aircraft,*aircraft);
                    trim=measureTrim(eval,test,*c);
                    if (trim.sample)
                    {
                        const bool isA320=test.input.aircraft==Aircraft::A320;
                        writeLoads(force,moment,engines,test.id,trim.usable ? "Equilibrium" : "Candidate",*trim.sample,isA320);
                        if (trim.idle) writeLoads(force,moment,engines,test.id,"Settled idle",*trim.idle,isA320);
                        if (trim.maximum) writeLoads(force,moment,engines,test.id,"Settled maximum",*trim.maximum,isA320);
                        if (trim.idleBalanced) writeLoads(force,moment,engines,test.id,"Idle normal-pitch equilibrium",*trim.idleBalanced,isA320);
                    }
                }
            }
            catch (const std::exception& e)
            {
                trim.status="Numerically failed";
                trim.note=QString::fromUtf8(e.what());
                trim.usable=false;
            }
            manifest.row(caseFields(test)+QStringList{trim.status,trim.note});
            const auto data=trimFields(test,trim);
            summary.row(data);
            if (test.suite=="Other aircraft regression")
            {
                other.row(data);
                continue;
            }
            if (test.suite=="Baseline") baseline.row(data);
            else matrix.row(data);
            if (test.input.test==A320TrimCase::Approach) writeApproach(approach,test,trim);
            const auto run=[&](const char* label, ValidationMotion motion)
            {
                const auto suffix=QString::fromLatin1(label);
                const auto id=test.id+"_"+suffix;
                MotionResult r;
                try
                {
                    if (c) r=validateMotion(dir,test,id,*c,trim,motion,0,0,true);
                    else { r.status="Unsupported"; r.detail="Scenario outside the model input range."; }
                }
                catch (const std::exception& e)
                {
                    r.status="Numerically failed";
                    r.detail=QString::fromUtf8(e.what());
                }
                const bool gear=motion==ValidationMotion::GearExtend || motion==ValidationMotion::GearRetract;
                auto fields=caseFields(test);
                fields[0]=id;
                fields[1]=gear ? "Gear transition" : motion==ValidationMotion::Idle ? "Idle dynamics" : "Baseline dynamics";
                manifest.row(fields+QStringList{r.status,r.detail});
                QStringList row{id,test.id,suffix,r.status,decimal(r.seconds),r.detail};
                numbers(row,{r.finalIas,r.finalTas,r.finalGamma,r.finalVertical,r.peakRoll,r.maxBank,r.maxYaw,r.maxBeta,r.maxLimiter,r.energyChange});
                row<<r.dynamicsSummary;
                (gear ? transition : dynamics).row(row);
            };
            if (test.suite=="Baseline")
            {
                run("Undisturbed",ValidationMotion::Undisturbed);
                if (test.input.test==A320TrimCase::Approach)
                    run("ElevatorPulse",ValidationMotion::Elevator);
            }
            if (idleSelection(test))
                run("ThrottleToIdle",ValidationMotion::Idle);
            const auto& input=test.input;
            const bool transitionReference=test.suite=="Approach matrix" && input.configuration==4 &&
                input.speed==(input.massKg==42800 ? 120 : input.massKg==55000 ? 130 : 135);
            if (transitionReference)
            {
                if (input.gearDown.value_or(false)) run("GearRetract",ValidationMotion::GearRetract);
                else run("GearExtend",ValidationMotion::GearExtend);
            }
        }
        for (auto* file:{&summary,&baseline,&matrix,&other,&approach,&force,&moment,&engines,&dynamics,&transition,&manifest})
            file->finish();
        std::fprintf(stdout,"A320 gear drag calibration finished. Fixed-state regression %s.\n",fixedPassed ? "passed" : "failed");
        return fixedPassed ? 0 : 3;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr,"A320 gear drag calibration failed: %s\n",e.what());
        return 2;
    }
}

#include "A380CleanCalibration.inl"

int FlightCalibration::runA380CleanBatch(const QString& directory)
{
    try
    {
        const QFileInfo target(directory);
        if (target.exists() || !QDir().mkpath(directory))
            throw std::runtime_error("A new calibration output directory is required.");
        QDir out(directory);
        ValidationTable diagnostics(out,"DiagnosticManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
        writeA380CleanDiagnostics(out,diagnostics);
        diagnostics.finish();
        const auto header=QString::fromLatin1(caseHeader)+",status,detail";
        const auto summaryHeader=QString::fromLatin1(caseHeader)+
            ",status,mode,detail,primary_iterations,primary_starts,CL_AoA_per_deg,aoa_deg,pitch_deg,trim_deg,elevator_deg,throttle_pct,thrust_N,lift_N,drag_N,CL,CD,Cm,parallel_residual_N,normal_residual_N,pitch_residual_Nm,side_N,roll_Nm,yaw_Nm,TAS_kt,Mach,density_kg_m3,pressure_Pa,temperature_lapse_K,temperature_turbofan_K,profile_N,induced_N,control_N,gear_N,limiter_Nm,actual_flap_deg,actual_slat_deg,local_sampled_peak_CL,local_sampled_peak_AoA_deg,margin_to_sampled_peak_deg";
        for (const auto stage:{CleanStage::Original,CleanStage::Final})
        {
            const QString sub=stage==CleanStage::Original ? "Original" : "Revised";
            if (!out.mkdir(sub)) throw std::runtime_error("Could not create calibration stage directory.");
            QDir dir(out.filePath(sub));
            ValidationTable manifest(dir,"TestManifest",header.toLatin1().constData());
            ValidationTable summary(dir,"Summary",summaryHeader.toLatin1().constData());
            validateAircraft(Aircraft::A380,dir,manifest,summary,stage,A380CleanAerodynamics::stage1Effects);
            manifest.finish();
            summary.finish();
        }
        ValidationTable other(out,"OtherAircraftRuns",summaryHeader.toLatin1().constData());
        ValidationTable otherManifest(out,"OtherAircraftManifest",header.toLatin1().constData());
        for (const auto model:{Aircraft::A320,Aircraft::SR22})
        {
            const auto cases=validationCases(model);
            for (int index=0;index<4;++index)
            {
                if (model==Aircraft::SR22 && (index==1||index==3)) continue;
                const auto& test=cases[index];
                ValidatedTrim trim;
                try
                {
                    auto airframe=create(model);
                    const auto c=conditionFor(test.input);
                    if (airframe && airframe->ready() && c)
                    {
                        Evaluation eval(model,*airframe);
                        trim=measureTrim(eval,test,*c);
                    }
                    else { trim.status="Unsupported"; trim.note="Reference airframe or atmosphere unavailable."; }
                }
                catch (const std::exception& error)
                {
                    trim.status="Numerically failed";
                    trim.note=QString::fromUtf8(error.what());
                }
                other.row(trimFields(test,trim));
                otherManifest.row(caseFields(test)+QStringList{trim.status,trim.note});
            }
        }
        other.finish();
        otherManifest.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A380 clean calibration: %s\n",error.what());
        return 2;
    }
}
#include "A380Stage2Calibration.inl"
#include "A380HighLiftCalibration.inl"
#include "A380GearCalibration.inl"
#include "A380LateralCalibration.inl"
#include "A320LateralCalibration.inl"
#include "AirbusSpoilerCalibration.inl"
#include "AirbusSpoilerScheduling.inl"
#include "SR22Calibration.inl"
#include "MassPropertiesCalibration.inl"
#include "GroundPhysicsCalibration.inl"
#include "CoupledImpact.h"
#include "IntegratedContact.h"
#include "StepImpulseAudit.h"
#include "StructuralContact.h"
#include "tests/ForceMeasurementTrace.inl"
#include "AirbusFlightControlCalibration.inl"
#include "AirbusTrimPhaseCalibration.inl"
#include "A380FlareResponse.inl"
#include "A380AileronCalibration.inl"
#include "AtmosphereCalibration.inl"
#include "VirtualWindTunnel.inl"
#include "GeometryStudy.inl"
#include "tests/HarrierStage1Calibration.inl"
#include "tests/HarrierStage2Calibration.inl"
#include "tests/HarrierStage3Calibration.inl"
#include "tests/HarrierStage4Calibration.inl"
#include "tests/HarrierStage5Calibration.inl"
#include "tests/HarrierStage6Calibration.inl"
#include "tests/HarrierStage7Calibration.inl"
#include "tests/HarrierStage8Calibration.inl"
#include "tests/HarrierStage8BValidation.inl"
#include "tests/HarrierStage9Calibration.inl"
#include "tests/AirbusAutopilotCalibration.inl"
#include "tests/AirbusGuidanceCalibration.inl"
#include "tests/AirbusAutothrustCalibration.inl"
