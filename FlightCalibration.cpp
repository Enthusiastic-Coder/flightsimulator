#include "stdafx.h"
#include "FlightCalibration.h"
#include "AirProperties.h"
#include "BA380RigidBody.h"
#include "LongitudinalTrim.h"
#include "ReplayLibrary.h"
#include "SR22RigidBody.h"
#include "WorldSystem.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <utility>

using namespace FlightCalibration;

namespace
{
constexpr double knot = 0.514444, foot = 0.3048, gravity = 9.80665;
constexpr double radians = 0.017453292519943295;
// Loaded scenarios within the prepared IO-550-N model's 3,600 lb basis.
// The simulator retains its authored 32-degree FULL detent.
constexpr double sr22Light = 1250, sr22Heavy = 1600; // Representative loaded scenarios.
const GPSLocation testOrigin(51.464951, -0.434115);
const Profile a380{"A380", 845, 276800, 276800, 500000, true, true,
    {{"CLEAN",0,0,0},{"CONF 1",0,20,1},{"CONF 1+F",8,20,1},{"CONF 2",17,20,2},
     {"CONF 3",26,23,3},{"FULL",33,23,4}}};
const Profile sr22{"SR22", SR22Reference::area, 1400, sr22Light, SR22Reference::massMax, false, false,
    {{"UP",0,0,0},{"HALF",16,0,1},{"FULL",32,0,2}}};

struct Controls { double trim = 0, elevator = 0, aileron = 0, rudder = 0; };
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
    setSurface(body, surfaces.aileronR, -controls.aileron, immediate);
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
    body.setVelocity(QVRotate(body.getQGps(), QVRotate(yaw, velocity) + wind));
    body.setAngularVelocity(perturbation.rates.x, perturbation.rates.y, perturbation.rates.z);
    body.GSRigidBody::update(0.0);
}

const DiagnosticComponent& load(const AerodynamicSnapshot& snapshot, ForceGroup group)
{
    return snapshot.components[static_cast<std::size_t>(group)];
}

void readMotion(const JSONRigidBody& body, AerodynamicSnapshot& s)
{
    const auto air = body.velocityBody(); // Isolated Weather uses zero wind.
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
        if (&g == &b._vertical_tail) return ForceGroup::Fin;
        if (&g == &b._gravityFG) return ForceGroup::Gravity;
        if (const int engine = engineIndex(b, g); engine >= 0)
            return engine < 2 ? ForceGroup::LeftEngine : ForceGroup::RightEngine;
        if (dynamic_cast<const SpringForceGenerator*>(&g)) return ForceGroup::Ground;
        return ForceGroup::Other;
    }
    static ForceGroup group(const SR22RigidBody& b, const GSForceGenerator& g)
    {
        if (&g == &b._fin) return ForceGroup::Fin;
        if (&g == &b._gravity) return ForceGroup::Gravity;
        if (&g == &b._propeller) return ForceGroup::LeftEngine;
        if (dynamic_cast<const SpringForceGenerator*>(&g)) return ForceGroup::Ground;
        return ForceGroup::Other;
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
        b._propeller.advance(b, 120.0);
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
    }
    static std::vector<Engine> engines(const BAAirbus380JSONRigidBody& b, const AerodynamicSnapshot& s)
    {
        std::vector<Engine> data;
        for (int i = 0; i < 4; ++i)
        {
            const auto e = b.engineState(i, false);
            data.push_back({e.throttlePercent, e.thrustNewtons, s.calibrationEngineWrenches[i].moment.x,
                            e.commandedN1, e.n1, e.n2, e.n3, {}, {}});
        }
        return data;
    }
    static std::vector<Engine> engines(const SR22RigidBody& b, const AerodynamicSnapshot& s)
    {
        const auto& e = b._propeller;
        const double hp = 310 * e.powerFraction * std::clamp(s.density / SR22Reference::rho0, 0.0, 1.0);
        return {{e.throttle, e.thrustNewtons, s.calibrationEngineWrenches[0].moment.x,
                 {}, {}, {}, {}, e.rpm, hp}};
    }
};

namespace
{
class TestAirframe
{
public:
    virtual ~TestAirframe() = default;
    virtual bool ready() const = 0;
    virtual JSONRigidBody& body() = 0;
    virtual Surfaces surfaces() = 0;
    virtual std::array<const AeroForceGenerator*, 4> geometry() const = 0;
    virtual Vector3D inertia() const = 0;
    virtual bool configure(const A320TrimCondition& condition, double throttle) = 0;
    virtual void step(double dt) = 0;
    virtual const AerodynamicSnapshot& snapshot() const = 0;
    virtual std::vector<Engine> engines() const = 0;
    virtual void record(double dt) = 0;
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
        _ready = true;
    }

    bool ready() const override { return _ready; }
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
    void step(double dt) override
    {
        advanceIsolatedFlightStep(*this, dt);
    }
    const AerodynamicSnapshot& snapshot() const override { return _capture.snapshot; }
    std::vector<Engine> engines() const override { return FlightCalibrationAccess::engines(*this, snapshot()); }
    void record(double dt) override { this->recordCalibrationPose(dt); }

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

    WorldSystem _environment;
    AerodynamicCapture _capture;
    bool _ready = false;
};

std::unique_ptr<TestAirframe> create(Aircraft type)
{
    if (type == Aircraft::SR22)
        return std::make_unique<IsolatedAircraft<SR22RigidBody>>(Airport::EGLL);
    for (const auto* name : {"Models/BAA380/BAAirbusA380.body", "Models/BAA380/A380.afl",
                              "Models/BAA380/NACA 0009 (symmetrical).afl"})
        if (!std::ifstream(name))
            return {};
    return std::make_unique<IsolatedAircraft<BAAirbus380JSONRigidBody>>("BAA380:A380_Trim");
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
    c.gearDown = approach || !model.independentTrim;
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
    return {profile(type).independentTrim ? p.trimDeg : 0.0, p.elevatorDeg};
}

class Evaluation
{
public:
    Evaluation(Aircraft type, TestAirframe& aircraft) : model(profile(type)), airframe(aircraft) {}

    std::optional<Sample> sample(const A320TrimCondition& c, A320TrimPoint point, Controls controls,
                                 Perturbation perturbation = {})
    {
        auto& body = airframe.body();
        const GPSLocation position(testOrigin, static_cast<float>(c.altitudeM));
        setPose(body, c, point, position, 0, {}, perturbation);
        if (!airframe.configure(c, point.throttlePercent))
            return {};
        command(body, airframe.surfaces(), controls, true);
        airframe.step(0);
        const auto& loads = airframe.snapshot();
        const double limiter = loads.integrationAdjustment.moment.Magnitude();
        if (std::isfinite(limiter) && limiter > 1)
        {
            ++limiterEvents;
            maxLimiter = std::max(maxLimiter, limiter);
        }
        if (!finite(loads.total.force) || !finite(loads.total.moment) || !std::isfinite(limiter) || limiter > 1 ||
            !std::isfinite(loads.aoa) || std::abs(loads.aoa - point.aoaDeg) > 1e-4 ||
            !std::isfinite(loads.sideslip) || std::abs(loads.sideslip - perturbation.beta) > 1e-4 ||
            load(loads, ForceGroup::Ground).wrench.force.Magnitude() > 1)
            return {};
        return assemble(point);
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
        Vector3D aero = gear.wrench.force;
        double aeroMoment = gear.wrench.moment.x;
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

    const Profile& model;
    TestAirframe& airframe;
    unsigned limiterEvents = 0;
    double maxLimiter = 0;
};

A320TrimAttempt solve(Evaluation& eval, const A320TrimCondition& c)
{
    const bool stabiliser = eval.model.independentTrim;
    const double limit = stabiliser ? 10 : 20;
    const TrimSearchBounds bounds{{-8,-limit,0}, {23,limit,100}, {.05,.05,.2}};
    const std::vector<TrimCoordinates> starts{{2,0,40},{6,2,25},{0,-3,65},{10,-6,75},{-4,6,20},{15,0,90}};
    return solveLongitudinalTrim([&](const TrimCoordinates& x) -> std::optional<A320TrimPoint> {
        const Controls controls{stabiliser ? x[1] : 0, stabiliser ? 0 : x[1]};
        if (const auto sample = eval.sample(c, pointFor(c, x, controls), controls))
            return sample->point;
        return {};
    }, c.massKg, bounds, starts);
}

void derivatives(Evaluation& eval, Result& r)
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
    low.aoaDeg -= .1; low.pitchDeg -= .1;
    high.aoaDeg += .1; high.pitchDeg += .1;
    const auto aoaLow = eval.sample(r.condition, low, controls);
    const auto aoaHigh = eval.sample(r.condition, high, controls);
    addPair("Pitch moment vs AoA","N m/deg","AoA",-.1,.1,aoaLow,aoaHigh,pitch);
    addPair("Lift vs AoA","N/deg","AoA",-.1,.1,aoaLow,aoaHigh,[](const Sample& s){return s.point.liftN;});
    auto rate = [&](const char* label, int axis, auto read) {
        Perturbation a, b;
        if (axis == 0) { a.rates.x = -.01; b.rates.x = .01; }
        if (axis == 1) { a.rates.y = -.01; b.rates.y = .01; }
        if (axis == 2) { a.rates.z = -.01; b.rates.z = .01; }
        addPair(label,"N m/(rad/s)","Body rate",-.01,.01,eval.sample(r.condition,point,controls,a),
                eval.sample(r.condition,point,controls,b),read);
    };
    rate("Pitch moment vs pitch rate",0,pitch);
    rate("Roll moment vs roll rate",2,roll);
    rate("Yaw moment vs yaw rate",1,yaw);
    auto control = [&](const char* label, const char* variable, double Controls::* field, double step, double limit, auto read) {
        auto a = controls, b = controls;
        const double base = controls.*field;
        a.*field = std::max(-limit, base - step);
        b.*field = std::min(limit, base + step);
        addPair(label,"N m/deg",variable,a.*field-base,b.*field-base,
                eval.sample(r.condition,point,a),eval.sample(r.condition,point,b),read);
    };
    control("Pitch moment vs elevator","Elevator",&Controls::elevator,.2,eval.model.independentTrim ? 35 : 20,pitch);
    if (eval.model.independentTrim)
        control("Pitch moment vs trim","Stabiliser",&Controls::trim,.1,10,pitch);
    control("Roll moment vs aileron","Left aileron",&Controls::aileron,.2,20,roll);
    control("Yaw moment vs rudder","Rudder",&Controls::rudder,.2,25,yaw);
    const auto betaLow = eval.sample(r.condition,point,controls,{-.25,{}});
    const auto betaHigh = eval.sample(r.condition,point,controls,{.25,{}});
    addPair("Side force vs sideslip","N/deg","Sideslip",-.25,.25,betaLow,betaHigh,
            [](const Sample& s){return s.loads.total.force.x;});
    addPair("Roll moment vs sideslip","N m/deg","Sideslip",-.25,.25,betaLow,betaHigh,roll);
    addPair("Yaw moment vs sideslip","N m/deg","Sideslip",-.25,.25,betaLow,betaHigh,yaw);
    low = high = point;
    low.throttlePercent = std::max(0.,point.throttlePercent-.2);
    high.throttlePercent = std::min(100.,point.throttlePercent+.2);
    const auto thrustLow = eval.sample(r.condition,low,controls), thrustHigh = eval.sample(r.condition,high,controls);
    addPair("Pitch moment vs thrust","N m/N","Combined thrust",
            thrustLow ? thrustLow->point.thrustN-point.thrustN : 0,
            thrustHigh ? thrustHigh->point.thrustN-point.thrustN : 0,thrustLow,thrustHigh,pitch);
    auto slower = r.condition, faster = r.condition;
    slower.tasMps -= 1; faster.tasMps += 1;
    addPair("Drag vs true airspeed","N/(m/s)","TAS",-1,1,eval.sample(slower,point,controls),
            eval.sample(faster,point,controls),[](const Sample& s){return s.point.dragN;});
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

const Profile& FlightCalibration::profile(Aircraft type) { return type == Aircraft::A380 ? a380 : sr22; }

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
    result.limiterEvents = eval.limiterEvents;
    result.maxLimiterMoment = eval.maxLimiter;
    return result;
}

bool FlightCalibration::apply(const Result& r, JSONRigidBody& body, WorldSystem& world, const GPSLocation& position, double heading)
{
    if (!r.applicable() || body.getState() != JSONRigidBody::STATE::NORMAL || !body.getShowState())
        return false;
    HeightData ground;
    if (!world.getHeightFromPosition(position,ground) || !(ground.Height() > 30))
        return false;
    const auto& point = r.sample->point;
    const auto controls = solutionControls(r.input.aircraft,point);
    const auto setup = [&](auto& aircraft) {
        if (!FlightCalibrationAccess::ready(aircraft) ||
            !FlightCalibrationAccess::canPlace(aircraft,position,point,heading,world))
            return false;
        aircraft.reset();
        setPose(aircraft,r.condition,point,position,heading,world.getWeather()->getWindFromPosition({}),{});
        if (!FlightCalibrationAccess::initialise(aircraft,r.condition,point.throttlePercent))
            return false;
        command(aircraft,FlightCalibrationAccess::surfaces(aircraft),controls,true);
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
