#include "stdafx.h"
#include "SR22RigidBody.h"
#include "EngineResponse.h"

#include "AirProperties.h"
#include "JSONRigidBodyBuilder.h"
#include "AeroSectionElementForceGenerator.h"
#include "AeroSectionSubElementForceGenerator.h"
#include "AerodynamicDiagnostics.h"
#include "AerodynamicPanelMath.h"
#include "QtKeyState.h"
#include "SR22Reference.h"
#include "WorldSystem.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
// Supplied SR22_geometry.json, in the authored Y-up, -Z-forward frame.
const Vector3D propellerHub(0.000895, 1.15336, -3.58);
const Vector3D wheelCentres[] = {{0.00051, 0.11294, -3.10483},
                               {-1.5415, 0.19547, -1.0627}, {1.5408, 0.19547, -1.0627}};
constexpr double wheelRadii[] = {0.156, 0.1935, 0.1935};
constexpr double wheelLoads[] = {266, 567, 567};
constexpr double gearAreas[] = {.024,.028,.028};
constexpr double fuselageArea = .078;
constexpr double flapInboard=.927, flapOutboard=3.584;
constexpr float rudderTravel=20;

Vector3D wingWake(const AeroForceGenerator& wing)
{
    Vector3D wake;
    double area=0;
    for (std::size_t section=0;section<wing.size();++section)
        for (std::size_t strip=0;strip<wing.element(section)->size();++strip)
        {
            const auto* element=wing.element(section)->element(strip);
            for (std::size_t i=0;i<element->size();++i)
            {
                const auto* panel=element->element(i);
                wake+=panel->getDownWash()*static_cast<double>(panel->getArea());
                area+=panel->getArea();
            }
        }
    // Modest tail exposure to the far-field wing wake.
    return area>0 ? wake*(.62/area) : Vector3D{};
}
}

SR22RigidBody::SR22RigidBody(Airport airport)
    : JSONRigidBody(airport == Airport::EGLL ? "SR22:SR22_EGLL" : "SR22:SR22_LXGB", Type::PLANE)
{
    setMass(1400);
    const auto path = getPath();
    const char* files[] = {"sr22_clean.afl", "sr22_half.afl", "sr22_full.afl"};
    for (size_t i = 0; i < _wingPolars.size(); ++i)
        if (!_wingPolars[i].load(path + files[i]))
            throw std::runtime_error("SR22 wing polar unavailable");
    if (!_tailPolar.load(path + "sr22_tail.afl"))
        throw std::runtime_error("SR22 tail polar unavailable");

    addForceGenerator("gravity", &_gravity);
    addForceGenerator("left_wing", &_leftWing, 30);
    addForceGenerator("right_wing", &_rightWing, 30);
    addForceGenerator("left_tail_wing", &_leftTail, 30);
    addForceGenerator("right_tail_wing", &_rightTail, 30);
    addForceGenerator("vertical_tail", &_fin, 30);
    _propeller.setContactPoint(propellerHub);
    addForceGenerator("propeller", &_propeller, 30);

    const char* wheelNames[] = {"nose_wheel", "left_wheel", "right_wheel"};
    for (size_t i = 0; i < _wheels.size(); ++i)
    {
        auto& wheel = _wheels[i];
        auto& spring = wheel.spring();
        // The separator is the contact point. At static equilibrium its centre
        // must be one wheel radius above the contact patch.
        constexpr double equilibrium = 0.18;
        wheel.setContactPoint(wheelCentres[i] + Vector3D(0, equilibrium - wheelRadii[i], 0));
        spring.setChannelMass(wheelLoads[i]);
        spring.setMinEqLen(0.09, equilibrium, 0.065);
        spring.setSpringMass(22);
        spring.setSpringFriction(i == 0 ? 850 : 1300);
        spring.setRestitution(0.1);
        spring.setContactFrictionCoefficient(20);
        spring.setWheelRadius(wheelRadii[i]);
        spring.configureAircraftWheel(i == 0
            ? AircraftWheel::Parameters{0.42, 0.68, 0.018, 0, 30, false}
            : AircraftWheel::Parameters{0.86, 0.68, 0.018, 0.92, 0, false});
        spring.calculateSpringConstant();
        spring.reset();
        addForceGenerator(wheelNames[i], &wheel, 150);
        _gearDrag[i].setContactPoint(wheelCentres[i]);
        addForceGenerator(std::string(wheelNames[i])+"_aerodynamics",&_gearDrag[i],30);
    }

    JSONRigidBodyBuilder(this).build(path + "SR22.body");
    if (_leftWing.size() != 3 || _rightWing.size() != 3 ||
        _leftTail.size() != 1 || _rightTail.size() != 1 || _fin.size() != 1 ||
        _leftWing.element(2)->controlSurfaceCount() != 1 || _rightWing.element(2)->controlSurfaceCount() != 1 ||
        _leftTail.element(0)->controlSurfaceCount() != 1 || _rightTail.element(0)->controlSurfaceCount() != 1 ||
        _fin.element(0)->controlSurfaceCount() != 1)
        throw std::runtime_error("SR22 aerodynamic geometry is incomplete");

    _parasite.setContactPoint(Vector3D(0,1,-1.45));
    addForceGenerator("airframe_parasite",&_parasite,30);
    for (auto* wing : {&_leftWing, &_rightWing})
    {
        wing->setSectionLookup([this](double aoa, double& cl, double& cd, double& cm) {
            const double progress = _stage>=CalibrationStage::CleanWing ? 0. : std::clamp(_flapDegrees / 16.0, 0.0, 2.0);
            const auto lower = static_cast<size_t>(progress);
            const auto upper = std::min(lower + 1, _wingPolars.size() - 1);
            double nextCl, nextCd, nextCm;
            _wingPolars[lower].ClCdCm(aoa, cl, cd, cm);
            _wingPolars[upper].ClCdCm(aoa, nextCl, nextCd, nextCm);
            cl = SR22Reference::mix(cl, nextCl, progress - lower);
            cd = SR22Reference::mix(cd, nextCd, progress - lower);
            cm = SR22Reference::mix(cm, nextCm, progress - lower);
        });
        wing->setSectionFlowCorrection([this](const auto& panel,double aoa,double,auto source,auto,
                                               double& cl,double& cd,double& cm,double&) {
            if (_stage<CalibrationStage::CleanWing)
                return;
            const double aspectTerm=SR22Reference::pi*SR22Reference::ar*SR22Reference::oswald;
            const auto finiteWing=[aspectTerm](double sectionCl) {
                return sectionCl/(1+std::abs(sectionCl)/aspectTerm);
            };
            cl=finiteWing(source.cl);
            cd=source.cd;
            cm=source.cm;
            if (_stage<CalibrationStage::FlapsAndDrag || _flapDegrees<=0)
                return;
            double spanLow=100,spanHigh=0;
            for (unsigned i=0;i<4;++i)
            {
                const double x=std::abs(panel[i].x);
                spanLow=std::min(spanLow,x);
                spanHigh=std::max(spanHigh,x);
            }
            if (spanHigh<=spanLow)
                return;
            const double covered=std::max(0.,std::min(spanHigh,flapOutboard)-std::max(spanLow,flapInboard))/(spanHigh-spanLow);
            if (covered==0)
                return;
            const double progress=std::clamp(_flapDegrees/16.,0.,2.);
            const auto lower=static_cast<unsigned>(progress),upper=std::min(lower+1,2u);
            double fa,da,ma,fb,db,mb;
            _wingPolars[lower].ClCdCm(aoa,fa,da,ma);
            _wingPolars[upper].ClCdCm(aoa,fb,db,mb);
            const double p=progress-lower;
            // The staged flap tables were whole-wing targets. Distribute the
            // increment over the actual flap span without rotating the wing.
            cl+=1.55*covered*(SR22Reference::mix(finiteWing(fa),finiteWing(fb),p)-cl);
            cd+=1.55*covered*std::max(0.,SR22Reference::mix(da,db,p)-cd);
            cm-=.045*covered*_flapDegrees/32.;
        });
    }
    for (auto* control : {rollSurface(_leftWing), rollSurface(_rightWing), pitchSurface(_leftTail),
                         pitchSurface(_rightTail), pitchSurface(_fin)})
    {
        control->preservePanelNeutralNormals();
        control->useBoundaryHingeRotation();
        hydraulics().setResponseRate(control, 80);
    }
    for (auto* surface : std::array<AeroForceGenerator*,5>{&_leftWing,&_rightWing,&_leftTail,&_rightTail,&_fin})
        surface->setLocalAirflow([this](const Vector3D& point) {
            if (!_auditAxialWash || _stage<CalibrationStage::Wake || _propeller.loads.diskInflow<=0 || point.z<=propellerHub.z)
                return Vector3D{};
            const double distance=point.z-propellerHub.z;
            const double speedup=1-std::exp(-distance/(2*SR22Propeller::radius));
            const double radius=SR22Propeller::radius*(1-.22*speedup);
            const double radial=std::hypot(point.x-propellerHub.x,point.y-propellerHub.y);
            const double coverage=1-SR22Reference::smooth((radial/radius-.70)/.30);
            return Vector3D(0,0,coverage*(1+speedup)*_propeller.loads.diskInflow);
        });
    _leftTail.setInducedAirflow([this] { return _leftWing.tailWake; });
    _rightTail.setInducedAirflow([this] { return _rightWing.tailWake; });
    for (auto* tail : {&_leftTail,&_rightTail})
    {
        auto* elevator=pitchSurface(*tail);
        tail->setSectionFlowCorrection([this,tail,elevator](const auto& panel,double aoa,double,auto source,auto,
                                                          double& cl,double& cd,double& cm,double&) {
            if (_stage<CalibrationStage::CleanWing)
                return;
            double lo=100,hi=0;
            for (unsigned i=0;i<4;++i)
            {
                const double x=std::abs(panel[i].x);
                lo=std::min(lo,x);
                hi=std::max(hi,x);
            }
            const double covered=hi>lo ? std::max(0.,std::min(hi,1.799)-std::max(lo,.145))/(hi-lo) : 0.;
            const double angle=elevator->getDeflection();
            double deflectedCl,deflectedCd,deflectedCm;
            const double effectiveAngle=elevatorPolarAngle(aoa,panel.getContactPoint().x,angle);
            _tailPolar.ClCdCm(effectiveAngle,deflectedCl,deflectedCd,deflectedCm);
            const double factor=SR22Reference::pi*tail->getAspectRatio()*SR22Reference::oswald;
            const auto finite=[factor](double value) { return value/(1+std::abs(value)/factor); };
            cl=SR22Reference::mix(finite(source.cl),finite(deflectedCl),covered);
            cd=SR22Reference::mix(source.cd,deflectedCd,covered)+AerodynamicPanelMath::incrementalControlDrag(
                1.,panel.controlArea()/panel.getArea(),angle);
            cm=source.cm;
        });
    }
    configureCalibrationStage(CalibrationStage::Final);
}

void SR22RigidBody::configureCalibrationStage(CalibrationStage stage)
{
    _stage=stage;
    _propeller.legacy=stage<CalibrationStage::Propulsion;
    _leftWing.estimateWake=_rightWing.estimateWake=stage>=CalibrationStage::Wake;
    for (auto* tail : {&_leftTail,&_rightTail})
    {
        auto* elevator=pitchSurface(*tail);
        // Restore any normals rotated by the legacy hinge before external
        // aerodynamics bypasses that rotation path.
        elevator->setDeflection(0);
        elevator->useExternalAerodynamics(stage>=CalibrationStage::CleanWing);
    }
    if (stage==CalibrationStage::LegacyHinges)
        for (auto* control : {rollSurface(_leftWing),rollSurface(_rightWing),pitchSurface(_leftTail),
                             pitchSurface(_rightTail),pitchSurface(_fin)})
        {
            control->preservePanelNeutralNormals(false);
            control->useBoundaryHingeRotation(false);
        }
    _parasite.effectiveArea=stage>=CalibrationStage::FlapsAndDrag ? fuselageArea : 0;
    for (std::size_t i=0;i<_gearDrag.size();++i)
        _gearDrag[i].effectiveArea=stage>=CalibrationStage::FlapsAndDrag ? gearAreas[i] : 0;
}

void SR22RigidBody::Wing::onApplyForce(Particle* particle,double dt)
{
    AeroForceGenerator::onApplyForce(particle,dt);
    tailWake=estimateWake ? wingWake(*this) : Vector3D{};
}

void SR22RigidBody::orderForceGroup(std::vector<GSForceGenerator*>& group)
{
    const auto rank=[this](const auto* generator) {
        if (generator==&_propeller) return 0;
        if (generator==&_leftWing || generator==&_rightWing) return 1;
        return 2;
    };
    std::stable_sort(group.begin(),group.end(),[&](const auto* a,const auto* b){return rank(a)<rank(b);});
}

ForceGroup SR22RigidBody::aerodynamicGroup(const GSForceGenerator& g) const
{
    if (&g==&_leftWing) return ForceGroup::LeftWing;
    if (&g==&_rightWing) return ForceGroup::RightWing;
    if (&g==&_leftTail) return ForceGroup::LeftTail;
    if (&g==&_rightTail) return ForceGroup::RightTail;
    if (&g==&_fin) return ForceGroup::Fin;
    if (&g==&_propeller) return ForceGroup::LeftEngine;
    if (&g==&_gravity) return ForceGroup::Gravity;
    if (&g==&_parasite) return ForceGroup::Parasite;
    for (std::size_t i=0;i<_gearDrag.size();++i)
    {
        if (&g==&_gearDrag[i]) return ForceGroup::GearDrag;
        if (&g==&_wheels[i]) return ForceGroup::Ground;
    }
    return ForceGroup::Other;
}

void SR22RigidBody::AirframeDrag::onApplyForce(Particle* particle,double)
{
    dragN=0;
    if (effectiveArea<=0)
        return;
    auto& body=*static_cast<GSRigidBody*>(particle);
    const auto point=getContactPoint();
    const auto relative=body.getTotalBodyVelocity(point)-
        body.toLocalGroundFrame(getWeather()->getWindFromPosition(point));
    const double speed=relative.Magnitude();
    if (!(speed>0) || !std::isfinite(speed))
        return;
    dragN=.5*AirProperties::Density(body.Height())*speed*speed*effectiveArea;
    body.setBodyFrame();
    applyForce(particle,relative*(-dragN/speed));
}

double SR22RigidBody::fixedGearDrag() const
{
    double drag=0;
    for (const auto& leg : _gearDrag)
        drag+=leg.dragN;
    return drag;
}

void SR22RigidBody::Propeller::onApplyForce(Particle* particle, double dt)
{
    auto& body = *static_cast<GSRigidBody*>(particle);
    advance(body, dt);
    body.setBodyFrame();
    applyForce(particle, Vector3D(0, 0, -thrustNewtons));
    // Clockwise from the cockpit is about body -Z. Only the shaft reaction
    // and mechanical resistance act on the housing. Prop torque acts on the rotor.
    if (auditHousingTorque)
        body.setTorque(body.getTorque()+Vector3D(0,0,loads.housingTorque));
}

double SR22RigidBody::Propeller::axialAirflow(GSRigidBody& body)
{
    const auto relative = body.getTotalBodyVelocity(propellerHub)
        - body.toLocalGroundFrame(getWeather()->getWindFromPosition(propellerHub));
    return -relative.z;
}

void SR22RigidBody::Propeller::publish()
{
    rpm=static_cast<float>(state.omega*SR22Propeller::rpmPerRadSecond);
    thrustNewtons=loads.thrust;
    powerFraction=loads.shaftPower/SR22Reference::powerRated;
    engineSample=1;
}

void SR22RigidBody::Propeller::settle(GSRigidBody& body)
{
    if (legacy)
        advance(body,120.);
    else
    {
        loads=isolated ? SR22Propeller::Loads{} : SR22Propeller::settle(state,throttle*.01,axialAirflow(body),
            AirProperties::Density(body.Height()),mode);
        publish();
    }
}

void SR22RigidBody::Propeller::advance(GSRigidBody& body, double dt)
{
    if (isolated)
    {
        loads={};
        thrustNewtons=0;
        return;
    }
    if (!legacy)
    {
        loads=isolated ? SR22Propeller::Loads{} : SR22Propeller::advance(state,throttle*.01,axialAirflow(body),
            AirProperties::Density(body.Height()),mode,dt);
        publish();
        return;
    }
    constexpr double idlePower = SR22Reference::idlePowerFraction;
    constexpr double idleRpm = SR22Reference::idleRpm;
    const double target = idlePower + (1 - idlePower) * std::pow(std::clamp(throttle / 100.0, 0.0, 1.0), 1.18);
    powerFraction = advanceEngineResponse(powerFraction, target, dt, 0.28, 0.42);
    const double normalizedPower = std::clamp((powerFraction - idlePower) / (1 - idlePower), 0.0, 1.0);
    const double rpmTarget = idleRpm + (SR22Reference::rpmRated - idleRpm) * std::sqrt(normalizedPower);
    rpm = static_cast<float>(advanceEngineResponse(rpm, rpmTarget, dt, 0.24, 0.34));
    thrustNewtons = SR22Reference::thrust(powerFraction, AirProperties::Density(body.Height()), axialAirflow(body));
    loads={};
    loads.thrust=thrustNewtons;
    loads.shaftPower=powerFraction*SR22Reference::powerRated*std::clamp(AirProperties::Density(body.Height())/SR22Reference::rho0,0.,1.);
    engineSample = 1;
}

void SR22RigidBody::initialiseGeometry()
{
    setCG(Vector3D(0, 1.0, -1.45));
    setInertiaMatrix(physicalInertia().toDouble());
}

Matrix3x3F SR22RigidBody::physicalInertia() const
{
    return {3000, 0, 0, 0, 4650, 0, 0, 0, 1800};
}

std::optional<BoundingBox> SR22RigidBody::renderBounds() const
{
    return BoundingBox({-6.1f, -0.2f, -4.0f}, {6.1f, 2.8f, 4.1f});
}

void SR22RigidBody::reset()
{
    JSONRigidBody::reset();
    _flapDetent = 0;
    _flapDegrees = 0.0;
    _propeller.throttle = 0.0f;
    _propeller.rpm = SR22Reference::idleRpm;
    _propeller.powerFraction = SR22Reference::idlePowerFraction;
    _propeller.thrustNewtons = 0;
    _propeller.engineSample = 1;
    _propeller.state={};
    _propeller.loads={};
    _propeller.phase=0;
    _pilotPitch=_trimCommand=_manualTrim=0;
    clearMouseFlightCommands();
    _brakes = false;
}

void SR22RigidBody::updateCameraView()
{
    JSONRigidBody::updateCameraView();
    if (getCameraProvider()->curViewIdx() == CockpitForwards)
        getCameraProvider()->getCameraView()->setPosition(toNonLocalTranslateFrame(Vector3D(-0.33, 1.71, -1.47)));
}

AeroControlSurface* SR22RigidBody::rollSurface(AeroForceGenerator& wing)
{
    return wing.element(2)->controlSurfaceN(0);
}

AeroControlSurface* SR22RigidBody::pitchSurface(AeroForceGenerator& tail)
{
    return tail.element(0)->controlSurfaceN(0);
}

void SR22RigidBody::readRollPitchCommands(float& roll, float& pitch)
{
    roll = hydraulics().getDeflection(rollSurface(_leftWing));
    pitch = hydraulics().getDeflection(pitchSurface(_leftTail));
}

std::optional<FlightControlDeflections> SR22RigidBody::flightControlDeflections()
{
    float roll, pitch;
    readRollPitchCommands(roll, pitch);
    auto* rightAileron = rollSurface(_rightWing);
    return FlightControlDeflections{{roll, pitch},
        {rollSurface(_leftWing)->getDeflection(), pitchSurface(_leftTail)->getDeflection()},
        hydraulics().getDeflection(rightAileron), rightAileron->getDeflection(),
        aileronTravel, aileronTravel};
}

double SR22RigidBody::elevatorPolarAngle(double localAoA, double spanwisePosition, double actualAngle)
{
    const double x=std::clamp(std::abs(spanwisePosition)/1.910,0.,1.);
    const double leading=SR22Reference::mix(2.360,2.647,x);
    const double trailing=SR22Reference::mix(3.248,3.193,x);
    // Thin-airfoil plain-flap effectiveness. The actual surface angle enters
    // the sectional polar once, without rotating the section force vector.
    const double hinge=std::acos(std::clamp(1-2*(2.965-leading)/(trailing-leading),-1.,1.));
    const double effectiveness=1-(hinge-std::sin(hinge))/SR22Reference::pi;
    return localAoA+effectiveness*actualAngle;
}

float SR22RigidBody::elevatorTarget(float pilot, float trim)
{
    const float bias=std::clamp(trim,-trimDown,trimUp);
    const float command=std::clamp(pilot,-noseDownTravel,noseUpTravel);
    const float stop=command<0 ? noseDownTravel : noseUpTravel;
    const float fraction=std::abs(command)/stop;
    // Preserve the existing small-input gain, with a continuous correction
    // to reach each physical stop even when the spring neutral is biased.
    // The rational response is bounded by the available travel and stays
    // monotonic even when the remaining travel is small.
    const float remaining=command<0 ? stop+bias : stop-bias;
    const float displacement=stop*fraction/(1+(stop/remaining-1)*fraction);
    const float physical=bias+std::copysign(displacement,command);
    return -std::clamp(physical,-noseDownTravel,noseUpTravel);
}

void SR22RigidBody::setPitchCommands(float pilot,float trim,bool immediate)
{
    _pilotPitch=std::clamp(pilot,-noseDownTravel,noseUpTravel);
    _trimCommand=std::clamp(trim,-trimDown,trimUp);
    if (immediate)
        _manualTrim=_trimCommand;
    // The imported elevator hinge's positive deflection increases tail lift
    // (nose down), while the pilot and trim commands are positive nose up.
    const float requested=elevatorTarget(_pilotPitch,_manualTrim);
    for (auto* tail : {&_leftTail,&_rightTail})
    {
        auto* elevator=pitchSurface(*tail);
        hydraulics().setDeflection(elevator,requested,0);
        if (immediate)
            elevator->setDeflection(requested);
    }
}

void SR22RigidBody::playbackStateChanged()
{
    if (getState()!=STATE::PLAYBACK)
    {
        _pilotPitch=_manualTrim=_trimCommand=0;
        _propeller.state.omega=_propeller.rpm/SR22Propeller::rpmPerRadSecond;
        _propeller.state.pitch=SR22Propeller::pitchLow;
        _propeller.state.power=SR22Propeller::powerCommand(_propeller.throttle*.01);
        _propeller.loads={};
        clearMouseFlightCommands();
    }
}

void SR22RigidBody::setPower(float percent)
{
    _propeller.throttle = std::clamp(percent, 0.0f, 100.0f);
}

bool SR22RigidBody::onMouseWheel(int delta)
{
    setPower(_propeller.throttle + delta);
    return true;
}

bool SR22RigidBody::onAsyncKeyPress(IScreenMouseInfo* screen, float dt)
{
    const auto axis = [](Qt::Key minus, Qt::Key plus) {
        return static_cast<int>(simulatorKeyDown(plus)) - static_cast<int>(simulatorKeyDown(minus));
    };
    setPower(_propeller.throttle + 35 * dt * axis(Qt::Key_PageDown, Qt::Key_PageUp));
    float rollInput = axis(Qt::Key_3, Qt::Key_4);
    float pitchInput = axis(Qt::Key_6, Qt::Key_5);
    float yaw = rudderTravel * axis(Qt::Key_7, Qt::Key_8);
    const bool mouse = isUsingMouse();
    if (mouse)
    {
        const auto& input = screen->mouseFlightInput();
        rollInput=static_cast<float>(input.processed.roll);
        pitchInput=static_cast<float>(input.processed.pitch);
        int x, y, width, height;
        screen->GetMousePos(x, y);
        screen->GetScreenDims(width, height);
        yaw = input.suppressed ? 0.0f : std::clamp((x - width / 2) / 20.0f, -rudderTravel, rudderTravel);
    }
    else if (auto* joystick=_propeller.getJoystick(); joystick && joystick->isAvailable())
    {
        rollInput=std::clamp(joystick->joyGetX(),-1.f,1.f);
        pitchInput=-std::clamp(joystick->joyGetY(),-1.f,1.f);
        yaw=rudderTravel*std::clamp(joystick->joyGetZ(),-1.f,1.f);
    }
    const float roll=aileronTravel*rollInput;
    const float pitch=(pitchInput>=0 ? noseUpTravel : noseDownTravel)*pitchInput;
    const float tolerance = mouse ? 0.0f : Hydraulics::defaultTolerance;
    hydraulics().setDeflection(rollSurface(_leftWing), roll, tolerance);
    hydraulics().setDeflection(rollSurface(_rightWing), -roll, tolerance);
    setPitchCommands(pitch,_trimCommand+trimRate*dt*axis(Qt::Key_BracketLeft,Qt::Key_BracketRight),false);
    hydraulics().setDeflection(pitchSurface(_fin), yaw);
    const bool brakeKey = simulatorKeyDown(Qt::Key_B);
    const double brake = _brakes ? 1.0 : (brakeKey ? (simulatorKeyDown(Qt::Key_Shift) ? 1.0 : 0.45) : 0.0);
    // B+7/8 supplies differential braking independently of aerodynamic rudder input.
    const int differential = brakeKey && !_brakes ? axis(Qt::Key_7, Qt::Key_8) : 0;
    for (size_t i = 1; i < _wheels.size(); ++i)
        _wheels[i].spring().setAircraftBrake(differential == 0 || (differential < 0 ? i == 1 : i == 2) ? brake : 0);
    return true;
}

void SR22RigidBody::clearMouseFlightCommands()
{
    hydraulics().setDeflection(rollSurface(_leftWing), 0.0f, 0.0f);
    hydraulics().setDeflection(rollSurface(_rightWing), 0.0f, 0.0f);
    setPitchCommands(0,_trimCommand,false);
    hydraulics().setDeflection(pitchSurface(_fin), 0.0f, 0.0f);
}

void SR22RigidBody::airFlapIncr(int increment)
{
    if (getState() != STATE::PLAYBACK)
        _flapDetent = std::clamp(_flapDetent + increment, 0, 2);
}

int SR22RigidBody::flapDetent(bool playback) const
{
    return playback && !_propeller.engineSample ? std::clamp(static_cast<int>(std::lround(_flapDegrees / 16)), 0, 2)
                                                 : _flapDetent;
}

float SR22RigidBody::getPowerOutput(int)
{
    return getState() == STATE::PLAYBACK && !_propeller.engineSample ? _propeller.throttle
        : static_cast<float>(100 * _propeller.powerFraction);
}

void SR22RigidBody::update(double dt)
{
    JSONRigidBody::update(dt);
    _flapDegrees = SR22Reference::updateFlap(_flapDegrees, _flapDetent, dt);
    if (getState()!=STATE::PLAYBACK && dt>0)
    {
        _manualTrim=advanceHighLiftSurface(_manualTrim,_trimCommand,static_cast<float>(trimRate*dt));
        setPitchCommands(_pilotPitch,_trimCommand,false);
    }
    _propeller.phase -= 6 * _propeller.rpm * dt;
    _visualTime += dt;
}

void SR22RigidBody::setRecorderHook(FlightRecorder& recorder)
{
    JSONRigidBody::setRecorderHook(recorder);
    recorder.addDataRef(_flapDegrees);
    recorder.addDataRef(_propeller.throttle);
    recorder.addDataRef(_propeller.rpm);
    recorder.addDataRef(_propeller.phase);
    recorder.addDataRef(_visualTime);
}

void SR22RigidBody::hookAdditionalReplayChannels(FlightRecorder& recorder)
{
    constexpr unsigned int version = 6;
    recorder.addOptionalDataRef(_flapDetent, true, version, 2);
    recorder.addOptionalDataRef(_propeller.powerFraction, false, version);
    recorder.addOptionalDataRef(_propeller.thrustNewtons, false, version);
    recorder.addOptionalDataRef(_propeller.engineSample, true, version);
}

AircraftExteriorPose SR22RigidBody::exteriorPose()
{
    AircraftExteriorPose pose;
    pose.time = _visualTime;
    pose.propellerAngle = static_cast<float>(std::fmod(_propeller.phase, 360.0));
    pose.flapLeft = pose.flapRight = static_cast<float>(_flapDegrees);
    pose.aileronLeft = rollSurface(_leftWing)->getDeflection();
    pose.aileronRight = rollSurface(_rightWing)->getDeflection();
    pose.elevatorLeft = pitchSurface(_leftTail)->getDeflection();
    pose.elevatorRight = pitchSurface(_rightTail)->getDeflection();
    pose.rudder = pitchSurface(_fin)->getDeflection();
    pose.steering = static_cast<float>(_wheels[0].spring().getSteeringAngle());
    for (size_t i = 0; i < _wheels.size(); ++i)
    {
        pose.suspension[i] = static_cast<float>(_wheels[i].spring().displacementDistance());
        pose.wheelAngle[i] = static_cast<float>(_wheels[i].spring().wheelAnglePosition());
    }
    return pose;
}

void SR22RigidBody::renderMesh(Renderer* renderer, unsigned int shadowMaps)
{
    _exterior.render(*renderer, exteriorPose(), shadowMaps);
}
