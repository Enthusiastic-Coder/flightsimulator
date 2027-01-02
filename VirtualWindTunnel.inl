#include "VirtualWindTunnel.h"
#include "VirtualWindTunnelTests.h"

namespace AeroFlow
{
namespace
{
FlightCalibration::Aircraft calibrationAircraft(Aircraft type)
{
    switch (type)
    {
    case Aircraft::A320: return FlightCalibration::Aircraft::A320;
    case Aircraft::A380: return FlightCalibration::Aircraft::A380;
    default: return FlightCalibration::Aircraft::SR22;
    }
}

class TunnelHarrier final : public HarrierJSONRigidBody
{
public:
    TunnelHarrier() : HarrierJSONRigidBody("Harrier:Harrier_EGLL")
    {
        initialiseMassGeometry();
        onInitialise(&world);
    }

    void configure(const Condition& c)
    {
        airFlapIncr(c.configuration);
        const float nozzle=static_cast<float>(c.nozzle);
        const double flap=c.overrideSurfaces ? c.flap : c.configuration==0 ? 5. :
            25.+(c.configuration==2 && c.speed/knot<165 ? 37*std::clamp((c.nozzle-25)/25,0.,1.) : 0.);
        setNozzleAngle(nozzle);
        for (auto* n : {&_leftEngineFrontBleed,&_rightEngineFrontBleed,&_leftEngineBackBleed,&_rightEngineBackBleed})
            n->setPitch(-nozzle);
        for (auto* wing : {&_left_wing,&_right_wing})
            setSurface(*this,wing->element(1)->controlSurfaceN(0),flap,true);
        const Surfaces surfaces{_left_tail_wing.controlSurface0(),_right_tail_wing.controlSurface0(),
            _left_wing.element(0)->controlSurfaceN(0),_right_wing.element(0)->controlSurfaceN(0),
            _vertical_tail.element(0)->controlSurfaceN(0),nullptr,nullptr};
        command(*this,surfaces,Controls{0,c.elevator,c.aileron,c.rudder},true);
        setReactionPilotInput({float(-c.elevator/20),float(c.rudder/15),float(c.aileron/5)},c.harrierReaction);
        setPower(static_cast<float>(c.throttle));
        _engineFG.initialiseFlightSpools(*this);
    }
    IsolatedTerrain world;
};

AircraftExteriorPose poseFor(JSONRigidBody& body)
{
    if (auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(&body)) return airbus->exteriorPose();
    if (auto* cirrus=dynamic_cast<SR22RigidBody*>(&body)) return cirrus->exteriorPose();
    if (auto* harrier=dynamic_cast<HarrierJSONRigidBody*>(&body)) return harrier->exteriorPose();
    return {};
}

bool supported(const Condition& c)
{
    const double values[]={c.speed,c.height,c.alpha,c.beta,c.mass,c.heading,c.throttle,c.elevator,c.trim,c.aileron,
        c.rudder,c.spoilerLeft,c.spoilerRight,c.nozzle,c.flap,c.slat,c.wind,c.from,c.vertical,c.turbulence,
        c.gust,c.gustDuration,c.gustPropagation,c.seconds};
    return std::all_of(std::begin(values),std::end(values),[](double x){return std::isfinite(x);}) &&
        std::all_of(c.ailerons.begin(),c.ailerons.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=25;}) &&
        finite(c.rates) && c.rates.Magnitude()<=3 &&
        c.height>=100 && c.height<=15000 && c.speed>=0 &&
        c.speed<.95*AirProperties::SpeedOfSound(c.height,0) &&
        std::abs(c.alpha)<=(c.aircraft==Aircraft::Harrier ? 180 : 45) && std::abs(c.beta)<=40 &&
        c.throttle>=0 && c.throttle<=100 &&
        std::abs(c.elevator)<=25 && std::abs(c.trim)<=17 && std::abs(c.aileron)<=25 && std::abs(c.rudder)<=30 &&
        c.flap>=0 && c.flap<=62 && c.slat>=0 && c.slat<=30 && c.nozzle>=0 && c.nozzle<=100 &&
        c.spoilerLeft>=0 && c.spoilerLeft<=1 && c.spoilerRight>=0 && c.spoilerRight<=1 &&
        c.wind>=0 && c.wind<=180 && std::abs(c.vertical)<=30 && c.turbulence>=0 && c.turbulence<=15 &&
        c.gust>=0 && c.gust<=60 && c.gustDuration>=.1 && c.gustDuration<=120 &&
        c.gustPropagation>=0 && c.gustPropagation<=80 && c.seconds>=0 && c.seconds<=10000;
}
}

struct Tunnel::State
{
    std::optional<Aircraft> selected;
    std::unique_ptr<TestAirframe> standard;
    std::unique_ptr<TunnelHarrier> harrier;
    Vector3D nominalCG;
};

Tunnel::Tunnel() : _state(std::make_unique<State>()) {}
Tunnel::~Tunnel() = default;

static void installAngles(TestAirframe& frame, const Condition& c)
{
    if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(&frame.body()))
        jet->selectAeroStudy(static_cast<TrackerAirbusRigidBody::AeroStudy>(std::clamp(c.aeroStudy,0,3)));
    // Only isolated six-axis samples refine the static governor bisection.
    FlightCalibrationAccess::precisionStudy(frame.body(),c.balance);
    const auto surfaces=frame.geometry();
    const bool shifted=(c.aeroStudy==1 || c.aeroStudy==3) && c.aircraft!=Aircraft::SR22;
    for (int i=0;i<4;++i)
        const_cast<AeroForceGenerator*>(surfaces[i])->incidenceStudyDeg=
            i<2 ? c.wingOffset-(shifted?2.:0.) : c.tailOffset;
}

// Wings level, heading free. Beta is the velocity azimuth in the path frame.
// Use the actual actuator and spool setup for every Jacobian column.
struct BalancedFlight
{
    using State=std::array<double,6>;
    State x{},residual{};
    double peak=1.e30, pivotRatio=0;
    int passes=0;
    bool valid=false;
};

static BalancedFlight balanceFlight(Evaluation& eval,const A320TrimCondition& c,
    const A320TrimPoint& seed,double span,double chord,bool cirrus)
{
    using State=BalancedFlight::State;
    BalancedFlight out;
    out.x={seed.aoaDeg,seed.trimDeg,seed.throttlePercent,0,0,0};
    const State low{-8,cirrus?-double(SR22RigidBody::trimDown):-10.,0,-12,-12, -19};
    const State high{23,cirrus?double(SR22RigidBody::trimUp):10.,100,12,12,19};
    const State step{.015,.015,.08,.015,.02,.02};
    auto sample=[&](State x,State& r){
        for (int i=0;i<6;++i)
            if (!(low[i]<x[i] && x[i]<high[i])) return 1.e30;
        Controls u{x[1],0,x[4],x[5]};
        auto s=eval.sample(c,pointFor(c,{x[0],x[1],x[2]},u),u,{x[3],{}});
        if (!s) return 1.e30;
        auto& w=s->loads.total;
        r={w.force.x,w.force.y,w.force.z,w.moment.x/chord,w.moment.y/span,w.moment.z/span};
        double peak=0;
        for (double& v:r) { v/=gravity*c.massKg; peak=std::max(peak,std::abs(v)); }
        return peak;
    };
    for (;out.passes<14;++out.passes)
    {
        out.peak=sample(out.x,out.residual);
        if (out.peak<2.e-6) { out.valid=true; break; }
        if (out.peak>=1.e30) break;
        double a[6][7]{};
        for (int j=0;j<6;++j)
        {
            State plus=out.x,minus=out.x,p{},m{};
            plus[j]+=step[j]; minus[j]-=step[j];
            if (sample(plus,p)>=1.e30 || sample(minus,m)>=1.e30) return out;
            for (int i=0;i<6;++i) a[i][j]=(p[i]-m[i])/(2*step[j]);
            a[j][6]=-out.residual[j];
        }
        double largest=0,smallest=1.e30;
        for (int i=0;i<6;++i)
        {
            int pick=i;
            for (int j=i+1;j<6;++j) if (std::abs(a[j][i])>std::abs(a[pick][i])) pick=j;
            if (pick!=i) std::swap(a[pick],a[i]);
            double pivot=a[i][i];
            if (std::abs(pivot)<1.e-11) return out;
            largest=std::max(largest,std::abs(pivot));
            smallest=std::min(smallest,std::abs(pivot));
            for (int k=i;k<=6;++k) a[i][k]/=pivot;
            for (int j=0;j<6;++j) if (j!=i)
            {
                double factor=a[j][i];
                for (int k=i;k<=6;++k) a[j][k]-=factor*a[i][k];
            }
        }
        out.pivotRatio=largest/smallest;
        bool improved=false;
        for (double scale=1;scale>=1./64;scale*=.5)
        {
            State trial=out.x,r{};
            for (int i=0;i<6;++i) trial[i]+=scale*a[i][6];
            if (sample(trial,r)<out.peak) { out.x=trial; improved=true; break; }
        }
        if (!improved) break;
    }
    out.valid=out.valid && !eval.limiterEvents;
    return out;
}

QString Tunnel::solveCondition(Condition& c)
{
    if (c.aircraft==Aircraft::Harrier || c.overrideSurfaces || c.beta || c.rates.Magnitude() ||
        c.wind || c.vertical || c.turbulence || c.gust || c.spoilerLeft || c.spoilerRight ||
        c.aileron || c.rudder || c.independentAilerons || c.speed<1)
        return QStringLiteral("Use calm, straight flight with standard detents and neutral lateral controls.");
    Condition seed=c;
    seed.alpha=2; seed.trim=seed.elevator=0;
    const auto check=evaluate(seed);
    if (!check.frame) return check.issue;
    auto type=calibrationAircraft(c.aircraft);
    auto& aircraft=*_state->standard;
    Evaluation eval(type,aircraft);
    A320TrimCondition t;
    t.massKg=c.mass?c.mass:profile(type).runtimeMass;
    t.altitudeM=c.height; t.tasMps=c.speed; t.flightPathDeg=c.pathDeg;
    t.gearDown=c.gearDown || c.aircraft==Aircraft::SR22;
    configureCondition(t,type,c.configuration);
    const auto result=solve(eval,t);
    if (!result.point || !result.converged || result.saturated)
        return QStringLiteral("No interior equilibrium found.");
    auto& p=*result.point;
    if (c.balance)
    {
        auto ref=references(c.aircraft);
        auto b=balanceFlight(eval,t,p,ref.span,ref.chord,c.aircraft==Aircraft::SR22);
        if (!b.valid) return QStringLiteral("No interior six-axis solution.");
        c.alpha=b.x[0]; c.trim=b.x[1]; c.throttle=b.x[2];
        c.beta=b.x[3]; c.aileron=b.x[4]; c.rudder=b.x[5]; c.elevator=0;
        return {};
    }
    c.alpha=p.aoaDeg; c.trim=p.trimDeg; c.elevator=p.elevatorDeg; c.throttle=p.throttlePercent;
    return {};
}

TunnelResult Tunnel::evaluate(const Condition& input)
{
    TunnelResult result;
    if (!supported(input) || !(std::abs(input.wingOffset)<=4 && std::abs(input.tailOffset)<=4 &&
                              std::abs(input.pathDeg)<=10))
    {
        result.issue=QStringLiteral("Condition outside the supported diagnostic range.");
        return result;
    }
    auto& state=*_state;
    const bool isHarrier=input.aircraft==Aircraft::Harrier;
    const auto type=calibrationAircraft(input.aircraft);
    if (state.selected!=input.aircraft)
    {
        state.standard.reset();
        state.harrier.reset();
        state.selected=input.aircraft;
        if (isHarrier) state.harrier=std::make_unique<TunnelHarrier>();
        else state.standard=create(type);
        if (isHarrier || (state.standard && state.standard->ready()))
            state.nominalCG=isHarrier ? state.harrier->cg() : state.standard->body().cg();
    }
    if (!isHarrier && (!state.standard || !state.standard->ready()))
    {
        result.issue=QStringLiteral("Aircraft force geometry unavailable.");
        return result;
    }
    auto& body=isHarrier ? static_cast<JSONRigidBody&>(*state.harrier) : state.standard->body();
    auto& atmosphere=isHarrier ? state.harrier->world.atmosphere() : state.standard->testAtmosphere();
    const int configurations=isHarrier ? 3 : int(profile(type).configurations.size());
    const double mass=input.mass>0 ? input.mass : isHarrier ? 8000 : profile(type).runtimeMass;
    if (input.configuration<0 || input.configuration>=configurations ||
        (isHarrier ? (mass<7000 || mass>11000) : (mass<profile(type).minimumMass || mass>profile(type).maximumMass)))
    {
        result.issue=QStringLiteral("Mass or configuration out of range for this aircraft.");
        return result;
    }
    const GPSLocation position(testOrigin,static_cast<float>(input.height));
    body.reset();
    body.setCG(state.nominalCG);
    if (isHarrier && input.cgPreset==-1)
        body.setCG({0,state.nominalCG.y,state.nominalCG.z});
    else if (!isHarrier && input.cgPreset)
    {
        const auto model=type==FlightCalibration::Aircraft::A320 ? MassProperties::Aircraft::A320 :
            type==FlightCalibration::Aircraft::A380 ? MassProperties::Aircraft::A380 : MassProperties::Aircraft::SR22;
        const auto loading=MassProperties::loading(model,mass,input.cgPreset<0 ? MassProperties::Distribution::Forward :
                                                                                MassProperties::Distribution::Aft);
        if (!loading.state)
        {
            result.issue=QStringLiteral("The selected loading preset cannot represent this mass.");
            return result;
        }
        body.setCG(loading.state->cg);
    }
    atmosphere=Weather{};
    Atmosphere::Settings weather;
    weather.source=Atmosphere::Source::Manual;
    weather.layerCount=1;
    weather.layers[0]={0,Atmosphere::fromMeteorological(input.from,input.wind,input.vertical)};
    weather.turbulenceRms=input.turbulence;
    weather.gust={Atmosphere::fromMeteorological(input.from,input.gust),2,input.gustDuration,input.gustPropagation};
    atmosphere.field().configure(weather,position,0);
    atmosphere.advance(input.seconds);
    A320TrimCondition condition;
    condition.massKg=mass; condition.altitudeM=input.height; condition.tasMps=input.speed;
    condition.gearDown=input.gearDown || input.aircraft==Aircraft::SR22 || isHarrier;
    A320TrimPoint point;
    point.aoaDeg=input.alpha; condition.flightPathDeg=input.pathDeg; point.pitchDeg=input.alpha+input.pathDeg; point.throttlePercent=input.throttle;
    // Wind velocity is included once, so the requested TAS and angles describe
    // the air-relative condition at the CG, independently of the wind setting.
    setPose(body,condition,point,position,input.heading,atmosphere.windVelocityWorld(position.position()),
            {input.beta,input.rates});
    if (isHarrier)
        state.harrier->configure(input);
    else
    {
        installAngles(*state.standard,input);
        configureCondition(condition,type,input.configuration);
        if (input.overrideSurfaces)
        {
            condition.flapDeg=input.flap;
            condition.slatDeg=input.aircraft==Aircraft::SR22 ? 0 : input.slat;
        }
        if (!state.standard->configure(condition,input.throttle))
        {
            result.issue=QStringLiteral("Aircraft configuration rejected by the production adapter.");
            return result;
        }
        Controls commands{input.trim,input.elevator,input.aileron,input.rudder};
        if (input.aircraft==Aircraft::A380 && input.independentAilerons) commands.individualAilerons=input.ailerons;
        state.standard->applyControls(commands,true);
        if (auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(&body))
            for (std::size_t i=0;i<airbus->spoilerCount();++i)
                FlightCalibrationAccess::setSpoilerTest(*airbus,i,i<airbus->spoilerCount()/2 ? input.spoilerLeft : input.spoilerRight,true);
    }
    body.requestFlowFrame();
    advanceIsolatedFlightStep(body,0.);
    result.frame=body.flowFrame();
    result.exterior=poseFor(body);
    if (!result.frame || !finite(result.frame->totalForce) || !finite(result.frame->totalMoment) ||
        result.frame->rejected)
    {
        result.frame.reset();
        result.issue=QStringLiteral("Production force evaluation returned an invalid or limited diagnostic point.");
    }
    return result;
}

std::vector<double> Tunnel::diagnosticTrajectory(const Condition& condition,unsigned layers)
{
    if (!evaluate(condition).frame) return {};
    const auto harrier=condition.aircraft==Aircraft::Harrier;
    auto& state=*_state;
    auto& body=harrier ? static_cast<JSONRigidBody&>(*state.harrier) : state.standard->body();
    auto& weather=harrier ? state.harrier->world.atmosphere() : state.standard->testAtmosphere();
    std::vector<double> trajectory;
    trajectory.reserve(120*35);
    const auto append=[&](const Vector3D& v) { trajectory.insert(trajectory.end(),{v.x,v.y,v.z}); };
    Vector3D particle{0,3,-8};
    for (unsigned i=0;i<120;++i)
    {
        weather.advance(1./60.);
        if (layers && i%3==0) body.requestFlowFrame();
        advanceIsolatedFlightStep(body,1./60.);
        if (layers && i%3==0)
            if (const auto frame=body.flowFrame())
            {
                const auto point=Vector3D{0,3,-8};
                if (layers&Streams)
                {
                    const auto a=sample(*frame,point,frame->seconds);
                    const auto b=sample(*frame,point+0.5*a.incoming.Unit(),frame->seconds);
                    if (a.valid && b.valid) midpoint(point,a.incoming,b.incoming,1,true);
                }
                if (layers&Particles)
                {
                    const auto a=sample(*frame,particle,frame->seconds);
                    const auto b=sample(*frame,particle+a.incoming/40.,frame->seconds+.025);
                    if (a.valid && b.valid) particle=midpoint(particle,a.incoming,b.incoming,.05,false);
                }
            }
        append(body.position()); append(body.velocity()); append(body.getEuler());
        append(body.angularVelocity()); append(body.getForce()); append(body.getTorque());
        append(weather.windVelocityWorld(body.position()));
        const auto exterior=poseFor(body);
        trajectory.insert(trajectory.end(),{exterior.elevatorLeft,exterior.elevatorRight,exterior.aileronLeft,
            exterior.aileronRight,exterior.stabiliserLeft,exterior.flapLeft,exterior.slatLeft,exterior.rudder,
            exterior.gear,body.getPower(0),weather.seconds()});
    }
    return trajectory;
}

std::shared_ptr<const Frame> ambientFrame(const JSONRigidBody& body,const Weather& weather)
{
    auto frame=std::make_shared<Frame>();
    frame->cg=body.cg();
    frame->worldCG=body.position();
    frame->bodyToWorld=body.getOrientation();
    frame->velocity=body.toLocalFrame(body.velocity());
    frame->rates=body.angularVelocity();
    frame->density=AirProperties::Density(body.Height());
    frame->recorded=body.getState()==JSONRigidBody::STATE::PLAYBACK;
    if (frame->recorded)
    {
        const auto recorded=body.instrumentWindWorld();
        frame->ambientAvailable=recorded.has_value();
        frame->recordedAmbient=recorded.value_or(Vector3D{});
        frame->seconds=body.recordedAtmosphereSeconds();
    }
    else
    {
        frame->atmosphere=weather.field();
        frame->seconds=weather.seconds();
    }
    return frame;
}

std::optional<Condition> conditionFromAircraft(JSONRigidBody& body)
{
    auto pose=poseFor(body);
    Condition c;
    if (auto* a=dynamic_cast<BAAirbus320JSONRigidBody*>(&body))
    {
        c.aircraft=Aircraft::A320;
        c.configuration=a->highLiftState().configuration;
    }
    else if (auto* a=dynamic_cast<BAAirbus380JSONRigidBody*>(&body))
    {
        c.aircraft=Aircraft::A380;
        c.configuration=a->highLiftState().configuration;
        c.ailerons={pose.a380Ailerons[0],pose.a380Ailerons[1],pose.a380Ailerons[2],pose.a380Ailerons[3],pose.a380Ailerons[4],pose.a380Ailerons[5]};
        c.independentAilerons=a->hasSixAilerons();
    }
    else if (auto* cirrus=dynamic_cast<SR22RigidBody*>(&body))
    {
        c.aircraft=Aircraft::SR22;
        c.configuration=cirrus->flapDetent(body.getState()==JSONRigidBody::STATE::PLAYBACK);
        c.trim=cirrus->manualTrim();
    }
    else if (auto* harrier=dynamic_cast<HarrierJSONRigidBody*>(&body))
    {
        c.aircraft=Aircraft::Harrier;
        c.configuration=harrier->flapDetent();
        c.nozzle=harrier->nozzleDegrees(body.getState()==JSONRigidBody::STATE::PLAYBACK);
    }
    else return {};
    AerodynamicSnapshot motion;
    readMotion(body,motion);
    c.speed=motion.tas; c.height=std::max(100.,motion.altitude);
    c.alpha=std::clamp(motion.aoa,-45.,45.); c.beta=std::clamp(motion.sideslip,-40.,40.);
    c.rates=motion.rates; c.mass=motion.mass; c.heading=motion.attitudeDeg.z;
    c.throttle=body.getPower(0);
    c.gearDown=pose.gear>.5;
    c.elevator=pose.elevatorLeft;
    if (c.aircraft==Aircraft::A320 || c.aircraft==Aircraft::A380)
        c.trim=pose.stabiliserLeft;
    c.aileron=pose.aileronLeft;
    c.rudder=pose.rudder;
    c.overrideSurfaces=true;
    c.flap=std::max(0.f,pose.flapLeft); c.slat=std::max(0.f,pose.slatLeft);
    if (const auto wind=body.instrumentWindWorld())
    {
        const auto local=Atmosphere::toGeographic(body.position(),*wind);
        c.wind=std::hypot(local.x,local.z)/Atmosphere::metresPerSecondPerKnot;
        c.from=RadiansToDegrees(std::atan2(-local.x,local.z));
        c.vertical=local.y;
    }
    return c;
}
}
