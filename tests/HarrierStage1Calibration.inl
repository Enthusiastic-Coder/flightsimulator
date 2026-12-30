#include "AeroSectionSubElementForceGenerator.h"
#include "HarrierProfileDrag.h"

namespace
{
class HarrierBaselineWorld final : public WorldSystem
{
public:
    double surfaceRoll=0;
    bool surfaceAvailable=true;
    bool isolateContactSurface=false;
    bool getHeightFromPosition(const GPSLocation& position, HeightData& data) const override
    {
        if (isolateContactSurface)
        {
            data.setData(100.f);
            return true;
        }
        return sampleDatum(position,data);
    }
    bool sampleDatum(const GPSLocation& position, HeightData& data) const
    {
        if (surfaceRoll==0)
            data.setData(position._height);
        else
        {
            const double angle=DegreesToRadians(surfaceRoll);
            const double east=testOrigin.offSetTo(position).x;
            data.setData(float(position._height*std::cos(angle)-east*std::sin(angle)),
                         MathSupport<float>::MakeQ(0,0,float(surfaceRoll)));
        }
        return true;
    }
    bool groundEffectSurface(const GPSLocation& position, HeightData& data) const override
    { return surfaceAvailable && sampleDatum(position,data); }
};

class HarrierBaselineBody final : public HarrierJSONRigidBody
{
public:
    HarrierBaselineBody() : HarrierJSONRigidBody("Harrier:Harrier_EGLL")
    {
        // Same isolated initialisation as the existing atmosphere validation.
        setCG(Vector3F(-0.0216314923f,1.9121238f,0.0547661632f).toDouble());
        setInertiaMatrix(static_cast<JSONRigidBody&>(*this).physicalInertia().toDouble());
        onInitialise(&world);
        world.atmosphere().field().configure(uniformTestWind({}),testOrigin,0);
    }

    void seed(double height, double tas, double pitch, double gamma, double throttle, float nozzle, int flapLever)
    {
        reset();
        const GPSLocation position(testOrigin, float(height));
        setWorldFrame();
        setForce({});
        setTorque({});
        setPosition(position);
        setOrientation(position.makeQOrientation()*MathSupport<double>::MakeQ(pitch,0,0));
        setVelocity(QVRotate(position.makeQOrientation(),Vector3D(0,tas*std::sin(gamma*radians),-tas*std::cos(gamma*radians))));
        setAngularVelocity(0,0,0);
        GSRigidBody::update(0);
        airFlapIncr(flapLever);
        const float flap = flapLever==0 ? 5 : flapLever==1 ? 25 :
            25+37*std::clamp((nozzle-25)/25,0.f,1.f);
        for (auto* wing : {&_left_wing,&_right_wing})
        {
            auto* surface=wing->element(1)->controlSurfaceN(0);
            surface->setDeflection(flap);
            hydraulics().setDeflection(surface,flap);
        }
        commandNozzle(nozzle);
        for (auto* item : nozzles()) item->setPitch(-nozzle);
        steadyPower(throttle);
    }

    void steadyPower(double power)
    {
        setPower(static_cast<float>(power));
        _engineFG.initialiseFlightSpools(*this);
    }

    void commandNozzle(float degrees)
    {
        nozzleCommand=degrees;
        setNozzleAngle(degrees);
    }

    std::array<AircraftEngineNozzleBleeder*,4> nozzles()
    {
        return std::array{&_leftEngineFrontBleed,&_rightEngineFrontBleed,&_leftEngineBackBleed,&_rightEngineBackBleed};
    }

    auto wheels()
    {
        return std::array{&_front_wheel,&_middle_wheel,&_left_wheel,&_right_wheel};
    }

    void controls(float elevator,float aileron,float rudder)
    {
        hydraulics().setDeflection(_left_tail_wing.controlSurface0(),elevator);
        hydraulics().setDeflection(_right_tail_wing.controlSurface0(),elevator);
        hydraulics().setDeflection(_left_wing.element(0)->controlSurfaceN(0),aileron);
        hydraulics().setDeflection(_right_wing.element(0)->controlSurfaceN(0),-aileron);
        hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0),rudder);
    }

    void advance(double dt)
    {
        world.atmosphere().advance(dt);
        advanceIsolatedFlightStep(*this,dt);
    }

    float nozzleCommand=0;
    HarrierBaselineWorld world;
    AerodynamicCapture capture;
private:
    AerodynamicCapture* takeAerodynamicCapture() override { return &capture; }
    ForceGroup aerodynamicGroup(const GSForceGenerator& generator) const override
    {
        if (&generator==&_left_wing) return ForceGroup::LeftWing;
        if (&generator==&_right_wing) return ForceGroup::RightWing;
        if (&generator==&_left_tail_wing) return ForceGroup::LeftTail;
        if (&generator==&_right_tail_wing) return ForceGroup::RightTail;
        if (&generator==&_vertical_tail) return ForceGroup::Fin;
        if (&generator==&_engineFG) return ForceGroup::LeftEngine;
        if (&generator==&_gravityFG) return ForceGroup::Gravity;
        if (dynamic_cast<const SpringForceGenerator*>(&generator)) return ForceGroup::Ground;
        return ForceGroup::Other;
    }
    void readAerodynamicState(AerodynamicCapture& out,double) override { readMotion(*this,out.snapshot); }
};

struct BaselineCase
{
    const char* name;
    double height,tas,pitch,gamma,throttle;
    float nozzle;
    int flap,seconds;
    float targetNozzle=-1;
    int commandSecond=2;
    float elevator=0,aileron=0,rudder=0;
    bool approach=false;
    double targetThrottle=-1;
    float heldElevator=0;
    int hz=60;
    double initialPitchRate=0, initialSpeedDelta=0, initialAoADelta=0;
    int stepFlap=-1;
    bool gust=false;
};

double hoverThrottle(double height)
{
    HarrierBaselineBody body;
    body.seed(height,0,0,0,100,90,2);
    body.advance(0);
    if (body.capture.snapshot.total.force.y<0) return -1;
    double low=0,high=100;
    for (int i=0;i<22;++i)
    {
        const double mid=(low+high)/2;
        body.steadyPower(mid);
        body.advance(0);
        if (body.capture.snapshot.total.force.y<0) low=mid;
        else high=mid;
    }
    return (low+high)/2;
}

void harrierFixedBaseline(const QDir& out)
{
    ValidationTable table(out,"FixedState","family,alt_m,tas_mps,alpha_deg,flaps_deg,nozzle_deg,throttle_pct,n1_pct,n2_pct,rated_available_n,thrust_n,engine_x_n,engine_y_n,engine_z_n,engine_pitch_nm,engine_yaw_nm,engine_roll_nm,left_wing_y_n,right_wing_y_n,left_tail_y_n,right_tail_y_n,fin_x_n,fin_yaw_nm,net_x_n,net_y_n,net_z_n,pitch_nm,yaw_nm,roll_nm,force_residual_n,moment_residual_nm,density_kgm3");
    const auto run=[&](const char* family,double h,double tas,double alpha,float nozzle,double throttle,int detent) {
        HarrierBaselineBody b;
        b.seed(h,tas,alpha,0,throttle,nozzle,detent);
        b.advance(0);
        const auto& s=b.capture.snapshot;
        const auto state=b.engineState(false);
        QStringList row{QString::fromLatin1(family)};
        numbers(row,{h,tas,alpha,b.flapDegrees(),nozzle,throttle,state.n1,state.n2,state.availableThrustNewtons,state.thrustNewtons});
        const auto& engine=load(s,ForceGroup::LeftEngine).wrench;
        vectorFields(row,engine.force);
        vectorFields(row,engine.moment);
        numbers(row,{load(s,ForceGroup::LeftWing).wrench.force.y,load(s,ForceGroup::RightWing).wrench.force.y,
            load(s,ForceGroup::LeftTail).wrench.force.y,load(s,ForceGroup::RightTail).wrench.force.y,
            load(s,ForceGroup::Fin).wrench.force.x,load(s,ForceGroup::Fin).wrench.moment.y});
        vectorFields(row,s.total.force);
        vectorFields(row,s.total.moment);
        numbers(row,{s.residual.force.Magnitude(),s.residual.moment.Magnitude(),AirProperties::Density(h)});
        table.row(row);
    };
    for (double h : {50.,300.,1500.})
    {
        for (double throttle : {0.,25.,50.,75.,100.}) run("HoverPower",h,0,0,90,throttle,2);
        const double balance=hoverThrottle(h);
        if (balance>=0) run("VerticalForceBalance",h,0,0,90,balance,2);
    }
    for (float angle : {0.f,15.f,30.f,45.f,60.f,75.f,90.f,100.f})
        run("VectorSweep",300,0,0,angle,75,2);
    for (int detent : {0,1})
        for (double alpha : {-4.,0.,4.,7.,10.,14.,18.})
            run("ForwardPolar",1500,80,alpha,0,25,detent);
    table.finish();
}

// The geometry accessors predate const traversal. The audit only reads them.
double harrierLegacyDenominator(const SectionAerodynamicSample& sample)
{
    auto* panel=const_cast<AeroSectionSubElementForceGenerator*>(sample.panel);
    auto* section=panel->parent()->parent();
    const double scale=M_PI*section->parent()->getAspectRatio()*section->getEfficiency();
    return 1+sample.rawCd/(sample.rawCl>0 ? scale : -scale);
}

void harrierDynamicBaseline(const QDir& out,ValidationTable& manifest,const BaselineCase& c)
{
    HarrierBaselineBody b;
    if (c.approach)
        windRequire(b.initialiseForwardApproach(GPSLocation(testOrigin,float(c.height)),0,-3),"Forward approach seed rejected");
    else
        b.seed(c.height,c.tas+c.initialSpeedDelta,c.pitch+c.initialAoADelta,c.gamma,c.throttle,c.nozzle,c.flap);
    b.setAngularVelocity(c.initialPitchRate,0,0);
    if (c.gust)
    {
        auto settings=uniformTestWind({});
        settings.gust={{0,3,0},2,4,0};
        b.world.atmosphere().field().configure(settings,testOrigin,0);
    }
    ValidationTable raw(out,c.name,
        "t_s,alt_m,east_m,south_m,tas_mps,ias_proxy_kt,horiz_mps,vertical_mps,aoa_deg,beta_deg,pitch_deg,roll_deg,heading_deg,pitch_rate_radps,yaw_rate_radps,roll_rate_radps,throttle_pct,n1_pct,n2_pct,steady_max_available_n,engine_thrust_n,nozzle_command_deg,nozzle_fl_deg,nozzle_fr_deg,nozzle_rl_deg,nozzle_rr_deg,flap_l_deg,flap_r_deg,elevator_target_deg,aileron_target_deg,rudder_target_deg,elevator_l_deg,elevator_r_deg,aileron_l_deg,aileron_r_deg,rudder_deg,wheel_front,wheel_main,wheel_left,wheel_right,engine_fx_n,engine_fy_n,engine_fz_n,engine_mx_nm,engine_my_nm,engine_mz_nm,left_wing_fy_n,right_wing_fy_n,ground_fy_n,net_fx_n,net_fy_n,net_fz_n,net_mx_nm,net_my_nm,net_mz_nm,torque_adjustment_nm,force_residual_n,moment_residual_nm");
    for (auto* tail : {&b._left_tail_wing,&b._right_tail_wing})
        tail->controlSurface0()->setDeflection(c.heldElevator);
    b.controls(c.heldElevator,0,0);
    b.capture.collectSections=true;
    std::unique_ptr<ValidationTable> panels;
    if (b.capture.collectSections)
        panels=std::make_unique<ValidationTable>(out,QString::fromLatin1(c.name)+"_LargestPanel",
            "t_s,panel_order,force_group,panel_x_m,panel_y_m,panel_z_m,panel_area_m2,aoa_deg,flow_mps,q_pa,mach,pg,raw_cl,raw_cd,raw_cm,cl,cd,cm,hypothetical_negative_cl_legacy_denominator,abs_panel_resultant_n,profile_drag_n,induced_drag_n,control_drag_n,arm_mx_nm,arm_my_nm,arm_mz_nm");
    b.advance(0);
    QString status="Completed";
    int completed=0;
    int firstAirborne=-1,firstContact=-1;
    double maxAbsRoll=0,maxAbsPitch=0,peakRate=0,minAlt=c.height,maxAlt=c.height,maxRec=0;
    for (int i=0;i<=c.hz*c.seconds;++i)
    {
        const double t=double(i)/c.hz;
        if (i>0)
        {
            if (i==c.commandSecond*c.hz)
            {
                if (c.targetNozzle>=0) b.commandNozzle(c.targetNozzle);
                if (c.targetThrottle>=0) b.setPower(static_cast<float>(c.targetThrottle));
                if (c.stepFlap>=0) b.airFlapIncr(c.stepFlap-c.flap);
            }
            b.advance(1./c.hz);
        }
        const auto& s=b.capture.snapshot;
        const auto engine=b.engineState(false);
        const auto offset=QVRotate(~testOrigin.makeQOrientation(),b.position()-GPSLocation(testOrigin,float(c.height)).position());
        const auto& e=load(s,ForceGroup::LeftEngine).wrench;
        const bool pulse=i>=c.hz && i<2*c.hz;
        b.controls(c.heldElevator+(pulse?c.elevator:0),pulse?c.aileron:0,pulse?c.rudder:0);
        QStringList row;
        numbers(row,{t,s.altitude,offset.x,offset.z,s.tas,s.ias/knot,s.groundSpeed,s.verticalSpeedMps,
                     s.aoa,s.sideslip,s.attitudeDeg.x,s.attitudeDeg.y,s.attitudeDeg.z});
        vectorFields(row,s.rates);
        numbers(row,{b.getPower(0),engine.n1,engine.n2,engine.availableThrustNewtons,engine.thrustNewtons,b.nozzleCommand});
        for (auto* nozzle : b.nozzles()) numbers(row,{-nozzle->pitch()});
        numbers(row,{b._left_wing.element(1)->controlSurfaceN(0)->getDeflection(),b._right_wing.element(1)->controlSurfaceN(0)->getDeflection(),
            c.heldElevator+(pulse?c.elevator:0),pulse?c.aileron:0,pulse?c.rudder:0,b._left_tail_wing.controlSurface0()->getDeflection(),
            b._right_tail_wing.controlSurface0()->getDeflection(),b._left_wing.element(0)->controlSurfaceN(0)->getDeflection(),
            b._right_wing.element(0)->controlSurfaceN(0)->getDeflection(),b._vertical_tail.element(0)->controlSurfaceN(0)->getDeflection()});
        bool contact=false;
        for (auto* wheel : b.wheels())
        {
            const bool down=wheel->spring().isGroundContact();
            numbers(row,{double(down)});
            contact|=down;
        }
        if (contact && firstContact<0) firstContact=i;
        if (!contact && firstContact>=0 && firstAirborne<0) firstAirborne=i;
        vectorFields(row,e.force);
        vectorFields(row,e.moment);
        numbers(row,{load(s,ForceGroup::LeftWing).wrench.force.y,load(s,ForceGroup::RightWing).wrench.force.y,load(s,ForceGroup::Ground).wrench.force.y});
        vectorFields(row,s.total.force);
        vectorFields(row,s.total.moment);
        numbers(row,{s.integrationAdjustment.moment.Magnitude(),s.residual.force.Magnitude(),s.residual.moment.Magnitude()});
        raw.row(row);
        for (const auto& section : b.capture.sections)
            windRequire(section.profileDrag>=0 && std::isfinite(section.profileDrag),
                        "Revised dynamic case produced invalid profile drag");
        if (panels && !b.capture.sections.empty())
        {
            const auto& samples=b.capture.sections;
            const auto it=std::max_element(samples.begin(),samples.end(),[](const auto& l,const auto& r) {
                return (std::abs(l.profileDrag)+l.inducedDrag+l.force.Magnitude())<(std::abs(r.profileDrag)+r.inducedDrag+r.force.Magnitude());
            });
            // Section sample stores the lift projection in force; profile,
            // induced, and control drag are recorded separately.
            const auto& panel=*it;
            QStringList fields;
            numbers(fields,{t,double(it-samples.begin()),double(static_cast<int>(panel.group))});
            vectorFields(fields,panel.panel->getContactPoint());
            numbers(fields,{panel.panel->getArea(),panel.aoa,panel.flow.Magnitude(),panel.pressure,panel.mach,
                panel.legacyPrandtlGlauert,panel.rawCl,panel.rawCd,panel.rawCm,panel.cl,panel.cd,panel.cm,
                harrierLegacyDenominator(panel),
                panel.force.Magnitude(),panel.profileDrag,panel.inducedDrag,panel.controlDrag});
            vectorFields(fields,panel.armMoment);
            panels->row(fields);
        }
        completed=i;
        maxAbsRoll=std::max(maxAbsRoll,std::abs(s.attitudeDeg.y));
        maxAbsPitch=std::max(maxAbsPitch,std::abs(s.attitudeDeg.x));
        peakRate=std::max(peakRate,s.rates.Magnitude());
        minAlt=std::min(minAlt,s.altitude);
        maxAlt=std::max(maxAlt,s.altitude);
        maxRec=std::max(maxRec,s.residual.force.Magnitude());
        if (!std::isfinite(s.tas) || !finite(s.rates) || !finite(s.total.force) || !std::isfinite(s.altitude)) status="Nonfinite";
        else if (s.altitude < -2) status="Terrain penetration guard";
        else if (s.rates.Magnitude()>3) status="Angular rate guard";
        else if (std::abs(s.attitudeDeg.y)>80 || std::abs(s.attitudeDeg.x)>75) status="Attitude guard";
        else if (s.tas>350) status="Speed guard";
        if (status!="Completed") break;
    }
    raw.finish();
    if (panels) panels->finish();
    const auto& s=b.capture.snapshot;
    QStringList row{QString::fromLatin1(c.name),status};
    numbers(row,{double(c.seconds),double(completed)/c.hz,c.height,c.tas,c.throttle,c.nozzle,c.targetNozzle,c.targetThrottle,s.altitude,s.tas,
        s.verticalSpeedMps,s.attitudeDeg.x,s.attitudeDeg.y,maxAbsPitch,maxAbsRoll,peakRate,minAlt,maxAlt,maxRec});
    row << (firstContact>=0 ? decimal(double(firstContact)/c.hz) : QString()) << (firstAirborne>=0 ? decimal(double(firstAirborne)/c.hz) : QString());
    manifest.row(row);
}

void harrierLongitudinalBaseline(const QDir& out,std::vector<BaselineCase>& cases)
{
    ValidationTable table(out,"LongitudinalBalance","case,converged,at_bound,alt_m,tas_mps,flight_path_deg,aoa_deg,elevator_deg,throttle_pct,pitch_deg,along_residual_n,normal_residual_n,pitch_residual_nm,side_residual_n,yaw_residual_nm,roll_residual_nm");
    const double approachTas=AirProperties::TAS(145.,1500.,0)*.514444;
    for (auto test : {BaselineCase{"Forward_CleanTrim",1500,100,0,0,15,0,0,20},
                      BaselineCase{"Forward_ApproachTrim",1500,approachTas,0,-3,15,0,1,20}})
    {
        HarrierBaselineBody body;
        const auto sample=[&](const TrimCoordinates& x)->std::optional<A320TrimPoint> {
            body.seed(test.height,test.tas,x[0]+test.gamma,test.gamma,x[2],0,test.flap);
            body._left_tail_wing.controlSurface0()->setDeflection(static_cast<float>(x[1]));
            body._right_tail_wing.controlSurface0()->setDeflection(static_cast<float>(x[1]));
            body.controls(static_cast<float>(x[1]),0,0);
            body.advance(0);
            const auto& s=body.capture.snapshot;
            const double alpha=radians*x[0];
            A320TrimPoint p;
            p.aoaDeg=x[0];
            p.trimDeg=x[1]; // The shared solver stores its second search coordinate here.
            p.elevatorDeg=x[1];
            p.throttlePercent=x[2];
            p.pitchDeg=x[0]+test.gamma;
            p.alongN=s.total.force*Vector3D(0,-std::sin(alpha),-std::cos(alpha));
            p.normalN=s.total.force*Vector3D(0,std::cos(alpha),-std::sin(alpha));
            p.pitchNm=s.total.moment.x;
            if (!std::isfinite(p.alongN) || !std::isfinite(p.normalN) || !std::isfinite(p.pitchNm)) return {};
            return p;
        };
        const auto result=solveLongitudinalTrim(sample,8000,{{-8,-15,0},{18,15,100},{.05,.05,.2}},
            {{1,0,15},{3,-5,20},{6,-10,10},{6,10,45},{-4,5,10}});
        QStringList row{QString::fromLatin1(test.name)};
        numbers(row,{double(result.converged),double(result.saturated),test.height,test.tas,test.gamma});
        if (result.point)
        {
            const auto& p=*result.point;
            sample({p.aoaDeg,p.elevatorDeg,p.throttlePercent});
            const auto& s=body.capture.snapshot;
            numbers(row,{p.aoaDeg,p.elevatorDeg,p.throttlePercent,p.pitchDeg,p.alongN,p.normalN,p.pitchNm,
                s.total.force.x,s.total.moment.y,s.total.moment.z});
            if (result.converged)
            {
                test.pitch=p.pitchDeg;
                test.throttle=p.throttlePercent;
                test.heldElevator=static_cast<float>(p.elevatorDeg);
                cases.push_back(test);
            }
        }
        table.row(row);
    }
    table.finish();
}
}

int FlightCalibration::runHarrierStage1(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New result directory required");
        const QDir out(directory);
        windRequire(runHarrierProfileDragTest(directory)==0,"Profile drag validation failed");
        harrierFixedBaseline(out);
        const double balanced=hoverThrottle(300);
        const double lowHover=hoverThrottle(50);
        windRequire(balanced>=0 && lowHover>=0,"Stationary force-balance unavailable");
        std::vector<BaselineCase> cases{
            {"Forward_ApproachSeed",1500,0,0,-3,25,0,1,20,-1,2,0,0,0,true},
            {"Forward_Clean",1500,100,4,0,35,0,0,20},
            {"Forward_ElevatorPulse",1500,100,4,0,35,0,0,20,-1,2,3},
            {"Forward_AileronPulse",1500,100,4,0,35,0,0,20,-1,2,0,3},
            {"Forward_RudderPulse",1500,100,4,0,35,0,0,20,-1,2,0,0,5},
            {"Hover_ForceBalanced",300,0,0,0,balanced,90,2,15},
            {"Hover_PitchOffset",300,0,3,0,balanced,90,2,15},
            {"Hover_MaxPower",300,0,0,0,100,90,2,15},
            {"Hover_PowerStep",300,0,0,0,balanced,90,2,15,-1,2,0,0,0,false,100},
            {"Transition_ForwardToVertical",300,55,6,0,65,0,2,16,90},
            {"Transition_ForwardToPartial",300,55,6,0,65,0,2,16,45},
            {"Transition_VerticalToForward",300,0,0,0,balanced,90,2,16,0},
            {"Transition_VerticalToPartial",300,0,0,0,balanced,90,2,16,45},
            {"Ground_VerticalPowerUp",2.3,0,0,0,0,90,2,12,-1,2,0,0,0,false,100},
            {"Ground_DescendingVertical",12,0,0,0,lowHover-7,90,2,12},
        };
        BaselineCase highRate{"Hover_MaxPower_120Hz",300,0,0,0,100,90,2,15};
        highRate.hz=120;
        cases.push_back(highRate);
        auto focused=highRate;
        focused.name="Hover_MaxPower_240Hz";
        focused.hz=240;
        cases.push_back(focused);
        harrierLongitudinalBaseline(out,cases);
        ValidationTable manifest(out,"Cases","case,status,planned_s,actual_s,seed_alt_m,seed_tas_override_mps,seed_throttle_pct,seed_nozzle_deg,step_nozzle_deg,step_throttle_pct,end_alt_m,end_tas_mps,end_vertical_mps,end_pitch_deg,end_roll_deg,peak_abs_pitch_deg,peak_abs_roll_deg,peak_rate_radps,min_alt_m,max_alt_m,maximum_force_residual_n,first_wheel_contact_s,first_airborne_after_contact_s");
        for (const auto& c : cases) harrierDynamicBaseline(out,manifest,c);
        manifest.finish();
        std::printf("Harrier baseline completed %zu dynamic cases. Vertical-only balance %.6f%% at 300 m.\n",cases.size(),balanced);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr,"Harrier baseline: %s\n",e.what());
        return 2;
    }
}


int FlightCalibration::runHarrierProfileDragTest(const QString& directory)
{
    try
    {
        // Archived samples identify the negative-CL branch and its pole.
        // Recover the exact section scale from the observed denominator.
        constexpr double historicalCd=8.8137739523654322;
        constexpr double historicalDenominator=-2.1240965897284525e-7;
        constexpr double historicalMach=.0085061906141208083;
        constexpr double historicalQ=4.8213041904156491;
        constexpr double historicalArea=.63847851753234863;
        constexpr double sectionScale=historicalCd/(1-historicalDenominator);
        const auto legacy=[&](double cd,double mach) {
            return cd/(1-cd/sectionScale)/std::sqrt(1-mach*mach);
        };
        const double original=historicalQ*historicalArea*legacy(historicalCd,historicalMach);
        const double corrected=historicalQ*historicalArea*
            HarrierProfileDrag::coefficient(historicalCd,sectionScale,historicalMach);
        windRequire(original < -127.e6 && corrected > 0 && corrected<100,
                    "Archived profile drag pole regression");
        const double attachedCd=.03;
        const double attachedMach=.32;
        const double legacyPositive=attachedCd/(1+attachedCd/sectionScale)/std::sqrt(1-attachedMach*attachedMach);
        windRequire(std::abs(HarrierProfileDrag::coefficient(attachedCd,sectionScale,attachedMach)-legacyPositive)<1.e-15,
                    "Attached positive-CL drag branch changed");
        for (double mach : {.89,.90,.91,.999,1.,1.1})
        {
            const auto cd=HarrierProfileDrag::coefficient(historicalCd,sectionScale,mach);
            windRequire(cd>0 && std::isfinite(cd) && cd<sectionScale/std::sqrt(.19),
                        "Unbounded high-subsonic profile drag");
        }
        for (double offset : {-1.e-4,-1.e-6,-1.e-8,0.,1.e-8,1.e-6,1.e-4})
        {
            const auto a=HarrierProfileDrag::coefficient(sectionScale+offset,sectionScale,historicalMach);
            const auto b=HarrierProfileDrag::coefficient(sectionScale-offset,sectionScale,historicalMach);
            windRequire(std::isfinite(a) && std::abs(a-b)<1.e-4,"Discontinuous profile drag near the old pole");
        }

        const bool detailed=!directory.isEmpty();
        const QDir out(directory);
        std::unique_ptr<ValidationTable> sweeps,singularity,timings;
        if (detailed)
        {
            sweeps=std::make_unique<ValidationTable>(out,"DragCoefficientSweep",
                "probe,alpha_input_deg,beta_input_deg,speed_input_mps,flap_detent,wind_mode,panel_id,group,area_m2,alpha_local_deg,beta_local_deg,speed_local_mps,q_pa,mach,raw_cl,raw_cd,raw_cm,legacy_denominator,cl,cd,cm,legacy_profile_n,profile_n,induced_drag_n,control_drag_n,air_relative_power_w,force_x_n,force_y_n,force_z_n,moment_x_nm,moment_y_nm,moment_z_nm,reconciliation_n,reconciliation_nm,chord_x,chord_y,chord_z,normal_x,normal_y,normal_z,relative_x_mps,relative_y_mps,relative_z_mps,position_x_m,position_y_m,position_z_m,actual_boundary_deg,chord_m");
            singularity=std::make_unique<ValidationTable>(out,"SingularityFineSweep",
                "offset_cd,section_scale,raw_cd,q_pa,area_m2,mach,legacy_denominator,legacy_profile_n,corrected_profile_n");
            for (double offset:{-1.e-3,-1.e-4,-1.e-6,-1.e-8,0.,1.e-8,1.e-6,1.e-4,1.e-3})
            {
                QStringList row;
                const double cd=sectionScale+offset;
                numbers(row,{offset,sectionScale,cd,historicalQ,historicalArea,historicalMach,1-cd/sectionScale,
                    historicalQ*historicalArea*legacy(cd,historicalMach),
                    historicalQ*historicalArea*HarrierProfileDrag::coefficient(cd,sectionScale,historicalMach)});
                singularity->row(row);
            }
        }
        int evaluations=0;
        HarrierBaselineBody body;
        const auto probe=[&](const char* kind,double alpha,double beta,double speed,int flap,int wind,bool panelAxes=false) {
            constexpr double h=300;
            body.seed(h,speed,0,0,25,flap==2?90.f:0.f,flap);
            body.capture.collectSections=true;
            body.requestFlowFrame();
            body.advance(0);
            const auto initial=body.flowFrame();
            windRequire(initial && initial->panels.size()>21,"Missing Harrier panel 21");
            const auto ref=initial->panels[21];
            windRequire(ref.group==int(ForceGroup::LeftWing) && (ref.position-Vector3D(-2.025,2.1767635,.4711052)).Magnitude()<.01,
                        "Harrier panel order no longer matches the archived defect");
            const auto a=radians*alpha,b=radians*beta;
            Vector3D velocity{speed*std::sin(b),-speed*std::sin(a)*std::cos(b),-speed*std::cos(a)*std::cos(b)};
            if (panelAxes)
                velocity=speed*(ref.chord*(std::cos(a)*std::cos(b))-ref.normal*(std::sin(a)*std::cos(b))+
                                (ref.chord^ref.normal).Unit()*std::sin(b));
            if (wind>=1 && wind<=6)
            {
                const std::array<Vector3D,6> winds{{{0,0,8},{0,0,-8},{8,0,0},{-8,0,0},{0,4,0},{0,-4,0}}};
                body.world.atmosphere().field().configure(uniformTestWind(winds[wind-1]),testOrigin,0);
            }
            if (wind==7)
            {
                auto settings=uniformTestWind({});
                settings.turbulenceRms=1;
                settings.seed=1701;
                body.world.atmosphere().field().configure(settings,testOrigin,0);
                body.setAngularVelocity(.06,-.08,.07);
                body.world.atmosphere().advance(4.);
            }
            if (wind==8)
            {
                for (auto* tail : {&body._left_tail_wing,&body._right_tail_wing})
                    tail->controlSurface0()->setDeflection(5);
                body._left_wing.element(0)->controlSurfaceN(0)->setDeflection(4);
                body._right_wing.element(0)->controlSurfaceN(0)->setDeflection(-4);
                body._vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(5);
            }
            body.setWorldFrame();
            body.setVelocity(QVRotate(body.getOrientation(),velocity));
            // Refresh the cached body-frame CG velocity before the force pass.
            body.GSRigidBody::update(0);
            body.requestFlowFrame();
            body.advance(0);
            const auto frame=body.flowFrame();
            const auto& samples=body.capture.sections;
            windRequire(frame && frame->panels.size()==samples.size(),"Harrier flow sample alignment");
            double error=0;
            for (std::size_t i=0;i<samples.size();++i)
            {
                const auto& p=frame->panels[i];
                const auto& originalPanel=samples[i];
                const auto expected=-p.relative.Unit()*originalPanel.profileDrag;
                const auto power=p.profileDrag*p.relative;
                error=std::max(error,(p.profileDrag-expected).Magnitude());
                windRequire(std::isfinite(p.cd) && std::isfinite(p.cl) && std::isfinite(p.cm) &&
                    finite(p.profileDrag) && finite(originalPanel.force) && finite(p.armMoment+p.intrinsic) &&
                    originalPanel.profileDrag>=0 && power<=1.e-8,"Harrier panel violated profile drag invariants");
                if (!sweeps || (i!=21 && wind!=8 && std::strcmp(kind,"panel_pole")!=0)) continue;
                const double oldDen=harrierLegacyDenominator(originalPanel);
                QStringList row{QString::fromLatin1(kind)};
                numbers(row,{alpha,beta,speed,double(flap),double(wind),double(i),double(p.group),p.area,p.aoa,p.beta,
                    p.relative.Magnitude(),p.q,originalPanel.mach,originalPanel.rawCl,originalPanel.rawCd,originalPanel.rawCm,
                    oldDen,p.cl,p.cd,p.cm,p.q*p.area*originalPanel.rawCd/oldDen*originalPanel.legacyPrandtlGlauert,
                    originalPanel.profileDrag,originalPanel.inducedDrag,originalPanel.controlDrag,power});
                vectorFields(row,originalPanel.force);
                vectorFields(row,p.armMoment+p.intrinsic);
                numbers(row,{frame->forceResidual.Magnitude(),frame->momentResidual.Magnitude()});
                vectorFields(row,p.chord); vectorFields(row,p.normal); vectorFields(row,p.relative); vectorFields(row,p.position);
                numbers(row,{p.deflection,originalPanel.panel->getChord()});
                sweeps->row(row);
            }
            windRequire(error<1.e-8,"Profile drag visualisation does not match the production component");
            ++evaluations;
            return std::pair{samples[21].profileDrag,samples[21].aoa};
        };
        const auto poleBefore=probe("panel_pole",-80.6851,0,2.8846573407240705,2,0,true);
        const auto pole=probe("panel_pole",-80.684928440074685,0,2.8846573407240705,2,0,true);
        const auto poleAfter=probe("panel_pole",-80.6847,0,2.8846573407240705,2,0,true);
        // Check the archived incidence on both sides. With the independent
        // flap polar the Stage 2 raw CD is no longer an input to that pole.
        constexpr double archivedIncidence=-80.684928440074685;
        windRequire(poleBefore.second<archivedIncidence && poleAfter.second>archivedIncidence &&
                    std::abs(pole.second-archivedIncidence)<1.e-4 &&
                    std::abs(poleBefore.first-poleAfter.first)<.01,
                    "Production forces were not continuous about the archived pole incidence");
        const double still=probe("low_speed",-80.684928440074685,0,0,2,0,true).first;
        const double slow=probe("low_speed",-80.684928440074685,0,.01,2,0,true).first;
        const double faster=probe("low_speed",-80.684928440074685,0,.1,2,0,true).first;
        windRequire(still==0 && slow>0 && std::abs(faster/slow-100)<.01,"Low-speed quadratic drag limit");
        if (detailed)
        {
            for (int flap=0;flap<3;++flap)
            {
                for (int a=-180;a<=180;a+=2) probe("incidence",a,0,40,flap,0);
                for (double speed:{0.,.01,.1,.5,1.,2.88,5.,10.,20.,40.,80.,120.,200.,250.})
                    for (double a:{-81.,-5.,0.,10.,70.,180.}) probe("speed",a,0,speed,flap,0);
            }
            for (int i=-100;i<=100;++i) probe("fine_zero",i*.02,0,70,1,0);
            for (double beta:{-80.,-25.,-.001,0.,.001,25.,80.})
                for (int wind=0;wind<=8;++wind) probe("wind_beta_controls",7,beta,40,1,wind);
            sweeps->finish();
            singularity->finish();
            sweeps.reset();

            using Clock=std::chrono::steady_clock;
            timings=std::make_unique<ValidationTable>(out,"EvaluationTiming","scenario,repeat,samples,force_step_ns,flow_snapshot_step_ns,compiled_profile_helper_ns,reference_legacy_helper_ns");
            for (int repeat=0;repeat<5;++repeat)
                for (const bool pole:{false,true})
                {
                    if (pole)
                        probe("timing_seed",-80.684928440074685,0,2.8846573407240705,2,0,true);
                    else
                        body.seed(300,100.,4.,0,25,0.f,0);
                    body.capture.collectSections=false;
                    constexpr int steps=250;
                    auto measure=[&](bool capture) {
                        const auto start=Clock::now();
                        for (int i=0;i<steps;++i)
                        {
                            if (capture) body.requestFlowFrame();
                            body.advance(0);
                        }
                        return std::chrono::duration<double,std::nano>(Clock::now()-start).count()/steps;
                    };
                    const auto bare=measure(false), snapshot=measure(true);
                    auto math=[&](bool revised) {
                        constexpr int count=100000;
                        volatile double accumulator=0;
                        const auto start=Clock::now();
                        for (int i=0;i<count;++i)
                        {
                            const auto cd=(pole?historicalCd:.03)+(i%33)*1.e-8;
                            accumulator+=revised?HarrierProfileDrag::coefficient(cd,sectionScale,historicalMach):legacy(cd,historicalMach);
                        }
                        return std::chrono::duration<double,std::nano>(Clock::now()-start).count()/count;
                    };
                    const auto fixed=math(true),reference=math(false);
                    QStringList row{pole?"former_pole":"conventional"};
                    numbers(row,{double(repeat),double(steps),bare,snapshot,fixed,reference});
                    timings->row(row);
                }
            timings->finish();
        }
        std::printf("Harrier profile drag: legacy %.9g N; revised %.9g N; %d production cases passed.\n",original,corrected,evaluations);
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier profile drag: %s\n",error.what());
        return 1;
    }
}
