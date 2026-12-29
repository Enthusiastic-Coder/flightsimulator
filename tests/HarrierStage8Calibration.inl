namespace
{
Vector3D transitionAeroMoment(const HarrierBaselineBody& body)
{
    Vector3D sum;
    for (auto group:{ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,ForceGroup::RightTail,ForceGroup::Fin})
        sum+=body.capture.snapshot.components[std::size_t(group)].wrench.moment;
    return sum;
}

void transitionAuthoritySamples(const QDir& directory)
{
    ValidationTable table(directory,"AuthorityEnvelope",
        "tas_m_s,nozzle_deg,mass_kg,height_m,power_pct,aoa_deg,flap_lever,axis,sign,q_pa,"
        "aero_dx_nm,aero_dy_nm,aero_dz_nm,reaction_x_nm,reaction_y_nm,reaction_z_nm,"
        "engine_n,main_n,vertical_force_n,budget_error_n,arm_error_nm");
    HarrierBaselineBody body;
    for (int condition=0;condition<4;++condition)
        for (double tas:{0.,15.,25.,35.,45.,49.9,50.,50.1,60.,80.,100.})
            for (float nozzle:{0.f,30.f,60.f,90.f,100.f})
            {
                const double mass=condition==2?8800:8000, height=condition==2?3000:300;
                const double power=condition==1?55:100, alpha=condition==3?8:0;
                const int flap=condition==3?2:0;
                const auto seed=[&] {
                    body.setMass(mass);
                    body.seed(height,tas,alpha,0,power,nozzle,flap);
                    body.controls(0,0,0);
                    body.hydraulics().update(1);
                    body.setReactionPilotInput({},false);
                };
                seed();
                harrierPropulsionSample(body,0);
                const auto neutral=transitionAeroMoment(body);
                for (int axis=0;axis<3;++axis)
                    for (float sign:{-1.f,1.f})
                    {
                        seed();
                        body.controls(axis==0?sign*5:0,axis==2?sign*5:0,axis==1?sign*5:0);
                        body.hydraulics().update(1);
                        harrierPropulsionSample(body,0);
                        const auto delta=transitionAeroMoment(body)-neutral;
                        const auto q=body.capture.snapshot.dynamicPressure;
                        seed();
                        body.setReactionPilotInput({axis==0?sign:0,axis==1?sign:0,axis==2?-sign:0},true);
                        const auto frame=harrierPropulsionSample(body,0);
                        const auto reaction=measureReaction(body,*frame);
                        const auto main=harrierNozzleMeasurement(*frame);
                        QStringList row;
                        numbers(row,{tas,nozzle,mass,height,power,alpha,double(flap),double(axis),sign,q});
                        vectorFields(row,delta);
                        vectorFields(row,reaction.moment);
                        numbers(row,{main.engineForce.Magnitude(),main.scalar,
                            QVRotate(frame->bodyToWorld,frame->totalForce)*frame->worldCG.Unit(),
                            reaction.budgetError,reaction.armError});
                        table.row(row);
                    }
            }
}

struct Stage8TransitionCase
{
    const char* name;
    double speed, height, mass, power, duration;
    float start, target, reverse;
    Vector3D wind;
    bool hover=false, gust=false, throttleOverride=false;
};
const Stage8TransitionCase stage8TransitionCases[]{
    {"Conventional",100,1000,8000,68,18,0,0,0,{}},
    {"ForwardToVTOL",65,1000,8000,87,25,0,90,90,{}},
    {"VTOLToForward",0,300,8000,87,20,90,0,0,{}},
    {"Intermediate",45,750,8000,87,20,0,55,55,{}},
    {"Reversal",37,750,8000,87,20,20,90,25,{}},
    {"Crosswind",37,750,8000,87,20,20,85,85,{8,0,0}},
    {"Headwind",37,750,8000,87,20,20,85,85,{0,0,8}},
    {"Tailwind",37,750,8000,87,20,20,85,85,{0,0,-8}},
    {"VerticalWind",37,750,8000,87,20,20,85,85,{0,3,0}},
    {"InsufficientThrust",0,3000,8800,100,20,90,90,90,{}},
    {"LongTransition",30,1500,8000,87,60,25,75,75,{}},
    {"GustTurbulence",37,750,8000,87,20,20,85,85,{3,0,0},false,true},
    {"HoverCapture",0,300,8000,87,20,90,90,90,{},true},
    {"HoverTooFast",22,500,8000,87,20,90,90,90,{},true},
    {"HoverNozzleTakeover",0,300,8000,87,20,90,55,90,{},true},
    {"HoverThrottleTakeover",0,300,8000,87,20,90,90,90,{},true,false,true}
};
void transitionTrajectories(const QDir& directory, bool enabled, const QDir* diagnostics=nullptr)
{
    std::unique_ptr<ValidationTable> supplemental;
    if (diagnostics)
        supplemental=std::make_unique<ValidationTable>(*diagnostics,"VerticalForceBalance",
            "case,hz,command_t_s,state_t_s,vertical_speed,main_up_n,reaction_up_n,aero_up_n,gravity_up_n,"
            "wheel_aero_up_n,contact_up_n,other_up_n,total_up_n,estimated_up_n,support_sample,budget_scale,budget_error_n,"
            "hover_ref,inner_captured,reference_error_x,reference_error_y,reference_error_z,"
            "request_x,request_y,request_z,allocated_x,allocated_y,allocated_z,"
            "estimated_delivery_x,estimated_delivery_y,estimated_delivery_z,"
            "reaction_mx,reaction_my,reaction_mz,main_mx,main_my,main_mz,aero_mx,aero_my,aero_mz");
    ValidationTable summary(directory,"DynamicTransitionSummary",
        "case,hz,status,time_s,height_m,tas_m_s,max_rate_rad_s,peak_moment_change_nm,"
        "min_vertical_margin_n,max_budget_error_n,maximum_nozzle_rate_deg_s,mode_changes,hover_steps,saturated_s");
    QDir telemetry(directory.filePath("Telemetry"));
    directory.mkpath("Telemetry");
    for (const auto& c:stage8TransitionCases)
        for (int hz:{30,60,120,240})
        {
            HarrierBaselineBody body;
            body.setMass(c.mass);
            auto wind=uniformTestWind(c.wind);
            if (c.gust)
            {
                wind.gust.peak={4,1,-2}; wind.gust.startSeconds=4; wind.gust.durationSeconds=5;
                wind.turbulenceRms=1.05; wind.seed=72551;
            }
            body.world.atmosphere().field().configure(wind,testOrigin,0);
            body.seed(c.height,c.speed,c.speed>0?4:0,0,c.power,c.start,0);
            auto& feeder=body._engineFG;
            feeder.transitionEnabled=enabled;
            if (c.hover)
            {
                feeder.assistanceMode=HarrierAssistance::Mode::Attitude;
                feeder.hoverSettings.mode=HarrierHover::Mode::Hover;
            }
            body.setReactionPilotInput({},true);
            ValidationTable trace(telemetry,QString("%1_%2").arg(c.name).arg(hz).toUtf8().constData(),
                "time_s,height_m,tas_m_s,ground_m_s,command_deg,nozzle_deg,nozzle_rate_deg_s,engine_n,"
                "pitch_deg,heading_deg,bank_deg,rate_x,rate_y,rate_z,moment_x,moment_y,moment_z,"
                "reaction_gate,main_n,reaction_n,vertical_margin_n,budget_error_n,pilot_pitch,pilot_yaw,pilot_roll,"
                "mode,hover_status,engagement,limited,q_pa,blend_x,blend_y,blend_z,"
                "aero_capacity_x,aero_capacity_y,aero_capacity_z,rc_capacity_x,rc_capacity_y,rc_capacity_z,"
                "target_elev_deg,target_rudder_deg,target_aileron_deg,actual_elev_deg,actual_rudder_deg,actual_aileron_deg,"
                "request_x,request_y,request_z,estimated_delivered_x,estimated_delivered_y,estimated_delivered_z,"
                "reaction_x,reaction_y,reaction_z,aero_x,aero_y,aero_z,throttle_command_pct,n1_pct,n2_pct");
            double time=0, maxRate=0, maxDelta=0, minMargin=1.e9, budgetError=0;
            Vector3D previous;
            const char* status="completed";
            double maxNozzleRate=0, saturated=0;
            int modeChanges=0, hoverSteps=0;
            auto lastMode=HarrierTransition::Mode::Off;
            for (int n=0;n<int(c.duration*hz);++n)
            {
                time=double(n)/hz;
                body.commandNozzle(time<2?c.start:time<5?c.target:c.reverse);
                if (c.throttleOverride && n==4*hz) body.setPower(float(c.power-8));
                const float pilot=c.hover?0.f:time>=3 && time<4?.22f:time>=5 && time<6?-.22f:0.f;
                body.controls(-pilot*15,pilot*6.25f,pilot*15);
                body.setReactionPilotInput({pilot,pilot,pilot},true);
                const auto frame=harrierPropulsionSample(body,1./hz);
                const auto main=harrierNozzleMeasurement(*frame);
                const auto reaction=measureReaction(body,*frame);
                const auto& state=body._engineFG.reactionState();
                const auto& transition=feeder.transitionState();
                const auto attitude=body.getEuler();
                const auto rates=body.angularVelocity();
                const double margin=QVRotate(frame->bodyToWorld,frame->totalForce)*frame->worldCG.Unit();
                maxRate=std::max(maxRate,rates.Magnitude());
                if (n) maxDelta=std::max(maxDelta,(frame->totalMoment-previous).Magnitude());
                previous=frame->totalMoment;
                minMargin=std::min(minMargin,margin);
                budgetError=std::max(budgetError,std::abs(reaction.budgetError));
                maxNozzleRate=std::max(maxNozzleRate,std::abs(double(body.actualNozzleRate())));
                if (transition.mode!=lastMode) { ++modeChanges; lastMode=transition.mode; }
                hoverSteps+=feeder.hoverState().activeMode!=HarrierHover::Mode::Off;
                if (transition.limited) saturated+=1./hz;
                if (n%(hz/30)==0)
                {
                    QStringList row;
                    numbers(row,{time,body.Height(),state.airspeed,body.velocityBody().Magnitude(),
                        body.commandedNozzleDegrees(),body.nozzleDegrees(),body.actualNozzleRate(),
                        body.engineState(false).thrustNewtons});
                    vectorFields(row,attitude); vectorFields(row,rates); vectorFields(row,frame->totalMoment);
                    numbers(row,{state.speedFactor*state.nozzleFactor,main.scalar,reaction.delivered,margin,
                                 reaction.budgetError,pilot,pilot,pilot});
                    row.push_back(HarrierTransition::modeLabel(transition.mode));
                    numbers(row,{double(feeder.hoverState().status),transition.engagement,
                                 double(transition.limited),transition.dynamicPressure});
                    vectorFields(row,transition.weight); vectorFields(row,transition.aerodynamic);
                    vectorFields(row,transition.reaction); vectorFields(row,body.transitionSurfaces(false));
                    vectorFields(row,body.transitionSurfaces(true)); vectorFields(row,transition.requested);
                    vectorFields(row,transition.delivered); vectorFields(row,reaction.moment);
                    vectorFields(row,transitionAeroMoment(body));
                    const auto engine=body.engineState(false);
                    numbers(row,{body.getPower(0),engine.n1,engine.n2});
                    trace.row(row);
                    if (supplemental)
                    {
                        const auto up=frame->worldCG.Unit();
                        const auto vertical=[&](const Vector3D& force) {
                            return QVRotate(frame->bodyToWorld,force)*up;
                        };
                        const auto& snapshot=body.capture.snapshot;
                        const auto gravity=load(snapshot,ForceGroup::Gravity).wrench.force;
                        const auto wheel=load(snapshot,ForceGroup::GearDrag).wrench.force;
                        const auto contact=load(snapshot,ForceGroup::Ground).wrench.force;
                        const auto aero=frame->aerodynamicForce-wheel;
                        const auto other=frame->totalForce-main.engineForce-aero-gravity-contact-wheel;
                        row={c.name};
                        numbers(row,{double(hz),time,time+1./hz,body.velocityBody()*body.toLocalFrame(up),
                            vertical(main.force),vertical(reaction.force),vertical(aero),vertical(gravity),
                            vertical(wheel),vertical(contact),vertical(other),margin,transition.verticalMargin,
                            double(state.supportSample),state.scale,reaction.budgetError,
                            double(feeder.hoverState().attitudeCommand),double(state.assistance.captured)});
                        vectorFields(row,state.assistance.error); vectorFields(row,transition.requested);
                        vectorFields(row,transition.allocated); vectorFields(row,transition.delivered);
                        vectorFields(row,reaction.moment); vectorFields(row,main.moment);
                        vectorFields(row,transitionAeroMoment(body));
                        supplemental->row(row);
                    }
                }
                if (!std::isfinite(margin) || !std::isfinite(rates.Magnitude())) { status="nonfinite"; break; }
                if (body.Height()<30) { status="ground buffer"; break; }
                if (std::abs(attitude.x)>70 || std::abs(attitude.z)>80 || rates.Magnitude()>3)
                { status="attitude or rate guard"; break; }
            }
            QStringList row{c.name,QString::number(hz),status};
            numbers(row,{time,body.Height(),body._engineFG.reactionState().airspeed,maxRate,maxDelta,minMargin,
                         budgetError,maxNozzleRate,double(modeChanges),double(hoverSteps),saturated});
            summary.row(row);
        }
}
}

int FlightCalibration::runHarrierStage8(const QString& path,bool enabled)
{
    try
    {
        QDir directory(path);
        windRequire(directory.mkpath("."),"Stage 8 output directory unavailable");
        transitionAuthoritySamples(directory);
        transitionTrajectories(directory,enabled);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 8: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierTransition()
{
    try
    {
        using HarrierTransition::allocate;
        for (double demand:{-5000.,-100.,0.,100.,5000.})
            for (double gain:{-120.,0.,120.})
                for (double rc:{0.,100.,500.})
                {
                    const auto axis=allocate(demand,gain,5.,rc);
                    windRequire(std::abs(axis.surface)<=5. && std::abs(axis.bleed)<=rc+1.e-9 &&
                        std::abs(axis.surface*gain+axis.bleed-axis.achievable)<1.e-9 &&
                        axis.achievable*demand>=0.,"Stage 8 signed split and capacity");
                }
        const auto negativeTravel=allocate(50.,30.,-1.,100.);
        const auto invalidGain=allocate(50.,std::numeric_limits<double>::quiet_NaN(),5.,100.);
        windRequire(negativeTravel.surface==0. && negativeTravel.bleed==50. &&
                    invalidGain.achievable==0.,"Stage 8 invalid input containment");
        HarrierBaselineBody body;
        for (double tas:{24.99,25.,25.01,49.99,50.,50.01})
        {
            seedReaction(body,300,tas,87,60,{});
            body._engineFG.transitionEnabled=true;
            body.setReactionPilotInput({.15f,.15f,.15f},true);
            const auto frame=harrierPropulsionSample(body,1./60.);
            measureReaction(body,*frame);
            const auto& transition=body._engineFG.transitionState();
            windRequire(transition.engagement>0 && finite(transition.allocated) &&
                        transition.dynamicPressure>0,"Stage 8 finite production allocation");
            windRequire(tas<50 || transition.reaction.Magnitude()==0,
                        "Stage 8 reaction capacity must follow airspeed");
        }
        body._engineFG.clearAssistanceForReplay();
        windRequire(body._engineFG.transitionState().engagement==0 &&
                    !body._engineFG.reactionState().enabled,"Stage 8 replay isolation");
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier transition test: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::timeHarrierTransition(const QString& path)
{
    try
    {
        QDir directory(path);
        windRequire(directory.mkpath("."),"Stage 8 timing directory unavailable");
        ValidationTable values(directory,"PhysicsTiming",
            "case,mode,repeat,sample,physics_us,authority_us,blend_us,attitude_us,reaction_us");
        ValidationTable observations(directory,"SnapshotTiming",
            "case,mode,repeat,sample,live_flow_snapshot_and_physics_us,tunnel_evaluation_us");
        using Clock=std::chrono::steady_clock;
        const auto elapsed=[](Clock::time_point start) {
            return std::chrono::duration<double,std::micro>(Clock::now()-start).count();
        };
        const char* names[]{"Conventional","Transition","Hover"};
        for (int type=0;type<3;++type)
        {
            for (int repeat=0;repeat<5;++repeat)
            {
                for (const bool enabled:{repeat%2!=0,repeat%2==0})
                {
                    HarrierBaselineBody body;
                    HarrierTransition::Timing timing;
                    const double speed=type==0?100.:type==1?35.:0.;
                    const float nozzle=type==0?0.f:type==1?65.f:90.f;
                    const double power=type==0?68.:87.;
                    body.setMass(8000);
                    body.seed(300,speed,0,0,power,nozzle,0);
                    auto& feeder=body._engineFG;
                    feeder.transitionEnabled=enabled;
                    if (type==2)
                    {
                        feeder.assistanceMode=HarrierAssistance::Mode::Attitude;
                        feeder.hoverSettings.mode=HarrierHover::Mode::Hover;
                    }
                    const auto position=body.position();
                    const auto orientation=body.getOrientation();
                    const auto velocity=QVRotate(orientation,Vector3D(0,0,-speed));
                    const auto restore=[&] {
                        body.setWorldFrame();
                        body.setPosition(position);
                        body.setOrientation(orientation);
                        body.setVelocity(velocity);
                        body.setAngularVelocity(0,0,0);
                        body.GSRigidBody::update(0);
                        body.controls(-1.f,1.f,.3f);
                        body.setReactionPilotInput(type==2?Vector3F{}:Vector3F{.067f,.02f,.16f},true);
                    };
                    for (int n=0;n<45;++n) { restore(); body.advance(1./60.); }
                    feeder.setTransitionTiming(&timing);
                    for (int sample=0;sample<300;++sample)
                    {
                        restore();
                        timing={};
                        const auto start=Clock::now();
                        body.advance(1./60.);
                        const double physics=elapsed(start);
                        QStringList row{names[type],enabled?"Enabled":"Disabled"};
                        numbers(row,{double(repeat),double(sample),physics,timing.authorityUs,timing.blendUs,
                                     timing.attitudeUs,timing.reactionUs});
                        values.row(row);
                    }
                    feeder.setTransitionTiming(nullptr);
                    AeroFlow::Condition condition;
                    condition.aircraft=AeroFlow::Aircraft::Harrier;
                    condition.height=300;
                    condition.speed=speed;
                    condition.nozzle=nozzle;
                    condition.throttle=power;
                    AeroFlow::Tunnel tunnel;
                    windRequire(bool(tunnel.evaluate(condition).frame),"Stage 8 timing tunnel initialisation");
                    for (int sample=0;sample<30;++sample)
                    {
                        restore();
                        auto start=Clock::now();
                        harrierPropulsionSample(body,1./60.);
                        const double snapshot=elapsed(start);
                        start=Clock::now();
                        windRequire(bool(tunnel.evaluate(condition).frame),"Stage 8 timing tunnel sample");
                        const double isolated=elapsed(start);
                        QStringList row{names[type],enabled?"Enabled":"Disabled"};
                        numbers(row,{double(repeat),double(sample),snapshot,isolated});
                        observations.row(row);
                    }
                }
            }
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier transition timing: %s\n",error.what());
        return 1;
    }
}
