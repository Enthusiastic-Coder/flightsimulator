namespace
{
using HarrierAssistance::Mode;
constexpr double stage6HoverPower=79.707419872283936;

struct AssistanceCase
{
    const char* name;
    Vector3D rates, pose;
    Vector3F pilot;
    double seconds=10, height=300, power=stage6HoverPower, speed=0;
    float nozzle=90;
    bool input=true, reverse=false, transition=false, switching=false, gust=false;
    Vector3D wind;
};

const AssistanceCase assistanceCases[]{
    {"OpenLoop",{}, {}, {},20,300,stage6HoverPower,0,90,false},
    {"PitchRate",{.08,0,0}}, {"RollRate",{0,0,.08}}, {"YawRate",{0,.08,0}},
    {"PitchRateNegative",{-.08,0,0}}, {"RollRateNegative",{0,0,-.08}}, {"YawRateNegative",{0,-.08,0}},
    {"Capture",{}, {6,27,-8}},
    {"PitchPulse",{}, {}, {.6,0,0}}, {"PitchPulseNegative",{}, {}, {-.6,0,0}},
    {"RollPulse",{}, {}, {0,0,.6}}, {"RollPulseNegative",{}, {}, {0,0,-.6}},
    {"YawPulse",{}, {}, {0,.6,0}}, {"YawPulseNegative",{}, {}, {0,-.6,0}},
    {"Combined",{.08,-.06,.1}, {5,30,-6},{1,1,1}},
    {"FullCombined",{}, {}, {1,1,1},8,300,100},
    {"SmallPulse",{}, {}, {.12,0,-.12}},
    {"Reversal",{}, {},{.8,.7,-.8},10,300,88,0,90,true,true},
    {"Idle",{}, {}, {.8,.8,.8},12,300,0},
    {"MarginLow",{}, {}, {.5,.5,.5},12,300,72},
    {"MarginHigh",{}, {}, {.5,.5,.5},12,300,90},
    {"Hold30",{}, {3,25,-2}, {},30,600,82},
    {"Hold60",{}, {3,25,-2}, {},60,600,84},
    {"Hold120",{}, {3,25,-2}, {},120,600,84},
    {"Crosswind",{.04,0,.03}, {},{},20,300,85,0,90,true,false,false,false,false,{8,0,0}},
    {"GustTurbulence",{.04,0,.03}, {},{},20,300,85,0,90,true,false,false,false,true,{4,0,0}},
    {"NozzleCycle",{}, {}, {.4,-.4,.4},12,600,90,0,0,true,false,true},
    {"Forward",{}, {}, {.5,.5,.5},6,600,85,60,0},
    {"Intermediate",{}, {}, {.5,.5,.5},6,600,85,25,45},
    {"SpeedGate",{}, {}, {.5,.5,.5},6,600,85,50.01},
    {"ModeInputReset",{}, {}, {.55,-.55,.55},12,600,88,0,90,true,false,false,true}
};

const char* assistanceName(Mode mode)
{
    switch (mode)
    {
        case Mode::Rate: return "Rate";
        case Mode::Attitude: return "Attitude";
        default: return "Stage5";
    }
}

void controllerUnitChecks()
{
    using namespace HarrierAssistance;
    const auto initial=rotation({.12,-.36,.25});
    const auto changed=initial*rotation({.03,0,0});
    const auto inverted=QuarternionD(-changed.n,-changed.v.x,-changed.v.y,-changed.v.z);
    windRequire((rotationError(initial,inverted)-Vector3D{.03,0,0}).Magnitude()<1.e-12,
                "Quaternion shortest-arc or antipodal equivalence");
    const auto headingA=rotation({0,179*radians,0});
    const auto headingB=rotation({0,-179*radians,0});
    windRequire(std::abs(rotationError(headingA,headingB).y-2*radians)<1.e-12,"Heading wrap");
    for (const int hz:{30,60,120,240})
    {
        Controller controller;
        const double dt=1./hz;
        const auto captured=controller.step(Mode::Attitude,true,true,initial,{},{},dt);
        windRequire(captured.captured && captured.error.Magnitude()<1.e-12 &&
                    captured.acceleration.Magnitude()<1.e-12,"Neutral attitude capture");
        for (int i=0;i<hz;++i) controller.step(Mode::Attitude,true,true,changed,{},{},dt);
        const auto displaced=controller.output();
        windRequire(displaced.acceleration.x<0 && displaced.blend>.999,"Attitude restoring command");
        const auto takeover=controller.step(Mode::Attitude,true,true,changed,{},{1,0,0},dt);
        windRequire(takeover.acceleration.x>0 && std::abs(takeover.error.x)<1.e-11,"Manual takeover");
        const auto recentre=controller.step(Mode::Attitude,true,true,changed,{},{},dt);
        windRequire(std::abs(recentre.error.x)<1.e-11,"Axis recapture");
        const auto lost=controller.step(Mode::Attitude,true,false,initial,{},{},dt);
        windRequire(!lost.captured && lost.error.Magnitude()<1.e-12,"Lost authority retained stale attitude");
        for (int i=0;i<hz;++i) controller.step(Mode::Stage5,false,true,changed,{},{},dt);
        windRequire(controller.output().blend==0 && controller.output().managementBlend==0,"Legacy mode settle");
    }
    windRequire(managedScale(1,100,200,1000,0,1000)==.7,"Managed scalar share");
    windRequire(managedScale(1,100,200,975,100,1000)==.25,"Vertical reserve with headroom");
    windRequire(managedScale(1,100,200,900,100,1000)==.16,"Infeasible vertical demand retains bounded recovery");
}

void runAssistanceCase(const QDir& out,ValidationTable& summary,HarrierBaselineBody& body,
                       const AssistanceCase& c,Mode mode,bool managed,int hz)
{
    auto& feeder=body._engineFG;
    feeder.assistanceMode=Mode::Stage5;
    seedReaction(body,c.height,c.speed,c.power,c.nozzle,c.rates,c.wind,true,c.gust);
    if (c.gust)
    {
        auto winds=uniformTestWind(c.wind);
        winds.seed=72551;
        winds.turbulenceRms=1.4;
        winds.gust.peak={4,2,-2};
        winds.gust.startSeconds=2;
        winds.gust.durationSeconds=5;
        body.world.atmosphere().field().configure(winds,testOrigin,0);
    }
    const auto initial=body.getOrientation()*MathSupport<double>::MakeQ(c.pose.x,c.pose.y,c.pose.z);
    body.setOrientation(initial);
    body.GSRigidBody::update(0);
    feeder.assistanceMode=mode;
    feeder.manageReactionBudget=managed;
    feeder.resetAssistance();
    const QString label=QString(c.name)+"_"+assistanceName(mode)+(managed?"_Managed":"")+
                        "_"+QString::number(hz);
    ValidationTable raw(out,label,
        "time_s,alt_m,tas_mps,actual_nozzle_deg,command_nozzle_deg,requested_mode,input_enabled,pilot_x,pilot_y,pilot_z,"
        "pitch_deg,bank_deg,heading_deg,rate_x,rate_y,rate_z,accel_x,accel_y,accel_z,initial_attitude_error_deg,"
        "hold_error_x,hold_error_y,hold_error_z,desired_rate_x,desired_rate_y,desired_rate_z,"
        "desired_mx,desired_my,desired_mz,achievable_mx,achievable_my,achievable_mz,actual_mx,actual_my,actual_mz,"
        "moment_deficit_x,moment_deficit_y,moment_deficit_z,engine_n,main_n,requested_n,delivered_n,"
        "weight_n,pre_propulsion_aero_up_n,propulsion_up_n,support_margin_n,vertical_speed_mps,vertical_accel_mps2,"
        "budget_error_n,force_error_n,moment_error_nm,arm_error_nm,"
        "scale,unmanaged_scale,support_limited,captured,blend,management_blend,ref_qw,ref_qx,ref_qy,ref_qz");
    const double dt=1./hz;
    double end=0, sat=0, reserveTime=0, captureTime=0, maxRate=0, maxAngle=0, peakLoad=0, impulse=0;
    double minSupport=0, maxBudget=0, maxForce=0, maxMoment=0, maxArm=0;
    double settling=-1, lastAbove=.0, supportIntegral=0, mainIntegral=0;
    Vector3D endRate;
    double endAngle=0;
    QString status="Completed";
    const int limit=int(c.seconds*hz);
    for (int n=0;n<limit;++n)
    {
        const double t=n*dt;
        if (c.transition && n==hz/2) body.commandNozzle(90);
        if (c.transition && n==3*hz) body.commandNozzle(15);
        if (c.transition && n==5*hz) body.commandNozzle(90);
        if (c.switching && n==2*hz) feeder.assistanceMode=Mode::Rate;
        if (c.switching && n==4*hz) feeder.assistanceMode=Mode::Stage5;
        if (c.switching && n==6*hz) feeder.assistanceMode=mode;
        if (c.switching && n==9*hz) feeder.resetAssistance();
        const auto pilot=t<1. ? c.pilot : c.reverse && t<2. ? -c.pilot : Vector3F{};
        const bool enabled=c.input && !(c.switching && n>=7*hz && n<8*hz);
        body.setReactionPilotInput(pilot,enabled);
        const auto priorRate=body.angularVelocity();
        const auto frame=harrierPropulsionSample(body,dt);
        const auto measure=measureReaction(body,*frame);
        const auto main=harrierNozzleMeasurement(*frame);
        const auto& r=feeder.reactionState();
        const auto& assist=r.assistance;
        const auto state=body.capture.snapshot;
        const auto worldUp=frame->worldCG.Unit();
        const double weight=body.getMass()*body.gravity().Magnitude();
        const double propulsionUp=QVRotate(frame->bodyToWorld,main.engineForce)*worldUp;
        const double verticalAcceleration=(QVRotate(frame->bodyToWorld,frame->totalForce)*worldUp)/body.getMass();
        const double verticalSpeed=QVRotate(body.getOrientation(),body.velocityBody())*worldUp;
        const double aeroUp=verticalAcceleration*body.getMass()+weight-propulsionUp;
        const double margin=verticalAcceleration*body.getMass();
        const double angle=HarrierAssistance::rotationError(initial,body.getOrientation()).Magnitude()/radians;
        end=t+dt;
        sat+=measure.requested>measure.delivered+.05 ? dt : 0.;
        reserveTime+=r.supportLimited ? dt : 0.;
        captureTime+=assist.captured ? dt : 0.;
        maxRate=std::max(maxRate,state.rates.Magnitude());
        maxAngle=std::max(maxAngle,angle);
        peakLoad=std::max(peakLoad,measure.delivered);
        impulse+=measure.delivered*dt;
        mainIntegral+=main.scalar*dt;
        supportIntegral+=(aeroUp+propulsionUp)*dt;
        minSupport=std::min(minSupport,margin);
        maxBudget=std::max(maxBudget,std::abs(measure.budgetError));
        maxForce=std::max(maxForce,measure.forceError);
        maxMoment=std::max(maxMoment,measure.momentError);
        maxArm=std::max(maxArm,measure.armError);
        endRate=state.rates;
        endAngle=angle;
        if (endRate.Magnitude()>.02) lastAbove=end;
        if (r.supportSample)
            windRequire((r.propulsionForce-main.engineForce).Magnitude()<.075 &&
                        (r.deliveredMoment-measure.moment).Magnitude()<.075,
                        "Assistance wrench disagrees with production propulsion");
        if (n%std::max(1,hz/20)==0 || n+1==limit)
        {
            QStringList row;
            numbers(row,{end,state.altitude,state.tas,body.nozzleDegrees(),body.nozzleCommand,double(feeder.assistanceMode),
                         double(enabled)});
            vectorFields(row,pilot.toDouble()); vectorFields(row,state.attitudeDeg); vectorFields(row,state.rates);
            vectorFields(row,(body.angularVelocity()-priorRate)/dt);
            numbers(row,{angle});
            vectorFields(row,assist.error); vectorFields(row,assist.commandedRate);
            vectorFields(row,r.requestedMoment); vectorFields(row,r.achievableMoment); vectorFields(row,measure.moment);
            vectorFields(row,r.requestedMoment-measure.moment);
            const auto& q=assist.reference;
            numbers(row,{body.engineState(false).thrustNewtons,main.scalar,measure.requested,measure.delivered,weight,
                         aeroUp,propulsionUp,margin,verticalSpeed,verticalAcceleration,measure.budgetError,
                         measure.forceError,measure.momentError,measure.armError,r.scale,r.normalScale,double(r.supportLimited),
                         double(assist.captured),assist.blend,assist.managementBlend,q.n,q.v.x,q.v.y,q.v.z});
            raw.row(row);
        }
        if (state.altitude<30) { status="Ground-clearance guard"; break; }
        if (std::abs(state.attitudeDeg.x)>70 || std::abs(state.attitudeDeg.y)>80) { status="Attitude guard"; break; }
        if (!finite(endRate) || endRate.Magnitude()>3.) { status="Angular-rate guard"; break; }
    }
    if (end-lastAbove>=.75) settling=lastAbove;
    QStringList row{c.name,assistanceName(mode),managed?"Managed":"Unmanaged",QString::number(hz),status,label+".csv"};
    numbers(row,{end,body.Height()-c.height,maxRate,endRate.Magnitude(),maxAngle,endAngle,settling,
                 peakLoad,impulse,sat,reserveTime,captureTime,minSupport,supportIntegral/end,mainIntegral/end,
                 maxBudget,maxForce,maxMoment,maxArm});
    summary.row(row);
}

void runStage6Batch(const QDir& root,bool quick)
{
    controllerUnitChecks();
    QDir().mkpath(root.filePath("Telemetry"));
    const QDir raw(root.filePath("Telemetry"));
    HarrierBaselineBody body;
    reactionActuatorsWarm(body);
    ValidationTable fixed(root,"FixedStateValidation",
        "case,mode,budget,mass_kg,throttle_pct,tas_mps,nozzle_deg,captured,request_n,delivered_n,main_n,engine_n,"
        "aero_up_n,propulsion_up_n,weight_n,estimated_margin_n,produced_margin_n,later_gear_up_n,requested_mx,requested_my,requested_mz,"
        "delivered_mx,delivered_my,delivered_mz,budget_error_n,force_error_n,moment_error_nm,arm_error_nm");
    const auto originalMass=body.getMass();
    for (const auto mode:{Mode::Stage5,Mode::Rate,Mode::Attitude})
        for (int scenario=0;scenario<7;++scenario)
        {
            const float mass=scenario==1?7000.f:scenario==2?8800.f:float(originalMass);
            const double power=scenario==3?0.:scenario==4?100.:stage6HoverPower;
            const double speed=scenario==5?50.01:0.;
            const float nozzle=scenario==6?0.f:90.f;
            const bool managed=scenario>=2;
            body.setMass(mass);
            seedReaction(body,300,speed,power,nozzle,{});
            auto& feeder=body._engineFG;
            feeder.assistanceMode=mode;
            feeder.manageReactionBudget=managed;
            feeder.resetAssistance();
            const auto attitude=body.getOrientation();
            const auto point=body.position();
            const auto velocity=QVRotate(attitude,body.velocityBody());
            const auto rates=scenario==0 ? Vector3D{} : Vector3D{.06,-.08,.07};
            const auto pilot=scenario==0 ? Vector3F{} : Vector3F{.7f,-.7f,.7f};
            body.setReactionPilotInput(pilot,true);
            std::shared_ptr<const AeroFlow::Frame> frame;
            for (int n=0;n<30;++n)
            {
                body.setWorldFrame();
                body.setOrientation(attitude);
                body.setPosition(point);
                body.setVelocity(velocity);
                body.setAngularVelocity(rates.x,rates.y,rates.z);
                body.GSRigidBody::update(0);
                frame=harrierPropulsionSample(body,1./60.);
            }
            const auto check=measureReaction(body,*frame);
            const auto nozzles=harrierNozzleMeasurement(*frame);
            const auto& r=feeder.reactionState();
            const auto up=frame->worldCG.Unit();
            const double producedMargin=QVRotate(frame->bodyToWorld,frame->totalForce)*up;
            const auto& components=body.capture.snapshot.components;
            const auto gearForce=components[std::size_t(ForceGroup::GearDrag)].wrench.force+
                                 components[std::size_t(ForceGroup::Ground)].wrench.force;
            const double gearUp=QVRotate(frame->bodyToWorld,gearForce)*up;
            if (mode!=Mode::Stage5)
            {
                windRequire(std::abs(r.aeroUp+r.propulsionUp-r.weight+gearUp-producedMargin)<.075,
                            "Projected support with later gear loads disagrees with production force");
                if (scenario==5 || scenario==6)
                    windRequire(!r.assistance.captured && check.delivered<.075,"Assistance ignored unavailable authority");
                if (scenario==0 && mode==Mode::Attitude)
                    windRequire(r.assistance.captured && check.delivered<.075,"Fixed neutral hold capture");
            }
            QStringList row{QString::number(scenario),assistanceName(mode),managed?"Managed":"Unmanaged"};
            numbers(row,{mass,power,speed,nozzle,double(r.assistance.captured),check.requested,check.delivered,
                         nozzles.scalar,body.engineState(false).thrustNewtons,r.aeroUp,r.propulsionUp,r.weight,
                         r.aeroUp+r.propulsionUp-r.weight,producedMargin,gearUp});
            vectorFields(row,r.requestedMoment); vectorFields(row,check.moment);
            numbers(row,{check.budgetError,check.forceError,check.momentError,check.armError});
            fixed.row(row);
        }
    fixed.finish();
    body.setMass(originalMass);
    ValidationTable summary(root,"HoverDynamicSummary",
        "case,mode,budget,hz,status,trace,elapsed_s,delta_alt_m,peak_rate_rad_s,end_rate_rad_s,peak_attitude_deg,end_attitude_deg,"
        "settling_to_0p02_s,peak_reaction_n,reaction_impulse_ns,saturation_s,reserve_s,capture_s,min_vertical_margin_n,"
        "mean_vertical_support_n,mean_main_n,max_budget_error_n,max_force_error_n,max_moment_error_nm,max_arm_error_nm");
    for (const auto& c:assistanceCases)
    {
        const QString name=c.name;
        if (quick && name!="OpenLoop" && name!="Capture" && name!="Combined") continue;
        runAssistanceCase(raw,summary,body,c,Mode::Stage5,false,60);
        if (!c.input) continue;
        runAssistanceCase(raw,summary,body,c,Mode::Rate,false,60);
        runAssistanceCase(raw,summary,body,c,Mode::Attitude,false,60);
        runAssistanceCase(raw,summary,body,c,Mode::Attitude,true,60);
        if (!quick && (name=="Capture" || name=="RollRate" || name=="Combined" || name=="Reversal"))
            for (const int hz:{30,120,240})
            {
                runAssistanceCase(raw,summary,body,c,Mode::Rate,false,hz);
                runAssistanceCase(raw,summary,body,c,Mode::Attitude,true,hz);
            }
    }
    summary.finish();
    if (quick) return;
    ValidationTable performance(root,"PerformanceComparison",
        "mode,repeat,live_integrated_us,integrated_with_snapshot_us,tunnel_us,controller_only_us,feeder_including_allocator_us");
    AeroFlow::Tunnel tunnel;
    AeroFlow::Condition input;
    input.aircraft=AeroFlow::Aircraft::Harrier; input.height=300; input.speed=0; input.nozzle=90; input.throttle=85;
    for (int i=0;i<7;++i)
        for (const auto mode:{Mode::Stage5,Mode::Rate,Mode::Attitude})
        {
            seedReaction(body,300,0,85,90,{});
            body._engineFG.assistanceMode=mode;
            body._engineFG.manageReactionBudget=true;
            body.setReactionPilotInput({.1f,.1f,.2f},true);
            const auto time=[](int count,const auto& action) {
                const auto start=std::chrono::steady_clock::now();
                for (int n=0;n<count;++n) action();
                return std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/count;
            };
            const double step=time(120,[&] { body.advance(1./240.); });
            const double sample=time(120,[&] { harrierPropulsionSample(body,1./240.); });
            const double isolated=time(60,[&] { windRequire(bool(tunnel.evaluate(input).frame),"Harrier tunnel unavailable"); });
            HarrierAssistance::Controller controller;
            double checksum=0.;
            const double controllerCost=mode==Mode::Stage5 ? 0. : time(4000,[&] {
                const auto& value=controller.step(mode,true,true,body.getOrientation(),body.angularVelocity(),
                                                  {.1,.1,-.2},1./240.);
                checksum+=value.acceleration.x;
            });
            windRequire(std::isfinite(checksum),"Invalid controller timing trajectory");
            const double feederCost=time(500,[&] {
                body.setForce({});
                body.setTorque({});
                static_cast<GSForceGenerator&>(body._engineFG).onApplyForce(&body,0);
            });
            QStringList row{assistanceName(mode)};
            numbers(row,{double(i),step,sample,isolated,controllerCost,feederCost});
            performance.row(row);
        }
}
}

int FlightCalibration::runHarrierStage6(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New Stage 6 directory required");
        runStage6Batch(QDir(directory),false);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 6: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierAssistance()
{
    try
    {
        QTemporaryDir directory;
        windRequire(directory.isValid(),"Harrier assistance test directory unavailable");
        runStage6Batch(QDir(directory.path()),true);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier assistance test: %s\n",error.what());
        return 1;
    }
}
