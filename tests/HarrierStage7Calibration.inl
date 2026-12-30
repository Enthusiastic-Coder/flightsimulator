namespace
{
void hoverAuthorityMatrix(const QDir& directory)
{
    HarrierBaselineBody body;
    const double authoredMass=body.getMass();
    std::vector<double> masses{7000,8000,8800};
    if (std::find(masses.begin(),masses.end(),authoredMass)==masses.end())
        masses.push_back(authoredMass);
    ValidationTable output(directory,"HoverAuthorityTests",
        "mass_kg,alt_m,lever_pct,nozzle_deg,pitch_deg,bank_deg,wind_x,wind_y,wind_z,managed,initial_rate_rad_s,"
        "engine_n,main_n,main_up_n,reaction_n,reaction_up_n,aerodynamic_up_n,support_n,weight_n,margin_n,"
        "requested_mx,requested_my,requested_mz,achievable_mx,achievable_my,achievable_mz,"
        "delivered_mx,delivered_my,delivered_mz,unmet_nm,force_x,force_y,force_z,total_mx,total_my,total_mz,"
        "budget_error_n,force_error_n,moment_error_nm,arm_error_nm");
    for (const auto mass:masses)
        for (const double height:{300.,1500.,3000.})
            for (const double throttle:{0.,stage6HoverPower,90.,100.})
                for (int condition=0;condition<5;++condition)
                    for (const bool managed:{false,true})
                    {
                        const float nozzle=condition==1?75.f:condition==2?100.f:90.f;
                        const double pitch=condition==1?8.:(condition==2?-8.:0.);
                        const double bank=condition==1?10.:0.;
                        const Vector3D wind=condition==3 ? Vector3D{8,2,0} :
                                            condition==4 ? Vector3D{-8,-2,0} : Vector3D{};
                        const auto rates=condition==0?Vector3D{}:Vector3D{.065,-.055,.085};
                        body.setMass(mass);
                        seedReaction(body,height,0,throttle,nozzle,rates,wind);
                        const auto pose=body.getOrientation()*MathSupport<double>::MakeQ(pitch,0,bank);
                        const auto position=body.position();
                        auto& feeder=body._engineFG;
                        feeder.assistanceMode=HarrierAssistance::Mode::Attitude;
                        feeder.manageReactionBudget=managed;
                        body.setReactionPilotInput({},true);
                        std::shared_ptr<const AeroFlow::Frame> frame;
                        for (int n=0;n<24;++n)
                        {
                            body.setWorldFrame();
                            body.setPosition(position);
                            body.setVelocity({});
                            body.setOrientation(pose);
                            body.setAngularVelocity(rates.x,rates.y,rates.z);
                            body.GSRigidBody::update(0);
                            frame=harrierPropulsionSample(body,1./60.);
                        }
                        const auto main=harrierNozzleMeasurement(*frame);
                        const auto reaction=measureReaction(body,*frame);
                        const auto& state=feeder.reactionState();
                        const auto up=frame->worldCG.Unit();
                        const auto vertical=[&](const Vector3D& force) {
                            return QVRotate(frame->bodyToWorld,force)*up;
                        };
                        const double weight=mass*body.gravity().Magnitude();
                        const double margin=vertical(frame->totalForce);
                        QStringList row;
                        numbers(row,{mass,height,throttle,nozzle,pitch,bank});
                        vectorFields(row,wind);
                        numbers(row,{double(managed),rates.Magnitude(),body.engineState(false).thrustNewtons,
                                     main.scalar,vertical(main.force),reaction.delivered,vertical(reaction.force),
                                     margin+weight-vertical(main.engineForce),margin+weight,weight,margin});
                        vectorFields(row,state.requestedMoment); vectorFields(row,state.achievableMoment);
                        vectorFields(row,reaction.moment);
                        numbers(row,{(state.requestedMoment-reaction.moment).Magnitude()});
                        vectorFields(row,frame->totalForce); vectorFields(row,frame->totalMoment);
                        numbers(row,{reaction.budgetError,reaction.forceError,reaction.momentError,reaction.armError});
                        output.row(row);
                    }
}

using HoverMode=HarrierHover::Mode;

struct HoverCase
{
    const char* name;
    HoverMode mode;
    double duration=24, height=300, mass=8000, power=stage6HoverPower;
    Vector3D velocity, wind; // Result of the seed in the local geographic frame.
    double target=0, descent=.5;
    bool driftOnly=false, gust=false;
};

const HoverCase hoverCases[]{
    {"VSZero",HoverMode::VerticalSpeed},
    {"VSClimb",HoverMode::VerticalSpeed,24,300,8000,stage6HoverPower,{}, {},.5},
    {"VSDescent",HoverMode::VerticalSpeed,24,300,8000,stage6HoverPower,{}, {},-.5},
    {"VSReverse",HoverMode::VerticalSpeed,28,300,8000,stage6HoverPower,{}, {},.7},
    {"VSDisturbance",HoverMode::VerticalSpeed,24,300,8000,stage6HoverPower,{0,-2,0}},
    {"VSSpool",HoverMode::VerticalSpeed,28,300,8000,35},
    {"AltitudeCapture",HoverMode::Altitude,30},
    {"AltitudeSmall",HoverMode::Altitude,32,300,8000,stage6HoverPower,{}, {},4},
    {"AltitudeLarge",HoverMode::Altitude,42,300,8000,stage6HoverPower,{}, {},12},
    {"AltitudeInsufficient",HoverMode::Altitude,28,3000,8800,100,{}, {},8},
    {"ForwardDrift",HoverMode::Hover,30,300,8000,stage6HoverPower,{0,0,-2},{},0,.5,true},
    {"LateralDrift",HoverMode::Hover,30,300,8000,stage6HoverPower,{2,0,0},{},0,.5,true},
    {"CombinedDrift",HoverMode::Hover,40,300,8000,stage6HoverPower,{1.6,0,-1.4}},
    {"PilotTranslate",HoverMode::Hover,45},
    {"Hover30",HoverMode::Hover,30},
    {"Hover60",HoverMode::Hover,60},
    {"Hover120",HoverMode::Hover,120},
    {"Crosswind",HoverMode::Hover,60,300,8000,stage6HoverPower,{}, {8,0,0}},
    {"Headwind",HoverMode::Hover,45,300,8000,stage6HoverPower,{}, {0,0,7}},
    {"Tailwind",HoverMode::Hover,45,300,8000,stage6HoverPower,{}, {0,0,-7}},
    {"GustTurbulence",HoverMode::Hover,60,300,8000,stage6HoverPower,{}, {3,0,0},0,.5,false,true},
    {"PositionDisturbance",HoverMode::Hover,45},
    {"CombinedAuthority",HoverMode::Hover,35,300,8800,90,{2,-1,-1}, {5,1,0},4},
    {"ManualThrottle",HoverMode::Altitude,18},
    {"ManualNozzle",HoverMode::Hover,23},
    {"FocusLoss",HoverMode::Hover,25},
    {"HoverReset",HoverMode::Hover,25},
    {"DescentArrest",HoverMode::VerticalSpeed,25,300,8000,stage6HoverPower,{}, {},-.5},
    {"Land025",HoverMode::Landing,45,7,8000,stage6HoverPower,{}, {},0,.25},
    {"Land050",HoverMode::Landing,35,7},
    {"Land100",HoverMode::Landing,28,7,8000,stage6HoverPower,{}, {},0,1.},
    {"LandLight",HoverMode::Landing,32,7,7000,75},
    {"LandHeavy",HoverMode::Landing,35,7,8800,88},
    {"LandCrosswind",HoverMode::Landing,35,7,8000,stage6HoverPower,{}, {6,0,0}},
    {"LandAbort",HoverMode::Landing,28,7},
    {"LandOverride",HoverMode::Landing,24,7},
    {"BounceStress",HoverMode::Landing,24,5,8000,68,{.4,-2.,0}},
    {"PartialContact",HoverMode::Landing,25,5,8000,stage6HoverPower,{0,-.7,0}},
    {"GroundInhibition",HoverMode::Hover,6,.2,8000,0}
};

bool named(const HoverCase& c,QStringView name)
{
    return name==QString::fromLatin1(c.name);
}

void hoverUnitChecks()
{
    using namespace HarrierHover;
    Controller controller;
    Settings settings;
    settings.mode=HoverMode::Hover;
    HarrierHover::Input in;
    in.pilotAvailable=true; in.manualThrottle=80; in.nozzle=in.nozzleCommand=90; in.altitude=300;
    in.mass=8000; in.gravity=9.80665; in.available=100000; in.upFraction=1.;
    in.up=in.mainDirection={0,1,0}; in.position={0,300,0};
    const auto inverse=[](double force){return std::clamp(force/1000.,0.,100.);};
    auto value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.altitudeCaptured && value.positionCaptured && value.altitudeTarget==300 &&
                value.positionError.Magnitude()==0 && value.activeMode==HoverMode::Hover,"Hover target capture");
    in.manualThrottle=72;
    value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.status==Status::Manual && !value.drivingThrottle && value.throttle==72,"Throttle override");
    controller.reset();
    in.nozzleCommand=65;
    value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.status==Status::Nozzle && !value.drivingThrottle,"Nozzle gate");
    in.nozzleCommand=90;
    settings.mode=HoverMode::Landing;
    settings.landingArmed=true;
    in.ground.valid=true; in.ground.clearance=8;
    value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.activeMode==HoverMode::Landing && value.verticalDemand<0,"Landing descent engagement");
    in.ground.contacts=1; in.ground.loads[0]=120;
    value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.status==Status::Touchdown && !value.attitudeCommand,"First loaded wheel disengagement");
    in.ground.contacts=0;
    value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.status==Status::Touchdown,"Touchdown latch survives contact loss");
    controller.reset();
    settings.mode=HoverMode::Hover;
    in.ground.contacts=1;
    value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.status==Status::Ground && !value.drivingThrottle,"Loaded-wheel inhibition");
    in.ground.contacts=0;
    value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.status==Status::Ground && !value.drivingThrottle,"Ground inhibit survives unloaded wheel");
    controller.reset();
    settings.mode=HoverMode::Altitude;
    settings.altitude=350;
    in.available=50000;
    for (int i=0;i<240;++i) value=controller.step(settings,in,1./60.,inverse);
    windRequire(value.status==Status::Limited && value.integrator==0.,"Thrust saturation anti-windup");
}

void runHoverCase(const QDir& raw,ValidationTable& summary,HarrierBaselineBody& body,
                  const HoverCase& c,int hz,bool legacy,ValidationTable* wheelAudit=nullptr,
                  bool nearSurfaceHover=false)
{
    struct LegacySamples
    {
        std::array<AeroWheelSpringForceGenerator*,4> wheels;
        std::array<SpringModel::LegacyLoadSample,4> samples{};
        ~LegacySamples() { for (auto* wheel:wheels) wheel->spring().setLegacyLoadSample(nullptr); }
    } loads{body.wheels()};
    if (wheelAudit)
        for (std::size_t i=0;i<loads.wheels.size();++i)
            loads.wheels[i]->spring().setLegacyLoadSample(&loads.samples[i]);
    using namespace HarrierHover;
    auto& engine=body._engineFG;
    body.setMass(c.mass);
    engine.hoverSettings={};
    engine.assistanceMode=HarrierAssistance::Mode::Attitude;
    engine.manageReactionBudget=true;
    seedReaction(body,c.height,0,c.power,90,{});
    auto wind=uniformTestWind(c.wind);
    if (c.gust)
    {
        wind.gust.peak={4,1,-2}; wind.gust.startSeconds=12; wind.gust.durationSeconds=6;
        wind.turbulenceRms=1.05; wind.seed=72551;
    }
    body.world.atmosphere().field().configure(wind,testOrigin,0);
    const auto startOrientation=body.getOrientation();
    const auto start=body.position();
    body.setWorldFrame();
    body.setVelocity(QVRotate(body.getGPSLocation().makeQOrientation(),c.velocity));
    if (named(c,u"PartialContact"))
        body.setOrientation(startOrientation*MathSupport<double>::MakeQ(3,0,5));
    body.GSRigidBody::update(0);
    body.steadyPower(c.power);
    engine.hoverSettings.mode=legacy?HoverMode::Off:c.mode;
    engine.hoverSettings.positionHold=!c.driftOnly;
    engine.hoverSettings.landingArmed=true;
    engine.hoverSettings.descentSpeed=c.descent;
    if (c.mode==HoverMode::VerticalSpeed) engine.hoverSettings.verticalSpeed=c.target;
    if ((c.mode==HoverMode::Altitude || c.mode==HoverMode::Hover) && c.target)
        engine.hoverSettings.altitude=c.height+c.target;
    const QString trace=QString::fromLatin1(c.name)+(legacy?"_Stage6_":"_Stage7_")+QString::number(hz);
    ValidationTable data(raw,trace,
        "time_s,alt_m,clearance_m,vertical_mps,vertical_demand_mps,altitude_target_m,altitude_error_m,"
        "drift_m,horizontal_speed_mps,position_error_m,desired_ground_speed_mps,pitch_deg,bank_deg,heading_deg,"
        "attitude_error_deg,peak_axis_rate_rad_s,tas_mps,manual_lever_pct,effective_lever_pct,n1_pct,n2_pct,actual_nozzle_deg,"
        "engine_n,main_n,reaction_n,requested_reaction_n,weight_n,produced_support_n,margin_n,class_status,active_mode,"
        "contact_count,load_nose_n,load_middle_n,load_left_n,load_right_n,integrator_mps2,budget_residual_n");
    const double dt=1./hz;
    double elapsed=0, lastAlt=0,lastVS=0, drift=0, peakAlt=0,peakVS=0,maxRate=0,peakAttitude=0;
    double errorAlt2=0,errorVS2=0,errorPos2=0, minMargin=0, minMain=1.e9, maxBudgetError=0;
    double sumLever=0, reactionImpulse=0, saturated=0, firstContact=-1,touchdownVS=0,touchdownX=0;
    double touchdownPitch=0,touchdownBank=0, lastOutside=0;
    double peakLoad=0;
    int tail=0, lastContacts=0, finalContacts=0, bounce=0;
    bool contactLatched=false, captured=false, manual=false;
    QString contactSequence, result="Completed";
    for (int i=0;i<int(c.duration*hz);++i)
    {
        const double t=i*dt;
        if (!legacy && i==8*hz && (named(c,u"VSReverse") || named(c,u"DescentArrest")))
            engine.hoverSettings.verticalSpeed=named(c,u"VSReverse")?-.5:0.;
        if (i==5*hz && (named(c,u"ManualThrottle") || named(c,u"LandOverride")))
            body.setPower(65);
        if (i==5*hz && named(c,u"ManualNozzle")) body.commandNozzle(65);
        if (i==10*hz && named(c,u"ManualNozzle")) body.commandNozzle(90);
        if (!legacy && i==5*hz && named(c,u"LandAbort"))
        {
            engine.hoverSettings.mode=HoverMode::Hover;
            engine.hoverSettings.altitude=body.Height()+1.;
        }
        if (!legacy && i==5*hz && named(c,u"HoverReset")) engine.suspendHover();
        if (i==7*hz && named(c,u"PositionDisturbance"))
        {
            // Prescribed velocity perturbation in the isolated test rig.
            const auto worldVelocity=QVRotate(body.getOrientation(),body.velocityBody());
            body.setWorldFrame();
            body.setVelocity(worldVelocity+QVRotate(body.getGPSLocation().makeQOrientation(),Vector3D(1.8,0,1.2)));
            body.GSRigidBody::update(0);
        }
        Vector3F pilot;
        if (named(c,u"PilotTranslate") && t>=4. && t<9.) pilot={.65f,0,.45f};
        if (named(c,u"PilotTranslate") && t>=9. && t<12.) pilot={-.45f,0,-.3f};
        if (named(c,u"CombinedAuthority") && t>=3. && t<5.) pilot={.7f,.6f,.6f};
        if (named(c,u"PartialContact") && t<.6) pilot={0,0,.23f};
        body.setReactionPilotInput(pilot,!(named(c,u"FocusLoss") && t>=6. && t<8.));
        const auto frame=harrierPropulsionSample(body,dt);
        const auto reaction=measureReaction(body,*frame);
        const auto main=harrierNozzleMeasurement(*frame);
        const auto& assist=engine.hoverState();
        const auto state=body.capture.snapshot;
        const auto ground=body.hoverGroundState();
        const auto up=frame->worldCG.Unit();
        const auto velocity=QVRotate(body.getOrientation(),body.velocityBody());
        const double vertical=velocity*up;
        const double horiz=horizontal(velocity,up).Magnitude();
        const double margin=QVRotate(frame->bodyToWorld,frame->totalForce)*up;
        const double weight=c.mass*body.gravity().Magnitude();
        const double target=assist.altitudeCaptured?assist.altitudeTarget:c.height+c.target;
        const double altError=state.altitude-target;
        const double demand=legacy && c.mode==HoverMode::VerticalSpeed?c.target:assist.verticalDemand;
        const double velocityError=vertical-demand;
        const double posError=assist.positionCaptured?assist.positionError.Magnitude():horizontal(body.position()-start,up).Magnitude();
        const double attitudeError=HarrierAssistance::rotationError(assist.attitudeCommand?assist.reference:startOrientation,
                                                                   body.getOrientation()).Magnitude()/radians;
        const auto spool=body.engineState(false);
        elapsed=t+dt;
        lastAlt=altError; lastVS=velocityError;
        drift=horizontal(body.position()-start,up).Magnitude();
        peakAlt=std::max(peakAlt,std::abs(altError)); peakVS=std::max(peakVS,std::abs(vertical));
        maxRate=std::max(maxRate,state.rates.Magnitude()); peakAttitude=std::max(peakAttitude,attitudeError);
        minMain=std::min(minMain,main.scalar); minMargin=std::min(minMargin,margin);
        maxBudgetError=std::max(maxBudgetError,std::abs(reaction.budgetError));
        sumLever+=spool.throttlePercent*dt;
        reactionImpulse+=reaction.delivered*dt;
        if (reaction.requested>reaction.delivered+.05 || assist.status==Status::Limited) saturated+=dt;
        if (t>=c.duration-10)
        {
            ++tail; errorAlt2+=altError*altError; errorVS2+=velocityError*velocityError; errorPos2+=posError*posError;
        }
        if (std::abs(velocityError)>.25) lastOutside=elapsed;
        captured=captured || assist.altitudeCaptured || assist.positionCaptured;
        contactLatched=contactLatched || assist.status==Status::Touchdown;
        manual=manual || assist.status==Status::Manual;
        finalContacts=ground.contacts;
        if (ground.contacts!=lastContacts)
        {
            contactSequence+=QString("%1s=%2 ").arg(elapsed,0,'f',3).arg(ground.contacts);
            if (ground.contacts==0 && firstContact>=0) ++bounce;
            lastContacts=ground.contacts;
        }
        if (ground.contacts>0 && firstContact<0)
        {
            firstContact=elapsed; touchdownVS=vertical; touchdownX=horiz;
            touchdownPitch=state.attitudeDeg.x; touchdownBank=state.attitudeDeg.y;
        }
        for (const auto wheel:ground.loads) peakLoad=std::max(peakLoad,wheel);
        if (wheelAudit)
        {
            for (std::size_t n=0;n<loads.wheels.size();++n)
            {
                auto& wheel=*loads.wheels[n];
                auto& spring=wheel.spring();
                const auto& record=loads.samples[n];
                const auto& contact=spring.aircraftContact();
                const auto normal=QVRotate(~body.getGroundOrientation(),
                    QVRotate(spring.getHeightData().qNormal().toDouble(),Vector3D(0,1,0)));
                const bool calibrated=spring.usesAircraftWheelContact();
                const double clearance=spring.getHeightData().Height()+(calibrated?AircraftWheel::legacyHeightBias:0.);
                const auto point=calibrated?spring.aircraftPatch(wheel.getContactPoint(),clearance,normal):
                    wheel.getContactPoint();
                const auto force=ground.loads[n]>0?spring.getBodyForce():Vector3D{};
                QStringList row{c.name};
                numbers(row,{double(hz),elapsed,double(n),double(calibrated),record.step,clearance,
                    calibrated?contact.compression:record.compression,calibrated?contact.compressionRate:record.rate,
                    calibrated?contact.spring:record.spring,calibrated?contact.damper:record.damper,
                    calibrated?contact.bumpStop:record.strutStop,record.bodyStop,ground.loads[n],
                    contact.longitudinal,contact.lateral,spring.separatorDistance(),vertical,body.Height()});
                vectorFields(row,normal); vectorFields(row,spring.getVelocityBody());
                vectorFields(row,force); vectorFields(row,(point-body.cg())^force);
                vectorFields(row,body.angularVelocity());
                wheelAudit->row(row);
            }
        }
        if (i%std::max(1,int(std::round(hz/20.)))==0 || ground.contacts>0)
        {
            QStringList row;
            numbers(row,{elapsed,state.altitude,ground.valid?ground.clearance:0,vertical,demand,target,
                         altError,drift,horiz,posError,assist.velocityDemand.Magnitude()});
            vectorFields(row,state.attitudeDeg);
            numbers(row,{attitudeError,state.rates.Magnitude(),state.tas,body.getPower(0),spool.throttlePercent,
                         spool.n1,spool.n2,body.nozzleDegrees(),spool.thrustNewtons,main.scalar,reaction.delivered,
                         reaction.requested,weight,weight+margin,margin,double(assist.status),double(assist.activeMode),
                         double(ground.contacts),ground.loads[0],ground.loads[1],ground.loads[2],ground.loads[3],
                         assist.integrator,reaction.budgetError});
            data.row(row);
        }
        if (std::abs(state.attitudeDeg.x)>70 || std::abs(state.attitudeDeg.y)>80)
        { result="Attitude guard"; break; }
        if (!finite(state.rates) || state.rates.Magnitude()>3.)
        { result="Angular-rate guard"; break; }
        if ((c.mode!=HoverMode::Landing && !named(c,u"GroundInhibition") &&
            state.altitude<(nearSurfaceHover?1.:30.)) ||
            (ground.valid && ground.clearance< -1.6))
        { result="Ground-clearance guard"; break; }
    }
    const auto rms=[tail](double square) { return tail?std::sqrt(square/tail):-1.; };
    const bool complete=result=="Completed";
    const bool attitude=complete && peakAttitude<=5.;
    const bool altitude=complete && std::abs(lastAlt)<=1.5 && rms(errorAlt2)>=0 && rms(errorAlt2)<=2.;
    const bool position=complete && drift<=5. && rms(errorPos2)>=0 && rms(errorPos2)<=5.;
    const bool speed=complete && rms(errorVS2)>=0 && rms(errorVS2)<=.25;
    const bool landing=complete && firstContact>=0 && finalContacts>=2 && touchdownVS>=-.9 && touchdownX<=1. &&
                       std::abs(touchdownPitch)<=8. && std::abs(touchdownBank)<=8.;
    QStringList row{c.name,legacy?"Stage6":"Stage7",QString::number(hz),result,trace+".csv",contactSequence.trimmed()};
    numbers(row,{elapsed,lastAlt,peakAlt,rms(errorAlt2),lastVS,peakVS,rms(errorVS2),drift,rms(errorPos2),peakAttitude,
                 maxRate,elapsed-lastOutside>=1?lastOutside:-1.,sumLever,reactionImpulse,minMain,minMargin,saturated,
                 firstContact,touchdownVS,touchdownX,touchdownPitch,touchdownBank,peakLoad,double(finalContacts),
                 double(bounce),double(contactLatched),double(captured),double(manual),maxBudgetError,
                 double(attitude),double(altitude),double(position),double(speed),double(landing)});
    summary.row(row);
}

void hoverBatch(const QDir& directory,bool quick)
{
    hoverUnitChecks();
    QDir().mkpath(directory.filePath("Telemetry"));
    HarrierBaselineBody body;
    reactionActuatorsWarm(body);
    ValidationTable output(directory,"HoverDynamicSummary",
        "case,version,hz,outcome,trace,contact_sequence,seconds,final_alt_error_m,peak_alt_error_m,rms_alt_error_m,"
        "final_vs_error_mps,peak_vs_mps,rms_vs_error_mps,drift_m,rms_position_error_m,peak_attitude_error_deg,"
        "peak_rate_rad_s,vs_settling_s,lever_effort_pct_s,reaction_impulse_ns,minimum_main_n,minimum_margin_n,"
        "saturation_s,first_touchdown_s,touchdown_vs_mps,touchdown_horizontal_mps,touchdown_pitch_deg,touchdown_bank_deg,"
        "peak_wheel_load_n,end_contacts,bounces,latch_seen,capture_seen,manual_seen,max_budget_residual_n,"
        "attitude_pass,altitude_pass,position_pass,vertical_speed_pass,touchdown_pass");
    for (const auto& c:hoverCases)
    {
        if (quick && !named(c,u"AltitudeCapture") && !named(c,u"Land050") && !named(c,u"ManualThrottle"))
            continue;
        runHoverCase(QDir(directory.filePath("Telemetry")),output,body,c,60,false);
        if (quick) continue;
        runHoverCase(QDir(directory.filePath("Telemetry")),output,body,c,60,true);
        if (named(c,u"VSZero") || named(c,u"AltitudeCapture") || named(c,u"CombinedDrift") || named(c,u"Land050"))
            for (const int hz:{30,120,240})
                runHoverCase(QDir(directory.filePath("Telemetry")),output,body,c,hz,false);
    }
    output.finish();
    if (quick) return;
    ValidationTable performance(directory,"PerformanceComparison",
        "mode,repeat,physics_step_us,physics_and_snapshot_us,tunnel_us,outer_controller_us");
    AeroFlow::Tunnel tunnel;
    AeroFlow::Condition tunnelInput;
    tunnelInput.aircraft=AeroFlow::Aircraft::Harrier;
    tunnelInput.height=300; tunnelInput.speed=0; tunnelInput.nozzle=90; tunnelInput.throttle=85;
    const auto time=[](int count,const auto& action) {
        const auto start=std::chrono::steady_clock::now();
        for (int i=0;i<count;++i) action();
        return std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/count;
    };
    for (int repeat=0;repeat<7;++repeat)
        for (const auto mode:{HoverMode::Off,HoverMode::VerticalSpeed,HoverMode::Hover})
        {
            body.setMass(8000);
            seedReaction(body,300,0,82,90,{});
            body._engineFG.hoverSettings={};
            body._engineFG.hoverSettings.mode=mode;
            body.setReactionPilotInput({},true);
            const double physics=time(120,[&] {body.advance(1./60.);});
            const double snapshot=time(120,[&] {harrierPropulsionSample(body,1./60.);});
            const double isolated=time(40,[&] {windRequire(bool(tunnel.evaluate(tunnelInput).frame),"Hover tunnel sample");});
            HarrierHover::Input in;
            HarrierHover::Settings settings;
            HarrierHover::Controller controller;
            settings.mode=mode;
            in.pilotAvailable=true; in.manualThrottle=82; in.nozzle=in.nozzleCommand=90;
            in.altitude=300; in.mass=8000; in.gravity=9.80665; in.available=100000; in.upFraction=1.;
            in.mainDirection=in.up={0,1,0}; in.position={0,300,0};
            double checksum=0;
            const double outer=mode==HoverMode::Off?0.:time(4000,[&] {
                in.position.x+=.001;
                checksum+=controller.step(settings,in,1./60.,[](double force) {return force*.001;}).throttle;
            });
            windRequire(std::isfinite(checksum),"Invalid hover timing result");
            QStringList row{mode==HoverMode::Off?"Stage6":mode==HoverMode::VerticalSpeed?"Vertical":"Horizontal"};
            numbers(row,{double(repeat),physics,snapshot,isolated,outer});
            performance.row(row);
        }
}
}

int FlightCalibration::runHarrierHoverAuthority(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New hover authority directory required");
        hoverAuthorityMatrix(QDir(directory));
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier hover authority: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::runHarrierStage7(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New Stage 7 directory required");
        hoverBatch(QDir(directory),false);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 7: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierHover()
{
    try
    {
        QTemporaryDir directory;
        windRequire(directory.isValid(),"Harrier hover test directory unavailable");
        hoverBatch(QDir(directory.path()),true);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier hover test: %s\n",error.what());
        return 1;
    }
}
