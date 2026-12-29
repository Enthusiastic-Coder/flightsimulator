namespace
{
constexpr const char* harrierReactionNames[]{"Left wing","Right wing","Front pitch","Rear pitch","Rear yaw"};

auto reactionElements(HarrierBaselineBody& body)
{
    return std::array{&body._leftWingBleed,&body._rightWingBleed,&body._frontPitchBleed,
                      &body._rearPitchBleed,&body._rearYawBleed};
}

struct ReactionMeasurement
{
    Vector3D force,moment;
    double requested=0,delivered=0,budgetError=0,forceError=0,momentError=0,armError=0;
};

ReactionMeasurement measureReaction(HarrierBaselineBody& body,const AeroFlow::Frame& frame)
{
    ReactionMeasurement r;
    const auto nozzles=harrierNozzleMeasurement(frame);
    for (const auto* element:reactionElements(body))
    {
        const auto& load=element->reactionLoad();
        r.requested+=std::abs(load.requested);
        r.delivered+=std::abs(load.delivered);
        r.force+=load.force;
        r.moment+=load.moment;
        r.armError=std::max(r.armError,(load.moment-((element->getContactPoint()-body.cg())^load.force)).Magnitude());
    }
    r.budgetError=r.delivered+nozzles.scalar-body.engineState(false).thrustNewtons;
    r.forceError=(r.force+nozzles.force-nozzles.engineForce).Magnitude();
    r.momentError=(r.moment+nozzles.moment-nozzles.engineMoment).Magnitude();
    windRequire(finite(r.force) && finite(r.moment) && std::abs(r.budgetError)<.075 &&
                r.forceError<.075 && r.momentError<.075 && r.armError<1.e-7,"Reaction wrench and engine budget failed reconciliation");
    return r;
}

void seedReaction(HarrierBaselineBody& body,double height,double speed,double power,float nozzle,
                  const Vector3D& rates,Vector3D wind={},bool matchAirspeed=false,bool turbulence=false)
{
    body.setReactionPilotInput({},false);
    auto settings=uniformTestWind(wind);
    if (turbulence) { settings.seed=72551; settings.turbulenceRms=1.4; }
    body.world.atmosphere().field().configure(settings,testOrigin,0);
    body.seed(height,speed,0,0,power,nozzle,nozzle>=60?2:0);
    if (matchAirspeed)
    {
        body.setWorldFrame();
        body.setVelocity(body.velocity()+body.world.atmosphere().windVelocityWorld(body.position()));
    }
    body.setAngularVelocity(rates.x,rates.y,rates.z);
    body.GSRigidBody::update(0);
    body.steadyPower(power);
}

struct ReactionCase
{
    const char* name;
    Vector3F pilot;
    Vector3D rates;
    float nozzle=90;
    double airspeed=0,throttle=79.707419872283936,height=300;
    Vector3D wind;
    bool matchAirspeed=false,turbulence=false,enabled=true;
    float transition=-1,reverse=-1;
    double pulse=1;
};

const ReactionCase reactionCases[]{
    {"OpenLoop",{}, {},90,0,79.707419872283936,300,{},false,false,false},
    {"PitchPositive",{1,0,0},{}},{"PitchNegative",{-1,0,0},{}},
    {"RollPositive",{0,0,1},{}},{"RollNegative",{0,0,-1},{}},
    {"YawPositive",{0,1,0},{}},{"YawNegative",{0,-1,0},{}},
    {"NeutralPitch",{}, {.06,0,0}},{"NeutralPitchNegative",{}, {-.06,0,0}},
    {"NeutralRoll",{}, {0,0,.06}},{"NeutralRollNegative",{}, {0,0,-.06}},
    {"NeutralYaw",{}, {0,.06,0}},{"NeutralYawNegative",{}, {0,-.06,0}},
    {"NeutralCombined",{}, {.06,-.08,.07}},
    {"Combined",{1,1,1},{}},{"CombinedOpposite",{-1,-1,-1},{}},
    {"IdleSaturated",{1,1,1},{},90,0,0},
    {"Partial",{.25,.25,.25},{},45},
    {"IntermediateSpeed",{.5,.5,.5},{},60,30},
    {"SpeedBelowGate",{1,1,1},{},90,49.99},
    {"SpeedAboveGate",{1,1,1},{},90,50.01},
    {"NearGround",{1,1,1},{},90,0,83,50},
    {"HighAltitude",{1,1,1},{},90,0,83,1500},
    {"Crosswind",{.5,.5,.5},{},90,0,79.707419872283936,300,{12,0,0}},
    {"SameAirspeedBase",{.5,.5,.5},{},90,30,79.707419872283936,300,{},true},
    {"SameAirspeedTailwind",{.5,.5,.5},{},90,30,79.707419872283936,300,{0,0,-25},true},
    {"SameAirspeedHeadwind",{.5,.5,.5},{},90,30,79.707419872283936,300,{0,0,25},true},
    {"Turbulence",{.5,.5,.5},{},90,0,79.707419872283936,300,{},false,true},
    {"Deploy",{.4,.4,.4},{},0,0,79.707419872283936,300,{},false,false,true,90},
    {"Retract",{.4,.4,.4},{},90,0,79.707419872283936,300,{},false,false,true,0},
    {"Reversal",{.4,.4,.4},{},0,0,79.707419872283936,300,{},false,false,true,90,15}
};

void reactionActuatorsWarm(HarrierBaselineBody& body)
{
    seedReaction(body,300,0,80,90,{});
    // Only primes authored legacy orientations. Every measured case is reset
    // to its prescribed pose, speed, spool state and atmospheric field.
    harrierPropulsionSample(body,2.);
}

void recordReactionDynamic(const QDir& out,ValidationTable& summary,HarrierBaselineBody& body,
                           const ReactionCase& c,int hz)
{
    seedReaction(body,c.height,c.airspeed,c.throttle,c.nozzle,c.rates,c.wind,c.matchAirspeed,c.turbulence);
    ValidationTable raw(out,QString(c.name)+"_"+QString::number(hz),
        "t_s,alt_m,tas_mps,ground_speed_mps,actual_nozzle_deg,command_nozzle_deg,pilot_pitch,pilot_yaw,pilot_roll,omega_x,omega_y,omega_z,accel_x,accel_y,accel_z,pitch_deg,roll_deg,heading_deg,lever_pct,n1_pct,engine_output_n,main_output_n,requested_n,delivered_n,force_x,force_y,force_z,moment_x,moment_y,moment_z,impulse_x,impulse_y,impulse_z,angular_impulse_x,angular_impulse_y,angular_impulse_z,net_fx,net_fy,net_fz,net_mx,net_my,net_mz,budget_error_n");
    const double dt=1./hz;
    const int limit=(c.enabled?5:20)*hz;
    double saturated=0,peakForce=0,peakMoment=0,peakDampingPower=-1.e20;
    Vector3D impulse,angularImpulse,previous=c.rates;
    QString status="Completed";
    double elapsed=0;
    int finish=0;
    harrierPropulsionSample(body,0);
    for (int step=1;step<=limit;++step)
    {
        const double t=step*dt;
        if (step==hz/2 && c.transition>=0) body.commandNozzle(c.transition);
        if (step==hz && c.reverse>=0) body.commandNozzle(c.reverse);
        const auto pilot=t<=c.pulse ? c.pilot : Vector3F{};
        const auto beforeRate=body.angularVelocity();
        body.setReactionPilotInput(pilot,c.enabled);
        const auto f=harrierPropulsionSample(body,dt);
        const auto observed=measureReaction(body,*f);
        const auto motion=body.capture.snapshot;
        const auto nozzles=harrierNozzleMeasurement(*f);
        impulse+=observed.force*dt;
        angularImpulse+=observed.moment*dt;
        if (observed.requested>observed.delivered+.05) saturated+=dt;
        peakForce=std::max(peakForce,observed.delivered);
        peakMoment=std::max(peakMoment,observed.moment.Magnitude());
        if (pilot==Vector3F{}) peakDampingPower=std::max(peakDampingPower,observed.moment*beforeRate);
        QStringList row;
        numbers(row,{t,motion.altitude,motion.tas,body.velocity().Magnitude(),body.nozzleDegrees(),body.nozzleCommand});
        vectorFields(row,pilot.toDouble()); vectorFields(row,motion.rates);
        vectorFields(row,(body.angularVelocity()-previous)/dt);
        numbers(row,{motion.attitudeDeg.x,motion.attitudeDeg.y,motion.attitudeDeg.z,body.getPower(0),
                     body.engineState(false).n1,body.engineState(false).thrustNewtons,nozzles.scalar,
                     observed.requested,observed.delivered});
        vectorFields(row,observed.force); vectorFields(row,observed.moment);
        vectorFields(row,impulse); vectorFields(row,angularImpulse);
        vectorFields(row,f->totalForce); vectorFields(row,f->totalMoment);
        numbers(row,{observed.budgetError});
        raw.row(row);
        previous=body.angularVelocity();
        elapsed=t;
        finish=step;
        if (motion.altitude<30) { status="Ground-clearance guard"; break; }
        if (std::abs(motion.attitudeDeg.x)>70 || std::abs(motion.attitudeDeg.y)>80)
        { status="Attitude guard"; break; }
        if (!finite(previous) || previous.Magnitude()>3.) { status="Angular-rate guard"; break; }
    }
    QStringList fields{c.name,QString::number(hz),status};
    numbers(fields,{elapsed,double(finish),saturated,peakForce,peakMoment,
                    peakDampingPower==-1.e20?0.:peakDampingPower,body.nozzleDegrees(),body.Height()});
    vectorFields(fields,impulse); vectorFields(fields,angularImpulse); vectorFields(fields,previous);
    summary.row(fields);
    raw.finish();
}

void harrierReactionBatch(const QDir& out,bool quick)
{
    HarrierBaselineBody body;
    reactionActuatorsWarm(body);
    ValidationTable fixed(out,"ReactionForceConsistency","case,hz,command_deg,actual_deg,lever_pct,engine_n,main_n,requested_n,delivered_n,ground_speed_mps,tas_mps,force_x,force_y,force_z,moment_x,moment_y,moment_z,rate_power_w,budget_error_n,force_error_n,moment_error_nm,arm_error_nm,net_fx,net_fy,net_fz,net_mx,net_my,net_mz");
    ValidationTable elements(out,"ReactionNozzleGeometry","case,hz,id,r_x_m,r_y_m,r_z_m,dir_x,dir_y,dir_z,requested_n,delivered_n,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm");
    ValidationTable impulse(out,"TimestepConvergence","case,hz,saturation_s,requested_force_impulse_ns,delivered_force_impulse_ns,impulse_x,impulse_y,impulse_z,angular_impulse_x,angular_impulse_y,angular_impulse_z");
    const auto fixedRow=[&](const QString& name,double hz,HarrierBaselineBody& aircraft,const AeroFlow::Frame& frame,Vector3D rate) {
        const auto s=measureReaction(aircraft,frame);
        const auto main=harrierNozzleMeasurement(frame);
        QStringList row{name};
        numbers(row,{hz,aircraft.nozzleCommand,aircraft.nozzleDegrees(),aircraft.getPower(0),aircraft.engineState(false).thrustNewtons,
            main.scalar,s.requested,s.delivered,aircraft.velocity().Magnitude(),aircraft.capture.snapshot.tas});
        vectorFields(row,s.force); vectorFields(row,s.moment);
        numbers(row,{s.moment*rate,s.budgetError,s.forceError,s.momentError,s.armError});
        vectorFields(row,frame.totalForce); vectorFields(row,frame.totalMoment);
        fixed.row(row);
        const auto jets=reactionElements(aircraft);
        for (unsigned i=0;i<jets.size();++i)
        {
            const auto& load=jets[i]->reactionLoad();
            QStringList jet{name,decimal(hz),harrierReactionNames[i]};
            vectorFields(jet,jets[i]->getContactPoint()-aircraft.cg());
            vectorFields(jet,load.direction);
            numbers(jet,{load.requested,load.delivered});
            vectorFields(jet,load.force); vectorFields(jet,load.moment);
            elements.row(jet);
        }
        return s;
    };
    std::optional<ReactionMeasurement> equalAirspeed;
    for (const auto& scenario:reactionCases)
    {
        std::optional<ReactionMeasurement> steadyForce;
        for (int hz:{30,60,120,240})
        {
            seedReaction(body,scenario.height,scenario.airspeed,scenario.throttle,scenario.nozzle,
                         scenario.rates,scenario.wind,scenario.matchAirspeed,scenario.turbulence);
            body.setReactionPilotInput(scenario.pilot,scenario.enabled);
            const auto f=harrierPropulsionSample(body,1./hz);
            const auto sample=fixedRow(scenario.name,hz,body,*f,scenario.rates);
            if (quick)
            {
                if (!steadyForce) steadyForce=sample;
                windRequire((steadyForce->force-sample.force).Magnitude()<.025 &&
                            (steadyForce->moment-sample.moment).Magnitude()<.1,
                            "Held reaction force depends on the physics rate");
                if (QString(scenario.name).startsWith("SameAirspeed"))
                {
                    if (!equalAirspeed) equalAirspeed=sample;
                    windRequire((equalAirspeed->force-sample.force).Magnitude()<.05 &&
                                (equalAirspeed->moment-sample.moment).Magnitude()<.2,
                                "Reaction gate depends on ground speed at equal TAS");
                }
                if (scenario.enabled)
                {
                    const auto& allocation=body._engineFG.reactionState();
                    windRequire(f->hasReactionLoads,"Reaction overlays did not capture the production allocation");
                    for (const auto* jet:reactionElements(body))
                    {
                        const auto& load=jet->reactionLoad();
                        windRequire(std::abs(load.delivered-load.requested*allocation.scale)<.04,
                                    "Proportional reaction limit starved a nozzle");
                    }
                    if (QString(scenario.name)=="IdleSaturated")
                        windRequire(allocation.scale<1 && sample.delivered>0,"Idle test did not exercise saturation");
                }
            }
            if (quick && scenario.pilot==Vector3F{} && scenario.rates.Magnitude()>0)
                windRequire(sample.moment*scenario.rates<0,"Centred-input reaction moment reinforced the body rate");
            if (quick && (QString(scenario.name).endsWith("Positive")||QString(scenario.name).endsWith("Negative")) &&
                scenario.pilot.Magnitude()>0)
            {
                const auto expected=Vector3D(scenario.pilot.x,scenario.pilot.y,-scenario.pilot.z);
                windRequire(expected*sample.moment>0,"Reaction moment direction disagrees with the pilot axis");
            }
            if (scenario.pilot.Magnitude()>0 && scenario.rates==Vector3D{})
            {
                QStringList row{scenario.name,QString::number(hz)};
                // Fixed-state one-second impulse from this force evaluation.
                // Dynamic integration is measured separately for each step.
                numbers(row,{sample.requested>sample.delivered+.05?1.:0.,sample.requested,sample.delivered});
                vectorFields(row,sample.force); vectorFields(row,sample.moment);
                impulse.row(row);
            }
        }
    }

    const auto jets=reactionElements(body);
    for (unsigned i=0;i<jets.size();++i)
        for (const float sign:{-1.f,1.f})
        {
            seedReaction(body,300,0,79.707419872283936,90,{});
            const Vector3F dW=i<2?Vector3F(0,0,sign*.002f):
                              i<4?Vector3F(sign*.002f,0,0):Vector3F(0,sign*.002f,0);
            jets[i]->setDw(dW);
            const auto f=harrierPropulsionSample(body,1./60.);
            fixedRow(QString("Isolated ")+harrierReactionNames[i]+(sign>0?" +":" -"),60,body,*f,{});
        }
    body.setReactionPilotInput({},false);
    fixed.finish(); elements.finish(); impulse.finish();
    if (quick) return;

    ValidationTable dynamics(out,"HoverDynamicSummary","case,hz,status,elapsed_s,steps,saturation_s,peak_reaction_n,peak_moment_nm,max_neutral_power_w,end_nozzle_deg,end_altitude_m,impulse_x,impulse_y,impulse_z,angular_impulse_x,angular_impulse_y,angular_impulse_z,end_rate_x,end_rate_y,end_rate_z");
    for (const auto& scenario:reactionCases)
    {
        recordReactionDynamic(out,dynamics,body,scenario,60);
        if (QString(scenario.name)=="RollPositive" || QString(scenario.name)=="NeutralRoll" ||
            QString(scenario.name)=="Combined" || QString(scenario.name)=="Reversal")
            for (int hz:{30,120,240})
                recordReactionDynamic(out,dynamics,body,scenario,hz);
    }
    dynamics.finish();
    ValidationTable perf(out,"PerformanceComparison","condition,repeat,integrated_step_us,snapshot_integrated_step_us,tunnel_us");
    AeroFlow::Tunnel tunnel;
    AeroFlow::Condition input;
    input.aircraft=AeroFlow::Aircraft::Harrier; input.height=300; input.speed=0; input.nozzle=90; input.throttle=80;
    const auto measure=[](int count,const auto& test) {
        const auto begin=std::chrono::steady_clock::now();
        for (int i=0;i<count;++i) test();
        return std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count()/count;
    };
    for (const bool enable:{false,true})
        for (int repeat=0;repeat<5;++repeat)
        {
            seedReaction(body,300,0,80,90,{});
            const auto step=[&](bool capture) {
                body.setReactionPilotInput({.1f,.2f,.3f},enable);
                if (capture) body.requestFlowFrame();
                body.advance(1./240.);
            };
            const double force=measure(100,[&] { step(false); });
            const double capture=measure(100,[&] { step(true); });
            const double isolated=measure(25,[&] { windRequire(bool(tunnel.evaluate(input).frame),"Harrier tunnel unavailable"); });
            QStringList row{enable?"Reaction command":"Unassisted"};
            numbers(row,{double(repeat),force,capture,isolated});
            perf.row(row);
        }
    perf.finish();
}
}

int FlightCalibration::runHarrierStage5(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New Stage 5 directory required");
        harrierReactionBatch(QDir(directory),false);
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 5: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierReactionControl()
{
    try
    {
        QTemporaryDir directory;
        windRequire(directory.isValid(),"Harrier reaction test directory unavailable");
        harrierReactionBatch(QDir(directory.path()),true);
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier reaction regression: %s\n",error.what());
        return 1;
    }
}
