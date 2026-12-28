namespace
{
struct FBWTest
{
    QString name;
    AirbusFBW::Axes input{};
    double pulse=0, duration=14, bank=0, beta=0, pitch=0, speedScale=1;
    int hz=60;
    bool yawOff=false, switchLaw=false, spoilers=false;
    double inertiaScale=1, cgShift=0;
    bool coordinationOff=false, protectionsOff=false;
    double pitchRate=0;
    int flapIncrement=0;
    bool powerStep=false;
};

void flyFBWTest(const QDir& raw, ValidationTable& summary, const ValidationCase& reference,
    const FlightCalibration::Result& result, FBWTest test, bool normal)
{
    using namespace AirbusFBW;
    const auto name=reference.id+(normal ? "_Normal_" : "_Direct_")+test.name;
    auto aircraft=create(reference.input.aircraft);
    if (!result.trim.converged || !result.sample || !aircraft || !aircraft->ready())
    {
        summary.row({name,"Skipped","No converged trim or isolated geometry"});
        return;
    }
    auto& body=aircraft->body();
    auto& tracker=dynamic_cast<TrackerAirbusRigidBody&>(body);
    const auto& p=tracker.flightControlParameters();
    const auto& trim=result.sample->point;
    auto condition=result.condition;
    GPSLocation origin(testOrigin,static_cast<float>(condition.altitudeM));
    body.reset();
    setPose(body,condition,trim,origin,0,{},{test.beta,{test.pitchRate*radians,0,0}});
    if (!aircraft->configure(condition,trim.throttlePercent))
    {
        summary.row({name,"Failed","Initialisation rejected"});
        return;
    }
    const auto base=solutionControls(reference.input.aircraft,trim);
    aircraft->applyControls(base,true);
    if (test.inertiaScale!=1)
        body.setInertiaMatrix(body.inertiaMatrix()*test.inertiaScale);
    if (test.cgShift!=0)
        body.setCG(body.cg()+Vector3D(0,0,test.cgShift));
    if (test.pitch || test.bank)
        body.setOrientation(origin.makeQOrientation()*MathSupport<double>::MakeQ(trim.pitchDeg+test.pitch,0,-test.bank));
    if (test.speedScale!=1)
        body.setVelocity(body.velocity()*test.speedScale);
    body.GSRigidBody::update(0);
    aircraft->step(0);
    Settings settings;
    settings.law=normal && !test.switchLaw ? Law::Normal : Law::Direct;
    settings.yaw=!test.yawOff;
    settings.coordination=!test.yawOff && !test.coordinationOff;
    if (test.protectionsOff)
        settings.alpha=settings.bank=settings.load=settings.pitch=false;
    tracker.setFlightControlSettings(settings);
    tracker.setSpoilerSchedulingActive(test.spoilers);
    tracker.spoilerController().rollEnabled=test.spoilers;
    ValidationTable telemetry(raw,name,"seconds,law,phase,flags,blend,raw_pitch,raw_roll,raw_yaw,"
        "nz_demand,nz_measured,nz_filtered,roll_demand_degps,bank_target_deg,yaw_demand_degps,"
        "pitch_deg,bank_deg,heading_deg,alpha_deg,beta_deg,q_degps,p_degps,r_degps,"
        "tas_mps,ias_proxy_mps,altitude_m,vertical_mps,gamma_deg,"
        "elevator_target_deg,left_aileron_target_deg,rudder_target_deg,elevator_actual_deg,"
        "left_aileron_actual_deg,right_aileron_actual_deg,rudder_actual_deg,stabiliser_deg,"
        "Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm,limiter_Nm,alpha_prot_deg,alpha_max_deg,vmax_kt,"
        "pitch_gain,roll_gain,yaw_gain,pitch_P,pitch_I,pitch_D,roll_P,roll_I,roll_feedforward,antiwindup,wow,"
        "mass_kg,dynamic_pressure_Pa,configuration,flap_deg,slat_deg,gear_extended,side_g,roll_inertia_kgm2,"
        "pitch_inertia_kgm2,yaw_inertia_kgm2,thrust_N,roll_spoilers_enabled");
    auto surfaces=aircraft->surfaces();
    double peakP=0,peakQ=0,peakR=0,peakBank=0,maxBeta=0,lastTime=0,peakNz=0,peakAlpha=0;
    double previousElevator=base.elevator, maxElevatorStep=0;
    unsigned flags=0, guards=0;
    const double dt=1.0/test.hz;
    QString status="Completed", detail;
    for (int frame=0;frame<=test.duration*test.hz;++frame)
    {
        const auto time=frame*dt;
        if (frame==2*test.hz)
        {
            if (test.flapIncrement)
                body.airFlapIncr(test.flapIncrement);
            if (test.powerStep)
                body.setPower(std::min(100.0,trim.throttlePercent+15));
        }
        if (test.switchLaw && normal && (frame==2*test.hz || frame==8*test.hz))
        {
            settings.law=settings.law==Law::Direct ? Law::Normal : Law::Direct;
            tracker.setFlightControlSettings(settings);
        }
        const bool active=time>=2 && time<2+test.pulse;
        const Axes input=active ? test.input : Axes{};
        tracker.setFlightControlPilot({input,input,{}});
        const auto law=tracker.flightControlSettings().law==Law::Normal;
        if (!law && !(normal && test.switchLaw && frame>=8*test.hz))
            aircraft->applyControls({base.trim,base.elevator-input.pitch*p.elevatorTravel,
                base.aileron+input.roll*p.aileronTravel,base.rudder+input.yaw*p.rudderTravel},false);
        aircraft->step(frame ? dt : 0);
        const auto& s=aircraft->snapshot();
        if (!finite(s.total.force) || !finite(s.total.moment) || !finite(body.getEuler()) ||
            !finite(body.angularVelocity()) || !std::isfinite(s.tas) || !std::isfinite(s.altitude))
        {
            status="Numerically failed"; detail="Nonfinite state"; break;
        }
        if (s.altitude<=30 || load(s,ForceGroup::Ground).wrench.force.Magnitude()>1 ||
            s.tas<10 || s.mach>=1 || s.altitude>20000)
        {
            status="Terminated"; detail="Existing airspeed, Mach, altitude or contact guard"; ++guards; break;
        }
        const auto& d=tracker.flightControlDiagnostic();
        const auto& m=tracker.flightControlMeasurements();
        const auto rate=body.angularVelocity();
        const double q=RadiansToDegrees(rate.x), roll=RadiansToDegrees(-rate.z), yaw=RadiansToDegrees(-rate.y);
        const double nz=law && m.valid ? m.nz : -(load(s,ForceGroup::Gravity).wrench.force.y-s.total.force.y)/(body.getMass()*9.80665);
        peakP=std::max(peakP,std::abs(roll));
        peakQ=std::max(peakQ,std::abs(q));
        peakR=std::max(peakR,std::abs(yaw));
        peakBank=std::max(peakBank,std::abs(s.attitudeDeg.y));
        maxBeta=std::max(maxBeta,std::abs(s.sideslip));
        peakNz=std::max(peakNz,nz);
        peakAlpha=std::max(peakAlpha,s.aoa);
        flags|=d.flags;
        lastTime=time;
        const auto elevator=surfaces.elevatorL->getDeflection();
        maxElevatorStep=std::max(maxElevatorStep,std::abs(elevator-previousElevator));
        previousElevator=elevator;
        if (frame%(test.hz/20)) continue;
        QStringList row{decimal(time),law ? "Normal" : "Direct",QString::number(int(d.phase)),QString::number(d.flags)};
        numbers(row,{d.blend,input.pitch,input.roll,input.yaw,d.nzDemand,nz,d.nzFiltered,d.rollDemand,d.bankTarget,d.yawDemand,
            s.attitudeDeg.x,s.attitudeDeg.y,s.attitudeDeg.z,s.aoa,s.sideslip,q,roll,yaw,s.tas,s.ias,s.altitude,
            s.verticalSpeedMps,s.flightPathDeg,tracker.hydraulics().getDeflection(surfaces.elevatorL),
            tracker.hydraulics().getDeflection(surfaces.aileronL),tracker.hydraulics().getDeflection(surfaces.rudder),
            elevator,surfaces.aileronL->getDeflection(),surfaces.aileronR->getDeflection(),surfaces.rudder->getDeflection(),
            surfaces.trimL->getDeflection()});
        vectorFields(row,s.total.force);
        vectorFields(row,s.total.moment);
        numbers(row,{s.integrationAdjustment.moment.Magnitude(),m.alphaProt,m.alphaMax,m.vmax,d.pitchScale,d.rollScale,d.yawScale,
            d.proportional.pitch,d.integral.pitch,d.damping.pitch,d.proportional.roll,d.integral.roll,d.damping.roll,
            d.antiWindup ? 1. : 0.,d.wow ? 1. : 0.,s.mass,s.dynamicPressure,
            double(s.flapConfiguration),s.flap.value_or(0),s.slat.value_or(0),s.gearExtension,m.lateralG,
            m.rollInertia,m.pitchInertia,m.yawInertia,propulsion(s).Magnitude(),test.spoilers ? 1. : 0.});
        telemetry.row(row);
    }
    telemetry.finish();
    QStringList row{name,status,detail};
    numbers(row,{lastTime,peakP,peakQ,peakR,peakBank,maxBeta,peakNz,peakAlpha,maxElevatorStep,double(flags),double(guards)});
    summary.row(row);
}

void flightControlParameters(const QDir& folder)
{
    ValidationTable table(folder,"FlightControlParameters",
        "aircraft,reference_mass_kg,pitch_inertia_kgm2,roll_inertia_kgm2,yaw_inertia_kgm2,max_roll_rate_degps,"
        "bank_hold_deg,bank_max_deg,nose_up_deg,nose_down_deg,pitch_P,pitch_I,pitch_D,roll_P,roll_I,"
        "clean_roll_feedforward,flap_roll_feedforward,yaw_D,elevator_deg,aileron_deg,rudder_deg,slew_degps");
    for (const auto& p:{&AirbusFBW::a320,&AirbusFBW::a380})
    {
        QStringList row{p==&AirbusFBW::a320 ? "A320" : "A380"};
        numbers(row,{p->mass,p->pitchInertia,p->rollInertia,p->yawInertia,p->rollRate,p->bankHold,
            p->bankLimit,p->noseUp,p->noseDown,p->pitchP,p->pitchI,p->pitchD,p->rollP,p->rollI,
            p->rollDampingClean,p->rollDampingFlap,p->yawD,p->elevatorTravel,p->aileronTravel,p->rudderTravel,p->surfaceRate});
        table.row(row);
    }
    table.finish();
}

void measureFlightControlCost(const QDir& folder)
{
    using namespace AirbusFBW;
    ValidationTable table(folder,"ControllerPerformance","aircraft,case,mean_us,median_us,p95_us,max_us,samples,checksum");
    constexpr int batches=200, batchSize=1000;
    for (const auto& p:{&AirbusFBW::a320,&AirbusFBW::a380})
        for (const bool readDiagnostics:{false,true})
        {
            const Settings settings{Law::Normal};
            State s;
            s.valid=true; s.tas=150; s.cas=260; s.qbar=9000; s.mass=p->mass;
            s.rollInertia=p->rollInertia; s.pitchInertia=p->pitchInertia; s.yawInertia=p->yawInertia;
            Computer controller;
            Pilot input;
            std::vector<double> samples;
            samples.reserve(batches);
            double checksum=0,sum=0;
            for (int sample=0;sample<batches;++sample)
            {
                const auto begin=std::chrono::steady_clock::now();
                for (int i=0;i<batchSize;++i)
                {
                    s.nz=1+.22*(i%41-20)/20;
                    input.processed.roll=.25*(i%37-18)/18;
                    const auto command=controller.update(1./60,input,s,*p,settings);
                    s.actual=command;
                    checksum+=command.roll+command.pitch;
                    if (readDiagnostics)
                        checksum+=controller.diagnostics().nzDemand+controller.diagnostics().flags;
                }
                const auto elapsed=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count()/batchSize;
                samples.push_back(elapsed);
                sum+=elapsed;
            }
            std::sort(samples.begin(),samples.end());
            QStringList row{p==&AirbusFBW::a320 ? "A320" : "A380",readDiagnostics ? "Read measured controller state" : "Controller only"};
            numbers(row,{sum/batches,samples[batches/2],samples[batches*95/100],samples.back(),double(batches*batchSize),checksum});
            table.row(row);
        }
    table.finish();
}
}

int FlightCalibration::runAirbusFlightControlBatch(const QString& directory)
{
    try
    {
        const QDir output(directory);
        if (!QDir().mkpath(output.filePath("Telemetry"))) return 2;
        const QDir raw(output.filePath("Telemetry"));
        flightControlParameters(output);
        measureFlightControlCost(output);
        ValidationTable summary(output,"TestManifest","test,status,detail,seconds,peak_roll_rate_degps,"
            "peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,"
            "max_actual_elevator_step_deg,flags,guard_count");
        for (const auto type : {Aircraft::A320,Aircraft::A380})
        {
            const auto cases=lateralReferences(type);
            for (std::size_t i=0;i<cases.size();++i)
            {
                const auto& reference=cases[i];
                const auto result=run(reference.input,true,false);
                const bool cruise=reference.input.test==A320TrimCase::Cruise;
                if (i>=4)
                {
                    for (const bool normal:{false,true})
                        for (const auto& test:std::array{FBWTest{"Undisturbed",{},0,45},
                            FBWTest{"Pitch25",{.25,0,0},2,18},FBWTest{"Roll50",{0,.5,0},3,18}})
                            flyFBWTest(raw,summary,reference,result,test,normal);
                    continue;
                }
                std::vector<FBWTest> tests{
                    {"Undisturbed",{},0,cruise ? 180. : 60.},
                    {"Bank20",{},0,22,20},
                    {"Bank20NoCoordination",{},0,22,20,0,0,1,60,false,false,false,1,0,true}, {"Bank45",{},0,22,45}, {"Bank70",{0,1,0},4,20,70},
                    {"Sideslip",{},0,25,0,4}, {"YawDamperOff",{},0,25,0,4,0,1,60,true},
                    {"YawPulse",{0,0,.5},1,20}, {"YawPulseLeft",{0,0,-.5},1,20},
                    {"AlphaLowSpeed",{.75,0,0},2,15,0,0,4,.92},
                    {"NoseDown",{},0,15,0,0,-8},
                    {"AcceleratedAlpha",{1,0,0},4,18,0,0,8,1.02},
                    {"AcceleratedAlphaNoProtection",{1,0,0},4,18,0,0,8,1.02,60,false,false,false,1,0,false,true},
                    {"Overspeed",{},0,10,0,0,0,cruise ? 1.11 : 1.45},
                    {"SustainedPitch",{.30,0,0},8,22},
                    {"LoadDemand",{1,0,0},6,20},
                    {"PitchLimit",{1,0,0},3,15,0,0,28},
                    {"LowSpeed",{},0,12,0,0,0,.45}, {"ModeSwitch",{.1,.1,0},7,18,0,0,0,1,60,false,true},
                    {"Roll120Hz",{0,.5,0},3,16,0,0,0,1,120},
                    {"Roll240Hz",{0,.5,0},3,16,0,0,0,1,240},
                    {"RollWithSpoilers",{0,.75,0},3,16,0,0,0,1,60,false,false,true},
                    {"RollNoSpoilers",{0,.75,0},3,16},
                    {"InertiaMinus20",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,.8},
                    {"InertiaPlus20",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,1.2},
                    {"CgForward",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,1,-.12},
                    {"CgAft",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,1,.12}
                };
                FBWTest pitchRate{"PitchRateDisturbance",{},0,25};
                pitchRate.pitchRate=3;
                tests.push_back(pitchRate);
                FBWTest power{"PowerStep",{},0,25};
                power.powerStep=true;
                tests.push_back(power);
                if (!cruise)
                {
                    FBWTest flap{"FlapTransition",{},0,22};
                    flap.flapIncrement=reference.input.configuration==5 ? -1 : 1;
                    tests.push_back(flap);
                }
                for (int percent : {-100,-75,-50,-25,-10,10,25,50,75,100})
                {
                    const auto suffix=QString::number(percent);
                    tests.push_back({"Pitch"+suffix,{percent/100.,0,0},2,16});
                    tests.push_back({"Roll"+suffix,{0,percent/100.,0},3,16});
                }
                for (bool normal : {false,true})
                    for (const auto& test:tests)
                        flyFBWTest(raw,summary,reference,result,test,normal);
            }
        }
        summary.finish();
        const QDir ground(output.filePath("Ground"));
        if (!QDir().mkpath(ground.absolutePath())) return 2;
        ValidationTable groundTests(ground,"GroundTransition","test,aircraft,scenario,status,fixture,"
            "mass_kg,rate_hz,start_mps,sink_mps,final_mps,minimum_mps,travel_m,contact_s,unload_s,stop_s,"
            "max_normal_N,max_stroke_m,final_altitude_m");
        ValidationTable geometry(ground,"GroundGeometry","aircraft,leg,x_m,y_m,z_m,unloaded_x_m,unloaded_y_m,"
            "unloaded_z_m,radius_m,stroke_m,stiffness_Npm,inertia_kgm2,mu,rolling_resistance,brake_scale");
        ValidationTable performance(ground,"GroundPerformance","test,samples,median_us,p95_us,p99_us");
        for (const auto type:{Aircraft::A320,Aircraft::A380})
        {
            for (auto test:groundCases(type))
            {
                if (test.hz!=60 || (test.name!="Takeoff" && test.name!="Touchdown" &&
                    test.name!="Touchdown_go_around" && test.name!="Rejected_takeoff"))
                    continue;
                test.normalLaw=true;
                groundProbe(type,test,ground,false,groundTests,geometry,performance);
            }
        }
        groundTests.finish();
        geometry.finish();
        performance.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Airbus flight control calibration: %s\n",error.what());
        return 2;
    }
}
