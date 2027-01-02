namespace
{
enum class PhaseExercise { Departure, Landing, Bounce, EarlyGoAround, LateGoAround, AlphaRecovery, Manual, Idle };
enum class DiagnosticPilot { Historical, Common, OpenLoop };

struct PhaseScenario
{
    QString name;
    FlightCalibration::Input input;
    PhaseExercise exercise;
    bool automaticTrim;
    std::optional<bool> flare;
    std::optional<bool> independentAilerons;
    bool fullRate=false, keepFixture=false, rollProbe=false, directLaw=false;
    DiagnosticPilot pilot=DiagnosticPilot::Historical;
    std::vector<double>* capturedPitch=nullptr;
    const std::vector<double>* replayPitch=nullptr;
    const AirbusFlare::Parameters* flareParameters=nullptr;
    double cueHeightOffset=0, stickScale=1, releaseSeconds=2, flightPathOffset=0;
    std::optional<double> goAroundClearance, goAroundAfterNose;
    bool goAroundAfterBounce=false;
    bool thrustInterlock=false;
    bool sustained=false, handover=false, audit=false;
    int hz=60, perturb=0;
};

void phaseRun(const QDir& output, const QDir& raw, const PhaseScenario& test,
              ValidationTable& summary, ValidationTable& idle)
{
    const double dt=1./test.hz;
    const auto type=test.input.aircraft;
    const bool narrow=type==Aircraft::A320;
    const bool departure=test.exercise==PhaseExercise::Departure;
    const bool recovery=test.exercise==PhaseExercise::AlphaRecovery;
    const bool idleCase=test.exercise==PhaseExercise::Idle;
    const bool manual=test.exercise==PhaseExercise::Manual;
    const auto id=QStringLiteral("%1_%2_%3_%4").arg(profile(type).name).arg(test.input.massKg,0,'f',0)
        .arg(test.name,test.independentAilerons.has_value() ?
            (*test.independentAilerons ? "Scheduled" : "Linked") :
            (test.flare.value_or(test.automaticTrim) ? "On" : "Off"));
    const auto equilibrium=FlightCalibration::run(test.input,true,false);
    if (!equilibrium.trim.converged || !equilibrium.sample)
    {
        summary.row({id,"No converged initial trim",equilibrium.error});
        return;
    }
    auto aircraft=create(type);
    if (!aircraft || !aircraft->ready())
        throw std::runtime_error("Trim phase test aircraft unavailable");
    auto& body=aircraft->body();
    auto& airbus=spoilerAirframe(*aircraft);
    auto condition=equilibrium.condition;
    auto point=equilibrium.sample->point;
    const auto settingsBefore=airbus.flightControlSettings();
    auto settings=settingsBefore;
    settings.sustained=test.sustained;
    settings.handover=test.handover;
    settings.law=test.directLaw ? AirbusFBW::Law::Direct : AirbusFBW::Law::Normal;
    settings.automaticTrim=test.automaticTrim;
    settings.flare=test.flare.value_or(false);
    settings.independentAilerons=test.independentAilerons.value_or(false);
    body.reset();
    if (departure)
    {
        condition.altitudeM=0;
        condition.tasMps=0;
        condition.flightPathDeg=0;
        point.pitchDeg=0;
        point.trimDeg=0; // Existing ground regression's neutral takeoff trim.
    }
    else if (test.exercise==PhaseExercise::Bounce)
        condition.flightPathDeg-=2.5;
    condition.flightPathDeg+=test.flightPathOffset;
    point.pitchDeg+=test.flightPathOffset;

    if (test.perturb==1) point.pitchDeg+=.0001;
    const double initialThrottle=departure ? 0 : point.throttlePercent;
    setPose(body,condition,point,GPSLocation(testOrigin,static_cast<float>(condition.altitudeM)),88,{},{0,{test.perturb==2 ? .0001*radians : 0.,0,0}});
    if (test.perturb==3) body.setVelocity(body.velocity()+body.position().Unit()*.0001);
    if (!aircraft->configure(condition,initialThrottle))
        throw std::runtime_error("Trim phase configuration rejected");
    const auto surfaces=aircraft->surfaces();
    aircraft->applyControls(solutionControls(type,point),true);
    if (narrow)
        for (auto* surface:{surfaces.trimL,surfaces.trimR,surfaces.elevatorL,surfaces.elevatorR})
            body.hydraulics().clearDeflection(surface);
    if (recovery)
    {
        const double sound=AirProperties::SpeedOfSound(condition.altitudeM,0);
        const FlightEnvelope::State envelope{condition.massKg,condition.tasMps/sound,
            AirProperties::Pressure(condition.altitudeM),AirProperties::Density(condition.altitudeM),sound,point.aoaDeg,
            profile(type).configurations[condition.configuration].lever,condition.configuration,
            condition.flapDeg,condition.slatDeg,true,true,false};
        const auto limits=narrow ? A320FlightEnvelope::calculate(envelope) : A380FlightEnvelope::calculate(envelope);
        if (!limits || !limits->sampledPeakAlphaDeg)
            throw std::runtime_error("No calibrated alpha protection threshold for recovery case");
        auto disturbed=point;
        disturbed.pitchDeg=limits->alphaProtDeg+1.0+condition.flightPathDeg;
        setPose(body,condition,disturbed,GPSLocation(testOrigin,static_cast<float>(condition.altitudeM)),88,{},{});
    }

    std::vector<std::pair<std::string,WheelSpringForceGenerator*>> wheels;
    for (const auto& [name,force]:body.forceGeneratorMap())
        if (auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(force))
            wheels.emplace_back(name,wheel);
    if (wheels.size()<3)
        throw std::runtime_error("Missing landing gear for trim phase test");
    const auto nose=std::min_element(wheels.begin(),wheels.end(),[](const auto& a,const auto& b) {
        return a.second->getContactPoint().z<b.second->getContactPoint().z;
    })->second;
    const auto wheelClearance=[&](WheelSpringForceGenerator* wheel) {
        return double(GPSLocation(body.toNonLocalTranslateFrame(
            wheel->spring().aircraftUnloadedPoint(wheel->getContactPoint())))._height);
    };
    if (departure)
    {
        std::vector<WheelSpringForceGenerator*> supports;
        for (const auto& [name,wheel]:wheels) supports.push_back(wheel);
        const auto support=AircraftWheel::staticSupport(supports,body.cg(),condition.massKg*gravity,
            narrow ? AircraftWheel::StaticSupportMode::NominalTravel : AircraftWheel::StaticSupportMode::AuthoredGeometry);
        if (support.size()!=supports.size())
            throw std::runtime_error("No static parking fit for trim phase test");
        double lowest=0;
        for (const auto& wheel:support)
            lowest=std::min(lowest,double(GPSLocation(body.toNonLocalTranslateFrame(wheel.point))._height));
        setPose(body,condition,point,GPSLocation(testOrigin,static_cast<float>(-lowest+.01)),88,{},{});
    }
    for (const auto& [name,wheel]:wheels)
        wheel->spring().setWheelSpeed(-condition.tasMps);
    aircraft->step(0);
    FlightCalibrationAccess::setFlareParameters(airbus,test.flareParameters);
    airbus.setFlightControlSettings(settings);

    if (idleCase)
    {
        auto probe=create(type);
        Evaluation eval(type,*probe);
        const auto base=solutionControls(type,point);
        const auto accepted=eval.sample(condition,point,base,{},true);
        auto zero=point;
        zero.throttlePercent=0;
        const auto atIdle=eval.sample(condition,zero,base,{},true);
        for (const auto* sample:{&accepted,&atIdle})
        {
            if (!*sample) continue;
            const auto& s=(*sample)->loads;
            const auto along=pathAlong(s);
            const double thrust=propulsion(s)*along;
            const double weight=load(s,ForceGroup::Gravity).wrench.force*along;
            const double drag=thrust+weight-s.total.force*along;
            QStringList row{id,sample==&accepted ? "Accepted trim" : "Same state at steady idle"};
            numbers(row,{equilibrium.sample->point.throttlePercent,(*sample)->point.throttlePercent,
                s.ias/.514444,s.aoa,s.flightPathDeg,thrust,weight,drag,s.total.force*along,
                (s.total.force*along)/s.mass,-load(s,ForceGroup::GearDrag).wrench.force*along});
            idle.row(row);
        }
    }

    QString header="seconds,event,auto_enabled,auto_status,contact_used,contact_resolved,main_loaded,nose_loaded,"
        "centre_agl_m,lowest_main_extra_clearance_m,auto_agl_m,IAS_proxy_kt,TAS_kt,tas_accel_mps2,"
        "gamma_deg,pitch_deg,pitch_rate_degps,alpha_deg,nz,pilot_pitch,elevator_target_deg,elevator_actual_deg,"
        "ths_target_L_deg,ths_target_R_deg,ths_actual_L_deg,ths_actual_R_deg,ths_actual_rate_degps,auto_rate_degps,"
        "alpha_weight,alpha_blocks_nose_up,protection_flags,flap_deg,slat_deg,gear_fraction,gear_down_command,"
        "throttle_command_pct,thrust_along_N,gravity_along_N,ground_along_N,airframe_drag_N,profile_drag_N,induced_drag_N,"
        "control_drag_N,gear_drag_N,parasite_drag_N,wing_drag_N,tail_drag_N,fin_drag_N,net_along_N,net_pitch_Nm";
    for (std::size_t i=0;i<wheels.size();++i)
        header+=",wheel_"+QString::fromStdString(wheels[i].first)+"_normal_N";
    for (int i=1;i<=(narrow ? 2:4);++i)
        header+=QStringLiteral(",engine%1_thrust_N,engine%1_N1_pct").arg(i);
    if (test.independentAilerons.has_value())
        header+=",aileron_schedule_active,left_aileron_target_deg,right_aileron_target_deg,left_aileron_actual_deg,right_aileron_actual_deg";
    if (test.flare.has_value())
        header+=",flare_mode,flare_agl_m,flare_pitch_ref_deg,flare_blend,flare_priority,flare_trim_hold";
    const std::array groups{ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,ForceGroup::RightTail,
                           ForceGroup::Fin,ForceGroup::GearDrag,ForceGroup::Other};
    if (test.fullRate)
    {
        header+=",mass_kg,cg_x_m,cg_y_m,cg_z_m,law,processed_pitch,flare_seed_deg,flare_pilot_term_deg,"
            "flare_rate_term_deg,flare_total_cue_deg,flare_speed_cue_deg,flare_target_deg,normal_pitch_demand_deg,"
            "vertical_speed_mps,pitch_accel_degps2,aero_pitch_Nm,thrust_pitch_Nm,ground_pitch_Nm,rigid_body_pitch_Nm,"
            "wing_lift_N,tail_lift_N,tail_wake_y_weighted_mps,bank_deg,sideslip_deg,roll_rate_degps,"
            "go_around,lowest_gear_clearance_m";
        for (const auto name:{"wing_L","wing_R","tail_L","tail_R","fin","gear_drag","other"})
            header+=QStringLiteral(",%1_pitch_Nm").arg(QString::fromLatin1(name));
        for (const auto& [name,wheel]:wheels)
        {
            const auto prefix=QStringLiteral(",wheel_")+QString::fromStdString(name);
            for (const auto suffix:{"_unloaded_x_m","_unloaded_y_m","_unloaded_z_m","_clearance_m","_compression_m",
                                    "_compression_rate_mps","_unloaded_vertical_mps","_loaded"})
                header+=prefix+QString::fromLatin1(suffix);
        }
    }
    if (test.thrustInterlock) header+=",at_mode,at_reason,effective_pct,cas_kt,at_clearance_m";
    struct SpringProbe {
        QString name;
        SpringForceGenerator* generator;
        SpringModel::LegacyLoadSample load{};
    };
    std::vector<SpringProbe> probes;
    if (test.audit)
    {
        for (const auto& [name,g]:body.forceGeneratorMap())
            if (auto* spring=dynamic_cast<SpringForceGenerator*>(g); spring && !spring->spring().usesAircraftWheelContact())
                probes.push_back({QString::fromStdString(name),spring});
        for (auto& p:probes) p.generator->spring().setLegacyLoadSample(&p.load);
        header+=",legacy_count,legacy_peak,legacy_y,legacy_step,legacy_compression,legacy_rate,legacy_spring,legacy_damper,legacy_strut_N,legacy_body_N,legacy_height,legacy_x,legacy_y_m,legacy_z";
        header+=",prior_up_y,post_up_y,post_force_y";
        for (int i=0;i<8;++i) header+=QString(",branch_%1_y").arg(i);
        header+=",dt,branches,peak_force_N,nz_filtered,energy_eligible,unload_g,contact_lock,release_s,go_input,load_valid,spoiler_deg,spoiler_target";
        for (auto key:{"position","world_v","local_v","rates","prior_force_body","net_body","ground","gravity","aero","engine","moment","impulse_world","delta_p_world","dv_body","inertia","attitude"})
            for (auto axis:{"x","y","z"}) header+=QString(",%1_%2").arg(key,axis);
        for (const auto& [name,wheel]:wheels)
            for (auto field:{"spring","damper","stop","long_N","side_N","patch_x","patch_y","patch_z","gap"})
                header+=QString(",%1_%2").arg(QString::fromStdString(name),field);
    }
    QFile rotations(raw.filePath(id+"_Rotation.csv"));
    QTextStream spin(&rotations);
    if(test.audit && RotationStudy::singleImpact){
        if(!rotations.open(QIODevice::NewOnly|QIODevice::WriteOnly))throw std::runtime_error("rotation capture");
        spin.setRealNumberPrecision(17);
        spin<<"t,leaf,h,mass,qw,qx,qy,qz,endW,endX,endY,endZ";
        for(auto key:{"cg","v","v1","w","w1","J","raw","received","H0","H1","deficit"})
            for(auto axis:{"x","y","z"})spin<<','<<key<<axis;
        spin<<",E0,E1,Jerr,Herr,EulerSame,MidSame,FourthSame,WorldSame\n";
    }
    QFile contacts(raw.filePath(id+"_Leaves.csv"));
    QTextStream stream(&contacts);
    if (test.audit && StructuralContact::study!=StructuralContact::Study::Off)
    {
        if (!contacts.open(QIODevice::WriteOnly|QIODevice::Truncate)) throw std::runtime_error("contact trace");
        stream.setRealNumberPrecision(17);
        stream<<"t,leaf,dt,name,mass,channel,meff,vn,rate,rest,ideal_J,gap,separator,compression,elastic,damper,strut,stop";
        for (auto key:{"r","n","v","rot","F","M","omega","netWorld","rawWorld","limited","dL","gyro","error","springWorld","vEnd","pointWorld"})
            for (auto axis:{"x","y","z"}) stream<<','<<key<<'_'<<axis;
        stream<<",qw,qx,qy,qz";
        if (StructuralContact::laboratory()) stream<<",postFrozenVn";
        stream<<'\n';
    }
    QFile balance(raw.filePath(id+"_Balance.csv"));
    QTextStream ledger(&balance);
    int expected=0, observed=0, stored=0;
    double worstLinear=0,worstEuler=0;
    Vector3D priorVelocity;
    const bool lab=StructuralContact::laboratory();
    if (lab) {
        if (!balance.open(QIODevice::WriteOnly|QIODevice::Truncate)) throw std::runtime_error("balance trace");
        ledger.setRealNumberPrecision(16);
        ledger<<"parent,leaf,index,start,end,dt,count,iterations,residual,relativeWork,linearError,eulerError,energyBefore,energyAfter";
        for (auto key:{"aero","engine","wheel","structure","other","raw","applied","deltaL","J","deltaP","split"})
            for (auto axis:{"x","y","z"}) ledger<<','<<key<<'_'<<axis;
        ledger<<"\n";
    }
    ForceMeasurementTrace measurement;
    if (lab || ForceMeasurement::trace) measurement.header(header,test.audit && !lab);
    ValidationTable telemetry(raw,id,header.toUtf8().constData());
    const bool fixture=test.fullRate ? test.keepFixture :
        test.flare.value_or(test.automaticTrim) && !idleCase && !manual && !recovery;
    if (fixture)
    {
        body.getFlightRecorder().reset();
        body.getFlightRecorder().recordInitialSample();
    }
    double firstMain=-1,firstNose=-1,takeoff=-1,go=-1,rotation=-1,flare=-1,bounce=-1,recontact=-1;
    double wheelsClear=-1,unloadedSince=-1;
    double beforeTHS=surfaces.trimL->getDeflection(),priorTAS=condition.tasMps;
    double peakGroundRate=0,peakLowRate=0,peakFlightRate=0,maxGroundMotion=0,peakNz=0;
    int unsafe=0,alphaConflict=0,contactMismatch=0,manualSamples=0,rearmSamples=0,contactTransitions=0,rows=0;
    bool main=false,noseLoaded=false,lostMain=false;
    double elapsed=0,lowSpeedTime=0;
    QString status="Completed";
    const double total=departure ? 115 : idleCase ? 26 : manual ? 25 : recovery ? 13 : 72;
    for (int tick=0;tick<total*test.hz;++tick)
    {
        const double t=tick*dt;
        if(ImpactExperiment::mass==-1 && tick==2768 && test.hz==60){
            // Branch from the recorded parent at 46.1333 s without resetting any state.
            StructuralContact::study=StructuralContact::Study::Joint;
            ImpactExperiment::mode=2;
        }
        double throttle=initialThrottle, pitch=0, brake=0;
        QString phase="Approach";
        const double agl=body.Height();
        const double pitchRate=RadiansToDegrees(body.angularVelocity().x);
        double mainClearance=1e9;
        for (const auto& [name,wheel]:wheels)
            if (wheel!=nose) mainClearance=std::min(mainClearance,wheelClearance(wheel));
        if (departure)
        {
            brake=t<5 || (t>=11 && t<17);
            throttle=t<5 || (t>=10 && t<17) ? 0 : t<10 ? 13 : 100;
            phase=t<5 ? "Parking" : t<17 ? "Taxi" : "Takeoff roll";
            const double rotateSpeed=narrow ? (test.input.massKg<50000 ? 65 : 73) :
                (test.input.massKg<400000 ? 73 : 82);
            if (t>=17 && rotation<0 && priorTAS>rotateSpeed)
                rotation=t;
            if (rotation>=0)
            {
                phase=takeoff<0 ? "Rotation" : "Initial climb";
                const double targetPitch=takeoff<0 ? 11 : 10;
                const double attitude=aircraft->snapshot().attitudeDeg.x;
                pitch=std::clamp(.045*(targetPitch-attitude)-.035*pitchRate,-.30,.34);
                if (takeoff>=0 && agl>20) throttle=85;
            }
        }
        else if (idleCase)
        {
            throttle=t<3 ? initialThrottle : 0;
            phase=t<3 ? "Stabilisation" : "Flight idle";
        }
        else if (manual)
        {
            const int direction=t>=4 && t<5 ? 1 : t>=9 && t<10 ? -1 : 0;
            FlightCalibrationAccess::requestManualTrim(airbus,direction,dt);
            if (test.automaticTrim && (tick==12*60 || tick==13*60))
            {
                settings.automaticTrim=!settings.automaticTrim;
                airbus.setFlightControlSettings(settings);
            }
            phase=direction ? "Manual trim" : t<12 ? "Override hold" : "Explicit re-arm";
        }
        else if (recovery)
        {
            throttle=t<6 ? 100 : 65;
            const double attitude=aircraft->snapshot().attitudeDeg.x;
            pitch=t<1.7 ? -.20 : std::clamp(.045*(7-attitude)-.045*pitchRate,-.30,.20);
            phase="High-alpha go-around recovery";
        }
        else
        {
            const double idleHeight=test.exercise==PhaseExercise::Bounce ? 12. : 6.;
            if (mainClearance<idleHeight || firstMain>=0)
                throttle=0;
            const double flareHeight=(test.exercise==PhaseExercise::Bounce ? 3.5 : narrow ? 10 : 17)+test.cueHeightOffset;
            if (mainClearance<flareHeight && flare<0)
                flare=t;
            if (flare>=0 && firstMain<0)
            {
                phase="Flare";
                if (test.exercise!=PhaseExercise::Bounce)
                {
                    const double target=narrow ? 4. : 5.;
                    if (test.pilot==DiagnosticPilot::Common)
                    {
                        const auto& snapshot=aircraft->snapshot();
                        const double weight=AirbusFBW::ramp(t-flare,0,.85);
                        const double ease=AirbusFBW::ramp(t-flare,3.,3.+test.releaseSeconds);
                        const double correction=.043*(target-snapshot.attitudeDeg.x)-.035*pitchRate;
                        pitch=weight*std::clamp(test.stickScale*(.045+(1-.82*ease)*correction),.018,.32);
                    }
                    else if (test.flare.has_value())
                    {
                        // Matched diagnostic pilot procedure: ease back-pressure
                        // during a float and keep a small pull until contact.
                        const double eased=AirbusFBW::lerp(target,2.8,AirbusFBW::ramp(t-flare,3.,5.5));
                        pitch=std::clamp(.045*(eased-aircraft->snapshot().attitudeDeg.x)-.035*pitchRate,.02,.26);
                    }
                    else if (t-flare<(narrow ? 3. : 4.5))
                        pitch=std::clamp(.045*(target-aircraft->snapshot().attitudeDeg.x)-.035*pitchRate,-.12,.26);
                }
            }
            if (firstMain>=0)
            {
                phase=main ? (noseLoaded ? "Rollout" : "Main touchdown") : "Bounce";
                if (test.exercise==PhaseExercise::Landing || test.exercise==PhaseExercise::Bounce)
                {
                    brake=noseLoaded || t-firstMain>2 ? .52 : 0;
                    pitch=main && !noseLoaded ? -.045 : 0;
                }
            }
            const double missedApproachHeight=test.goAroundClearance.value_or(test.flare.has_value() && narrow ? 12. : 22.);
            const bool lateGo=test.goAroundAfterNose ? firstNose>=0 && t-firstNose>=*test.goAroundAfterNose :
                test.goAroundAfterBounce ? bounce>=0 && t-bounce>=.1 : firstMain>=0 && t-firstMain>=.65;
            if (go<0 && ((test.exercise==PhaseExercise::EarlyGoAround && mainClearance<missedApproachHeight) ||
                         (test.exercise==PhaseExercise::LateGoAround && lateGo)))
                go=t;
            if (go>=0)
            {
                throttle=100;
                brake=0;
                phase=firstMain<0 ? "Pre-contact go-around" : "Post-contact go-around";
                const double attitude=aircraft->snapshot().attitudeDeg.x;
                pitch=t-go<.65 ? .08 : std::clamp(.055*(10-attitude)-.045*pitchRate,-.40,.32);
                if (agl>30) throttle=85;
            }
        }
        if (test.replayPitch)
            pitch=tick<test.replayPitch->size() ? (*test.replayPitch)[tick] : 0.;
        if (test.capturedPitch)
            test.capturedPitch->push_back(pitch);
        const double roll=test.rollProbe && t>4 && t<7 ? .35 : 0.;
        if (test.perturb==4 && tick==0) pitch+=.0001;
        const AirbusFBW::Axes axes{pitch,roll,0};
        airbus.setFlightControlPilot({axes,axes,{}});
        if (test.directLaw)
            for (auto* elevator:{surfaces.elevatorL,surfaces.elevatorR})
                body.hydraulics().setDeflection(elevator,static_cast<float>(-pitch*35),0);
        // The historical pilot script writes even when the lever is stationary.
        // In the interlock exercise only a changed request takes the lever back.
        if (!test.thrustInterlock || departure || throttle!=initialThrottle)
            body.setPower(static_cast<float>(throttle));
        if (test.thrustInterlock && (tick==3*test.hz/2 || (departure && (tick==7*test.hz || tick==19*test.hz))))
            airbus.selectAutothrust(false);
        for (const auto& [name,wheel]:wheels)
        {
            const auto request=wheel==nose ? 0. : brake;
            wheel->spring().setAircraftBrake(request);
            wheel->spring().setDrivingState(request>0 ? SpringModel::DrivingState::BRAKE : SpringModel::DrivingState::NEUTRAL);
        }
        const bool wasLoaded=main || noseLoaded;
        const double priorAGL=agl;
        const auto v0=body.velocity();
        const auto priorUp=body.toLocalFrame(body.position().Unit());
        const auto priorForce=airbus.legacyControllerForce(); // historical comparison column
        for (auto& p:probes) p.load={};
        StepImpulseAudit audit;
        struct Scope {
            StepImpulseAudit* previous;
            ~Scope(){ StepImpulseAudit::current=previous; }
        } scope{StepImpulseAudit::current};
        if (test.audit) StepImpulseAudit::current=&audit;
        std::optional<ImpactLab::Set> constraints;
        struct RestoreSet {
            ImpactLab::Set* previous=ImpactLab::active;
            ~RestoreSet(){ ImpactLab::active=previous; }
        } restoreSet;
        if (StructuralContact::study>=StructuralContact::Study::Combined)
            ImpactLab::active=&constraints.emplace();
        std::optional<JointLab::Batch> joint;
        JointLab::Scope scope4FF(StructuralContact::study>=StructuralContact::Study::Joint?&joint.emplace():nullptr);
        ImpactExperiment::parentTime=t;
        priorVelocity=v0;
        if (contacts.isOpen()) audit.observe=[&](const auto& b,Vector3D omega,QuarternionD q) {
            if(ImpactExperiment::bottom>=0){
                for(const auto& [name,wheel]:wheels){
                    auto& s=wheel->spring();
                    const auto& contact=s.aircraftContact();
                    const double clearance=s.getHeightData().Height()+AircraftWheel::legacyHeightBias;
                    if(clearance>.05 && contact.normal==0)continue;
                    const auto n=QVRotate(~body.getGroundOrientation(),
                        QVRotate(s.getHeightData().qNormal().toDouble(),Vector3D(0,1,0)));
                    std::fprintf(stderr,"WH,%llu,%.15g,%d,%.15g,%s,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g\n",
                        PhysicsMath::counts.steps,t,audit.branches,b.dt,name.c_str(),clearance,
                        contact.compression,s.aircraftStroke(),s.unloadedLength()-s.separatorDistance(),
                        contact.compressionRate,contact.normal,contact.omega,n.x,n.y,n.z);
                }
            }
            if(rotations.isOpen()){
                const auto& I=body.inertiaMatrix();
                const auto end=body.getOrientation();
                const auto w1=body.angularVelocity();
                const auto h0=QVRotate(q,I*omega),h1=QVRotate(end,I*w1);
                const auto impulse=QVRotate(q,b.applied)*b.dt;
                spin<<t<<','<<audit.branches<<','<<b.dt<<','<<body.getMass()
                    <<','<<q.n<<','<<q.v.x<<','<<q.v.y<<','<<q.v.z
                    <<','<<end.n<<','<<end.v.x<<','<<end.v.y<<','<<end.v.z;
                for(auto x:{body.cg(),priorVelocity,body.velocity(),omega,w1,b.force*b.dt,b.torque*b.dt,impulse,h0,h1,b.torque*b.dt-impulse})
                    spin<<','<<x.x<<','<<x.y<<','<<x.z;
                spin<<','<<.5*(omega*(I*omega))<<','<<.5*(w1*(I*w1))
                    <<','<<((body.velocity()-priorVelocity)*body.getMass()-b.force*b.dt).Magnitude()
                    <<','<<(h1-h0-impulse).Magnitude();
                for(int mode:{0,4,3,5}){
                    // Shadow the received moment without a second limiter or impact application.
                    RotationStudy::State state{omega,q};
                    RotationStudy::Step sample;
                    if(mode==0){
                        state.w+=RotationStudy::rate(I,PhysicsMath::inverse(I),omega,b.applied)*b.dt;
                        state.q=RotationStudy::unit(q+q*state.w*b.dt/2.);
                    }else state=RotationStudy::advance(mode,state,I,PhysicsMath::inverse(I),b.applied,b.dt,sample);
                    spin<<','<<(QVRotate(RotationStudy::unit(state.q),I*state.w)-h0-impulse).Magnitude();
                }
                spin<<'\n';
                if(!lab)priorVelocity=body.velocity();
            }
            if (lab) {
                const auto dp=(body.velocity()-priorVelocity)*body.getMass();
                const double err=(dp-b.force*b.dt).Magnitude();
                worstLinear=std::max(worstLinear,err);
                worstEuler=std::max(worstEuler,b.error.Magnitude());
                const auto& m=audit.torqueWorld;
                {
                    const auto& I=body.inertiaMatrix();
                    auto energy=[&](Vector3D v,Vector3D w){return .5*(body.getMass()*(v*v)+w*(I*w));};
                    auto dl=QVRotate(body.getOrientation(),I*body.angularVelocity())-QVRotate(q,I*omega);
                    ledger<<t<<','<<audit.branches<<','<<audit.nestedIndex<<','<<t+audit.elapsed<<','<<t+audit.elapsed+b.dt
                          <<','<<b.dt<<','<<(constraints?constraints->count:0)<<','<<(constraints?constraints->iterations:0)
                          <<','<<(constraints?constraints->residual:0)<<','<<(constraints?constraints->work:0)
                          <<','<<err<<','<<b.error.Magnitude()<<','<<energy(priorVelocity,omega)
                          <<','<<energy(body.velocity(),body.angularVelocity());
                    for (auto v:{m[0],m[1],m[2],m[3],b.torque-m[0]-m[1]-m[2]-m[3],b.torque,
                                 QVRotate(q,b.applied),dl,b.force*b.dt,dp,constraints?QVRotate(q,constraints->angular):Vector3D{}})
                        ledger<<','<<v.x<<','<<v.y<<','<<v.z;
                    ledger<<'\n';
                }
                priorVelocity=body.velocity();
            }
            for (auto& p:probes)
            {
                const auto& s=p.generator->observation();
                if (!s.valid || (s.gap>.12 && s.force.Magnitude()<1)) continue;
                const auto response=StructuralContact::evaluate(body.getMass(),body.inertiaMatrix(),s.arm,s.normal,s.velocity,s.rest,b.dt);
                stream<<t<<','<<audit.branches<<','<<b.dt<<','<<p.name<<','<<body.getMass()<<','
                    <<p.generator->spring().channelMass()<<','<<response.mass<<','<<response.speed<<','<<s.load.rate
                    <<','<<s.rest<<','<<response.impulse<<','<<s.gap<<','<<s.separator<<','<<s.load.compression
                    <<','<<s.load.spring<<','<<s.load.damper<<','<<s.load.strutStop<<','<<s.load.bodyStop;
                for (auto v:{s.arm,s.normal,s.velocity,s.rotational,s.force,s.arm^s.force,omega,b.force,b.torque,
                             b.applied,b.angularChange,b.gyro,b.error,b.spring,body.velocity(),s.pointWorld})
                    stream<<','<<v.x<<','<<v.y<<','<<v.z;
                stream<<','<<q.n<<','<<q.v.x<<','<<q.v.y<<','<<q.v.z;
                if (lab) stream<<','<<s.normal*(QVRotate(~q,body.velocity())+(body.angularVelocity()^s.arm));
                stream<<'\n';
            }
            // K3A deterministic prefix replay. Switch only after historical
            // leaf 2 has committed, so the third leaf retains all hidden state.
            if(ImpactExperiment::forkMethod && tick==2768 && test.hz==60 && audit.branches==2){
                const int route=ImpactExperiment::forkMethod;
                const auto I=body.inertiaMatrix();
                const auto pose=body.getOrientation();
                std::fprintf(stderr,"INCOMING,%d,%.17g,%.17g,%.17g",route,t,b.dt,body.getMass());
                for(auto v:{body.position(),body.velocity(),body.angularVelocity(),body.cg(),body.getForce(),body.getTorque(),priorForce})
                    std::fprintf(stderr,",%.17g,%.17g,%.17g",v.x,v.y,v.z);
                for(double x:{pose.n,pose.v.x,pose.v.y,pose.v.z,I.e11,I.e12,I.e13,I.e22,I.e23,I.e33,
                              double(throttle),double(pitch),double(brake)})
                    std::fprintf(stderr,",%.17g",x);
                std::fputc('\n',stderr);
                for(const auto& [name,gen]:wheels){
                    auto& s=gen->spring();
                    std::fprintf(stderr,"GEAR,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                        s.getWheelSpeed(),s.wheelAnglePosition(),s.aircraftContact().normal,
                        s.aircraftContact().brakeRequest,s.displacementDistance(),s.getWheelRadius(),
                        s.aircraftStroke(),s.getHeightData().Height());
                }
                RotationStudy::method=ImpactExperiment::forkSpin;
                if(route==2)ImpactExperiment::mode=3; // unrestricted historical force
                if(route==3)StructuralContact::study=StructuralContact::Study::Effective;
                if(route>=4){
                    StructuralContact::study=StructuralContact::Study::Joint;
                    ImpactExperiment::mode=3;
                    ImpactExperiment::bottom=route==4?0:route==5?2:route==7?4:3;
                    ImpactExperiment::block=route==8;
                    ImpactExperiment::bounded=route==8;
                    ImpactLab::active=&constraints.emplace();
                    JointLab::active=&joint.emplace();
                }
            }
        };
        if (lab || ForceMeasurement::trace) measurement.before(airbus);
        if(ImpactExperiment::rate){
            SuspensionStudy::Probe sample;
            sample.mode=ImpactExperiment::rate==360?2:1;
            SuspensionStudy::Scope timing(sample);
            aircraft->step(dt);
        }else aircraft->step(dt);
        if (lab) {
            expected+=audit.expected;
            observed+=audit.branches;
            stored+=audit.stored;
            if (!audit.complete() || std::abs(dt-audit.elapsed)>1e-10)
                throw std::runtime_error("incomplete contact observation");
        }
        elapsed=t+dt;
        const auto& s=aircraft->snapshot();
        if (!finite(s.total.force) || !finite(s.total.moment) || !std::isfinite(s.tas) ||
            s.altitude<-3 || std::abs(s.attitudeDeg.x)>35 || std::abs(s.attitudeDeg.y)>45 ||
            s.tas>165 || s.altitude>550)
        {
            status="Flight guard";
            break;
        }
        const auto& law=airbus.flightControlDiagnostic();
        const auto& m=airbus.flightControlMeasurements();
        const auto& trim=airbus.automaticTrimDiagnostic();
        const bool oldMain=main;
        main=false;
        for (const auto& [name,wheel]:wheels)
            if (wheel!=nose) main |= wheel->spring().isGroundContact();
        noseLoaded=nose->spring().isGroundContact();
        const double ths=surfaces.trimL->getDeflection();
        const double actualRate=(ths-beforeTHS)/dt;
        const double accel=(s.tas-priorTAS)/dt;
        beforeTHS=ths;
        priorTAS=s.tas;
        if (m.wow!=wasLoaded && tick>2) ++contactMismatch;
        if (wasLoaded!=(main || noseLoaded)) ++contactTransitions;
        if (main && firstMain<0) firstMain=elapsed;
        if (noseLoaded && firstNose<0) firstNose=elapsed;
        if (oldMain && !main && firstMain>=0)
            lostMain=true;
        if (lostMain && !main && bounce<0 && !departure) bounce=elapsed;
        if (bounce>=0 && main && recontact<0) recontact=elapsed;
        if (!main && !noseLoaded && (rotation>=0 || go>=0))
        {
            if (unloadedSince<0) unloadedSince=elapsed;
            if (wheelsClear<0 && elapsed-unloadedSince>=.25) wheelsClear=unloadedSince;
            if (agl>6 && takeoff<0) takeoff=elapsed;
        }
        else
            unloadedSince=-1;
        if (m.wow)
        {
            peakGroundRate=std::max(peakGroundRate,std::abs(trim.rate));
            maxGroundMotion=std::max(maxGroundMotion,std::abs(actualRate));
        }
        if (priorAGL<15 && !manual)
        {
            peakLowRate=std::max(peakLowRate,std::abs(trim.rate));
            unsafe+=std::abs(trim.rate)>1.e-6;
        }
        peakFlightRate=std::max(peakFlightRate,std::abs(trim.rate));
        const bool alphaPriority=m.alphaEnvelope && (law.alphaWeight>0 || m.alpha>=m.alphaProt-.5);
        alphaConflict+=alphaPriority && trim.rate*airbus.automaticTrimParameters().noseUpSign>0;
        manualSamples+=trim.status==AirbusAutoTrim::Status::Manual;
        rearmSamples+=manual && t>13.1 && trim.status==AirbusAutoTrim::Status::Manual;
        peakNz=std::max(peakNz,m.nz);
        if (!departure && !idleCase && !manual && !recovery && go<0 && main && s.groundSpeed<1.5 &&
            firstMain>=0 && elapsed-firstMain>4) lowSpeedTime+=dt;
        if (fixture && tick%3==0) aircraft->record(.05);
        if (test.fullRate || tick%3==0 || wasLoaded!=(main || noseLoaded))
        {
            const auto along=pathAlong(s);
            const double prop=propulsion(s)*along;
            const double weight=load(s,ForceGroup::Gravity).wrench.force*along;
            const double ground=load(s,ForceGroup::Ground).wrench.force*along;
            double profileDrag=0, induced=0, control=0;
            for (const auto& c:s.components)
            {
                profileDrag-=c.profileDragForce*along;
                induced-=c.inducedDragForce*along;
                control-=c.controlDragForce*along;
            }
            const auto drag=[&](ForceGroup group){return -load(s,group).wrench.force*along;};
            QStringList row{decimal(elapsed),phase,QString::number(settings.automaticTrim),
                QString::fromLatin1(AirbusAutoTrim::statusName(trim.status))};
            numbers(row,{double(m.wow),double(main || noseLoaded),double(main),double(noseLoaded),
                s.altitude,mainClearance,trim.clearance,s.ias/.514444,s.tas/.514444,accel,s.flightPathDeg,
                s.attitudeDeg.x,RadiansToDegrees(body.angularVelocity().x),s.aoa,m.nz,pitch,law.command.pitch,
                surfaces.elevatorL->getDeflection(),settings.automaticTrim ? trim.targetL : ths,
                settings.automaticTrim ? trim.targetR : surfaces.trimR->getDeflection(),ths,surfaces.trimR->getDeflection(),
                actualRate,trim.rate,law.alphaWeight,double(trim.noseUpBlocked),double(law.flags),s.flap.value_or(0),
                s.slat.value_or(0),s.gearExtension,double(s.gearCommandedDown),throttle,prop,weight,ground,
                prop+weight+ground-s.total.force*along,profileDrag,induced,control,drag(ForceGroup::GearDrag),
                drag(ForceGroup::Parasite),drag(ForceGroup::LeftWing)+drag(ForceGroup::RightWing),
                drag(ForceGroup::LeftTail)+drag(ForceGroup::RightTail),drag(ForceGroup::Fin),s.total.force*along,s.total.moment.x});
            for (const auto& [name,wheel]:wheels) row<<decimal(wheel->spring().aircraftContact().normal);
            for (const auto& engine:aircraft->engines()) numbers(row,{engine.thrust,engine.n1.value_or(0)});
            if (test.independentAilerons.has_value())
                numbers(row,{double(static_cast<BAAirbus380JSONRigidBody&>(airbus).aileronScheduleActive()),
                    body.hydraulics().getDeflection(surfaces.aileronL),body.hydraulics().getDeflection(surfaces.aileronR),
                    surfaces.aileronL->getDeflection(),surfaces.aileronR->getDeflection()});
            if (test.flare.has_value())
            {
                const auto& flare=law.flare;
                row<<QString::fromLatin1(AirbusFlare::modeName(flare.mode));
                numbers(row,{flare.clearance,flare.referencePitch,flare.blend,double(flare.protectionPriority),
                    double(flare.holdTrim)});
            }
            if (test.fullRate)
            {
                const auto pitchMoment=[&](ForceGroup group) { return load(s,group).wrench.moment.x; };
                const double thrustPitch=pitchMoment(ForceGroup::LeftEngine)+pitchMoment(ForceGroup::RightEngine);
                const auto& f=law.flare;
                const auto& leftTail=load(s,ForceGroup::LeftTail);
                const auto& rightTail=load(s,ForceGroup::RightTail);
                numbers(row,{s.mass,s.cg.x,s.cg.y,s.cg.z,double(settings.law),pitch,f.seed,f.pilotTerm,f.rateTerm,
                    f.restoringCue,f.speedCue,f.target,law.normalElevatorDemand,s.verticalSpeedMps,
                    (RadiansToDegrees(body.angularVelocity().x)-pitchRate)/dt,
                    s.beforeIntegration.moment.x-thrustPitch-pitchMoment(ForceGroup::Ground)-pitchMoment(ForceGroup::Gravity),
                    thrustPitch,pitchMoment(ForceGroup::Ground),s.total.moment.x,
                    load(s,ForceGroup::LeftWing).lift+load(s,ForceGroup::RightWing).lift,
                    leftTail.lift+rightTail.lift,(leftTail.wakeSum.y+rightTail.wakeSum.y)/
                        std::max(1.e-9,leftTail.area+rightTail.area),
                    s.attitudeDeg.y,s.sideslip,RadiansToDegrees(-body.angularVelocity().z),double(m.goAround),
                    std::min(mainClearance,wheelClearance(nose))});
                for (const auto group:groups) row<<decimal(pitchMoment(group));
                for (const auto& [name,wheel]:wheels)
                {
                    auto& spring=wheel->spring();
                    const auto pos=spring.aircraftUnloadedPoint(wheel->getContactPoint());
                    const auto velocity=body.toNonLocalFrame(body.getTotalBodyVelocity(pos));
                    const auto up=QVRotate(body.getGPSLocation().makeQOrientation(),Vector3D(0,1,0));
                    numbers(row,{pos.x,pos.y,pos.z,wheelClearance(wheel),spring.aircraftContact().compression,
                        spring.aircraftContact().compressionRate,velocity*up,double(spring.isGroundContact())});
                }
            }
            if (test.thrustInterlock)
            {
                row<<airbus.autothrust().label()<<airbus.autothrust().reason;
                numbers(row,{body.getPower(0),airbus.thrustSample().cas,airbus.thrustSample().clearance});
            }
            if (test.audit)
            {
                SpringProbe* worst=nullptr;
                double sumY=0,peak=0;
                for (auto& p:probes)
                {
                    if (p.load.step<=0) continue;
                    const auto force=p.generator->spring().getBodyForce();
                    sumY+=force.y;
                    if (force.Magnitude()>peak) { peak=force.Magnitude(); worst=&p; }
                }
                row<<QString::number(probes.size())<<(worst ? worst->name : QString("-"));
                const auto data=worst ? worst->load : SpringModel::LegacyLoadSample{};
                const auto point=worst ? worst->generator->getContactPoint() : Vector3D(0,0,0);
                numbers(row,{sumY,data.step,data.compression,data.rate,data.spring,data.damper,data.strutStop,
                    data.bodyStop,worst ? worst->generator->Height() : 0.,point.x,point.y,point.z});
                numbers(row,{priorUp.y,body.toLocalFrame(body.position().Unit()).y,
                    airbus.legacyControllerForce().y});
                for (double sample:audit.branchY) numbers(row,{sample});
                numbers(row,{dt,double(audit.branches),audit.peak,law.nzFiltered,double(law.energyEligible),law.unload,
                    double(law.contactLock),law.clearTime,double(m.goAround),double(m.loadMeasured),airbus.spoilerAngle(0),airbus.spoilerTarget(0)});
                const auto vector=[&](const auto& v){ numbers(row,{v.x,v.y,v.z}); };
                vector(body.position()); vector(body.velocity()); vector(body.velocityBody()); vector(body.angularVelocity());
                vector(priorForce); vector(s.beforeIntegration.force);
                const auto groundForce=load(s,ForceGroup::Ground).wrench.force;
                const auto gravityForce=load(s,ForceGroup::Gravity).wrench.force;
                vector(groundForce); vector(gravityForce);
                vector(s.beforeIntegration.force-groundForce-gravityForce-propulsion(s));
                vector(propulsion(s)); vector(s.total.moment); vector(audit.impulse);
                vector((body.velocity()-v0)*s.mass); vector(body.toLocalFrame(body.velocity()-v0));
                numbers(row,{m.pitchInertia,m.yawInertia,m.rollInertia}); vector(s.attitudeDeg);
                for (const auto& [name,wheel]:wheels)
                {
                    auto& sp=wheel->spring();
                    const auto& w=sp.aircraftContact();
                    auto& surface=sp.getHeightData();
                    const auto normal=QVRotate(~body.getGroundOrientation(),QVRotate(surface.qNormal().toDouble(),Vector3D(0,1,0)));
                    const double gap=surface.Height()+AircraftWheel::legacyHeightBias;
                    const auto patch=sp.aircraftPatch(wheel->getContactPoint(),gap,normal);
                    const auto terms=AircraftWheel::compliantLoad(std::max(0.,-gap),sp.aircraftStroke(),w.compressionRate,sp.aircraftSpringStiffness(),sp.aircraftDamping());
                    numbers(row,{terms.spring,terms.damper,terms.bumpStop,w.longitudinal,w.lateral,patch.x,patch.y,patch.z,gap});
                }
            }
            if (lab || ForceMeasurement::trace) measurement.append(row,airbus,test.audit && !lab ? &audit : nullptr);
            telemetry.row(row);
            ++rows;
        }
        if ((departure || go>=0) && takeoff>=0 && elapsed-takeoff>9 && agl>43) break;
        if (lowSpeedTime>2) break;
    }
    for (auto& p:probes) p.generator->spring().setLegacyLoadSample(nullptr);
    if (status=="Completed")
    {
        if (departure && (takeoff<0 || body.Height()<=20)) status="Liftoff or climb incomplete";
        if (!departure && !idleCase && !manual && !recovery && test.exercise!=PhaseExercise::EarlyGoAround && firstMain<0)
            status="Main touchdown not reached";
        if (test.exercise==PhaseExercise::Bounce && recontact<0) status="Bounce and recontact not both observed";
        if (go>=0 && body.Height()<20) status="Go-around climb incomplete";
        if (test.exercise==PhaseExercise::EarlyGoAround && (go<0 || firstMain>=0))
            status="Pre-touchdown go-around contacted runway or was not reached";
    }
    if(rotations.isOpen()){
        spin.flush();
        if(spin.status()!=QTextStream::Ok)throw std::runtime_error("rotation trace write");
    }
    if (lab) {
        ledger.flush();
        stream.flush();
        QFile file(raw.filePath(id+"_Coverage.csv"));
        if (ledger.status()!=QTextStream::Ok || stream.status()!=QTextStream::Ok ||
            !file.open(QIODevice::WriteOnly|QIODevice::Truncate)) throw std::runtime_error("contact output failed");
        QTextStream coverage(&file);
        coverage<<"ExpectedLeafCount,ObservedLeafCount,StoredLeafCount,DroppedLeafCount,AuditComplete,maxLinearNs,maxEulerNms\n"
                <<expected<<','<<observed<<','<<stored<<','<<observed-stored<<','<<int(expected==stored)
                <<','<<worstLinear<<','<<worstEuler<<'\n';
    }
    telemetry.finish();
    QString replay;
    if (fixture)
    {
        const auto path=output.filePath(id+".bin");
        replay="Save or read-back failed";
        if (ReplayLibrary::save(body,path,QStringLiteral("EGLL")))
        {
            auto dest=create(type);
            auto& reader=dest->body().getFlightRecorder();
            const auto info=DataRecorder::inspect(path);
            bool loaded=info && reader.accepts(*info) && reader.load(path.toStdString());
            if (loaded)
            {
                const auto replaySurfaces=dest->surfaces();
                for (const auto fraction:{0.,1.,.45})
                {
                    const auto time=info->duration*fraction;
                    loaded &= reader.seek(time) && body.getFlightRecorder().seek(time) &&
                        replaySurfaces.trimL->getDeflection()==surfaces.trimL->getDeflection() &&
                        replaySurfaces.elevatorL->getDeflection()==surfaces.elevatorL->getDeflection();
                }
            }
            if (loaded) replay="Verified";
        }
    }
    QStringList stats{id,status,replay};
    numbers(stats,{elapsed,rotation,wheelsClear,takeoff,flare,firstMain,firstNose,bounce,recontact,go,
        peakGroundRate,maxGroundMotion,peakLowRate,peakFlightRate,double(unsafe),double(alphaConflict),
        double(contactMismatch),double(contactTransitions),double(manualSamples),double(rearmSamples),peakNz,double(rows)});
    summary.row(stats);
}
}

int FlightCalibration::runAirbusTrimPhases(const QString& directory,bool flareValidation,bool aileronValidation)
{
    try
    {
        const QDir out(directory);
        if (!QDir().mkpath(out.filePath("Telemetry")))
            return 2;
        const QDir raw(out.filePath("Telemetry"));
        ValidationTable summary(out,"PhaseSummary","test,status,native_replay,seconds,rotation_s,wheels_clear_s,climb_above_6m_s,"
            "flare_s,first_main_s,first_nose_s,contact_loss_s,recontact_s,go_around_command_s,peak_loaded_cmd_degps,"
            "peak_loaded_actual_degps,peak_below_15m_cmd_degps,peak_auto_cmd_degps,low_clearance_command_steps,"
            "alpha_conflict_steps,contact_measurement_mismatch_steps,contact_edges,manual_override_steps,"
            "manual_latch_after_rearm_steps,peak_nz,telemetry_rows");
        ValidationTable idle(out,"A320IdleFixedState","test,point,accepted_throttle_pct,throttle_pct,IAS_proxy_kt,"
            "alpha_deg,gamma_deg,thrust_along_N,gravity_along_N,drag_N,net_along_N,accel_mps2,gear_drag_N");
        for (const auto type:{Aircraft::A320,Aircraft::A380})
        for (const bool heavy:{false,true})
        for (const bool enabled:{false,true})
        {
            const bool narrow=type==Aircraft::A320;
            if (aileronValidation && narrow)
                continue;
            const double mass=narrow ? (heavy ? 62500. : 42800.) : (heavy ? 500000. : 350000.);
            const double speed=narrow ? (heavy ? 145. : 130.) : (heavy ? 177. : 155.);
            const FlightCalibration::Input landing{type,A320TrimCase::Approach,mass,230,speed,4,-3,true};
            auto departure=landing;
            departure.configuration=3;
            departure.speed+=12;
            const auto execute=[&](QString name,const Input& input,PhaseExercise exercise) {
                phaseRun(out,raw,{name,input,exercise,flareValidation || enabled,
                    flareValidation ? std::optional<bool>(aileronValidation || enabled) : std::nullopt,
                    aileronValidation ? std::optional<bool>(enabled) : std::nullopt},summary,idle);
            };
            execute("Departure",departure,PhaseExercise::Departure);
            execute("Landing",landing,PhaseExercise::Landing);
            execute("Bounce",landing,PhaseExercise::Bounce);
            execute("GoAroundAir",landing,PhaseExercise::EarlyGoAround);
            execute("GoAroundGround",landing,PhaseExercise::LateGoAround);
            if (flareValidation)
                continue;
            auto manual=landing;
            manual.altitudeFt=1300;
            phaseRun(out,raw,{"Manual",manual,PhaseExercise::Manual,enabled},summary,idle);
            auto recovery=landing;
            recovery.altitudeFt=625;
            phaseRun(out,raw,{"AlphaRecovery",recovery,PhaseExercise::AlphaRecovery,enabled},summary,idle);
            if (narrow)
                for (const auto config:{3,4,5})
                {
                    auto approach=landing;
                    approach.altitudeFt=1000;
                    approach.configuration=config;
                    phaseRun(out,raw,{QStringLiteral("Idle_CONF%1").arg(config==5 ? QStringLiteral("FULL") :
                        QString::number(config-1)),approach,PhaseExercise::Idle,enabled},summary,idle);
                }
        }
        summary.finish();
        idle.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Airbus trim phase validation: %s\n",error.what());
        return 2;
    }
}
