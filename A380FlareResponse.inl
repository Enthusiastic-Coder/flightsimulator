int FlightCalibration::runA380FlareResponse(const QString& directory)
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
        ValidationTable idle(out,"IdleFixedState","test,point");
        ValidationTable geometry(out,"LandingGearGeometryAudit","mass_kg,pitch_deg,leg,attachment_x_m,attachment_y_m,"
            "attachment_z_m,unloaded_x_m,unloaded_y_m,unloaded_z_m,unloaded_clearance_above_lowest_m,"
            "settled_support_load_N,settled_support_shift_m,stroke_m,stiffness_Npm,damping_Nspm");
        ValidationTable candidates(out,"FlareCandidates","candidate,stick_gain_deg,rate_gain_s,attitude_cue_gain,speed_cue_gain_s_per_m");
        ValidationTable elevator(out,"ElevatorAuthority","mass_kg,configuration,IAS_proxy_kt,aoa_deg,elevator_deg,stabiliser_deg,"
            "wing_pitch_Nm,tail_pitch_Nm,engine_pitch_Nm,total_pitch_Nm,tail_lift_N");
        auto cue=AirbusFlare::a380;
        cue.stabilityGain*=.5;
        cue.speedCueGain*=.5;
        auto damping=AirbusFlare::a380;
        damping.rateDamping=.85;
        auto stick=AirbusFlare::a380;
        stick.stickGain=29;
        const std::array profiles{std::pair{"Accepted",AirbusFlare::a380},std::pair{"HalfCue",cue},
                                  std::pair{"ReducedDamping",damping},std::pair{"Stick29",stick}};
        for (const auto& [name,p]:profiles)
        {
            QStringList row{QString::fromLatin1(name)};
            numbers(row,{p.stickGain,p.rateDamping,p.stabilityGain,p.speedCueGain});
            candidates.row(row);
        }
        const auto execute=[&](PhaseScenario test) {
            if (test.input.configuration==5)
                test.name.prepend("Full_");
            test.fullRate=true;
            phaseRun(out,raw,test,summary,idle);
        };
        for (const auto& [mass,speed,config]:std::array<std::array<int,3>,5>{{
              {350000,155,4},{500000,177,4},{300000,140,4},{400000,150,4},{400000,160,5}}})
        {
            const Input input{Aircraft::A380,A320TrimCase::Approach,double(mass),230,double(speed),config,-3,true};
            if (auto airframe=create(Aircraft::A380); airframe && airframe->ready())
            {
                auto& body=airframe->body();
                body.setMass(mass);
                std::vector<std::pair<std::string,WheelSpringForceGenerator*>> wheels;
                std::vector<WheelSpringForceGenerator*> supports;
                for (const auto& [name,force]:body.forceGeneratorMap())
                    if (auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(force))
                    {
                        wheels.emplace_back(name,wheel);
                        supports.push_back(wheel);
                    }
                const auto fitted=AircraftWheel::staticSupport(supports,body.cg(),mass*gravity,
                    AircraftWheel::StaticSupportMode::AuthoredGeometry);
                for (const double pitch:{-1.,0.,1.,2.,3.,4.,5.,6.})
                {
                    const auto attitude=MathSupport<double>::MakeQ(pitch,0,0);
                    std::vector<double> heights;
                    for (const auto& [name,wheel]:wheels)
                        heights.push_back(QVRotate(attitude,wheel->spring().aircraftUnloadedPoint(wheel->getContactPoint())).y);
                    const double lowest=*std::min_element(heights.begin(),heights.end());
                    for (std::size_t i=0;i<wheels.size();++i)
                    {
                        const auto& [name,wheel]=wheels[i];
                        const auto point=wheel->getContactPoint();
                        const auto& spring=wheel->spring();
                        const auto unloaded=spring.aircraftUnloadedPoint(point);
                        QStringList row{decimal(mass),decimal(pitch),QString::fromStdString(name)};
                        numbers(row,{point.x,point.y,point.z,unloaded.x,unloaded.y,unloaded.z,heights[i]-lowest,
                            i<fitted.size() ? fitted[i].normal : -1.,
                            i<fitted.size() ? (fitted[i].point-unloaded).Magnitude() : -1.,
                            spring.aircraftStroke(),spring.aircraftSpringStiffness(),spring.aircraftDamping()});
                        geometry.row(row);
                    }
                }
                const auto trimmed=run(input,true,false);
                if (trimmed.trim.converged && trimmed.sample)
                {
                    Evaluation eval(Aircraft::A380,*airframe);
                    const auto point=trimmed.sample->point;
                    for (const double delta:{-10.,-5.,-2.,0.,2.,5.,10.})
                    {
                        auto controls=solutionControls(Aircraft::A380,point);
                        controls.elevator+=delta;
                        const auto sensed=eval.sample(trimmed.condition,point,controls,{},true);
                        if (!sensed)
                            continue;
                        const auto& snapshot=sensed->loads;
                        const auto& leftTail=load(snapshot,ForceGroup::LeftTail);
                        const auto& rightTail=load(snapshot,ForceGroup::RightTail);
                        QStringList row;
                        numbers(row,{double(mass),double(config),double(speed),snapshot.aoa,controls.elevator,controls.trim,
                            load(snapshot,ForceGroup::LeftWing).wrench.moment.x+load(snapshot,ForceGroup::RightWing).wrench.moment.x,
                            leftTail.wrench.moment.x+rightTail.wrench.moment.x,
                            load(snapshot,ForceGroup::LeftEngine).wrench.moment.x+load(snapshot,ForceGroup::RightEngine).wrench.moment.x,
                            snapshot.total.moment.x,leftTail.lift+rightTail.lift});
                        elevator.row(row);
                    }
                }
            }
            std::vector<double> inputSequence;
            for (const bool enabled:{false,true})
            {
                PhaseScenario historical{"Historical",input,PhaseExercise::Landing,true,enabled};
                historical.keepFixture=mass==350000;
                if (!enabled)
                    historical.capturedPitch=&inputSequence;
                execute(historical);
                if (!inputSequence.empty())
                {
                    PhaseScenario open{"OpenLoop",input,PhaseExercise::Landing,true,enabled};
                    open.pilot=DiagnosticPilot::OpenLoop;
                    open.replayPitch=&inputSequence;
                    execute(open);
                }
                PhaseScenario closed{"Common",input,PhaseExercise::Landing,true,enabled};
                closed.pilot=DiagnosticPilot::Common;
                execute(closed);
            }
            for (std::size_t i=1;i<profiles.size();++i)
                for (const auto pilot:{DiagnosticPilot::Historical,DiagnosticPilot::Common})
                {
                    PhaseScenario trial{QString::fromLatin1(profiles[i].first)+(pilot==DiagnosticPilot::Common ? "_Common" : "_Historical"),
                        input,PhaseExercise::Landing,true,true};
                    trial.flareParameters=&profiles[i].second;
                    trial.pilot=pilot;
                    trial.keepFixture=mass==350000 && i==1 && pilot==DiagnosticPilot::Historical;
                    execute(trial);
                }
            if (mass==350000 || (mass==400000 && config==5))
            {
                for (const auto& [name,height,scale,release,gamma]:std::array<std::tuple<const char*,double,double,double,double>,5>{{
                    {"Earlier",4,1,2,0},{"Later",-4,1,2,0},{"LowAft",0,.7,.25,0},
                    {"HeldAft",0,1.25,8,0},{"HigherSink",0,1,2,-.6}}})
                    for (const bool enabled:{false,true})
                    {
                        PhaseScenario test{QString::fromLatin1(name),input,PhaseExercise::Landing,true,enabled};
                        test.pilot=DiagnosticPilot::Common;
                        test.cueHeightOffset=height;
                        test.stickScale=scale;
                        test.releaseSeconds=release;
                        test.flightPathOffset=gamma;
                        execute(test);
                    }
            }
            if (mass!=350000 && mass!=500000)
                continue;
            for (const bool enabled:{false,true})
            {
                for (const auto& [name,exercise,clearance,nose,bounce]:
                        std::array<std::tuple<const char*,PhaseExercise,double,double,bool>,7>{{
                    {"Bounce",PhaseExercise::Bounce,-1,-1,false},
                    {"GoBeforeFlare",PhaseExercise::EarlyGoAround,39,-1,false},
                    {"GoInFlare",PhaseExercise::EarlyGoAround,22,-1,false},
                    {"GoLateAir",PhaseExercise::EarlyGoAround,5,-1,false},
                    {"GoAfterMain",PhaseExercise::LateGoAround,-1,-1,false},
                    {"GoAfterBounce",PhaseExercise::LateGoAround,-1,-1,true},
                    {"GoAfterNose",PhaseExercise::LateGoAround,-1,.15,false}}})
                {
                    PhaseScenario test{QString::fromLatin1(name),input,exercise,true,enabled};
                    if (clearance>0) test.goAroundClearance=clearance;
                    if (nose>0) test.goAroundAfterNose=nose;
                    test.goAroundAfterBounce=bounce;
                    if (bounce) test.flightPathOffset=-.8;
                    execute(test);
                }
                auto recovery=input;
                recovery.altitudeFt=625;
                execute({"AlphaRecovery",recovery,PhaseExercise::AlphaRecovery,true,enabled});
            }
            for (const bool scheduled:{false,true})
            {
                PhaseScenario test{"ApproachRoll",input,PhaseExercise::Landing,true,true,scheduled};
                test.rollProbe=true;
                execute(test);
            }
            PhaseScenario direct{"Direct",input,PhaseExercise::Landing,false,false};
            direct.directLaw=true;
            execute(direct);
        }
        geometry.finish();
        elevator.finish();
        candidates.finish();
        summary.finish();
        idle.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A380 flare response: %s\n",error.what());
        return 2;
    }
}
