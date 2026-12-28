namespace
{
DiagnosticWrench outboardAileronLoad(const TestAirframe& aircraft,const AeroControlSurface& surface)
{
    DiagnosticWrench result;
    const auto& panels=surface.panels();
    for (const auto& sample:aircraft.sections())
        if (std::find(panels.begin(),panels.end(),sample.panel)!=panels.end())
        {
            result.force+=sample.force;
            result.moment+=sample.armMoment+sample.intrinsic;
        }
    return result;
}
}

int FlightCalibration::runA380AileronCalibration(const QString& directory)
{
    try
    {
        const QDir out(directory);
        if (!QDir().mkpath(out.filePath("Telemetry")))
            return 2;
        const QDir raw(out.filePath("Telemetry"));
        auto airframe=create(Aircraft::A380);
        if (!airframe || !airframe->ready())
            return 2;
        auto& body=airframe->body();
        auto& a380=static_cast<BAAirbus380JSONRigidBody&>(body);
        if (!a380.hasSixAilerons())
            return 2;
        const std::array controls{a380.aileron(0),a380.aileron(1),a380.aileron(2),
                                  a380.aileron(3),a380.aileron(4),a380.aileron(5)};
        const std::array names{"Left inboard","Left middle","Left outboard","Right inboard","Right middle","Right outboard"};
        ValidationTable geometry(out,"AileronGeometryAudit","surface,panel,area_m2,chord_m,position_x_m,position_y_m,"
            "position_z_m,neutral_nx,neutral_ny,neutral_nz,hinge_axis_x,hinge_axis_y,hinge_axis_z,control_area_m2");
        ValidationTable hinges(out,"AileronHingeAudit","surface,span_start_m,span_end_m,body_axis_x,body_axis_y,body_axis_z");
        for (std::size_t side=0;side<controls.size();++side)
        {
            const auto wings=airframe->geometry();
            const auto& panels=controls[side]->panels();
            const auto axis=controls[side]->getRotAxis().toDouble();
            const auto* wing=wings[side/3];
            QStringList hingeRow{QString::fromLatin1(names[side])};
            numbers(hingeRow,{std::abs(controls[side]->getBoundary(0).x),std::abs(controls[side]->getBoundary(1).x)});
            vectorFields(hingeRow,axis);
            hinges.row(hingeRow);
            for (std::size_t i=0;i<wing->size();++i)
                for (std::size_t j=0;j<wing->element(i)->size();++j)
                    for (std::size_t k=0;k<wing->element(i)->element(j)->size();++k)
                    {
                        const auto* panel=wing->element(i)->element(j)->element(k);
                        if (std::find(panels.begin(),panels.end(),panel)==panels.end())
                            continue;
                        QStringList row{QString::fromLatin1(names[side]),
                            QStringLiteral("%1:%2:%3").arg(i).arg(j).arg(k)};
                        numbers(row,{panel->getArea(),panel->getChord()});
                        vectorFields(row,panel->getContactPoint());
                        vectorFields(row,panel->getNormal().toDouble());
                        vectorFields(row,axis);
                        row<<decimal(panel->controlArea());
                        geometry.row(row);
                    }
        }
        geometry.finish();
        hinges.finish();
        ValidationTable parameters(out,"AileronParameters","aircraft,physical_deg,rate_degps,minimum_scheduled_deg,"
            "CAS_transition_kt,Mach_transition,q_transition_Pa,clean_low_speed_up_bias,clean_high_speed_up_bias");
        parameters.row({"A380","25","80","18","220–320",".54–.83","8000–15000",".12",".05"});
        parameters.finish();
        ValidationTable actuator(out,"ActuatorLimitTests","surface,physics_hz,step,target_deg,actual_deg,rate_degps");
        for (std::size_t side=0;side<controls.size();++side)
            for (const float hz:{60.f,120.f,240.f})
            {
                auto* control=controls[side];
                auto& tracker=static_cast<TrackerAirbusRigidBody&>(body);
                control->setDeflection(0);
                int index=0;
                for (const float target:{25.f,-25.f,0.f})
                {
                    tracker.hydraulics().setDeflection(control,target,0);
                    for (int i=0;i<int(hz);++i)
                    {
                        const float before=control->getDeflection();
                        tracker.hydraulics().update(1/hz);
                        const float actual=control->getDeflection();
                        QStringList row{QString::fromLatin1(names[side])};
                        numbers(row,{hz,double(++index),target,actual,(actual-before)*hz});
                        actuator.row(row);
                    }
                }
                tracker.hydraulics().clearDeflection(control);
            }
        actuator.finish();
        ValidationTable continuity(out,"SchedulingContinuityTests","axis,value,scheduled_deg,bias,positive_target_deg,negative_target_deg,"
            "inboard_deg,middle_deg,outboard_deg,inboard_limit_deg,middle_limit_deg,outboard_limit_deg");
        std::array<A380Ailerons::WingValues,2> weights{};
        for (std::size_t i=0;i<controls.size();++i)
            for (const auto* panel:controls[i]->panels())
                weights[i/3][i%3]+=panel->getArea()*std::abs(panel->getContactPoint().x);
        for (int axis=0;axis<4;++axis)
            for (int i=0;i<=1000;++i)
            {
                const std::array ranges{200.+i*.14,.45+i*.00045,6000.+i*11.,i*.033};
                const auto limits=A380Ailerons::schedule(axis==0 ? ranges[axis] : 190,
                    axis==1 ? ranges[axis] : .5,axis==2 ? ranges[axis] : axis==3 ? 12000 : 6000,
                    axis==3 ? ranges[axis] : 0,0);
                const auto allocation=A380Ailerons::allocate(12.5,limits);
                const std::array labels{"CAS_kt","Mach","q_Pa","flap_deg"};
                QStringList row{QString::fromLatin1(labels[axis])};
                numbers(row,{ranges[axis],limits.left,limits.differential,allocation.left,allocation.right});
                const auto distributed=A380Ailerons::distribute(allocation.left,limits.left,weights[0]);
                for (const auto value:distributed.target) row<<decimal(value);
                for (const auto value:distributed.limit) row<<decimal(value);
                continuity.row(row);
            }
        continuity.finish();
        ValidationTable sweep(out,"SurfaceAllocationSweep","reference,profile,virtual_deg,left_deg,right_deg,"
            "left_limit_deg,right_limit_deg,left_weight,right_weight,left_saturated,right_saturated,delta_roll_Nm,"
            "delta_yaw_Nm,delta_pitch_Nm,left_panel_lift_N,right_panel_lift_N,left_panel_roll_Nm,right_panel_roll_Nm");
        ValidationTable forces(out,"IndividualAileronEffectiveness","reference,surface,deflection_deg,delta_roll_Nm,"
            "delta_pitch_Nm,delta_yaw_Nm,delta_lift_N,delta_drag_N,panel_delta_lift_N,panel_delta_roll_Nm,"
            "panel_profile_drag_N,panel_induced_drag_N,panel_control_drag_N,panel_area_weighted_aoa_deg");
        ValidationTable sixSweep(out,"SixSurfaceAllocationSweep","reference,mode,virtual_command_deg,"
            "target_li_deg,target_lm_deg,target_lo_deg,target_ri_deg,target_rm_deg,target_ro_deg,"
            "limit_li_deg,limit_lm_deg,limit_lo_deg,limit_ri_deg,limit_rm_deg,limit_ro_deg,roll_Nm,yaw_Nm,pitch_Nm");
        ValidationTable trimTable(out,"LongitudinalTrim","reference,aoa_deg,pitch_deg,trim_deg,elevator_deg,throttle_pct,CL,CD,roll_Nm,yaw_Nm");
        ValidationTable neutral(out,"NeutralReturnTests","reference,cycles,total_F_error_N,total_M_error_Nm,panel_normal_max_delta");
        ValidationTable manifest(out,"TestManifest","test,status,detail,seconds,peak_roll_rate_degps,"
            "peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,"
            "max_actual_elevator_step_deg,flags,guard_count,native_fixture");
        Evaluation eval(Aircraft::A380,*airframe);
        airframe->captureSections(true);
        auto refs=lateralReferences(Aircraft::A380);
        refs.push_back(highLiftApproach(350000,140,3,"A380_LIGHT_CONF2"));
        refs.push_back(highLiftApproach(350000,150,1,"A380_CONF1"));
        refs.push_back(highLiftApproach(350000,150,2,"A380_CONF1F"));
        refs.push_back(highLiftApproach(350000,160,5,"A380_LIGHT_FULL"));
        refs.push_back({"A380_LIGHT_INTERMEDIATE","Cruise",{Aircraft::A380,A320TrimCase::Cruise,276800,12000,.55,0}});
        refs.push_back({"A380_CRUISE_M082","Cruise",{Aircraft::A380,A320TrimCase::Cruise,400000,35000,.82,0}});
        refs.push_back({"A380_INTERMEDIATE","Level",{Aircraft::A380,A320TrimCase::Cruise,400000,15000,.58,0}});
        for (const auto& ref:refs)
        {
            const auto trim=run(ref.input,true,false);
            if (!trim.trim.converged || !trim.sample)
            {
                manifest.row({ref.id,"Skipped","No converged equilibrium"});
                continue;
            }
            const auto base=solutionControls(Aircraft::A380,trim.sample->point);
            const auto seed=trim.sample->point;
            const auto& c=trim.condition;
            const auto baseline=eval.sample(c,seed,base,{},true);
            if (!baseline)
            {
                manifest.row({ref.id,"Skipped",eval.rejection});
                continue;
            }
            const auto along=pathAlong(baseline->loads),normal=pathNormal(baseline->loads);
            std::array<DiagnosticWrench,6> baselinePanels{};
            for (std::size_t i=0;i<controls.size();++i)
                baselinePanels[i]=outboardAileronLoad(*airframe,*controls[i]);
            QStringList trimRow{ref.id};
            numbers(trimRow,{seed.aoaDeg,seed.pitchDeg,seed.trimDeg,seed.elevatorDeg,seed.throttlePercent,
                baseline->cl,baseline->cd,-baseline->loads.total.moment.z,-baseline->loads.total.moment.y});
            trimTable.row(trimRow);
            std::vector<std::pair<const AeroSectionSubElementForceGenerator*,Vector3F>> normals;
            for (auto* surface:controls)
                for (const auto* panel:surface->panels())
                    normals.emplace_back(panel,panel->getNormal());
            for (std::size_t side=0;side<controls.size();++side)
                for (const double angle:{-25.,-10.,-2.,2.,10.,25.})
                {
                    auto command=base;
                    command.individualAilerons.emplace();
                    (*command.individualAilerons)[side]=angle;
                    const auto sample=eval.sample(c,seed,command,{},true);
                    if (!sample) continue;
                    const auto delta=sample->loads.total-baseline->loads.total;
                    const auto panel=outboardAileronLoad(*airframe,*controls[side])-baselinePanels[side];
                    QStringList row{ref.id,QString::fromLatin1(names[side])};
                    numbers(row,{angle,-delta.moment.z,delta.moment.x,-delta.moment.y,delta.force*normal,
                        -delta.force*along,panel.force*normal,-panel.moment.z});
                    double profile=0,induced=0,controlDrag=0,aoa=0,area=0;
                    const auto& owned=controls[side]->panels();
                    for (const auto& section:airframe->sections())
                        if (std::find(owned.begin(),owned.end(),section.panel)!=owned.end())
                        {
                            profile+=section.profileDrag;
                            induced+=section.inducedDrag;
                            controlDrag+=section.controlDrag;
                            area+=section.panel->getArea();
                            aoa+=section.panel->getArea()*section.aoa;
                        }
                    numbers(row,{profile,induced,controlDrag,aoa/area});
                    forces.row(row);
                }
            const double cas=FlightEnvelope::calibratedKnots(c.mach,AirProperties::Pressure(c.altitudeM)).value_or(0);
            const auto limits=A380Ailerons::schedule(cas,c.mach,baseline->loads.dynamicPressure,c.flapDeg,c.slatDeg);
            for (const bool enabled:{false,true})
                for (const double demand:{-25.,-18.75,-12.5,-6.25,-2.5,0.,2.5,6.25,12.5,18.75,25.})
                {
                    const auto available=enabled ? limits : A380Ailerons::Limits{};
                    const auto allocated=A380Ailerons::allocate(demand,available);
                    auto target=base;
                    target.aileron=allocated.left;
                    target.rightAileron=allocated.right;
                    std::array<A380Ailerons::WingAllocation,2> distribution{
                        A380Ailerons::distribute(allocated.left,available.left,weights[0]),
                        A380Ailerons::distribute(allocated.right,available.right,weights[1])};
                    target.individualAilerons.emplace();
                    for (std::size_t i=0;i<6;++i)
                    {
                        if (!enabled)
                            distribution[i/3].target[i%3]=i<3 ? allocated.left : allocated.right;
                        (*target.individualAilerons)[i]=distribution[i/3].target[i%3];
                    }
                    const auto sample=eval.sample(c,seed,target,{},true);
                    if (!sample) continue;
                    const auto d=sample->loads.total-baseline->loads.total;
                    std::array<DiagnosticWrench,2> panelLoads{};
                    for (std::size_t i=0;i<controls.size();++i)
                    {
                        const auto increment=outboardAileronLoad(*airframe,*controls[i])-baselinePanels[i];
                        panelLoads[i/3].force+=increment.force;
                        panelLoads[i/3].moment+=increment.moment;
                    }
                    const auto& l=panelLoads[0];
                    const auto& r=panelLoads[1];
                    QStringList row{ref.id,enabled ? "Scheduled" : "Legacy"};
                    const double virtualAngle=.5*std::abs(allocated.left-allocated.right);
                    numbers(row,{demand,allocated.left,allocated.right,available.left,available.right,
                        virtualAngle>0 ? std::abs(allocated.left)/virtualAngle : 0.,
                        virtualAngle>0 ? std::abs(allocated.right)/virtualAngle : 0.,
                        double(allocated.leftLimited),double(allocated.rightLimited),-d.moment.z,-d.moment.y,d.moment.x,
                        l.force*normal,r.force*normal,-l.moment.z,-r.moment.z});
                    sweep.row(row);
                    QStringList six{ref.id,enabled ? "Independent" : "LegacyEquivalent",decimal(demand)};
                    for (const auto& wing:distribution)
                        for (const auto value:wing.target) six<<decimal(value);
                    for (const auto& wing:distribution)
                        for (const auto value:wing.limit) six<<decimal(value);
                    numbers(six,{-d.moment.z,-d.moment.y,d.moment.x});
                    sixSweep.row(six);
                }
            for (int cycle=0;cycle<20;++cycle)
            {
                const float angle=cycle%2 ? -25.f : 25.f;
                for (std::size_t i=0;i<controls.size();++i)
                    controls[i]->setDeflection(i<3 ? angle : -angle*.7f);
                for (auto* control:controls)
                    control->setDeflection(0);
            }
            const auto restored=eval.sample(c,seed,base,{},true);
            double normalError=0;
            for (const auto& [panel,before]:normals)
                normalError=std::max(normalError,double((panel->getNormal()-before).Magnitude()));
            if (restored)
            {
                const auto delta=restored->loads.total-baseline->loads.total;
                QStringList row{ref.id};
                numbers(row,{20,delta.force.Magnitude(),delta.moment.Magnitude(),normalError});
                neutral.row(row);
            }
            for (const auto profile: {QStringLiteral("Direct"),QStringLiteral("Linked"),
                                     QStringLiteral("Scheduled"),QStringLiteral("ScheduledSpoilers")})
                for (const double sign:{-1.,1.})
                {
                    FBWTest test{profile+(sign<0 ? "_Left" : "_Right"),{0,sign,0},4,16};
                    test.detailed=true;
                    test.aileronTelemetry=true;
                    test.independentAilerons=profile.startsWith("Scheduled");
                    test.spoilers=profile=="ScheduledSpoilers";
                    test.exercise=FBWExercise::Reversal;
                    test.automaticTrim=true;
                    test.record=sign>0 && test.independentAilerons && (ref.id=="A380_BASE_B" || ref.id=="A380_BASE_C");
                    flyFBWTest(raw,manifest,ref,trim,test,profile!="Direct");
                    if (profile=="Linked" || test.independentAilerons)
                    {
                        test.name+="_Small";
                        test.input.roll*=.25;
                        test.record=false;
                        test.exercise=FBWExercise::Pulse;
                        test.pulse=2;
                        flyFBWTest(raw,manifest,ref,trim,test,true);
                    }
                }
            if (ref.id=="A380_BASE_A" || ref.id=="A380_BASE_C" || ref.id=="A380_ROLL_LOW")
            {
                for (const bool enabled:{false,true})
                {
                    const QString label=enabled ? "_Scheduled" : "_Linked";
                    const auto exercise=[&](FBWTest test) {
                        test.aileronTelemetry=true;
                        test.detailed=true;
                        test.independentAilerons=enabled;
                        test.automaticTrim=true;
                        flyFBWTest(raw,manifest,ref,trim,test,true);
                    };
                    FBWTest bank{"SustainedTurn"+label,{0,.55,0},12,24};
                    exercise(bank);
                    FBWTest disturbance{"BankSideslipDisturbance"+label,{},0,24,12,4};
                    exercise(disturbance);
                    FBWTest manual{"ManualTrimOverride"+label,{0,.25,0},6,24};
                    manual.exercise=FBWExercise::ManualTrim;
                    manual.trimTelemetry=true;
                    exercise(manual);
                    if (ref.id=="A380_BASE_C")
                    {
                        FBWTest configuration{"FlapTransition"+label,{0,.45,0},6,17};
                        configuration.flapIncrement=1;
                        exercise(configuration);
                    }
                    else if (ref.id=="A380_BASE_A")
                    {
                        FBWTest reversion{"LawTransition"+label,{0,.45,0},12,22};
                        reversion.switchLaw=true;
                        exercise(reversion);
                    }
                    else
                    {
                        FBWTest speed{"SpeedTransition"+label,{0,.45,0},12,24};
                        speed.throttleStep=35;
                        exercise(speed);
                        FBWTest recovery{"AlphaRecovery"+label,{.25,.25,0},8,24};
                        recovery.initialAlpha=14;
                        recovery.exercise=FBWExercise::ForwardRecovery;
                        exercise(recovery);
                    }
                }
                if (ref.id=="A380_ROLL_LOW")
                    for (const int hz:{60,120,240})
                    {
                        FBWTest timestep{QStringLiteral("Timestep_%1Hz").arg(hz),{0,.50,0},4,16};
                        timestep.hz=hz;
                        timestep.detailed=timestep.aileronTelemetry=timestep.automaticTrim=timestep.independentAilerons=true;
                        flyFBWTest(raw,manifest,ref,trim,timestep,true);
                    }
            }
        }
        sweep.finish();
        sixSweep.finish();
        trimTable.finish();
        forces.finish();
        neutral.finish();
        manifest.finish();
        return runAirbusTrimPhases(out.filePath("FlightPhases"),true,true);
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A380 aileron validation: %s\n",error.what());
        return 2;
    }
}
