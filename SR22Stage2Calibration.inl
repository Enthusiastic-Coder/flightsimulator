QString sr22CalibrationDetails(Evaluation& eval,const Result& result)
{
    const auto& sample=*result.sample;
    const auto& point=sample.point;
    const auto c=result.condition;
    QString description;
    QTextStream stream(&description);
    const auto formatted=[](double value) { return QString::number(value,'f',2); };
    const auto controls=solutionControls(Aircraft::SR22,point);
    auto& body=static_cast<SR22RigidBody&>(eval.airframe.body());
    eval.airframe.captureSections(true);
    eval.sample(c,point,controls,{},true);
    double area=0, effective=0;
    for (const auto& section : eval.airframe.sections())
        if (section.group==ForceGroup::LeftTail || section.group==ForceGroup::RightTail)
        {
            const double a=section.panel->getArea();
            area+=a;
            effective+=a*SR22RigidBody::elevatorPolarAngle(section.aoa,section.panel->getContactPoint().x,sample.loads.elevatorLeft);
        }
    eval.airframe.captureSections(false);
    stream << QObject::tr("Pilot elevator %1° · remaining up %2° / down %3° · tail deflected-polar AoA %4°")
        .arg(formatted(point.elevatorDeg),formatted(SR22RigidBody::noseUpTravel+sample.loads.elevatorLeft),
            formatted(SR22RigidBody::noseDownTravel-sample.loads.elevatorLeft),area ? formatted(effective/area) : QStringLiteral("—")) << '\n';
    const auto shaft=body.propellerLoads().housingTorque;
    FlightCalibrationAccess::sr22PropellerAudit(body,true,true,false);
    const auto withoutWash=eval.sample(c,point,controls,{},true);
    FlightCalibrationAccess::sr22PropellerAudit(body,true,true,true);
    if (withoutWash)
    {
        const auto wash=lateralWrench(sample.loads.beforeIntegration-withoutWash->loads.beforeIntegration);
        stream << QObject::tr("Shaft reaction about body Z %1 N m · axial wash roll %2 N m / yaw %3 N m")
            .arg(formatted(shaft),formatted(wash.y),formatted(wash.z)) << '\n';
    }
    const ValidationCase test{QStringLiteral("SR22_F11"),QStringLiteral("Selected condition"),result.input};
    if (result.trim.converged && !result.nearStall)
    {
        const auto balanced=lateralTrim(eval,test,c,point,nullptr);
        if (balanced)
            stream << QObject::tr("Wings-level diagnostic converged · sideslip %1° · aileron %2° · rudder %3°. Apply Trim uses the longitudinal solution.")
                .arg(formatted(balanced->state[3]),formatted(balanced->state[4]),formatted(balanced->state[5])) << '\n';
        else
            stream << QObject::tr("Wings-level diagnostic did not meet the six-component residual tolerance.") << '\n';
    }
    else
    {
        const bool atTrimStop=point.trimDeg>=SR22RigidBody::trimUp-.01 || point.trimDeg<=-SR22RigidBody::trimDown+.01;
        if (result.nearStall)
            stream << QObject::tr("The candidate is at or near the model's sampled lift limit.") << '\n';
        if (atTrimStop && !result.trim.converged)
        {
            const auto pilot=solve(eval,c,0,{},false);
            stream << (pilot.converged ? QObject::tr("Manual trim reached its stop. The model balances with sustained pilot elevator.") :
                QObject::tr("Manual trim reached its stop. The full-elevator search also failed to balance.")) << '\n';
        }
        else if (!result.trim.converged)
            stream << QObject::tr("The candidate does not satisfy all longitudinal residual tolerances.") << '\n';
    }
    return description;
}

void sr22Stage2Audits(const QDir& out,const std::vector<ValidationCase>& refs)
{
    auto plane=create(Aircraft::SR22);
    auto& body=static_cast<SR22RigidBody&>(plane->body());
    Evaluation eval(Aircraft::SR22,*plane);
    ValidationTable consistency(out,"SolverConsistencyAudit",
        "case,fresh_status,reused_status,AoA_abs_error_deg,trim_abs_error_deg,throttle_abs_error_pct,force_error_N,moment_error_Nm,status");
    ValidationTable trimAuthority(out,"PitchTrimAuthority",
        "case,trim_status,trim_only_deg,candidate_AoA_deg,candidate_pitch_residual_Nm,peak_AoA_deg,margin_deg,"
        "full_elevator_status,full_elevator_pilot_deg,full_elevator_AoA_deg,full_elevator_pitch_residual_Nm,classification");
    constexpr auto columns="case,mass_kg,altitude_ft,speed_input_kt,speed_convention,flap_deg,status,detail,lateral_status,"
        "TAS_kt,EAS_proxy_kt,AoA_deg,pitch_deg,trim_deg,pilot_deg,actual_elevator_deg,elevator_up_remaining_deg,"
        "elevator_down_remaining_deg,trim_up_remaining_deg,trim_down_remaining_deg,beta_deg,aileron_deg,rudder_deg,"
        "throttle_pct,RPM,blade_deg,shaft_kW,thrust_N,CL,CD,Cm_legacy,along_N,normal_N,side_N,pitch_Nm,roll_Nm,yaw_Nm,stall_margin_deg";
    ValidationTable cruise(out,"CruiseTrimAndEquilibrium",columns);
    ValidationTable approach(out,"ApproachTrimAndEquilibrium",columns);
    ValidationTable reference(out,"HistoricalTrimAndEquilibrium",columns);
    auto matrixCase=[&](const ValidationCase& test, ValidationTable& table) {
        const auto c=*conditionFor(test.input);
        // Exercise the same object after a deliberately different flap,
        // airspeed, power and control state.
        auto previous=*conditionFor({Aircraft::SR22,A320TrimCase::Approach,1250,4000,95,2});
        eval.sample(previous,pointFor(previous,{9,-7,93},{}),{-7,9,7,-11});
        const auto trim=measureTrim(eval,test,c);
        const auto fresh=FlightCalibration::run(test.input,true,false);
        QStringList comparison{test.id,fresh.trim.converged ? "Converged" : "Unconverged",
            trim.neutral.converged ? "Converged" : "Unconverged"};
        if (fresh.sample && trim.sample)
        {
            const auto delta=fresh.sample->loads.beforeIntegration-trim.sample->loads.beforeIntegration;
            const auto& a=fresh.sample->point;
            const auto& b=trim.sample->point;
            numbers(comparison,{std::abs(a.aoaDeg-b.aoaDeg),std::abs(a.trimDeg-b.trimDeg),
                std::abs(a.throttlePercent-b.throttlePercent),delta.force.Magnitude(),delta.moment.Magnitude()});
            comparison<<(delta.force.Magnitude()<1e-6 && delta.moment.Magnitude()<1e-6 &&
                fresh.trim.converged==trim.neutral.converged ? "Pass" : "Mismatch");
        }
        else
        {
            for (int i=0;i<5;++i) comparison<<QString();
            comparison<<(!fresh.sample && !trim.sample ? "Neither returned a candidate" : "Mismatch");
        }
        consistency.row(comparison);
        const auto append=[&](const Sample* sample,const QString& lateralStatus) {
            QStringList row{test.id};
            numbers(row,{test.input.massKg,test.input.altitudeFt,test.input.speed});
            row<<(test.input.test==A320TrimCase::Cruise ? "TAS" : "IAS proxy (EAS)")<<decimal(c.flapDeg)
               <<trim.status<<trim.note<<lateralStatus;
            if (sample)
            {
                const auto& s=*sample;
                const auto& p=s.point;
                const auto& engine=s.engines.front();
                const auto lateral=lateralWrench(s.loads.beforeIntegration);
                auto peakAngle=trim.peakAngle;
                if (!peakAngle)
                {
                    const Controls held{p.trimDeg,p.elevatorDeg,s.loads.calibrationAileron,s.loads.calibrationRudder};
                    auto condition=c;
                    condition.flightPathDeg=p.pitchDeg-p.aoaDeg;
                    double peak=-std::numeric_limits<double>::infinity();
                    for (double alpha=0;alpha<=24;alpha+=.5)
                    {
                        auto point=p;
                        point.aoaDeg=alpha;
                        point.pitchDeg=alpha+condition.flightPathDeg;
                        const auto fixed=eval.sample(condition,point,held,{s.loads.sideslip,{}},true);
                        if (fixed && fixed->cl>peak)
                        {
                            peak=fixed->cl;
                            peakAngle=alpha;
                        }
                    }
                }
                numbers(row,{s.loads.tas/knot,s.loads.ias/knot,p.aoaDeg,p.pitchDeg,p.trimDeg,p.elevatorDeg,
                    s.loads.elevatorLeft,SR22RigidBody::noseUpTravel+s.loads.elevatorLeft,
                    SR22RigidBody::noseDownTravel-s.loads.elevatorLeft,SR22RigidBody::trimUp-p.trimDeg,
                    SR22RigidBody::trimDown+p.trimDeg,s.loads.sideslip,s.loads.calibrationAileron,s.loads.calibrationRudder,
                    p.throttlePercent,engine.rpm.value_or(missing),engine.bladePitch.value_or(missing),engine.shaftKw.value_or(missing),
                    p.thrustN,s.cl,s.cd,s.cm,p.alongN,p.normalN,lateral.x,p.pitchNm,lateral.y,lateral.z,
                    peakAngle ? *peakAngle-p.aoaDeg : missing});
            }
            table.row(row);
        };
        append(trim.sample ? &*trim.sample : nullptr,"Longitudinal only");
        if (trim.usable && trim.sample)
        {
            const auto equilibrium=lateralTrim(eval,test,c,trim.sample->point,nullptr);
            append(equilibrium ? &equilibrium->sample : nullptr,
                equilibrium ? "Full convergence" : "Six-component tolerance not met");
        }
        if (!trim.neutral.converged && trim.sample)
        {
            const auto& p=trim.sample->point;
            const auto pilot=solve(eval,c,0,{},false);
            QString classification=trim.status;
            if (trim.status=="Pitch trim limited")
            {
                if (pilot.converged)
                    classification="Requires sustained pilot elevator at neutral trim";
                else if (pilot.point && (pilot.point->elevatorDeg>=SR22RigidBody::noseUpTravel-.05 ||
                         pilot.point->elevatorDeg<=-SR22RigidBody::noseDownTravel+.05))
                    classification="Physical elevator bound reached in strict solve";
                else
                    classification="Trim bound; full-elevator solve also unresolved";
            }
            QStringList row{test.id,trim.status};
            numbers(row,{p.trimDeg,p.aoaDeg,p.pitchNm,trim.peakAngle.value_or(missing),
                trim.peakAngle ? *trim.peakAngle-p.aoaDeg : missing});
            row<<(pilot.converged ? "Converged" : "Unresolved");
            numbers(row,{pilot.point ? pilot.point->elevatorDeg : missing,pilot.point ? pilot.point->aoaDeg : missing,
                pilot.point ? pilot.point->pitchNm : missing});
            row<<classification;
            trimAuthority.row(row);
        }
    };
    for (const auto& test : refs)
    {
        if (test.suite=="Baseline") matrixCase(test,reference);
        if (test.suite=="Approach matrix") matrixCase(test,approach);
    }
    auto index=0;
    for (const auto& input : FlightCalibration::presets(Aircraft::SR22,A320TrimCase::Cruise))
        matrixCase({"SR22_CRUISE_"+QString::number(++index),"Cruise matrix",input},cruise);
    for (auto* table : {&consistency,&trimAuthority,&cruise,&approach,&reference}) table->finish();

    ValidationTable authority(out,"ControlAuthorityComparison",
        "trim_deg,pilot_command_deg,target_deg,actual_left_deg,actual_right_deg,up_remaining_deg,down_remaining_deg,trim_after_mouse_clear_deg,status");
    for (float bias : {-SR22RigidBody::trimDown,-5.f,0.f,5.f,SR22RigidBody::trimUp})
        for (int i=-10;i<=10;++i)
        {
            const float pilot=i*.1f*(i<0 ? SR22RigidBody::noseDownTravel : SR22RigidBody::noseUpTravel);
            body.setPitchCommands(pilot,bias,true);
            const auto controls=plane->surfaces();
            const double left=controls.elevatorL->getDeflection(),right=controls.elevatorR->getDeflection();
            body.clearMouseFlightCommands();
            QStringList row;
            numbers(row,{bias,pilot,SR22RigidBody::elevatorTarget(pilot,bias),left,right,
                SR22RigidBody::noseUpTravel+left,SR22RigidBody::noseDownTravel-left,body.manualTrim()});
            row<<(std::abs(left-right)<1e-6 && left>=-SR22RigidBody::noseUpTravel && left<=SR22RigidBody::noseDownTravel &&
                std::abs(body.manualTrim()-bias)<1e-6 && (i!=-10 || std::abs(left-SR22RigidBody::noseDownTravel)<1e-6) &&
                (i!=10 || std::abs(left+SR22RigidBody::noseUpTravel)<1e-6) ? "Pass" : "Mismatch");
            authority.row(row);
        }
    authority.finish();

    ValidationTable moments(out,"PropellerMomentBreakdown",
        "case,stage,group,FX_N,FY_N,FZ_N,pitch_Nm,roll_Nm,yaw_Nm,centered_CG_pitch_Nm,centered_CG_roll_Nm,"
        "centered_CG_yaw_Nm,shaft_reaction_body_Z_Nm,disk_inflow_mps");
    ValidationTable sweep(out,"Stage2FixedControlSweep",
        "case,flap_deg,alpha_deg,beta_deg,throttle_pct,mode,axis,trim_deg,pilot_deg,left_aileron_deg,rudder_deg,"
        "actual_elevator_deg,tail_local_AoA_deg,tail_deflected_polar_AoA_deg,CL,CD,Cm,along_N,normal_N,side_N,"
        "pitch_Nm,roll_Nm,yaw_Nm,status");
    plane->captureSections(true);
    for (std::size_t j=0;j<4;++j)
    {
        const auto& test=refs[j];
        const auto c=*conditionFor(test.input);
        const auto trim=measureTrim(eval,test,c);
        if (!trim.sample) continue;
        const auto p=trim.sample->point;
        const auto controls=solutionControls(Aircraft::SR22,p);
        for (int stage=0;stage<5;++stage)
        {
            FlightCalibrationAccess::sr22PropellerAudit(body,stage>=1,stage>=2,stage>=3);
            const auto s=eval.sample(c,p,stage==4 ? controls : Controls{},{},true);
            if (!s) continue;
            auto write=[&](const QString& group,const DiagnosticWrench& wrench) {
                const auto shifted=wrench.moment+(Vector3D(s->loads.cg.x,0,0)^wrench.force);
                QStringList row{test.id,QString::number(stage),group};
                vectorFields(row,wrench.force);
                numbers(row,{wrench.moment.x,-wrench.moment.z,-wrench.moment.y,shifted.x,-shifted.z,-shifted.y,
                    stage>=2 ? body.propellerLoads().housingTorque : 0,stage>=3 ? body.propellerLoads().diskInflow : 0});
                moments.row(row);
            };
            for (std::size_t group=0;group<forceGroupNames.size();++group)
                write(QString::fromLatin1(forceGroupNames[group]),s->loads.components[group].wrench);
            write("Non-gravity total",s->loads.beforeIntegration-load(s->loads,ForceGroup::Gravity).wrench);
        }
        FlightCalibrationAccess::sr22PropellerAudit(body,true,true,true);
        for (const QString axis : {"Elevator","Trim","Combined pitch","Aileron","Rudder","Sideslip","Flaps","Power","Windmill"})
            for (int i=-4;i<=4;++i)
            {
                auto configuration=c;
                auto command=controls;
                auto point=p;
                Perturbation flow;
                const double x=i*.25;
                const bool windmill=axis=="Windmill";
                FlightCalibrationAccess::sr22Propeller(body,windmill ? PropMode::Windmill : PropMode::Running);
                if (axis=="Elevator" || axis=="Combined pitch") command.elevator=x*(x<0 ? SR22RigidBody::noseDownTravel : SR22RigidBody::noseUpTravel);
                if (axis=="Trim" || axis=="Combined pitch") command.trim=x*(x<0 ? SR22RigidBody::trimDown : SR22RigidBody::trimUp);
                if (axis=="Aileron") command.aileron=x*SR22RigidBody::aileronTravel;
                if (axis=="Rudder") command.rudder=x*20;
                if (axis=="Sideslip") flow.beta=x*8;
                if (axis=="Flaps") configuration.flapDeg=16*(1+x);
                if (axis=="Power") point.throttlePercent=50*(1+x);
                if (windmill) { point.throttlePercent=0; point.aoaDeg+=x*4; point.pitchDeg+=x*4; }
                const auto s=eval.sample(configuration,point,command,flow,true);
                QStringList row{test.id};
                numbers(row,{configuration.flapDeg,point.aoaDeg,flow.beta,point.throttlePercent});
                row<<(windmill ? "Windmill" : "Running")<<axis;
                numbers(row,{command.trim,command.elevator,command.aileron,command.rudder});
                if (s)
                {
                    double area=0, local=0, deflected=0;
                    for (const auto& panel : plane->sections())
                        if (panel.group==ForceGroup::LeftTail || panel.group==ForceGroup::RightTail)
                        {
                            const double a=panel.panel->getArea();
                            area+=a;
                            local+=a*panel.aoa;
                            deflected+=a*SR22RigidBody::elevatorPolarAngle(panel.aoa,panel.panel->getContactPoint().x,s->loads.elevatorLeft);
                        }
                    const auto v=lateralWrench(s->loads.beforeIntegration);
                    numbers(row,{s->loads.elevatorLeft,area ? local/area : missing,area ? deflected/area : missing,
                        s->cl,s->cd,s->cm,s->point.alongN,s->point.normalN,v.x,s->point.pitchNm,v.y,v.z});
                }
                else for (int k=0;k<12;++k) row<<QString();
                row<<(s ? "Evaluated" : eval.rejection);
                sweep.row(row);
            }
        FlightCalibrationAccess::sr22Propeller(body,PropMode::Running);
    }
    moments.finish();
    sweep.finish();
}
