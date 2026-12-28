namespace
{
double lateralSpan(Aircraft aircraft)
{
    if (aircraft==Aircraft::SR22) return SR22Reference::span;
    return aircraft==Aircraft::A320 ? 34.10 : A380CleanAerodynamics::span;
}

Vector3D lateralWrench(const DiagnosticWrench& wrench)
{
    return {wrench.force.x, -wrench.moment.z, -wrench.moment.y};
}

Vector3D lateralCoefficients(const Sample& sample,Aircraft aircraft)
{
    auto value = lateralWrench(sample.loads.beforeIntegration);
    value.y /= lateralSpan(aircraft);
    value.z /= lateralSpan(aircraft);
    return value / (sample.loads.dynamicPressure * profile(aircraft).referenceArea);
}

std::vector<ValidationCase> lateralReferences(Aircraft aircraft)
{
    auto cases = validationCases(aircraft);
    std::vector<ValidationCase> references;
    for (const auto& test : cases)
        if (test.suite == "Baseline" || test.suite == "Roll reference")
            references.push_back(test);
    if (aircraft==Aircraft::A320)
    {
        auto configured=references[3];
        configured.id="A320_REF_CONF2";
        configured.input.configuration=3;
        references.push_back(configured);
        configured.id="A320_REF_FULL";
        configured.input.configuration=5;
        references.push_back(configured);
        return references;
    }
    references[4].input.speed=AirProperties::TAS(200,3000*foot,0)*knot/AirProperties::SpeedOfSound(3000*foot,0);
    references.push_back(highLiftApproach(400000, 150, 3, "A380_REF_CONF2"));
    return references;
}

std::unique_ptr<TestAirframe> lateralAircraft(const QString& geometry,Aircraft aircraft=Aircraft::A380)
{
    if (geometry.isEmpty())
        return create(aircraft);
    if (!QFileInfo(geometry).isFile())
        throw std::runtime_error("Missing diagnostic A380 geometry file.");
    return std::make_unique<IsolatedAircraft<BAAirbus380JSONRigidBody>>(
        "BAA380:A380_Lateral", QDir::toNativeSeparators(geometry).toStdString());
}

void checkLateralReplay(const QDir& out,const QString& originalGeometry)
{
    auto original=lateralAircraft(originalGeometry);
    auto revised=lateralAircraft({});
    ValidationTable table(out,"NativeReplayCompatibility","direction,version,payload_bytes,accepted,loaded,"
        "seek_ok,position_error_m,N1_error_pct,flap_error_deg,aileron_error_deg");
    for (const bool legacySource : {true,false})
    {
        auto& source=legacySource ? *original : *revised;
        auto& destination=legacySource ? *revised : *original;
        const auto c=*conditionFor(highLiftApproach(400000,150,4,"Replay").input);
        const Controls controls{-.5,.25,3.5,-1.25};
        const auto pose=pointFor(c,{2,controls.trim,23},controls);
        setPose(source.body(),c,pose,GPSLocation(testOrigin,c.altitudeM),0,{},{});
        if (!source.configure(c,pose.throttlePercent))
            throw std::runtime_error("Cannot initialise A380 replay compatibility fixture.");
        source.applyControls(controls,true);
        auto& writer=source.body().getFlightRecorder();
        writer.reset();
        writer.recordInitialSample();
        source.step(validationDt);
        source.record(validationDt);
        auto& writerBody=static_cast<BAAirbus380JSONRigidBody&>(source.body());
        auto& readerBody=static_cast<BAAirbus380JSONRigidBody&>(destination.body());
        const QString direction=legacySource ? "BaselineToRevised" : "RevisedToBaseline";
        const auto name=out.filePath(direction+".bin");
        QString error;
        if (!writer.save(name,&error))
            throw std::runtime_error(error.toStdString());
        const auto info=DataRecorder::inspect(name);
        auto& reader=readerBody.getFlightRecorder();
        const bool accepted=info && reader.accepts(*info);
        const bool loaded=accepted && reader.load(name.toStdString());
        const bool sought=loaded && reader.seek(validationDt);
        const auto recorded=reader.worldPositionAt(validationDt);
        const auto expected=writer.worldPositionAt(validationDt);
        const double positionError=recorded && expected ? (*recorded-*expected).Magnitude() : missing;
        const double engineError=readerBody.engineState(0,true).n1-writerBody.engineState(0,false).n1;
        const double flapError=readerBody.highLiftState().flap-writerBody.highLiftState().flap;
        const double aileronError=destination.surfaces().aileronL->getDeflection()-source.surfaces().aileronL->getDeflection();
        QStringList row{direction};
        if (info) numbers(row,{double(info->version),double(info->payloadBytes)});
        else row << QString() << QString();
        numbers(row,{double(accepted),double(loaded),double(sought),positionError,engineError,flapError,aileronError});
        table.row(row);
        if (!sought || !std::isfinite(positionError) || positionError>1e-5 || std::abs(engineError)>.01 ||
            std::abs(flapError)>.01 || std::abs(aileronError)>.01)
            throw std::runtime_error("A380 recording channel compatibility check failed.");
    }
    table.finish();
}

std::optional<Sample> lateralSample(Evaluation& eval, const A320TrimCondition& c,
    A320TrimPoint p, Controls controls, const Vector3D& flow, double aileron = 0, double rudder = 0)
{
    controls.aileron = aileron;
    controls.rudder = rudder;
    return eval.sample(c, p, controls, {flow.x, {0, -flow.z, -flow.y}}, true);
}

using LateralState = std::array<double,6>; // AoA, stabiliser, throttle, beta, aileron, rudder.
using LateralJacobian = std::array<LateralState,6>;

bool solveLateralJacobian(LateralJacobian a, LateralState b, LateralState& solution)
{
    for (std::size_t i=0;i<a.size();++i)
    {
        auto pivot=i;
        for (std::size_t row=i+1;row<a.size();++row)
            if (std::abs(a[row][i])>std::abs(a[pivot][i])) pivot=row;
        if (std::abs(a[pivot][i])<1e-10) return false;
        std::swap(a[pivot],a[i]);
        std::swap(b[pivot],b[i]);
        for (std::size_t row=i+1;row<a.size();++row)
        {
            const double ratio=a[row][i]/a[i][i];
            for (std::size_t col=i;col<a.size();++col)
                a[row][col]-=ratio*a[i][col];
            b[row]-=ratio*b[i];
        }
    }
    for (std::size_t row=a.size();row-- > 0;)
    {
        for (std::size_t col=row+1;col<a.size();++col)
            b[row]-=a[row][col]*solution[col];
        solution[row]=b[row]/a[row][row];
    }
    return true;
}

struct LateralEquilibrium { Sample sample; LateralState state; };

std::optional<LateralEquilibrium> lateralTrim(Evaluation& eval, const ValidationCase& test, const A320TrimCondition& c,
                 const A320TrimPoint& longitudinal, ValidationTable* table)
{
    LateralState state{longitudinal.aoaDeg,longitudinal.trimDeg,longitudinal.throttlePercent,0,0,0};
    auto sample = [&](const LateralState& x) {
        auto condition=c;
        // With wings level, the lateral velocity component is horizontal.
        // Preserve actual gamma while allowing beta to vary in the solve.
        condition.flightPathDeg=std::asin(std::sin(c.flightPathDeg*radians)/std::cos(x[3]*radians))/radians;
        const Controls controls{x[1],longitudinal.elevatorDeg};
        return lateralSample(eval,condition,pointFor(condition,{x[0],x[1],x[2]},controls),controls,{x[3],0,0},x[4],x[5]);
    };
    const bool cirrus=test.input.aircraft==Aircraft::SR22;
    auto residual = [span=cirrus ? 1. : lateralSpan(test.input.aircraft)](const Sample& s) {
        const auto v=lateralWrench(s.loads.beforeIntegration);
        return LateralState{s.point.alongN,s.point.normalN,s.point.pitchNm/span,
            v.x,v.y/span,v.z/span};
    };
    auto norm=[](const LateralState& x) {
        double value=0;
        for (double v : x) value+=v*v;
        return std::sqrt(value);
    };
    auto result=sample(state);
    auto writeResult=[&](const QString& mode, const QString& status) {
        if (!table) return;
        QStringList row{test.id,mode,status};
        for (double value : state) row << decimal(value);
        if (result)
        {
            const auto v=lateralWrench(result->loads.beforeIntegration);
            numbers(row,{result->loads.attitudeDeg.y,result->loads.flightPathDeg,result->point.alongN,
                result->point.normalN,result->point.pitchNm,v.x,v.y,v.z,result->loads.integrationAdjustment.moment.Magnitude()});
        }
        table->row(row);
    };
    writeResult("Longitudinal neutral controls",result ? "Evaluated" : eval.rejection);
    // On the SR22 every force and moment must be within 0.25 N or N m.
    // Retain the established Airbus weighting and tolerance.
    const double tolerance = cirrus ? .25 : 15.;
    for (int iteration=0;result && norm(residual(*result))>tolerance && iteration<20;++iteration)
    {
        const auto current=residual(*result);
        LateralJacobian matrix{};
        bool complete=true;
        for (std::size_t i=0;i<state.size();++i)
        {
            auto a=state,b=state;
            constexpr double step=.1;
            a[i]-=step;
            b[i]+=step;
            const auto lo=sample(a), hi=sample(b);
            if (!lo || !hi)
            {
                complete=false;
                break;
            }
            const auto lower=residual(*lo), upper=residual(*hi);
            for (std::size_t j=0;j<state.size();++j)
                matrix[j][i]=(upper[j]-lower[j])/(2*step);
        }
        LateralState change{};
        if (!complete || !solveLateralJacobian(matrix,current,change))
            break;
        bool improved=false;
        for (double damping=1;damping>=1./128;damping*=.5)
        {
            const LateralState minima{-8,cirrus ? -SR22RigidBody::trimDown : -10.,0,-15,
                cirrus ? -SR22RigidBody::aileronTravel : -25.,cirrus ? -20. : -25.};
            const LateralState maxima{23,cirrus ? SR22RigidBody::trimUp : 10.,100,15,
                cirrus ? SR22RigidBody::aileronTravel : 25.,cirrus ? 20. : 25.};
            auto next=state;
            for (std::size_t i=0;i<state.size();++i)
                next[i]=std::clamp(state[i]-damping*change[i],minima[i],maxima[i]);
            auto candidate=sample(next);
            if (candidate && norm(residual(*candidate))<norm(current))
            {
                state=next;
                result=std::move(candidate);
                improved=true;
                break;
            }
        }
        if (!improved) break;
    }
    const bool converged=result && norm(residual(*result))<=tolerance &&
        result->loads.integrationAdjustment.moment.Magnitude()<=1;
    writeResult("Wings level, free sideslip",converged ? "Converged" : "Residual or numerical limit");
    if (!converged) return {};
    return LateralEquilibrium{*result,state};
}

void lateralDynamics(const QDir& out,const QString& geometry,Aircraft aircraft=Aircraft::A380)
{
    ValidationTable summary(out,"DynamicTestSummary","reference,run_id,test,status,detail,duration_s,bank_max_deg,"
        "heading_max_deg,beta_max_deg,roll_rate_peak_rad_s,target_left_deg,actual_left_deg,actual_right_deg,"
        "target_time_s,initial_body_z_acceleration_rad_s2,final_IAS_kt,final_TAS_kt,final_gamma_deg,limiter_max_Nm");
    const auto path=out.filePath("Telemetry");
    if (!QDir().mkdir(path)) throw std::runtime_error("Cannot create lateral telemetry directory.");
    const QDir telemetry(path);
    auto plane=lateralAircraft(geometry,aircraft);
    Evaluation eval(aircraft,*plane);
    for (auto test : lateralReferences(aircraft))
    {
        const auto reference=test;
        const bool approach=test.input.test==A320TrimCase::Approach;
        if (approach)
            test.input.altitudeFt=5000;
        auto condition=conditionFor(test.input);
        if (!condition) continue;
        const auto trim=measureTrim(eval,test,*condition);
        auto run=[&](const QString& kind,const QString& name,const LateralMotion& motion,
                     ValidationMotion validation=ValidationMotion::Undisturbed,double roll=0.,
                     const ValidatedTrim* trimmed=nullptr,const A320TrimCondition* adjusted=nullptr) {
            const auto id=test.id+"_"+name;
            double raw=roll;
            if (aircraft==Aircraft::A320 && validation==ValidationMotion::RollCommand)
            {
                const auto settings=MouseJoystickSettings::defaultsFor(MouseJoystickProfile::A320);
                double lo=0,hi=1;
                for (int i=0;i<52;++i)
                {
                    const double mid=(lo+hi)*.5;
                    if (settings.map({mid,0}).roll<std::abs(roll)) lo=mid;
                    else hi=mid;
                }
                raw=std::copysign(std::abs(roll)==1 ? 1 : hi,roll);
                roll=settings.map({raw,0}).roll;
            }
            const auto result=validateMotion(telemetry,test,id,adjusted ? *adjusted : *condition,
                trimmed ? *trimmed : trim,validation,raw,roll,true,
                CleanStage::Final,A380CleanAerodynamics::productionEffects,true,0,&motion,lateralAircraft(geometry,aircraft));
            QStringList row{test.id,id,kind,result.status,result.detail};
            numbers(row,{result.seconds,result.maxBank,result.maxYaw,result.maxBeta,result.peakRoll,result.targetLeft,
                result.actualLeft,result.actualRight,result.targetTime,result.initialRollAcceleration,
                result.finalIas,result.finalTas,result.finalGamma,result.maxLimiter});
            summary.row(row);
        };
        run("Undisturbed","Undisturbed",{});
        if (trim.sample)
            if (const auto full=lateralTrim(eval,test,*condition,trim.sample->point,nullptr))
            {
                auto initial=trim;
                initial.sample=full->sample;
                auto adjusted=*condition;
                adjusted.flightPathDeg=full->sample.point.pitchDeg-full->sample.point.aoaDeg;
                LateralMotion motion;
                motion.beta=full->state[3];
                motion.heldAileron=full->state[4];
                motion.heldRudder=full->state[5];
                run("Undisturbed full trim","UndisturbedFullTrim",motion,ValidationMotion::Undisturbed,0,&initial,&adjusted);
            }
        if (aircraft==Aircraft::A320 && approach)
        {
            auto shortCondition=*conditionFor(reference.input);
            auto shortTrim=measureTrim(eval,reference,shortCondition);
            LateralMotion shortMotion;
            shortMotion.duration=60;
            run("Undisturbed","UndisturbedAt1000ft",shortMotion,ValidationMotion::Undisturbed,0,&shortTrim,&shortCondition);
            if (shortTrim.sample)
                if (const auto full=lateralTrim(eval,reference,shortCondition,shortTrim.sample->point,nullptr))
                {
                    shortTrim.sample=full->sample;
                    shortCondition.flightPathDeg=full->sample.point.pitchDeg-full->sample.point.aoaDeg;
                    shortMotion.beta=full->state[3];
                    shortMotion.heldAileron=full->state[4];
                    shortMotion.heldRudder=full->state[5];
                    run("Undisturbed full trim","UndisturbedFullTrimAt1000ft",shortMotion,
                        ValidationMotion::Undisturbed,0,&shortTrim,&shortCondition);
                }
        }
        for (double command : {-.25,.25,-.5,.5,-1.,1.})
            run("Roll authority",QStringLiteral("Roll_%1").arg(command),{},ValidationMotion::RollCommand,command);
        for (const double sign : {-1.,1.})
        {
            const auto suffix=sign>0 ? QStringLiteral("_P") : QStringLiteral("_M");
            LateralMotion motion;
            motion.bank=5*sign;
            run("Perturbation","Bank"+suffix,motion);
            motion={}; motion.beta=2*sign;
            run("Perturbation","Beta"+suffix,motion);
            motion={}; motion.rollRate=2*sign;
            run("Perturbation","RollRate"+suffix,motion);
            motion={}; motion.yawRate=2*sign;
            run("Perturbation","YawRate"+suffix,motion);
            motion={}; motion.aileronPulse=2*sign;
            run("Control pulse","AileronPulse"+suffix,motion);
            motion={}; motion.rudderPulse=2*sign;
            run("Control pulse","RudderPulse"+suffix,motion);
            motion.aileronPulse=2*sign;
            run("Control pulse","CombinedPulse"+suffix,motion);
            motion={}; motion.reducedEngine=sign>0 ? (aircraft==Aircraft::A320 ? 1 : 3) : 0;
            run("Engine asymmetry","OuterAtIdle"+suffix,motion);
        }
    }
    summary.finish();
}

void runLateralProbes(const QDir& out, const QString& geometry,Aircraft aircraft=Aircraft::A380,bool neutralOnly=false)
{
    auto plane = lateralAircraft(geometry,aircraft);
    if (!plane || !plane->ready())
        throw std::runtime_error("Lateral calibration geometry unavailable.");
    if (neutralOnly)
        FlightCalibrationAccess::useA320LegacyRootHinges(static_cast<BAAirbus320JSONRigidBody&>(plane->body()));
    Evaluation eval(aircraft, *plane);
    ValidationTable geometryTable(out,"WingGeometryAudit","surface,strip_id,panel_id,body_x_m,chord_m,area_m2,projected_area_m2,"
        "incidence_deg,twist_from_segment_normal_deg,half_chord_sweep_deg,control_area_fraction,normal_x,normal_y,normal_z,chord_x,chord_y,chord_z");
    const auto ids = inspectA380Panels(*plane, &geometryTable);
    ValidationTable vertexTable(out,"WingPanelVertices","surface,strip_id,panel_id,vertex,x_m,y_m,z_m");
    std::vector<std::pair<const AeroSectionSubElementForceGenerator*,QStringList>> ordered(ids.begin(),ids.end());
    std::sort(ordered.begin(),ordered.end(),[](const auto& a,const auto& b) { return a.second[2]<b.second[2]; });
    for (const auto& [panel,id] : ordered)
        for (int i = 0; i < 4; ++i)
        {
            auto row = id;
            row << QString::number(i);
            vectorFields(row, (*panel)[i].toDouble());
            vertexTable.row(row);
        }
    ValidationTable loads(out,"WingForceSymmetry","case_id,surface,mass_kg,altitude_m,IAS_kt,gear_down,flap_deg,slat_deg,"
        "AoA_deg,beta_deg,p_rad_s,r_rad_s,aileron_deg,rudder_deg,area_m2,projected_area_m2,lift_N,drag_N,"
        "Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm,CmX_Nm,CmY_Nm,CmZ_Nm,load_centre_x_m,load_centre_y_m,load_centre_z_m,"
        "wake_x_mps,wake_y_mps,wake_z_mps,local_AoA_deg,q_Pa");
    ValidationTable panelLoads(out,"PanelForceBreakdown","stage,condition_id,surface,strip_id,panel_id,body_AoA_deg,"
        "local_AoA_deg,local_incidence_deg,induced_AoA_deg,section_zero_lift_AoA_deg,q_Pa,local_Mach,legacy_PG,"
        "applied_CL_over_raw_CL,raw_CL,CL,raw_CD,CD,raw_Cm,Cm,lift_N,profile_drag_N,induced_drag_N,control_drag_N,"
        "velocity_x_mps,velocity_y_mps,velocity_z_mps,wake_x_mps,wake_y_mps,wake_z_mps,Fx_N,Fy_N,Fz_N,"
        "intrinsic_pitch_Nm,intrinsic_yaw_Nm,intrinsic_roll_Nm,arm_pitch_Nm,arm_yaw_Nm,arm_roll_Nm");
    ValidationTable sweeps(out,"LateralSweeps","case_id,variable,input,AoA_deg,beta_deg,p_rad_s,r_rad_s,aileron_deg,rudder_deg,"
        "CY,Cl,Cn,Fx_N,conventional_roll_Nm,conventional_yaw_Nm,limiter_Nm,status");
    ValidationTable derivativesTable(out,"LateralStabilityDerivatives","case_id,variable,step_display_units,dCY,dCl,dCn,"
        "dY_N,dL_Nm,dN_Nm,normalised_step,status");
    ValidationTable parity(out,"MirrorParityTests","case_id,variable,step_display_units,CY_even,Cl_even,Cn_even,"
        "CL_odd,CD_odd,Cm_odd,Cl_even_minus_neutral,Cn_even_minus_neutral");
    ValidationTable trimTable(out,"LateralReferenceTrim","case_id,status,mass_kg,altitude_m,IAS_kt,TAS_mps,AoA_deg,"
        "pitch_deg,trim_deg,throttle_pct,Ixx_kgm2,Iyy_kgm2,Izz_kgm2,cg_x_m,cg_y_m,cg_z_m,CY,Cl,Cn");
    ValidationTable lateralTrimTable(out,"LateralTrimResults","case_id,mode,status,AoA_deg,trim_deg,throttle_pct,beta_deg,"
        "aileron_deg,rudder_deg,actual_bank_deg,actual_gamma_deg,along_N,normal_N,pitch_Nm,side_N,roll_Nm,yaw_Nm,limiter_Nm");
    ValidationTable cost(out,"SolverCost","case_id,repetition,mean_step_us,median_step_us,p95_step_us,p99_step_us");
    ValidationTable cgAudit(out,"MassInertiaAudit","case_id,CG_mode,cg_x_m,cg_y_m,cg_z_m,body_Ixx_kgm2,body_Iyy_kgm2,"
        "body_Izz_kgm2,body_Ixy_kgm2,body_Ixz_kgm2,body_Iyz_kgm2,side_N,roll_Nm,yaw_Nm");
    ValidationTable returnToNeutral(out,"AileronNeutralReturn","case_id,aileron_excursion_deg,delta_Fx_N,delta_Fy_N,delta_Fz_N,"
        "delta_Mx_Nm,delta_My_Nm,delta_Mz_Nm,max_panel_normal_change");
    auto refs = lateralReferences(aircraft);
    for (auto test : refs)
    {
        const auto condition = conditionFor(test.input);
        if (!condition)
            throw std::runtime_error("Unavailable lateral reference condition.");
        const auto& c = *condition;
        const auto trim = measureTrim(eval, test, c);
        if (!trim.sample)
        {
            trimTable.row({test.id, trim.status});
            continue;
        }
        const auto point = trim.sample->point;
        const auto controls = solutionControls(aircraft, point);
        if (aircraft==Aircraft::A380)
        {
            auto fixture=lateralAircraft(geometry);
            Evaluation check(Aircraft::A380,*fixture);
            std::vector<std::pair<const AeroSectionSubElementForceGenerator*,Vector3F>> panels;
            for (const auto& [panel,id] : inspectA380Panels(*fixture,nullptr))
                if (id[0]=="Left wing" || id[0]=="Right wing")
                    panels.emplace_back(panel,panel->getNormal());
            const auto initial=lateralSample(check,c,point,controls,{});
            lateralSample(check,c,point,controls,{},12.5);
            const auto returned=lateralSample(check,c,point,controls,{});
            if (initial && returned)
            {
                const auto delta=returned->loads.beforeIntegration-initial->loads.beforeIntegration;
                double change=0;
                for (const auto& [panel,normal] : panels)
                    change=std::max(change,double((panel->getNormal()-normal).Magnitude()));
                QStringList row{test.id,decimal(12.5)};
                vectorFields(row,delta.force);
                vectorFields(row,delta.moment);
                row<<decimal(change);
                returnToNeutral.row(row);
                if (geometry.isEmpty() && (change>1e-6 || delta.moment.Magnitude()>1 || delta.force.Magnitude()>1))
                    throw std::runtime_error("A380 neutral aileron force/normal round trip failed.");
            }
        }
        if (test.suite=="Baseline")
        {
            plane->captureSections(false);
            for (int repeat=0;repeat<3;++repeat)
            {
                // Time only the real fixed-state integrator step. The aircraft
                // stays at the sampled pose and no telemetry is written here.
                lateralSample(eval,c,point,controls,{});
                std::vector<double> times;
                double sum=0;
                for (int i=0;i<350;++i)
                {
                    const auto start=std::chrono::steady_clock::now();
                    plane->step(0);
                    if (i>=50)
                    {
                        const double elapsed=std::chrono::duration<double,std::micro>(
                            std::chrono::steady_clock::now()-start).count();
                        times.push_back(elapsed);
                        sum+=elapsed;
                    }
                }
                std::sort(times.begin(),times.end());
                QStringList row{test.id,QString::number(repeat+1)};
                numbers(row,{sum/times.size(),times[149],times[284],times[296]});
                cost.row(row);
            }
        }
        const auto neutral = lateralCoefficients(*trim.sample,aircraft);
        lateralTrim(eval,test,c,point,&lateralTrimTable);
        const auto cg=trim.sample->loads.cg;
        const auto inertia=plane->body().physicalInertia();
        for (const bool centered : {false,true})
        {
            plane->body().setCG({centered ? 0 : cg.x,cg.y,cg.z});
            if (const auto sample=lateralSample(eval,c,point,controls,{}))
            {
                QStringList row{test.id,centered ? "Diagnostic x=0" : "Authored"};
                vectorFields(row,sample->loads.cg);
                numbers(row,{inertia.e11,inertia.e22,inertia.e33,inertia.e12,inertia.e13,inertia.e23});
                vectorFields(row,lateralWrench(sample->loads.beforeIntegration));
                cgAudit.row(row);
            }
        }
        plane->body().setCG(cg);
        QStringList trimRow{test.id, trim.status};
        numbers(trimRow,{c.massKg,c.altitudeM,c.iasKnots,c.tasMps,point.aoaDeg,point.pitchDeg,point.trimDeg,point.throttlePercent});
        vectorFields(trimRow,plane->inertia());
        vectorFields(trimRow,trim.sample->loads.cg);
        vectorFields(trimRow,neutral);
        trimTable.row(trimRow);

        auto probe = [&](A320TrimCondition configuration, double aoa, const Vector3D& flow,
                         double aileron, double rudder, const QString& label, bool details) {
            auto pose = point;
            pose.aoaDeg = aoa;
            pose.pitchDeg = aoa + configuration.flightPathDeg;
            plane->captureSections(details);
            const auto sample = lateralSample(eval, configuration, pose, controls, flow, aileron, rudder);
            if (details && sample)
            {
                recordA380Sections(panelLoads,*plane,ids,"force-only",label,aoa,aircraft);
                auto rowFor = [&](QString group, const DiagnosticComponent& component) {
                    QStringList row{label,group};
                    numbers(row,{configuration.massKg,configuration.altitudeM,configuration.iasKnots,
                        double(configuration.gearDown),configuration.flapDeg,configuration.slatDeg,aoa,
                        flow.x,flow.y,flow.z,aileron,rudder,component.area,component.projectedArea,
                        component.wrench.force*pathNormal(sample->loads),-component.wrench.force*pathAlong(sample->loads)});
                    vectorFields(row,component.wrench.force);
                    vectorFields(row,component.wrench.moment);
                    vectorFields(row,component.intrinsicMoment);
                    vectorFields(row,component.positionWeight>0 ? component.positionSum/component.positionWeight : Vector3D{});
                    vectorFields(row,component.area>0 ? component.wakeSum/component.area : Vector3D{});
                    numbers(row,{component.area>0 ? component.aoaSum/component.area : missing,sample->loads.dynamicPressure});
                    loads.row(row);
                };
                for (std::size_t i=0;i<forceGroupNames.size();++i)
                    rowFor(QString::fromLatin1(forceGroupNames[i]),sample->loads.components[i]);
                DiagnosticComponent total;
                total.wrench=sample->loads.beforeIntegration;
                rowFor("Total",total);
                for (std::size_t i=0;i<sample->loads.calibrationEngineWrenches.size();++i)
                {
                    DiagnosticComponent engine;
                    engine.wrench=sample->loads.calibrationEngineWrenches[i];
                    rowFor(QStringLiteral("Engine %1").arg(i+1),engine);
                }
                for (std::size_t i=0;i<sample->loads.gearLegWrenches.size();++i)
                {
                    DiagnosticComponent gear;
                    gear.wrench=sample->loads.gearLegWrenches[i];
                    rowFor(QStringLiteral("Gear leg %1").arg(i+1),gear);
                }
            }
            return sample;
        };

        probe(c,point.aoaDeg,{},0,0,test.id+"_trim",true);
        for (bool gear : {false,true})
            for (double alpha : {-4.,0.,4.,8.,12.,16.})
            {
                auto conditionAtGear=c;
                conditionAtGear.gearDown=gear;
                probe(conditionAtGear,alpha,{},0,0,test.id+QStringLiteral("_alpha%1_gear%2").arg(alpha).arg(int(gear)),true);
            }

        for (const QString variable : {"Beta","Roll rate","Yaw rate","Aileron","Rudder","Combined"})
        {
            const bool rate=variable.endsWith("rate");
            const std::vector<double> steps = variable=="Beta"
                ? std::vector<double>{.1,.25,.5,1,2,3,5,7.5,10,12.5,15}
                : rate ? std::vector<double>{.25,.5,1,2,5,10}
                : variable=="Aileron" ? std::vector<double>{.1,.25,.5,1,2,6.25,12.5,25}
                : std::vector<double>{.1,.25,.5,1,2,5,10,20};
            for (double step : steps)
            {
                auto pair = [&](double x) {
                    const Vector3D flow(variable=="Beta" || variable=="Combined" ? x : 0,
                        variable=="Roll rate" || variable=="Combined" ? x*radians : 0,
                        variable=="Yaw rate" || variable=="Combined" ? x*radians : 0);
                    const double aileron=variable=="Aileron" || variable=="Combined" ? x : 0;
                    const double rudder=variable=="Rudder" || variable=="Combined" ? x : 0;
                    const auto sample=probe(c,point.aoaDeg,flow,aileron,rudder,
                        test.id+QStringLiteral("_%1_%2").arg(variable).arg(x),std::abs(x)==.5 || std::abs(x)==2);
                    QStringList row{test.id,variable};
                    numbers(row,{x,point.aoaDeg,flow.x,flow.y,flow.z,aileron,rudder});
                    if (sample)
                    {
                        vectorFields(row,lateralCoefficients(*sample,aircraft));
                        vectorFields(row,lateralWrench(sample->loads.beforeIntegration));
                        row << decimal(sample->loads.integrationAdjustment.moment.Magnitude());
                    }
                    else
                        for (int i=0;i<7;++i) row << QString();
                    row << (sample ? QStringLiteral("Evaluated") : eval.rejection);
                    sweeps.row(row);
                    return sample;
                };
                const auto low=pair(-step), high=pair(step);
                if (!low || !high)
                    continue;
                const double scale=step*radians*(rate ? lateralSpan(aircraft)/(2*c.tasMps) : 1);
                const auto lo=lateralCoefficients(*low,aircraft), hi=lateralCoefficients(*high,aircraft);
                QStringList row{test.id,variable,decimal(step)};
                vectorFields(row,(hi-lo)/(2*scale));
                vectorFields(row,(lateralWrench(high->loads.beforeIntegration)-lateralWrench(low->loads.beforeIntegration))/(2*step*radians));
                row << decimal(scale) << "Evaluated";
                derivativesTable.row(row);
                row={test.id,variable,decimal(step)};
                const auto even=(hi+lo)*.5;
                vectorFields(row,even);
                numbers(row,{.5*(high->cl-low->cl),.5*(high->cd-low->cd),.5*(high->cm-low->cm),
                    even.y-neutral.y,even.z-neutral.z});
                parity.row(row);
            }
        }
    }
    for (auto* table : {&geometryTable,&vertexTable,&loads,&panelLoads,&sweeps,&derivativesTable,&parity,&trimTable,&lateralTrimTable,
                        &cost,&cgAudit,&returnToNeutral})
        table->finish();
}
}

int FlightCalibration::runA380LateralBatch(const QString& directory, const QStringList& geometries)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new calibration output directory is required.");
        if (geometries.isEmpty())
        {
            runLateralProbes(QDir(directory),{});
            lateralDynamics(QDir(directory),{});
        }
        else
            for (const auto& geometry : geometries)
            {
                const auto path=QDir(directory).filePath(QFileInfo(geometry).completeBaseName());
                if (!QDir().mkdir(path))
                    throw std::runtime_error("Diagnostic geometry output directory could not be created.");
                runLateralProbes(QDir(path),geometry);
                if (QFileInfo(geometry).completeBaseName()=="A_original")
                {
                    checkLateralReplay(QDir(path),geometry);
                    lateralDynamics(QDir(path),geometry);
                }
            }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A380 lateral calibration: %s\n",error.what());
        return 2;
    }
}
