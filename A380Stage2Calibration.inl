#include <chrono>

namespace
{
const std::array stage2Conditions{
    CleanPolarCondition{"Low180",1000,0,180}, CleanPolarCondition{"M030",35000,.30,0},
    CleanPolarCondition{"M050",35000,.50,0}, CleanPolarCondition{"M070",35000,.70,0},
    CleanPolarCondition{"M078",35000,.78,0}, CleanPolarCondition{"M082",35000,.82,0},
    CleanPolarCondition{"M085",35000,.85,0}, CleanPolarCondition{"M088",35000,.88,0}};

const auto stage2TrimHeader=QString::fromLatin1(caseHeader)+
    ",status,mode,detail,primary_iterations,primary_starts,CL_AoA_per_deg,aoa_deg,pitch_deg,trim_deg,elevator_deg,"
    "throttle_pct,thrust_N,lift_N,drag_N,CL,CD,Cm,parallel_residual_N,normal_residual_N,pitch_residual_Nm,side_N,roll_Nm,yaw_Nm,"
    "TAS_kt,Mach,density_kg_m3,pressure_Pa,temperature_lapse_K,temperature_turbofan_K,profile_N,induced_N,control_N,gear_N,"
    "limiter_Nm,actual_flap_deg,actual_slat_deg,local_sampled_peak_CL,local_sampled_peak_AoA_deg,margin_to_sampled_peak_deg";

void stage2Sensitivity(const QDir& dir, ValidationTable& manifest)
{
    ValidationTable table(dir,"ParasiticDragSensitivity",
        "test_id,reference_case_id,delta_CD_parasite,mass_kg,altitude_ft,IAS_proxy_kt,Mach,status,AoA_deg,pitch_deg,trim_deg,"
        "CL,CD,reference_CD,reference_minus_sim_CD,profile_N,induced_N,parasite_N,total_drag_N,thrust_N,thrust_margin_N,"
        "throttle_pct,mean_N1_pct,normal_residual_N,parallel_residual_N,pitch_residual_Nm");
    const auto references=a380CleanCases();
    std::vector<ValidationCase> cases{references[0],references[1]};
    const double altitude=3000*foot;
    const double lowMach=AirProperties::TAS(220,altitude,0)*knot/AirProperties::SpeedOfSound(altitude,0);
    cases.push_back({"A380_SENS_LOW","Low-speed clean",{Aircraft::A380,A320TrimCase::Cruise,400000,3000,lowMach,0,0,false}});
    cases.push_back({"A380_SENS_M050","Clean cruise matrix",{Aircraft::A380,A320TrimCase::Cruise,400000,20000,.50,0,0,false}});
    cases.push_back({"A380_SENS_M070","Clean cruise matrix",{Aircraft::A380,A320TrimCase::Cruise,400000,30000,.70,0,0,false}});
    for (const auto& test:cases)
    {
        const auto c=*conditionFor(test.input);
        int index=0;
        for (const double coefficient:{0.,.004,.006,.00665,.008})
        {
            auto plane=create(Aircraft::A380,CleanStage::Final,{true,coefficient});
            Evaluation eval(Aircraft::A380,*plane);
            const auto trim=measureTrim(eval,test,c);
            const auto id=test.id+QStringLiteral("_PAR_%1").arg(++index);
            QStringList row{id,test.id};
            numbers(row,{coefficient,c.massKg,test.input.altitudeFt,c.iasKnots,c.mach});
            row<<trim.status;
            if (trim.sample)
            {
                const auto& s=*trim.sample;
                const auto& p=s.point;
                const auto along=pathAlong(s.loads);
                const auto maximum=samePose(eval,test.input,c,p,100);
                double n1=0;
                for (const auto& engine:s.engines) n1+=engine.n1.value_or(0);
                const double referenceCd=.016+.050*s.cl*s.cl;
                numbers(row,{p.aoaDeg,p.pitchDeg,p.trimDeg,s.cl,s.cd,referenceCd,referenceCd-s.cd,
                    s.profileDrag,s.inducedDrag,-(load(s.loads,ForceGroup::Parasite).wrench.force*along),p.dragN,p.thrustN,
                    maximum ? (propulsion(maximum->loads)-propulsion(s.loads))*along+p.alongN : missing,
                    p.throttlePercent,n1/s.engines.size(),p.normalN,p.alongN,p.pitchNm});
            }
            table.row(row);
            auto fields=caseFields(test);
            fields[0]=id;
            fields[1]="Parasite drag sensitivity";
            manifest.row(fields+QStringList{trim.status,trim.note});
        }
    }
    table.finish();
}

void writeFixedWake(ValidationTable& table, const QStringList& keys, TestAirframe& plane, const Sample& sample)
{
    auto row=keys;
    const auto& s=sample.loads;
    const auto normal=pathNormal(s), along=pathAlong(s);
    const auto wing=load(s,ForceGroup::LeftWing).wrench.force+load(s,ForceGroup::RightWing).wrench.force;
    numbers(row,{sample.wingCl,wing*normal,sample.cl,sample.cd,sample.cm,sample.point.dragN,
        sample.profileDrag,sample.inducedDrag,-(load(s,ForceGroup::Parasite).wrench.force*along)});
    const auto parts=FlightCalibrationAccess::a380WakeParts(plane.body());
    for (const auto& part:parts) vectorFields(row,part);
    for (std::size_t index:{0u,1u}) row<<decimal(std::atan2(-parts[index].y,s.tas)/radians);
    for (const auto group:{ForceGroup::LeftTail,ForceGroup::RightTail})
    {
        const auto& tail=load(s,group);
        const auto wake=tail.area>0 ? tail.wakeSum/tail.area : Vector3D{};
        numbers(row,{tail.area>0 ? tail.aoaSum/tail.area : missing,tail.area>0 ? tail.dynamicPressureArea/tail.area : missing,
            tail.wrench.force*normal,-(tail.profileDragForce*along),-(tail.inducedDragForce*along),tail.wrench.moment.x,
            std::atan2(-wake.y,s.tas)/radians});
        vectorFields(row,wake);
    }
    table.row(row);
}

QString wakeHeader()
{
    QString header="wing_CL,wing_lift_N,CL,CD,Cm,total_drag_N,profile_N,induced_N,parasite_N";
    for (const QString part:{"L_internal_clean","R_internal_clean","L_highlift","R_highlift"})
        for (const QString axis:{"x","y","z"}) header+=","+part+"_"+axis+"_mps";
    header+=",L_internal_clean_induced_deg,R_internal_clean_induced_deg";
    for (const QString tail:{"L_tail","R_tail"})
        for (const QString field:{"AoA_deg","q_Pa","lift_N","profile_N","induced_N","pitch_Nm","turn_deg","wake_x_mps","wake_y_mps","wake_z_mps"})
            header+=","+tail+"_"+field;
    return header;
}

void writeStage2WakeProbes(const QDir& dir, ValidationTable& manifest)
{
    const auto header=wakeHeader();
    ValidationTable fixed(dir,"DownwashFixedStateTests",
        (QString("stage,condition_id,body_AoA_deg,status,")+header).toLatin1().constData());
    ValidationTable deployment(dir,"HighLiftContinuity",
        (QString("stage,from_configuration,to_configuration,body_AoA_deg,travel_fraction,flap_deg,slat_deg,status,")+header).toLatin1().constData());
    ValidationTable increments(dir,"HighLiftSectionIncrements",
        "from_configuration,to_configuration,body_AoA_deg,travel_fraction,surface,strip_id,panel_id,"
        "clean_CL,actual_CL,delta_CL,clean_CD,actual_CD,delta_CD,delta_lift_N,delta_profile_drag_N,delta_intrinsic_pitch_Nm");
    for (const bool cleanWake:{false,true})
    {
        const QString stage=cleanWake?"Stage2":"Stage1";
        auto plane=create(Aircraft::A380,CleanStage::Final,{cleanWake,0.0});
        Evaluation eval(Aircraft::A380,*plane);
        for (const int i:{0,6})
        {
            for (const bool highLift:{false,true})
            {
                if (highLift && (!cleanWake || i!=0)) continue;
                auto c=cleanCondition(stage2Conditions[i]);
                const QString condition=stage2Conditions[i].id+(highLift?"_CONF3":"");
                if (highLift) configureCondition(c,Aircraft::A380,4);
                for (int step=0;step<=32;++step)
                {
                    const double alpha=-6+.5*step;
                    const auto s=eval.sample(c,pointFor(c,{alpha,0,0},{}),{},{},true);
                    QStringList row{stage,condition,decimal(alpha),s?"Evaluated":eval.rejection};
                    if (s) writeFixedWake(fixed,row,*plane,*s);
                    else fixed.row(row);
                    manifest.row({stage+"_"+condition+QStringLiteral("_WAKE_%1").arg(step),"Fixed-state wake","A380",
                        decimal(c.massKg),decimal(c.altitudeM/foot),decimal(c.mach),"Mach",highLift?"CONF 3":"CLEAN","0","0",
                        s?"Completed":"Numerically failed",eval.rejection});
                }
            }
        }
        if (!cleanWake) continue;
        const auto ids=inspectA380Panels(*plane,nullptr);
        plane->captureSections(true);
        for (int i=0;i<5;++i)
        {
            auto start=cleanCondition(stage2Conditions[0]), end=start;
            configureCondition(start,Aircraft::A380,i);
            configureCondition(end,Aircraft::A380,i+1);
            for (const double alpha:{0.,6.,12.})
            {
                std::map<const AeroSectionSubElementForceGenerator*,SectionAerodynamicSample> baseline;
                auto clean=start;
                configureCondition(clean,Aircraft::A380,0);
                if (eval.sample(clean,pointFor(clean,{alpha,0,0},{}),{},{},true))
                    for (const auto& panel:plane->sections()) baseline.emplace(panel.panel,panel);
                for (const double fraction:{0.,.000001,.05,.25,.50,.75,.95,1.})
                {
                    auto c=end;
                    c.flapDeg=start.flapDeg+(end.flapDeg-start.flapDeg)*fraction;
                    c.slatDeg=start.slatDeg+(end.slatDeg-start.slatDeg)*fraction;
                    const auto s=eval.sample(c,pointFor(c,{alpha,0,0},{}),{},{},true);
                    QStringList row{stage,QString::number(i),QString::number(i+1),decimal(alpha),decimal(fraction),
                        decimal(c.flapDeg),decimal(c.slatDeg),s?"Evaluated":eval.rejection};
                    if (s) writeFixedWake(deployment,row,*plane,*s);
                    else deployment.row(row);
                    if (s) for (const auto& panel:plane->sections())
                    {
                        if (panel.group!=ForceGroup::LeftWing && panel.group!=ForceGroup::RightWing) continue;
                        const auto original=baseline.find(panel.panel);
                        if (original==baseline.end()) continue;
                        const auto& base=original->second;
                        QStringList values{QString::number(i),QString::number(i+1),decimal(alpha),decimal(fraction)};
                        values+=ids.at(panel.panel);
                        numbers(values,{base.cl,panel.cl,panel.cl-base.cl,base.cd,panel.cd,panel.cd-base.cd,
                            panel.lift-base.lift,panel.profileDrag-base.profileDrag,panel.intrinsic.x-base.intrinsic.x});
                        increments.row(values);
                    }
                }
            }
        }
        plane->captureSections(false);
    }
    fixed.finish();
    deployment.finish();
    increments.finish();
}

void stage2TrimAttribution(const QDir& dir)
{
    ValidationTable table(dir,"AerodynamicCorrectionStages",
        (stage2TrimHeader+",stage,CL_at_zero,zero_lift_AoA_deg,CL_slope_per_deg,sampled_max_CL,parasite_N,left_tail_N,right_tail_N,"
        "left_tail_AoA_deg,right_tail_AoA_deg,left_tail_wake_mps,right_tail_wake_mps,L_D").toLatin1().constData());
    const auto refs=validationCases(Aircraft::A380);
    const std::array configs{
        std::pair{QString("A_Stage1"),A380CleanAerodynamics::stage1Effects},
        std::pair{QString("C_IncidencePreserved_And_CleanWake"),A380CleanAerodynamics::AirframeEffects{true,0.0}},
        std::pair{QString("D_ResidualDrag"),A380CleanAerodynamics::AirframeEffects{}},
        std::pair{QString("E_F_ForceOnlyDiagnostics_And_Final"),A380CleanAerodynamics::AirframeEffects{}}};
    for (const auto& [stage,effects]:configs)
    {
        auto plane=create(Aircraft::A380,CleanStage::Final,effects);
        Evaluation eval(Aircraft::A380,*plane);
        for (const int ref:{0,1})
        {
            const auto& test=refs[ref];
            const auto c=*conditionFor(test.input);
            const auto trim=measureTrim(eval,test,c);
            auto row=trimFields(test,trim);
            while (row.size()<stage2TrimHeader.count(',')+1) row<<QString();
            row<<stage;
            // Attribution uses the same finite component loads as the final polar.
            std::vector<std::optional<Sample>> samples;
            for (int i=0;i<=64;++i)
                samples.push_back(eval.sample(c,pointFor(c,{-12+.5*i,0,0},{}),{},{},true));
            const auto cl=[&](int index) { return samples[index] ? samples[index]->cl : missing; };
            double zero=missing,peak=-std::numeric_limits<double>::infinity();
            for (int i=0;i<=64;++i)
            {
                if (std::isfinite(cl(i))) peak=std::max(peak,cl(i));
                if (i>0 && cl(i-1)<0 && cl(i)>=0) zero=-12+.5*i-.5*cl(i)/(cl(i)-cl(i-1));
            }
            numbers(row,{cl(24),zero,cl(25)-cl(23),peak});
            if (trim.sample)
            {
                const auto& s=trim.sample->loads;
                const auto& left=load(s,ForceGroup::LeftTail); const auto& right=load(s,ForceGroup::RightTail);
                numbers(row,{-(load(s,ForceGroup::Parasite).wrench.force*pathAlong(s)),left.wrench.force*pathNormal(s),
                    right.wrench.force*pathNormal(s),left.aoaSum/left.area,right.aoaSum/right.area,
                    (left.wakeSum/left.area).Magnitude(),(right.wakeSum/right.area).Magnitude(),
                    trim.sample->cd>0?trim.sample->cl/trim.sample->cd:missing});
            }
            table.row(row);
        }
    }
    table.finish();
}

void stage2Polars(const QDir& dir, ValidationTable& manifest)
{
    QString polarHeader="condition_id,altitude_m,IAS_proxy_kt,TAS_kt,Mach,AoA_deg,status,CL,CD,Cm,L_D,Cl_roll,Cn_yaw,profile_N,induced_N,control_N";
    for (const QString group:{"L_wing","R_wing","L_tail","R_tail"})
        for (const QString metric:{"lift_N","drag_N","pitch_Nm","AoA_deg","wake_x_mps","wake_y_mps","wake_z_mps"})
            polarHeader+=","+group+"_"+metric;
    polarHeader+=",parasite_N";
    ValidationTable recovered(dir,"Stage1ForceOnlyPolar",polarHeader.toLatin1().constData());
    ValidationTable final(dir,"CleanPolarStage2",polarHeader.toLatin1().constData());
    ValidationTable validity(dir,"PolarFailureDiagnostics","stage,condition_id,Mach,body_AoA_deg,status,detail,torque_adjustment_Nm,"
        "moment_residual_Nm,raw_pitch_Nm,raw_yaw_Nm,raw_roll_Nm,limited_pitch_Nm,limited_yaw_Nm,limited_roll_Nm");
    ValidationTable geometry(dir,"WingGeometryAudit","surface,strip_id,panel_id,body_x_m,chord_m,area_m2,projected_area_m2,"
        "incidence_deg,twist_from_segment_normal_deg,half_chord_sweep_deg,control_area_fraction,normal_x,normal_y,normal_z,chord_x,chord_y,chord_z");
    ValidationTable chord(dir,"ChordLineValidation","surface,strip_id,panel_id,LE_mid_x_m,LE_mid_y_m,LE_mid_z_m,TE_mid_x_m,TE_mid_y_m,TE_mid_z_m,"
        "geometric_chord_x,geometric_chord_y,geometric_chord_z,aero_chord_x,aero_chord_y,aero_chord_z,"
        "normal_x,normal_y,normal_z,span_x,span_y,span_z,geometric_chord_incidence_deg,normal_incidence_deg,chord_dot_normal,"
        "maximum_corner_plane_offset_m");
    ValidationTable sections(dir,"SectionAerodynamics",
        "stage,condition_id,surface,strip_id,panel_id,body_AoA_deg,local_AoA_deg,local_incidence_deg,induced_AoA_deg,section_zero_lift_AoA_deg,"
        "q_Pa,local_Mach,legacy_PG,applied_CL_over_raw_CL,raw_CL,CL,raw_CD,CD,raw_Cm,Cm,lift_N,profile_drag_N,induced_drag_N,control_drag_N,"
        "velocity_x_mps,velocity_y_mps,velocity_z_mps,wake_x_mps,wake_y_mps,wake_z_mps,Fx_N,Fy_N,Fz_N,intrinsic_pitch_Nm,intrinsic_yaw_Nm,intrinsic_roll_Nm,"
        "arm_pitch_Nm,arm_yaw_Nm,arm_roll_Nm");
    for (const bool stage2:{false,true})
    {
        const QString stage=stage2?"Stage2":"Stage1ForceOnly";
        auto plane=create(Aircraft::A380,CleanStage::Final,
            stage2 ? A380CleanAerodynamics::AirframeEffects{} : A380CleanAerodynamics::stage1Effects);
        if (!plane || !plane->ready()) throw std::runtime_error("A380 clean-wing geometry unavailable.");
        const auto ids=inspectA380Panels(*plane,stage2 ? &geometry : nullptr);
        if (stage2)
        {
            std::map<QString,const AeroSectionSubElementForceGenerator*> ordered;
            for (const auto& [panel,id]:ids) ordered.emplace(id[2],panel);
            for (const auto& [name,panel]:ordered)
            {
                const auto& p=*panel;
                auto row=ids.at(panel);
                const auto le=(p[2]+p[3]).toDouble()*0.5;
                const auto te=(p[0]+p[1]).toDouble()*0.5;
                const auto c=(le-te).Unit(), n=p.getNormal().toDouble();
                const auto a=(p.getNormalFlow()-n*(p.getNormalFlow()*n)).Unit();
                for (const auto& field:{le,te,c,a,n,(a^n).Unit()}) vectorFields(row,field);
                const double offset=std::abs((p[3]-p[0]).toDouble()*n);
                numbers(row,{std::asin(c.y)/radians,std::asin(std::clamp(n.z,-1.0,1.0))/radians,a*n,offset});
                chord.row(row);
            }
        }
        Evaluation eval(Aircraft::A380,*plane);
        for (const auto& condition:stage2Conditions)
        {
            const auto c=cleanCondition(condition);
            const auto points=a380Polar(eval,c,condition.id,stage2?&final:&recovered,&sections,ids,stage,&validity);
            for (std::size_t i=0;i<points.size();++i)
                manifest.row({stage+"_"+condition.id+QStringLiteral("_%1").arg(i),"Clean polar","A380",decimal(c.massKg),
                    decimal(condition.altitudeFt),decimal(c.mach),"Mach","CLEAN","0","0",
                    points[i]?"Completed":"Numerically failed",points[i]?QString():QStringLiteral("See PolarFailureDiagnostics.csv")});
        }
    }
    for (auto* table:{&recovered,&final,&validity,&geometry,&chord,&sections}) table->finish();
}

void stage2DragForceCheck(const QDir& dir)
{
    ValidationTable table(dir,"ParasiticDragCalibration",
        "TAS_kt,altitude_m,q_Pa,delta_CD,expected_drag_N,actual_drag_N,Fx_N,Fy_N,Fz_N,airflow_power_W,CGx_m,CGy_m,CGz_m,"
        "pitch_Nm,yaw_Nm,roll_Nm,status");
    auto plane=create(Aircraft::A380);
    Evaluation eval(Aircraft::A380,*plane);
    for (const double speed:{0.,80.,180.,250.,480.})
    {
        auto c=cleanCondition(stage2Conditions[0]);
        c.tasMps=speed*knot;
        c.iasKnots=AirProperties::Airspeed(speed,c.altitudeM,0);
        const auto sample=eval.sample(c,pointFor(c,{0.,0.,0.},{}),{},{},true);
        const auto& s=plane->snapshot();
        const auto& parasite=load(s,ForceGroup::Parasite).wrench;
        const auto along=speed>0?pathAlong(s):Vector3D{};
        const double coefficient=A380CleanAerodynamics::residualParasiteCd;
        const double expected=.5*AirProperties::Density(s.altitude)*c.tasMps*c.tasMps*A380CleanAerodynamics::referenceArea*coefficient;
        const double drag=-(parasite.force*along);
        const bool passed=std::abs(expected-drag)<1e-5 && parasite.moment.Magnitude()<1e-5 && drag>=0 &&
            (speed==0?parasite.force.Magnitude()==0:sample.has_value());
        QStringList row;
        numbers(row,{speed,s.altitude,s.dynamicPressure,coefficient,expected,drag});
        vectorFields(row,parasite.force);
        row<<decimal(-drag*c.tasMps);
        vectorFields(row,s.cg);
        vectorFields(row,parasite.moment);
        row<<(passed?"Passed":"Failed");
        table.row(row);
    }
    table.finish();
}

void stage2Performance(const QDir& dir)
{
    ValidationTable table(dir,"PerformanceComparison","stage,run,samples,mean_us,p95_us,p99_us,wing_wake_passes_per_evaluation,"
        "tail_wake_iterations,added_force_pass_allocations");
    const auto c=cleanCondition(stage2Conditions[6]);
    using Clock=std::chrono::steady_clock;
    for (int run=0;run<5;++run)
        for (const bool stage2:{run%2!=0,run%2==0})
        {
            auto plane=create(Aircraft::A380,CleanStage::Final,
                stage2?A380CleanAerodynamics::AirframeEffects{}:A380CleanAerodynamics::stage1Effects);
            Evaluation eval(Aircraft::A380,*plane);
            const auto point=pointFor(c,{-2.,0.,50.},{});
            std::vector<double> times;
            times.reserve(3000);
            for (int i=0;i<3100;++i)
            {
                const auto start=Clock::now();
                eval.sample(c,point,{});
                const double elapsed=std::chrono::duration<double,std::micro>(Clock::now()-start).count();
                if (i>=100) times.push_back(elapsed);
            }
            double sum=0;
            for (const auto elapsed:times) sum+=elapsed;
            std::sort(times.begin(),times.end());
            QStringList row{stage2?"Stage2":"Stage1",QString::number(run+1)};
            numbers(row,{double(times.size()),sum/times.size(),times[2849],times[2969],2.,0.,0.});
            table.row(row);
        }
    table.finish();
}

void stage2OtherAircraft(const QDir& dir, ValidationTable& manifest)
{
    ValidationTable table(dir,"OtherAircraftRuns",stage2TrimHeader.toLatin1().constData());
    for (const auto model:{Aircraft::A320,Aircraft::SR22})
    {
        const auto tests=validationCases(model);
        for (int index:{0,1,2,3})
        {
            if (model==Aircraft::SR22 && (index==1 || index==3)) continue;
            const auto& test=tests[index];
            auto plane=create(model);
            Evaluation eval(model,*plane);
            const auto trim=measureTrim(eval,test,*conditionFor(test.input));
            table.row(trimFields(test,trim));
            manifest.row(caseFields(test)+QStringList{trim.status,trim.note});
        }
    }
    table.finish();
}
}

int FlightCalibration::runA380Stage2Batch(const QString& directory, bool sensitivityOnly)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new calibration output directory is required.");
        const QDir out(directory);
        const auto header=QString::fromLatin1(caseHeader)+",status,detail";
        ValidationTable manifest(out,"DiagnosticManifest",header.toLatin1().constData());
        stage2Sensitivity(out,manifest);
        if (!sensitivityOnly)
        {
            stage2Polars(out,manifest);
            writeStage2WakeProbes(out,manifest);
            stage2TrimAttribution(out);
            stage2DragForceCheck(out);
            stage2Performance(out);
            stage2OtherAircraft(out,manifest);
            if (!out.mkdir("Revised")) throw std::runtime_error("Could not create revised results directory.");
            const QDir revised(out.filePath("Revised"));
            ValidationTable trimManifest(revised,"TestManifest",header.toLatin1().constData());
            ValidationTable trimSummary(revised,"Summary",stage2TrimHeader.toLatin1().constData());
            validateAircraft(Aircraft::A380,revised,trimManifest,trimSummary,CleanStage::Final,{},true);
            trimManifest.finish();
            trimSummary.finish();
        }
        manifest.finish();
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr,"A380 Stage 2: %s\n",e.what());
        return 2;
    }
}
