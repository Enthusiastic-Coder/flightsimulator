namespace
{
using Devices=A380HighLiftAerodynamics::Calibration;

A380CleanAerodynamics::AirframeEffects deviceEffects(Devices calibration)
{
    return {true,A380CleanAerodynamics::residualParasiteCd,calibration};
}

ValidationCase highLiftApproach(double mass,double speed,int config,QString id)
{
    const auto cases=a380HighLiftCases();
    const auto match=std::find_if(cases.begin(),cases.end(),[&](const auto& test) {
        const auto& in=test.input;
        return in.test==A320TrimCase::Approach && in.massKg==mass && in.speed==speed &&
               in.configuration==config && in.gearDown.value_or(false);
    });
    if (match!=cases.end() && id.isEmpty()) return *match;
    return {id,"Approach probe",{Aircraft::A380,A320TrimCase::Approach,mass,1000,speed,config,-3,true}};
}

void highLiftGeometry(const QDir& folder)
{
    ValidationTable geometry(folder,"DeviceCoverageAudit","surface,strip_id,panel_id,body_x_m,area_m2,chord_m,"
        "flap_coverage,slat_coverage,flap_projected_chord_fraction,slat_projected_chord_fraction");
    ValidationTable section(folder,"SectionHighLiftCoefficients","IAS_proxy_kt,configuration_index,body_AoA_deg,surface,strip_id,panel_id,"
        "flap_deg,slat_deg,local_AoA_deg,clean_CL,flap_delta_CL,slat_delta_CL,final_CL,flap_delta_CD,slat_delta_CD,flap_delta_Cm,slat_delta_Cm");
    auto plane=create(Aircraft::A380);
    const auto ids=inspectA380Panels(*plane,nullptr);
    Evaluation eval(Aircraft::A380,*plane);
    plane->captureSections(true);
    std::map<QString,const AeroSectionSubElementForceGenerator*> ordered;
    for (const auto& [panel,id]:ids)
        if (id[0]=="Left wing" || id[0]=="Right wing") ordered.emplace(id[2],panel);
    for (const auto& entry:ordered)
    {
        const auto* panel=entry.second;
        const auto& p=*panel;
        const double a=std::abs(.5*(p[0].x+p[3].x)), b=std::abs(.5*(p[1].x+p[2].x));
        const double ca=std::abs(p[0].z-p[3].z),cb=std::abs(p[1].z-p[2].z);
        const auto strip=a<=b ? A380HighLiftAerodynamics::Strip{a,b,ca,cb}:A380HighLiftAerodynamics::Strip{b,a,cb,ca};
        double fc=0,sc=0,fw=0,sw=0;
        for (const auto& d:A380HighLiftAerodynamics::trailingDevices) { const auto w=strip.coverage(d.span); fc+=w; fw+=w*d.chordFraction; }
        for (const auto& d:A380HighLiftAerodynamics::leadingDevices) { const auto w=strip.coverage(d.span); sc+=w; sw+=w*d.chordFraction; }
        auto row=ids.at(panel);
        numbers(row,{p.getContactPoint().x,p.getArea(),p.getChord(),fc,sc,fc ? fw/fc : 0,sc ? sw/sc : 0});
        geometry.row(row);
    }
    for (const int speed:{150,180})
        for (int index=0;index<6;++index)
        {
            auto c=cleanCondition({"",1000,0,double(speed)});
            configureCondition(c,Aircraft::A380,index);
            for (const double alpha:{-6.,0.,3.,6.,9.,12.,15.,18.,21.,24.})
            {
                if (!eval.sample(c,pointFor(c,{alpha,0,0},{}),{},{},true)) continue;
                for (const auto& p:plane->sections())
                {
                    if (p.group!=ForceGroup::LeftWing && p.group!=ForceGroup::RightWing) continue;
                    QStringList row;
                    numbers(row,{c.iasKnots,double(index),alpha});
                    row+=ids.at(p.panel);
                    const double clean=SweptWingAerodynamics::liftCoefficient(A380CleanAerodynamics::liftModel,p.rawCl,p.mach);
                    const auto d=FlightCalibrationAccess::a380Devices(plane->body(),p,clean);
                    numbers(row,{c.flapDeg,c.slatDeg,p.aoa,clean,d.flapLift,d.slatLift,p.cl,d.flapDrag,d.slatDrag,d.flapMoment,d.slatMoment});
                    section.row(row);
                }
            }
        }
    geometry.finish();
    section.finish();
    ValidationTable schedule(folder,"HighLiftConfigurationSchedule","configuration,lever,flap_deg,slat_deg,flap_deg_per_second,slat_deg_per_second");
    for (int config=0;config<6;++config)
        schedule.row({QString::fromLatin1(a380.configurations[config].label),QString::number(a380.configurations[config].lever),
            decimal(BAAirbus380JSONRigidBody::targetFlap(config)),decimal(BAAirbus380JSONRigidBody::targetSlat(config)),"3","2.5"});
    schedule.finish();
    ValidationTable parameters(folder,"HighLiftModelParameters","parameter,value,units");
    for (const auto& [key,value]:std::initializer_list<std::pair<const char*,double>>{
            {"flap nonlinear effectiveness",A380HighLiftAerodynamics::flapEffectiveness},
            {"flap local stall advance",A380HighLiftAerodynamics::flapStallAdvance},
            {"slat local stall delay",A380HighLiftAerodynamics::slatStallDelay},
            {"slat attached camber factor",A380HighLiftAerodynamics::slatCamberFactor},
            {"OpenAP slotted flap factor",A380HighLiftAerodynamics::slottedFlapDrag},
            {"slat pitch arm relative to chord",A380HighLiftAerodynamics::slatPitchArm},
            {"Stage 2 parasite CD",A380CleanAerodynamics::residualParasiteCd},
            {"wing reference area",A380CleanAerodynamics::referenceArea}})
        parameters.row({QString::fromLatin1(key),decimal(value),QString::fromLatin1(std::string_view(key).find("stall")!=std::string_view::npos?"deg":
            std::string_view(key)=="wing reference area"?"m²":"dimensionless")});
    parameters.finish();
}

void highLiftAttribution(const QDir& folder, ValidationTable& manifest)
{
    ValidationTable table(folder,"HighLiftCorrectionStages",
        (stage2TrimHeader+",stage,required_along_N,idle_along_N,engine_mean_N1_pct,flap_delta_lift_N,slat_delta_lift_N,"
         "flap_profile_drag_N,slat_profile_drag_N,left_tail_AoA_deg,right_tail_AoA_deg,left_tail_wake_y_mps,right_tail_wake_y_mps,"
         "left_tail_lift_N,right_tail_lift_N,wing_intrinsic_pitch_Nm,wing_arm_pitch_Nm,tail_pitch_Nm").toLatin1().constData());
    const std::array stages{std::pair{"A_Stage2",Devices::Stage2},std::pair{"B_CoverageAudit",Devices::Stage2},
        std::pair{"C_Flap",Devices::Flap},std::pair{"D_SlatAndStall",Devices::Slat},std::pair{"E_ProfileDrag",Devices::Drag},
        std::pair{"F_IntrinsicMoment",Devices::Moment},std::pair{"G_Wake",Devices::Wake},std::pair{"H_Final",Devices::Wake}};
    for (const auto& [name,stage]:stages)
        for (const int config:{3,4,5})
        {
            auto plane=create(Aircraft::A380,CleanStage::Final,deviceEffects(stage));
            auto test=highLiftApproach(400000,150,config,{});
            test.id=QString::fromLatin1(name)+"_"+test.id;
            test.suite="High-lift attribution";
            const auto c=*conditionFor(test.input);
            Evaluation eval(Aircraft::A380,*plane);
            const auto trim=measureTrim(eval,test,c);
            auto row=trimFields(test,trim);
            while (row.size()<stage2TrimHeader.count(',')+1) row<<QString();
            row<<QString::fromLatin1(name);
            if (trim.sample)
            {
                const auto& s=trim.sample->loads;
                const auto& l=load(s,ForceGroup::LeftTail); const auto& r=load(s,ForceGroup::RightTail);
                const auto& wl=load(s,ForceGroup::LeftWing); const auto& wr=load(s,ForceGroup::RightWing);
                const auto along=pathAlong(s),normal=pathNormal(s);
                double n1=0;
                for (const auto& engine:trim.sample->engines) n1+=engine.n1.value_or(0.0);
                numbers(row,{propulsion(s)*along-trim.sample->point.alongN,
                    trim.idle ? propulsion(trim.idle->loads)*along : missing,n1/4});
                if (stage>=Devices::Moment)
                {
                    plane->captureSections(true);
                    const auto exact=samePose(eval,test.input,c,trim.sample->point,trim.sample->point.throttlePercent);
                    const auto terms=exact ? highLiftLoads(*plane,s) : HighLiftLoads{};
                    numbers(row,{terms.flapLift,terms.slatLift,terms.flapDrag,terms.slatDrag});
                }
                else row+=QStringList{{},{},{},{}};
                const auto intrinsic=wl.intrinsicMoment.x+wr.intrinsicMoment.x;
                numbers(row,{l.aoaSum/l.area,r.aoaSum/r.area,l.wakeSum.y/l.area,r.wakeSum.y/r.area,l.wrench.force*normal,
                    r.wrench.force*normal,intrinsic,wl.wrench.moment.x+wr.wrench.moment.x-intrinsic,l.wrench.moment.x+r.wrench.moment.x});
            }
            table.row(row);
            manifest.row(caseFields(test)+QStringList{trim.status,trim.note});
        }
    table.finish();
}

void highLiftContinuity(const QDir& folder, ValidationTable& manifest)
{
    ValidationTable table(folder,"HighLiftContinuity","transition_id,from_index,to_index,step,time_s,lever,active_configuration,flap_deg,slat_deg,"
        "CL,CD,Cm,total_lift_N,total_drag_N,total_pitch_Nm,flap_lift_N,slat_lift_N,flap_drag_N,slat_drag_N,"
        "device_intrinsic_pitch_Nm,left_tail_wake_y_mps,right_tail_wake_y_mps,left_tail_AoA_deg,right_tail_AoA_deg,tail_lift_N,status");
    auto probe=create(Aircraft::A380);
    Evaluation eval(Aircraft::A380,*probe);
    probe->captureSections(true);
    for (int index=0;index<5;++index)
        for (const bool down:{false,true})
        {
            const int from=index+(down?1:0),to=index+(down?0:1);
            const auto id=QStringLiteral("HL_ACT_%1_%2").arg(from).arg(to);
            ValidationCase test{id,"Actuator continuity",{Aircraft::A380,A320TrimCase::Approach,400000,1000,180,from,-3,false}};
            if (from==1 && to==2)
            {
                manifest.row(caseFields(test)+QStringList{"Unsupported","The same lever detent cannot directly command CONF 1 to 1+F airborne. CONF 2 to 1+F is tested."});
                continue;
            }
            const bool automatic=from==2 && to==1;
            auto state=create(Aircraft::A380);
            auto c=cleanCondition({"",1000,0,automatic?214.:180.});
            configureCondition(c,Aircraft::A380,from);
            auto target=c;
            configureCondition(target,Aircraft::A380,to);
            auto& plane=static_cast<BAAirbus380JSONRigidBody&>(state->body());
            const GPSLocation position(testOrigin,static_cast<float>(c.altitudeM));
            setPose(plane,c,pointFor(c,{4,0,0},{}),position,0,{},{});
            state->configure(c,0);
            const double duration=std::max(std::abs(target.flapDeg-c.flapDeg)/3.,std::abs(target.slatDeg-c.slatDeg)/2.5);
            if (!automatic) plane.airFlapIncr(a380.configurations[to].lever-a380.configurations[from].lever);
            else FlightCalibrationAccess::advanceA380Devices(plane,0);
            bool completed=true;
            for (int step=0;step<=24;++step)
            {
                if (step) FlightCalibrationAccess::advanceA380Devices(plane,duration/24);
                const auto& actual=plane.highLiftState();
                c.configuration=actual.configuration;
                c.flapDeg=actual.flap;
                c.slatDeg=actual.slat;
                const auto sample=eval.sample(c,pointFor(c,{4,0,0},{}),{},{},true);
                QStringList row{id};
                numbers(row,{double(from),double(to),double(step),duration*step/24,double(actual.lever),
                    double(actual.configuration),actual.flap,actual.slat});
                if (sample)
                {
                    const auto& s=sample->loads;
                    const auto& l=load(s,ForceGroup::LeftTail); const auto& r=load(s,ForceGroup::RightTail);
                    const auto terms=highLiftLoads(*probe,s);
                    numbers(row,{sample->cl,sample->cd,sample->cm,sample->point.liftN,sample->point.dragN,sample->point.pitchNm,
                        terms.flapLift,terms.slatLift,terms.flapDrag,terms.slatDrag,terms.flapMoment+terms.slatMoment,
                        l.wakeSum.y/l.area,r.wakeSum.y/r.area,l.aoaSum/l.area,r.aoaSum/r.area,(l.wrench.force+r.wrench.force)*pathNormal(s)});
                    row<<"Evaluated";
                }
                else
                {
                    while (row.size()<24) row<<QString();
                    row<<eval.rejection;
                    completed=false;
                }
                table.row(row);
            }
            completed=completed && plane.highLiftState().configuration==to &&
                std::abs(plane.highLiftState().flap-target.flapDeg)<1e-9 && std::abs(plane.highLiftState().slat-target.slatDeg)<1e-9;
            manifest.row(caseFields(test)+QStringList{completed?"Completed":"Numerically failed",
                automatic?"Automatic retraction at 214 kt IAS proxy.":"Actuator advances at production rates."});
        }
    table.finish();
}

void highLiftDynamics(const QDir& folder, ValidationTable& manifest, Devices devices, double gearCd=-1.0, bool gearTelemetry=false)
{
    auto effects=deviceEffects(devices);
    effects.gearCd=gearCd;
    ValidationTable dynamics(folder,"HighLiftDynamicTestSummary",
        "case_id,parent_case_id,disturbance,status,seconds,detail,final_IAS_kt,final_TAS_kt,final_gamma_deg,final_vertical_mps,"
        "peak_roll_rad_s,max_bank_deg,max_heading_deviation_deg,max_beta_deg,max_limiter_Nm,energy_change_J_kg,oscillation_and_deviation_summary");
    ValidationTable transitions(folder,"ConfigurationTransitionSummary",
        "case_id,parent_case_id,from_index,to_index,mass_kg,IAS_proxy_kt,status,seconds,detail,final_IAS_kt,final_gamma_deg,"
        "max_bank_deg,energy_change_J_kg");
    ValidationTable rolls(folder,"HighLiftRollAuthority",
        "case_id,parent_case_id,status,detail,raw_mouse_fraction,processed_roll_fraction,left_target_deg,right_target_deg,final_left_actual_deg,"
        "final_right_actual_deg,seconds,seconds_to_target,first_step_roll_acceleration_rad_s2,peak_roll_rad_s,max_bank_deg,max_heading_deviation_deg,max_beta_deg,max_limiter_Nm");
    ValidationTable derivativesFile(folder,"HighLiftStabilityDerivatives",
        "case_id,quantity,units,input,perturbation_scale,minus_offset,plus_offset,value,status");
    auto plane=create(Aircraft::A380,CleanStage::Final,effects);
    Evaluation eval(Aircraft::A380,*plane);
    const auto run=[&](const ValidationCase& test,const A320TrimCondition& c,const ValidatedTrim& trim,
                      const QString& suffix,ValidationMotion motion,double raw=0,double processed=0,int leverDelta=0) {
        const auto id=test.id+"_"+suffix;
        MotionResult r;
        try { r=validateMotion(folder,test,id,c,trim,motion,raw,processed,gearTelemetry,CleanStage::Final,effects,true,leverDelta); }
        catch (const std::exception& e) { r.status="Numerically failed"; r.detail=QString::fromUtf8(e.what()); }
        auto fields=caseFields(test);
        fields[0]=id;
        fields[1]=leverDelta?"Configuration transition":motion==ValidationMotion::RollCommand?"Configured roll":
            motion==ValidationMotion::Idle?"Approach idle dynamics":"Approach disturbances";
        manifest.row(fields+QStringList{r.status,r.detail});
        if (motion==ValidationMotion::RollCommand)
        {
            QStringList row{id,test.id,r.status,r.detail};
            numbers(row,{raw,processed,r.targetLeft,-r.targetLeft,r.actualLeft,r.actualRight,r.seconds,r.targetTime,
                r.initialRollAcceleration,r.peakRoll,r.maxBank,r.maxYaw,r.maxBeta,r.maxLimiter});
            rolls.row(row);
        }
        else if (leverDelta)
        {
            const int to=test.input.configuration==1 && leverDelta==1 ? 3 : test.input.configuration+leverDelta;
            QStringList row{id,test.id,QString::number(test.input.configuration),QString::number(to),decimal(c.massKg),
                decimal(c.iasKnots),r.status,decimal(r.seconds),r.detail};
            numbers(row,{r.finalIas,r.finalGamma,r.maxBank,r.energyChange});
            transitions.row(row);
        }
        else
        {
            QStringList row{id,test.id,suffix,r.status,decimal(r.seconds),r.detail};
            numbers(row,{r.finalIas,r.finalTas,r.finalGamma,r.finalVertical,r.peakRoll,r.maxBank,r.maxYaw,r.maxBeta,r.maxLimiter,r.energyChange});
            row<<r.dynamicsSummary;
            dynamics.row(row);
        }
    };
    const auto refs=validationCases(Aircraft::A380);
    for (const int config:{3,4,5})
    {
        auto test=config==3?highLiftApproach(400000,150,3,QStringLiteral("A380_HL_CONF2_REFERENCE")):refs[config==4?2:3];
        const auto c=*conditionFor(test.input);
        const auto trim=measureTrim(eval,test,c);
        if (config>3)
            for (int i=0;i<6;++i)
                run(test,c,trim,QString::fromLatin1(responseLabels[i]),static_cast<ValidationMotion>(i));
        const auto settings=MouseJoystickSettings::defaultsFor(MouseJoystickProfile::A380);
        for (const int direction:{-1,1})
            for (const int fraction:{25,50,100})
            {
                double lo=0,hi=1;
                for (int i=0;i<52;++i)
                {
                    const double mid=(lo+hi)/2;
                    if (settings.map({mid,0}).roll<fraction/100.) lo=mid; else hi=mid;
                }
                const double raw=direction*(fraction==100?1:hi);
                run(test,c,trim,QStringLiteral("Roll_%1%2").arg(direction<0?"L":"R").arg(fraction),
                    ValidationMotion::RollCommand,raw,settings.map({raw,0}).roll);
            }
    }
    for (const double mass:{300000.,350000.,390000.,400000.})
        for (const int config:{3,4,5})
        {
            if (config==3 && mass!=350000) continue;
            const auto test=highLiftApproach(mass,150,config,{});
            const auto c=*conditionFor(test.input);
            run(test,c,measureTrim(eval,test,c),"ThrottleToIdle",ValidationMotion::Idle);
        }
    for (const double mass:{300000.,390000.})
        for (const auto& [from,to]:std::array{std::pair{1,3},std::pair{3,4},std::pair{4,5},std::pair{5,4},std::pair{4,3}})
        {
            const auto test=highLiftApproach(mass,mass==300000 ? 150 : 165,from,
                QStringLiteral("A380_TRANS_%1_%2").arg(mass/1000).arg(from));
            const auto c=*conditionFor(test.input);
            const int leverDelta=a380.configurations[to].lever-a380.configurations[from].lever;
            run(test,c,measureTrim(eval,test,c),QStringLiteral("To_%1").arg(to),ValidationMotion::Undisturbed,0,0,leverDelta);
        }
    for (const auto& test:{highLiftApproach(400000,150,3,QStringLiteral("A380_HL_CONF2_REFERENCE")),refs[2],refs[3],
                          highLiftApproach(300000,150,4,QStringLiteral("A380_HL_LIGHT_REFERENCE"))})
    {
        Result r{test.input};
        r.condition=*conditionFor(test.input);
        const auto trim=measureTrim(eval,test,r.condition);
        r.sample=trim.sample;
        auto fields=caseFields(test);
        fields[0]+="_HL_DERIV";
        fields[1]="High-lift derivatives";
        manifest.row(fields+QStringList{trim.sample?"Completed":"Skipped",trim.note});
        if (!trim.sample) continue;
        for (const double scale:{1.,2.})
        {
            r.derivatives.clear();
            derivatives(eval,r,scale);
            for (const auto& d:r.derivatives)
                derivativesFile.row({test.id,QString::fromLatin1(d.label),QString::fromLatin1(d.units),
                    QString::fromLatin1(d.input),decimal(scale),decimal(d.minusOffset),decimal(d.plusOffset),decimal(d.value),
                    d.value ? (trim.usable?"Equilibrium":"Candidate") : "Unsupported"});
        }
    }
    for (auto* t:{&dynamics,&transitions,&rolls,&derivativesFile}) t->finish();
}

void highLiftPerformance(const QDir& folder)
{
    using Clock=std::chrono::steady_clock;
    ValidationTable table(folder,"PerformanceComparison","model,configuration_index,run,samples,mean_sample_us,p95_sample_us,p99_sample_us,"
        "wing_wake_passes_per_eval,incremental_wake_iterations,new_force_pass_allocations");
    for (const int config:{0,4})
        for (int run=0;run<5;++run)
            for (const auto model:{run%2?Devices::Wake:Devices::Stage2,run%2?Devices::Stage2:Devices::Wake})
            {
                auto c=cleanCondition({"",1000,0,150});
                configureCondition(c,Aircraft::A380,config);
                auto plane=create(Aircraft::A380,CleanStage::Final,deviceEffects(model));
                Evaluation eval(Aircraft::A380,*plane);
                std::vector<double> times;
                times.reserve(1800);
                const auto p=pointFor(c,{4,0,25},{});
                for (int i=0;i<1900;++i)
                {
                    const auto start=Clock::now();
                    eval.sample(c,p,{});
                    if (i>=100) times.push_back(std::chrono::duration<double,std::micro>(Clock::now()-start).count());
                }
                double sum=0;
                for (const auto time:times) sum+=time;
                std::sort(times.begin(),times.end());
                QStringList row{model==Devices::Stage2?"Stage2":"Revised"};
                numbers(row,{double(config),double(run+1),double(times.size()),sum/times.size(),times[1709],times[1781],2,0,0});
                table.row(row);
            }
    table.finish();
}

void highLiftStallEstimates(const QDir& folder)
{
    ValidationTable stalls(folder,"StallSpeedEstimates","stage,configuration_index,mass_kg,peak_CL,peak_body_AoA_deg,"
        "neutral_1g_TAS_kt,neutral_1g_CAS_kt,illustrative_VLS_CAS_kt,trimmable_CL_max,status");
    ValidationTable pfd(folder,"PFDEnvelopeComparison","stage,configuration_index,mass_kg,"
        "polar_neutral_stall_CAS_kt,PFD_stall_CAS_kt,illustrative_VLS_CAS_kt,PFD_VLS_CAS_kt,"
        "PFD_Alpha_Prot_deg,PFD_Alpha_Max_deg");
    for (const auto model:{Devices::Stage2,Devices::Wake})
    {
        auto plane=create(Aircraft::A380,CleanStage::Final,deviceEffects(model));
        Evaluation eval(Aircraft::A380,*plane);
        for (int index=0;index<6;++index)
        {
            auto c=cleanCondition({"",1000,0,150});
            configureCondition(c,Aircraft::A380,index);
            double peak=0, angle=missing;
            for (int i=0;i<73;++i)
            {
                const double alpha=-12+.5*i;
                const auto s=eval.sample(c,pointFor(c,{alpha,0,0},{}),{},{},true);
                if (s && s->cl>peak) { peak=s->cl; angle=alpha; }
            }
            const double rho=AirProperties::Density(c.altitudeM),sound=AirProperties::SpeedOfSound(c.altitudeM,0);
            const double pressure=AirProperties::Pressure(c.altitudeM);
            for (const double mass:{300000.,350000.,390000.,400000.})
            {
                const double tas=std::sqrt(2*mass*gravity/(rho*A380CleanAerodynamics::referenceArea*peak));
                const auto cas=FlightEnvelope::calibratedKnots(tas/sound,pressure);
                const FlightEnvelope::State state{mass,c.mach,pressure,rho,sound,0,a380.configurations[index].lever,index,
                    c.flapDeg,c.slatDeg,false,true,false};
                const auto display=A380FlightEnvelope::calculate(state);
                QStringList prefix{model==Devices::Stage2?"Stage2":"Revised",QString::number(index),decimal(mass)};
                auto row=prefix;
                numbers(row,{peak,angle,tas/knot,cas.value_or(missing),1.23*cas.value_or(missing)});
                row<<QString()<<"Neutral-control estimate, trim not established";
                stalls.row(row);
                if (display)
                {
                    numbers(prefix,{cas.value_or(missing),display->stallKnots,1.23*cas.value_or(missing),display->vlsKnots,
                        display->alphaProtDeg,display->alphaMaxDeg});
                    pfd.row(prefix);
                }
            }
        }
    }
    stalls.finish();
    pfd.finish();
}

void runHighLiftProbes(const QDir& folder)
{
    ValidationTable diagnostic(folder,"DiagnosticManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
    highLiftGeometry(folder);
    highLiftAttribution(folder,diagnostic);
    highLiftContinuity(folder,diagnostic);
    highLiftStallEstimates(folder);
    stage2OtherAircraft(folder,diagnostic);
    highLiftPerformance(folder);
    auto out=folder;
    for (const auto devices:{Devices::Stage2,Devices::Wake})
    {
        const QString name=devices==Devices::Stage2?"Before":"Revised";
        if (!out.mkdir(name)) throw std::runtime_error("Could not create high-lift comparison directory.");
        const QDir model(out.filePath(name));
        ValidationTable manifest(model,"TestManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
        ValidationTable summary(model,"Summary",stage2TrimHeader.toLatin1().constData());
        validateAircraft(Aircraft::A380,model,manifest,summary,CleanStage::Final,deviceEffects(devices),true,true);
        highLiftDynamics(model,manifest,devices);
        manifest.finish();
        summary.finish();
    }
    diagnostic.finish();
}
}
