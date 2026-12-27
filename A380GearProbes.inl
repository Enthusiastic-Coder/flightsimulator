namespace
{
constexpr double aircraftGearArea=A380CleanAerodynamics::referenceArea;

A380CleanAerodynamics::AirframeEffects gearEffects(double cd)
{
    auto effects=A380CleanAerodynamics::productionEffects;
    effects.gearCd=cd;
    return effects;
}

double gearExposure(double fraction)
{
    const double x=std::clamp((fraction-A380GearAerodynamics::legStarts)/
        (A380GearAerodynamics::legEnds-A380GearAerodynamics::legStarts),0.,1.);
    return x*x*(3-2*x);
}

double doorExposure(double fraction)
{
    const auto smooth=[](double value) { const double x=std::clamp(value,0.,1.); return x*x*(3-2*x); };
    return smooth(fraction/.2)*smooth((1-fraction)/.2);
}

void a380GearGeometry(const QDir& folder)
{
    ValidationTable geometry(folder,"GearGeometryAudit","assembly,tyres,axles,tyre_diameter_m,tyre_width_m,sim_suspension_radius_m,"
        "body_x_m,body_y_m,body_z_m,unshielded_tyre_frontal_m2,shielded_tyre_frontal_m2,estimated_strut_and_structure_frontal_m2,"
        "unscaled_effective_area_m2");
    ValidationTable allocation(folder,"GearDragAllocation","assembly,legacy_effective_area_m2,revised_effective_area_m2,relative_weight,"
        "delta_CD_contribution");
    auto plane=create(Aircraft::A380);
    const auto wheels=FlightCalibrationAccess::a380Gear(plane->body());
    for (std::size_t i=0;i<wheels.size();++i)
    {
        const auto& a=A380GearAerodynamics::assemblies[i];
        const double weight=a.effectiveArea()/A380GearAerodynamics::estimatedArea;
        QStringList row{QString::fromLatin1(a.name)};
        numbers(row,{2.*a.axles,double(a.axles),a.tyreDiameter,a.tyreWidth,wheels[i]->spring().getWheelRadius()});
        vectorFields(row,wheels[i]->getContactPoint());
        numbers(row,{2*a.axles*a.tyreDiameter*a.tyreWidth,
            a.effectiveArea()/A380GearAerodynamics::bluffDragFactor-a.structureFrontalArea,
            a.structureFrontalArea,a.effectiveArea()});
        geometry.row(row);
        row={QString::fromLatin1(a.name)};
        const double cd=A380GearAerodynamics::coefficient*weight;
        numbers(row,{.1,aircraftGearArea*cd,weight,cd});
        allocation.row(row);
    }
    geometry.finish();
    allocation.finish();
    ValidationTable params(folder,"GearDragModelParameters","parameter,value");
    for (const auto& [name,value]:std::initializer_list<std::pair<const char*,double>>{
        {"Reference area m2",aircraftGearArea},{"Legacy effective area m2",.50},
        {"Geometry-estimated effective area m2",A380GearAerodynamics::estimatedArea},
        {"Selected aircraft delta CD",A380GearAerodynamics::coefficient},
        {"Global bluff factor",A380GearAerodynamics::bluffDragFactor},
        {"Second axle exposure",A380GearAerodynamics::secondAxleExposure},
        {"Third axle exposure",A380GearAerodynamics::thirdAxleExposure},
        {"First structural exposure actuator fraction",A380GearAerodynamics::legStarts},
        {"Full structural exposure actuator fraction",A380GearAerodynamics::legEnds},
        {"Existing actuator travel seconds",AircraftLandingGear::travelSeconds}})
        params.row({QString::fromLatin1(name),decimal(value)});
    params.finish();
}

void a380GearFixed(const QDir& folder,ValidationTable& manifest)
{
    ValidationTable table(folder,"GearDragFixedStateTests","case_id,IAS_proxy_kt,TAS_kt,alpha_deg,beta_deg,pitch_rate_rad_s,roll_rate_rad_s,"
        "actuator_fraction,exposure,density_kg_m3,gear_drag_along_N,incremental_force_error_N,incremental_moment_error_Nm,"
        "per_leg_prediction_error_N,per_leg_arm_error_Nm,energy_dissipation_W,limiter_Nm,status");
    ValidationTable component(folder,"GearDragFixedComponents","case_id,assembly,relative_Vx_mps,relative_Vy_mps,relative_Vz_mps,local_q_Pa,"
        "Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm,arm_x_m,arm_y_m,arm_z_m,expected_force_N");
    auto plane=create(Aircraft::A380);
    auto& body=static_cast<BAAirbus380JSONRigidBody&>(plane->body());
    const auto wheels=FlightCalibrationAccess::a380Gear(body);
    int index=0;
    const auto run=[&](double speed,double alpha,const Perturbation& perturbation) {
        auto c=cleanCondition({"",1000,0,speed});
        if (speed==0.) { c.tasMps=0.; c.iasKnots=0.; c.mach=0.; }
        const GPSLocation position(testOrigin,static_cast<float>(c.altitudeM));
        const auto point=pointFor(c,{alpha,0,0},{});
        DiagnosticWrench retracted;
        for (const double fraction:{0.,.10,.25,.50,.75,.90,1.})
        {
            setPose(body,c,point,position,0,{},perturbation);
            if (!plane->configure(c,0) || !body.toggleLandingGear())
                throw std::runtime_error("Cannot initialise fixed-state A380 gear test.");
            FlightCalibrationAccess::advanceA380Gear(body,fraction*AircraftLandingGear::travelSeconds);
            plane->applyControls({},true);
            plane->step(0);
            const auto& s=plane->snapshot();
            const auto& gear=load(s,ForceGroup::GearDrag).wrench;
            if (fraction==0) retracted=s.beforeIntegration;
            const auto increment=s.beforeIntegration-retracted;
            const double forceError=(increment.force-gear.force).Magnitude();
            const double momentError=(increment.moment-gear.moment).Magnitude();
            const double exposure=gearExposure(s.gearExtension);
            const auto id=QStringLiteral("A380_FIX_%1").arg(++index,3,10,QLatin1Char('0'));
            double legError=0,armError=0,dissipation=0;
            Vector3D legTotal, armTotal;
            for (std::size_t i=0;i<wheels.size();++i)
            {
                const auto point=wheels[i]->getContactPoint();
                const auto arm=point-s.cg;
                const auto real=s.gearLegWrenches[i];
                const auto flow=body.getTotalBodyVelocity(point); // Isolated ISA world has zero wind.
                const double q=.5*s.density*(flow*flow);
                const double weight=A380GearAerodynamics::assemblies[i].effectiveArea()/A380GearAerodynamics::estimatedArea;
                const double expected=q*aircraftGearArea*A380GearAerodynamics::coefficient*weight*exposure;
                const auto direction=flow.Magnitude()>0 ? -flow.Unit():Vector3D{};
                legError=std::max(legError,(real.force-expected*direction).Magnitude());
                const auto moment=arm^real.force;
                armError=std::max(armError,(real.moment-moment).Magnitude());
                dissipation-=real.force*flow;
                legTotal+=real.force;
                armTotal+=real.moment;
                QStringList row{id,QString::fromLatin1(A380GearAerodynamics::assemblies[i].name)};
                vectorFields(row,flow); row<<decimal(q);
                vectorFields(row,real.force); vectorFields(row,real.moment); vectorFields(row,arm);
                row<<decimal(expected);
                component.row(row);
            }
            const auto limiter=s.integrationAdjustment.moment.Magnitude();
            const auto symmetric=perturbation.beta==0 && perturbation.rates.Magnitude()==0;
            const auto midline=gear.moment+(s.cg^gear.force);
            const bool pass=forceError<1e-5 && momentError<1e-4 && legError<1e-5 && armError<1e-5 &&
                (legTotal-gear.force).Magnitude()<1e-5 && (armTotal-gear.moment).Magnitude()<1e-5 &&
                (!symmetric || (std::abs(midline.y)<1e-5 && std::abs(midline.z)<1e-5)) &&
                dissipation>=0 && std::abs(s.gearExtension-fraction)<1e-10 && (speed>180 || limiter<1);
            QStringList row{id};
            numbers(row,{speed,s.tas/knot,alpha,perturbation.beta,perturbation.rates.x,perturbation.rates.z,s.gearExtension,
                exposure,s.density,-(gear.force*pathAlong(s)),forceError,momentError,legError,armError,dissipation,limiter});
            row<<(pass?"Passed":"Failed");
            table.row(row);
            ValidationCase test{id,"Fixed-state force",{Aircraft::A380,A320TrimCase::Cruise,c.massKg,1000,c.mach,0,0,false}};
            manifest.row(caseFields(test)+QStringList{pass?"Completed":"Numerically failed",pass?"":"See vector probes."});
        }
    };
    for (const double speed:{0.,100.,120.,135.,150.,165.,180.,200.,250.})
        for (const double alpha:{-5.,0.,5.,10.}) run(speed,alpha,{});
    for (const double speed:{135.,180.})
        for (const auto& disturbance:{Perturbation{-4.,{}},Perturbation{4.,{}},
                                      Perturbation{0.,{.05,0,.08}},Perturbation{0.,{-.05,0,-.08}}})
            run(speed,5.,disturbance);
    table.finish();
    component.finish();
}

void a380GearContinuity(const QDir& folder,ValidationTable& manifest)
{
    ValidationTable table(folder,"GearDragDeploymentContinuity","case_id,cycle,t_s,gear_command_down,actuator_fraction,visual_door_proxy,"
        "leg_exposure,actual_drag_N,predicted_drag_N,gear_pitch_Nm,gear_yaw_Nm,gear_roll_Nm,status");
    const auto c=cleanCondition({"",1000,0,150});
    const auto point=pointFor(c,{4,0,0},{});
    const auto dt=AircraftLandingGear::travelSeconds/28;
    for (const int cycle:{0,1,2})
    {
        auto plane=create(Aircraft::A380);
        auto& body=static_cast<BAAirbus380JSONRigidBody&>(plane->body());
        auto start=c; start.gearDown=cycle==1;
        const GPSLocation position(testOrigin,static_cast<float>(c.altitudeM));
        setPose(body,start,point,position,0,{},{});
        if (!plane->configure(start,0) || !body.toggleLandingGear())
            throw std::runtime_error("Cannot initiate A380 fixed gear cycle.");
        plane->applyControls({},true);
        const QString id=cycle==0?"A380_STATIC_EXTEND":cycle==1?"A380_STATIC_RETRACT":"A380_STATIC_REVERSE";
        bool passed=true;
        double before=0;
        for (int step=0;step<=28;++step)
        {
            if (cycle==2 && step==14)
            {
                plane->step(0);
                before=load(plane->snapshot(),ForceGroup::GearDrag).wrench.force.Magnitude();
                if (!body.toggleLandingGear()) throw std::runtime_error("Cannot reverse A380 gear cycle.");
            }
            plane->step(0);
            const auto& s=plane->snapshot();
            const auto& gear=load(s,ForceGroup::GearDrag).wrench;
            const double drag=-(gear.force*pathAlong(s));
            const auto exposure=gearExposure(s.gearExtension);
            const double expected=s.dynamicPressure*aircraftGearArea*A380GearAerodynamics::coefficient*exposure;
            const double fraction=cycle==0?double(step)/28:cycle==1?1-double(step)/28:(14.-std::abs(14.-step))/28;
            const bool good=std::abs(expected-drag)<1e-5 && std::abs(fraction-s.gearExtension)<1e-12 &&
                (cycle!=2 || step!=14 || std::abs(gear.force.Magnitude()-before)<1e-8);
            passed=passed && good;
            QStringList row{id+QStringLiteral("_%1").arg(step),id};
            numbers(row,{dt*step,double(s.gearCommandedDown),s.gearExtension,doorExposure(s.gearExtension),exposure,drag,expected});
            vectorFields(row,gear.moment);
            row<<(good?"Passed":"Failed");
            table.row(row);
            FlightCalibrationAccess::advanceA380Gear(body,dt);
        }
        ValidationCase test{id,"Fixed gear cycle",{Aircraft::A380,A320TrimCase::Cruise,c.massKg,1000,c.mach,0,0,start.gearDown}};
        manifest.row(caseFields(test)+QStringList{passed?"Completed":"Numerically failed",{}});
    }
    table.finish();
}

void a380GearPolars(const QDir& folder)
{
    auto armed=create(Aircraft::A380);
    highLiftPolars(folder,*armed,"HighLiftGearUpPolars",true);
    const auto header=highLiftPolarHeader+",gear_drag_N,gear_pitch_Nm,gear_roll_Nm,gear_yaw_Nm";
    ValidationTable before(folder,"HighLiftGearExtendedBefore",header.toLatin1().constData());
    ValidationTable after(folder,"HighLiftGearExtendedPolars",header.toLatin1().constData());
    for (const bool revised:{false,true})
    {
        auto plane=create(Aircraft::A380,CleanStage::Final,gearEffects(revised?A380GearAerodynamics::coefficient:-1.));
        Evaluation eval(Aircraft::A380,*plane);
        for (const int speed:{150,180})
            for (int conf=0;conf<6;++conf)
            {
                auto c=cleanCondition({"",1000,0,double(speed)});
                configureCondition(c,Aircraft::A380,conf);
                c.gearDown=true;
                for (int j=0;j<73;++j)
                    highLiftPolarRow(revised?after:before,eval,c,QStringLiteral("HL_%1_%2_%3").arg(speed).arg(conf).arg(j),-12+.5*j,false,true);
            }
    }
    before.finish();
    after.finish();
}

void a380GearFlightCases(const QDir& folder,ValidationTable& manifest)
{
    const auto effects=A380CleanAerodynamics::productionEffects;
    auto plane=create(Aircraft::A380);
    Evaluation eval(Aircraft::A380,*plane);
    ValidationTable cycles(folder,"GearCycleDynamicSummary","case_id,parent_case_id,action,configuration,mass_kg,altitude_ft,"
        "IAS_proxy_kt,status,seconds,detail,final_IAS_kt,final_gamma_deg,peak_bank_deg,energy_change_J_kg,max_limiter_Nm");
    ValidationTable regress(folder,"GearAdditionalDynamics","case_id,parent_case_id,disturbance,status,seconds,detail,final_IAS_kt,"
        "final_TAS_kt,final_gamma_deg,final_vertical_mps,max_bank_deg,max_heading_deviation_deg,max_beta_deg,max_limiter_Nm,energy_change_J_kg,"
        "oscillation_and_deviation_summary");
    const auto run=[&](const ValidationCase& test,const QString& suffix,ValidationMotion action,bool cycle) {
        const auto id=test.id+"_"+suffix;
        const auto c=conditionFor(test.input);
        MotionResult r;
        try
        {
            if (c)
            {
                const auto trim=measureTrim(eval,test,*c);
                r=validateMotion(folder,test,id,*c,trim,action,0,0,true,CleanStage::Final,effects,true);
                if (r.status=="Skipped") r.detail+=QStringLiteral(" Trim status: %1. %2").arg(trim.status,trim.note);
            }
            else { r.status="Unsupported"; r.detail="Invalid scenario."; }
        }
        catch (const std::exception& e) { r.status="Numerically failed"; r.detail=QString::fromUtf8(e.what()); }
        auto fields=caseFields(test); fields[0]=id;
        fields[1]=cycle?"Airborne gear cycle":action==ValidationMotion::Idle?"Approach idle dynamics":"Cruise disturbances";
        manifest.row(fields+QStringList{r.status,r.detail});
        if (cycle)
        {
            QStringList row{id,test.id,suffix,QString::fromLatin1(a380.configurations[test.input.configuration].label)};
            numbers(row,{test.input.massKg,test.input.altitudeFt,c?c->iasKnots:missing});
            row<<r.status<<decimal(r.seconds)<<r.detail;
            numbers(row,{r.finalIas,r.finalGamma,r.maxBank,r.energyChange,r.maxLimiter});
            cycles.row(row);
        }
        else
        {
            QStringList row{id,test.id,suffix,r.status,decimal(r.seconds),r.detail};
            numbers(row,{r.finalIas,r.finalTas,r.finalGamma,r.finalVertical,r.maxBank,r.maxYaw,r.maxBeta,r.maxLimiter,r.energyChange});
            row<<r.dynamicsSummary;
            regress.row(row);
        }
    };
    for (const double mass:{350000.,400000.})
    {
        const double cleanSpeed=mass==350000?220:230;
        const double alt=3500*foot;
        const double mach=AirProperties::TAS(cleanSpeed,alt,0)*knot/AirProperties::SpeedOfSound(alt,0);
        run({QStringLiteral("A380_CYCLE_%1_CLEAN").arg(mass/1000),"Gear cycle",
             {Aircraft::A380,A320TrimCase::Cruise,mass,3500,mach,0,0,false}},"GearExtend",ValidationMotion::GearExtend,true);
        for (const int conf:{3,4,5})
        {
            auto test=highLiftApproach(mass,155,conf,QStringLiteral("A380_CYCLE_%1_C%2").arg(mass/1000).arg(conf));
            test.input.altitudeFt=3500;
            test.input.gearDown=false;
            run(test,"GearExtend",ValidationMotion::GearExtend,true);
            if (conf==4)
            {
                run(test,"GearReverse",ValidationMotion::GearReverse,true);
                test.input.gearDown=true;
                run(test,"GearRetract",ValidationMotion::GearRetract,true);
            }
        }
    }
    const auto refs=validationCases(Aircraft::A380);
    for (int ref:{0,1})
        for (int test=0;test<6;++test)
            run(refs[ref],QString::fromLatin1(responseLabels[test]),static_cast<ValidationMotion>(test),false);
    for (const double mass:{300000.,350000.,390000.,400000.})
    {
        auto test=highLiftApproach(mass,150,4,QStringLiteral("A380_IDLE_UP_%1").arg(mass/1000));
        test.input.gearDown=false;
        run(test,"ThrottleToIdle",ValidationMotion::Idle,false);
    }
    cycles.finish();
    regress.finish();
}

void a380GearPerformance(const QDir& folder)
{
    using Clock=std::chrono::steady_clock;
    ValidationTable table(folder,"PerformanceComparison","model,gear_down,run,samples,median_us,p95_us,p99_us");
    for (const bool gearDown:{false,true})
        for (int run=0;run<5;++run)
            for (const bool revised:{run%2!=0,run%2==0})
            {
                auto c=cleanCondition({"",1000,0,150});
                configureCondition(c,Aircraft::A380,4);
                c.gearDown=gearDown;
                auto plane=create(Aircraft::A380,CleanStage::Final,gearEffects(revised?A380GearAerodynamics::coefficient:-1.));
                Evaluation eval(Aircraft::A380,*plane);
                std::vector<double> times;
                times.reserve(2000);
                for (int i=0;i<2100;++i)
                {
                    const auto start=Clock::now();
                    eval.sample(c,pointFor(c,{3,0,25},{}),{});
                    if (i>=100) times.push_back(std::chrono::duration<double,std::micro>(Clock::now()-start).count());
                }
                std::sort(times.begin(),times.end());
                QStringList row{revised?"Revised":"Legacy",gearDown?"1":"0",QString::number(run+1)};
                numbers(row,{double(times.size()),times[999],times[1899],times[1979]});
                table.row(row);
            }
    table.finish();
}

void runA380GearProbes(const QDir& folder,ValidationTable& manifest)
{
    a380GearGeometry(folder);
    a380GearFixed(folder,manifest);
    a380GearContinuity(folder,manifest);
    a380GearPolars(folder);
    stage2OtherAircraft(folder,manifest);
    a380GearPerformance(folder);
    auto out=folder;
    if (!out.mkdir("Revised")) throw std::runtime_error("Cannot create revised A380 output directory.");
    const QDir revised(out.filePath("Revised"));
    ValidationTable sub(revised,"TestManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
    ValidationTable summary(revised,"Summary",stage2TrimHeader.toLatin1().constData());
    validateAircraft(Aircraft::A380,revised,sub,summary,CleanStage::Final,A380CleanAerodynamics::productionEffects,true,true);
    highLiftDynamics(revised,sub,Devices::Wake,A380GearAerodynamics::coefficient,true);
    a380GearFlightCases(revised,sub);
    sub.finish();
    summary.finish();
}
}
