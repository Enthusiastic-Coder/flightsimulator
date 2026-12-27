namespace
{
struct A320ControlPanel
{
    Vector3D normal,chord,point;
    double aoa;
};

using A320ControlPanels = std::map<const AeroSectionSubElementForceGenerator*,A320ControlPanel>;

A320ControlPanels captureA320ControlPanels(const TestAirframe& airframe)
{
    A320ControlPanels panels;
    for (const auto& section : airframe.sections())
        panels.emplace(section.panel,A320ControlPanel{section.panel->getNormal().toDouble(),section.panel->getNormalFlow(),
            section.panel->getContactPoint(),section.aoa});
    return panels;
}

void a320ControlSurfaceProbes(const QDir& out,bool neutralOnly)
{
    ValidationTable neutral(out,"ControlSurfaceNeutralReturn","case_id,control,excursion_deg,cycle,status,delta_Fx_N,delta_Fy_N,delta_Fz_N,"
        "delta_Mx_Nm,delta_My_Nm,delta_Mz_Nm,max_panel_normal_change,max_panel_chord_change,max_panel_point_change_m,"
        "max_panel_local_AoA_change_deg,delta_lift_N,delta_drag_N,panels");
    ValidationTable spoilers(out,"SpoilerAudit","case_id,command,status,delta_Fx_N,delta_Fy_N,delta_Fz_N,delta_Mx_Nm,"
        "delta_My_Nm,delta_Mz_Nm,delta_lift_N,delta_drag_N,left_outer_deg,left_inner_deg,right_outer_deg,right_inner_deg");
    for (const auto& test : lateralReferences(Aircraft::A320))
    {
        const auto c=*conditionFor(test.input);
        auto basis=create(Aircraft::A320);
        Evaluation equilibrium(Aircraft::A320,*basis);
        const auto trim=measureTrim(equilibrium,test,c);
        if (!trim.sample)
            continue;
        const auto point=trim.sample->point;
        const auto standard=solutionControls(Aircraft::A320,point);
        for (const QString control : {"Aileron","Elevator","Rudder","Stabiliser","Spoiler","Flaps and slats"})
        {
            auto plane=create(Aircraft::A320);
            if (neutralOnly)
                FlightCalibrationAccess::useA320LegacyRootHinges(static_cast<BAAirbus320JSONRigidBody&>(plane->body()));
            Evaluation eval(Aircraft::A320,*plane);
            plane->captureSections(true);
            const auto surfaces=FlightCalibrationAccess::spoilers(static_cast<BAAirbus320JSONRigidBody&>(plane->body()));
            const auto first=eval.sample(c,point,standard,{},true);
            if (!first)
            {
                neutral.row({test.id,control,{}, {},eval.rejection});
                continue;
            }
            const auto initial=captureA320ControlPanels(*plane);
            int cycle=0;
            const auto angles=control=="Aileron" ? std::vector<double>{6.25,-6.25,12.5,-12.5,25,-25,25,-25}
                : control=="Spoiler" ? std::vector<double>{-50,50,-50,50}
                : control=="Flaps and slats" ? std::vector<double>{1,2,3,4,5,0}
                : std::vector<double>{6,-6,9,-9,6,-6};
            for (const double angle : angles)
            {
                ++cycle;
                auto controls=standard;
                auto changed=c;
                if (control=="Aileron") controls.aileron=angle;
                if (control=="Elevator") controls.elevator+=angle;
                if (control=="Rudder") controls.rudder=angle;
                if (control=="Stabiliser") controls.trim=std::clamp(controls.trim+angle,-10.,10.);
                if (control=="Flaps and slats") configureCondition(changed,Aircraft::A320,static_cast<int>(angle));
                if (control=="Spoiler")
                {
                    const std::size_t side=angle<0 ? 0 : 2;
                    for (std::size_t i=side;i<side+2;++i)
                        setSurface(plane->body(),surfaces[i],-std::abs(angle),true);
                    const auto deployed=eval.sample(c,point,controls,{},true);
                    if (deployed && cycle<=2)
                    {
                        const auto delta=deployed->loads.beforeIntegration-first->loads.beforeIntegration;
                        QStringList row{test.id,angle<0 ? "Left manual" : "Right manual","Evaluated"};
                        vectorFields(row,delta.force);
                        vectorFields(row,delta.moment);
                        numbers(row,{deployed->point.liftN-first->point.liftN,deployed->point.dragN-first->point.dragN});
                        for (const auto* spoiler : surfaces)
                            row<<decimal(spoiler->getDeflection());
                        spoilers.row(row);
                    }
                    for (auto* spoiler : surfaces)
                        setSurface(plane->body(),spoiler,0,true);
                }
                else
                    eval.sample(changed,point,controls,{},true);
                const auto returned=eval.sample(c,point,standard,{},true);
                QStringList row{test.id,control,decimal(angle),QString::number(cycle),returned ? "Evaluated" : eval.rejection};
                if (returned)
                {
                    const auto delta=returned->loads.beforeIntegration-first->loads.beforeIntegration;
                    vectorFields(row,delta.force);
                    vectorFields(row,delta.moment);
                    double normal=0,chord=0,position=0,aoa=0;
                    const auto panels=captureA320ControlPanels(*plane);
                    for (const auto& [key,start] : initial)
                    {
                        const auto& end=panels.at(key);
                        normal=std::max(normal,(end.normal-start.normal).Magnitude());
                        chord=std::max(chord,(end.chord-start.chord).Magnitude());
                        position=std::max(position,(end.point-start.point).Magnitude());
                        aoa=std::max(aoa,std::abs(end.aoa-start.aoa));
                    }
                    numbers(row,{normal,chord,position,aoa,returned->point.liftN-first->point.liftN,
                        returned->point.dragN-first->point.dragN,double(panels.size())});
                }
                neutral.row(row);
            }
        }
    }
    neutral.finish();
    spoilers.finish();
}

void a320LateralPolars(const QDir& out)
{
    ValidationTable manifest(out,"PolarTestManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
    ValidationTable sweeps(out,"AerodynamicSweeps","case_id,parent_case_id,aircraft,config,mass_kg,altitude_m,IAS_proxy_kt,TAS_kt,"
        "Mach,gear_down,AoA_deg,flap_deg,slat_deg,status,CL,CD,Cm,Cl_roll,Cn_yaw,L_D,pitch_Nm,profile_N,induced_N,control_N,gear_N,"
        "left_wing_lift_N,right_wing_lift_N,left_wing_drag_N,right_wing_drag_N,left_wing_roll_Nm,right_wing_roll_Nm");
    const auto cases=validationCases(Aircraft::A320);
    for (const auto& test : cases)
        if (test.suite=="Baseline" || test.suite=="Roll reference")
            writeSweep(test,sweeps,manifest);
    sweeps.finish();
    manifest.finish();
}

void otherAircraftNeutralGeometry(const QDir& out)
{
    ValidationTable table(out,"OtherAircraftNeutralGeometry","aircraft,control,excursion_deg,panels,max_panel_normal_change");
    const auto check=[&](const QString& aircraft, const QString& control, double displacement,
                         const std::vector<AeroControlSurface*>& surfaces,
                         const std::vector<const AeroForceGenerator*>& groups) {
        std::vector<std::pair<const AeroSectionSubElementForceGenerator*,Vector3F>> panels;
        for (const auto* group : groups)
            for (std::size_t i=0;i<group->size();++i)
                for (std::size_t j=0;j<group->element(i)->size();++j)
                {
                    const auto* strip=group->element(i)->element(j);
                    for (std::size_t k=0;k<strip->size();++k)
                        panels.emplace_back(strip->element(k),strip->element(k)->getNormal());
                }
        if (panels.empty() || std::any_of(surfaces.begin(),surfaces.end(),[](const auto* p){return p==nullptr;}))
            throw std::runtime_error("Missing aircraft geometry for a neutral-control comparison.");
        for (double direction : {-1.,1.})
        {
            for (std::size_t i=0;i<surfaces.size();++i)
                surfaces[i]->setDeflection(static_cast<float>((i%2 ? -1 : 1)*direction*displacement));
            for (auto* surface : surfaces)
                surface->setDeflection(0);
            double change=0;
            for (const auto& [panel,normal] : panels)
                change=std::max(change,double((panel->getNormal()-normal).Magnitude()));
            QStringList row{aircraft,control};
            numbers(row,{direction*displacement,double(panels.size()),change});
            table.row(row);
        }
    };
    auto sr22Plane=create(Aircraft::SR22);
    const auto sr22Controls=sr22Plane->surfaces();
    const auto sr22Geometry=sr22Plane->geometry();
    check("SR22","Aileron",10,{sr22Controls.aileronL,sr22Controls.aileronR},{sr22Geometry[0],sr22Geometry[1]});
    WorldSystem world;
    HarrierJSONRigidBody harrier("Harrier:Harrier_LateralGeometry");
    harrier.onInitialise(&world);
    if (!harrier._left_wing.size() || !harrier._right_wing.size() ||
        !harrier._left_wing.element(0)->controlSurfaceCount() || !harrier._right_wing.element(0)->controlSurfaceCount())
        throw std::runtime_error("Unable to initialise the Harrier cross-aircraft control geometry.");
    check("Harrier","Aileron",6.25,{harrier._left_wing.element(0)->controlSurfaceN(0),
          harrier._right_wing.element(0)->controlSurfaceN(0)},{&harrier._left_wing,&harrier._right_wing});
    table.finish();
}

void a320ReplayFixture(const QDir& out)
{
    auto aircraft=create(Aircraft::A320);
    const auto c=*conditionFor(validationCases(Aircraft::A320)[3].input);
    const Controls controls{-.5,.25,3.5,-1.25};
    const auto point=pointFor(c,{2,controls.trim,23},controls);
    setPose(aircraft->body(),c,point,GPSLocation(testOrigin,c.altitudeM),0,{},{});
    if (!aircraft->configure(c,point.throttlePercent))
        throw std::runtime_error("A320 replay fixture could not initialise.");
    aircraft->applyControls(controls,true);
    auto& writer=aircraft->body().getFlightRecorder();
    writer.reset();
    writer.recordInitialSample();
    aircraft->step(validationDt);
    aircraft->record(validationDt);
    const auto name=out.filePath("A320ControlFixture.bin");
    QString error;
    if (!writer.save(name,&error))
        throw std::runtime_error(error.toStdString());
    auto destination=create(Aircraft::A320);
    auto& reader=destination->body().getFlightRecorder();
    const auto info=DataRecorder::inspect(name);
    const bool read=info && reader.accepts(*info) && reader.load(name.toStdString()) && reader.seek(validationDt);
    const auto actual=reader.worldPositionAt(validationDt);
    const auto expected=writer.worldPositionAt(validationDt);
    const double positionError=actual && expected ? (*actual-*expected).Magnitude() : missing;
    const double aileronError=destination->surfaces().aileronL->getDeflection()-aircraft->surfaces().aileronL->getDeflection();
    ValidationTable table(out,"NativeReplayCompatibility","version,payload_bytes,seek_ok,position_error_m,aileron_error_deg");
    if (info)
    {
        QStringList row;
        numbers(row,{double(info->version),double(info->payloadBytes),double(read),positionError,aileronError});
        table.row(row);
    }
    table.finish();
    if (!read || !std::isfinite(positionError) || positionError>1e-5 || std::abs(aileronError)>1e-4)
        throw std::runtime_error("A320 native replay round trip failed.");
    const auto baseline=QDir(out.filePath("..")).filePath("Before/A320ControlFixture.bin");
    if (out.dirName()!="Before" && QFileInfo::exists(baseline))
    {
        const auto saved=DataRecorder::inspect(baseline);
        const bool result=saved && reader.accepts(*saved) && reader.load(baseline.toStdString()) && reader.seek(validationDt);
        ValidationTable compatibility(out,"BaselineReplayCompatibility","version,payload_bytes,seek_ok,world_position_available");
        QStringList row;
        if (saved)
            numbers(row,{double(saved->version),double(saved->payloadBytes),double(result),
                double(reader.worldPositionAt(validationDt).has_value())});
        compatibility.row(row);
        compatibility.finish();
        if (!result)
            throw std::runtime_error("Revised A320 cannot seek the original native replay fixture.");
    }
}
}

int FlightCalibration::runA320LateralBatch(const QString& directory, bool probesOnly, bool neutralOnly)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new A320 calibration output directory is required.");
        const QDir out(directory);
        runLateralProbes(out,{},Aircraft::A320,neutralOnly);
        a320ControlSurfaceProbes(out,neutralOnly);
        a320LateralPolars(out);
        a320ReplayFixture(out);
        otherAircraftNeutralGeometry(out);
        if (!probesOnly)
            lateralDynamics(out,{},Aircraft::A320);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A320 lateral calibration: %s\n",error.what());
        return 2;
    }
}

int FlightCalibration::runA320LongitudinalDisturbances(const QString& directory,bool legacyHinges)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new A320 disturbance directory is required.");
        const QDir out(directory);
        ValidationTable summary(out,"LongitudinalDisturbances","case_id,reference,test,configuration,status,seconds,detail,"
            "final_IAS_kt,final_TAS_kt,final_gamma_deg,final_vertical_mps,max_bank_deg,max_heading_deg,max_limiter_Nm,energy_change_J_kg,metrics");
        const auto aircraftForTest=[&] {
            auto aircraft=create(Aircraft::A320);
            if (legacyHinges)
                FlightCalibrationAccess::useA320LegacyRootHinges(static_cast<BAAirbus320JSONRigidBody&>(aircraft->body()),false);
            return aircraft;
        };
        {
            auto aircraft=aircraftForTest();
            auto& body=static_cast<BAAirbus320JSONRigidBody&>(aircraft->body());
            std::size_t strips=0,panels=0;
            for (const auto& [key,generator] : body.forceGeneratorMap())
                if (const auto* aerodynamic=dynamic_cast<const AeroForceGenerator*>(generator))
                    for (std::size_t i=0;i<aerodynamic->size();++i)
                    {
                        const auto* section=aerodynamic->element(i);
                        strips+=section->size();
                        for (std::size_t j=0;j<section->size();++j)
                            panels+=section->element(j)->size();
                    }
            ValidationTable registry(out,"ForceGeneratorInventory","root_force_generators,aerodynamic_strips,leaf_panels");
            QStringList row;
            numbers(row,{double(body.forceGeneratorMap().size()),double(strips),double(panels)});
            registry.row(row);
            registry.finish();
        }
        const auto reference=validationCases(Aircraft::A320);
        const auto run=[&](const ValidationCase& test,const QString& label,ValidationMotion motion,int flapDelta=0) {
            const auto c=*conditionFor(test.input);
            const auto id=test.id+"_"+label;
            auto aircraft=aircraftForTest();
            Evaluation eval(Aircraft::A320,*aircraft);
            const auto trim=measureTrim(eval,test,c);
            const auto result=validateMotion(out,test,id,c,trim,motion,0,0,true,CleanStage::Final,
                A380CleanAerodynamics::productionEffects,false,flapDelta,nullptr,aircraftForTest());
            QStringList row{id,test.id,label,QString::fromLatin1(a320.configurations[c.configuration].label),result.status,
                decimal(result.seconds),result.detail};
            numbers(row,{result.finalIas,result.finalTas,result.finalGamma,result.finalVertical,result.maxBank,
                result.maxYaw,result.maxLimiter,result.energyChange});
            row<<result.dynamicsSummary;
            summary.row(row);
        };
        for (std::size_t ref=0;ref<4;++ref)
            for (const auto mode : {ValidationMotion::Elevator,ValidationMotion::NoseUp,ValidationMotion::NoseDown,
                                    ValidationMotion::Faster,ValidationMotion::Slower})
                run(reference[ref],QString::fromLatin1(responseLabels[static_cast<std::size_t>(mode)]),mode);
        auto approach=reference[3];
        approach.input.altitudeFt=3000;
        run(approach,"CONF3_to_FULL",ValidationMotion::Undisturbed,1);
        run(approach,"CONF3_to_CONF2",ValidationMotion::Undisturbed,-1);
        approach.input.configuration=3;
        run(approach,"CONF2_to_CONF3",ValidationMotion::Undisturbed,1);
        summary.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A320 longitudinal disturbances: %s\n",error.what());
        return 2;
    }
}
