namespace
{
using PropMode=SR22Propeller::EngineMode;
constexpr const char* propHeader="thrust_N,rpm,blade_pitch_deg,advance_ratio,CT,CQ,CP,available_W,shaft_W,shaft_torque_Nm,"
    "prop_torque_Nm,mechanical_loss_Nm,airframe_body_Z_Nm,absorbed_W,useful_W,efficiency,induced_mps,windmill_drag_N,turbine_dissipation_W";

void propFields(QStringList& row,const SR22Propeller::Loads& p,double rpm,double pitch)
{
    numbers(row,{p.thrust,rpm,pitch,p.advanceRatio,p.ct,p.cq,p.cp,p.availablePower,p.shaftPower,p.engineTorque,
        p.propTorque,p.lossTorque,p.housingTorque,p.propPower,p.usefulPower,p.efficiency,p.diskInflow,
        std::max(0.,-p.thrust),p.propPower-p.usefulPower});
}

#include "SR22Stage2Calibration.inl"

void sr22PropellerGrid(const QDir& root)
{
    const auto header=QString("mode,altitude_ft,TAS_kt,throttle_pct,")+propHeader+",torque_residual_Nm,status";
    ValidationTable table(root,"PropellerFixedStateTests",header.toLatin1().constData());
    for (const auto mode : {PropMode::Running,PropMode::Windmill,PropMode::Locked})
        for (double altitude : {0.,3000.,8000.,10000.})
            for (double speed : {0.,30.,60.,85.,92.,120.,140.,160.,175.})
                for (double lever : {0.,.25,.5,.75,1.})
                {
                    if (lever>0 && mode!=PropMode::Running) continue;
                    const QString type=mode==PropMode::Running ? "Running" : mode==PropMode::Windmill ? "Windmill" : "Locked";
                    SR22Propeller::State state;
                    const auto p=SR22Propeller::settle(state,lever,speed*knot,AirProperties::Density(altitude*foot),mode);
                    QStringList row{type};
                    numbers(row,{altitude,speed,lever*100});
                    propFields(row,p,state.omega*SR22Propeller::rpmPerRadSecond,state.pitch);
                    const auto torque=mode==PropMode::Locked ? 0. : SR22Propeller::netTorque(p);
                    numbers(row,{torque});
                    const bool energy=std::isfinite(p.thrust) && std::isfinite(p.propTorque) &&
                        p.propPower-p.usefulPower>=-1 && (mode==PropMode::Running || p.thrust<=1);
                    row<<(energy ? (std::abs(torque)<1 ? "Pass" : "Speed or pitch search bound") : "Energy/sign check");
                    table.row(row);
                }
    table.finish();
    ValidationTable dynamics(root,"PropellerGovernorTests",
        (QString("scenario,time_s,throttle_pct,dt_s,")+propHeader).toLatin1().constData());
    for (const QString name : {"Static advance","Cruise to idle","Cruise cutoff","Cruise gradual"})
        for (int rate : {60,120,240})
        {
            const double dt=1./rate, velocity=name=="Static advance" ? 0. : 160*knot;
            SR22Propeller::State state;
            const double initial=name=="Static advance" ? 0. : .72;
            auto torque=SR22Propeller::settle(state,initial,velocity,1.225,PropMode::Running);
            for (int step=0;step<=12*rate;++step)
            {
                const double t=step*dt;
                const double lever=t<1 ? initial : name=="Static advance" ? 1. : name=="Cruise gradual" ? .72*std::max(0.,(4-t)/3) : 0.;
                const auto mode=name=="Cruise cutoff" && t>=1 ? PropMode::Windmill : PropMode::Running;
                if (step) torque=SR22Propeller::advance(state,lever,velocity,1.225,mode,dt);
                if (step%(rate/20)) continue;
                QStringList row{name};
                numbers(row,{t,lever*100,dt});
                propFields(row,torque,state.omega*SR22Propeller::rpmPerRadSecond,state.pitch);
                dynamics.row(row);
            }
        }
    dynamics.finish();
}

void sr22FixedTests(const QDir& out,const std::vector<ValidationCase>& refs)
{
    auto plane=create(Aircraft::SR22);
    auto& body=static_cast<SR22RigidBody&>(plane->body());
    Evaluation eval(Aircraft::SR22,*plane);
    ValidationTable stages(out,"CorrectionStageComparison","case_id,stage,mode,status,AoA_deg,trim_deg,pilot_elevator_deg,throttle_pct,CL,CD,Cm,"
        "lift_N,drag_N,prop_N,pitch_Nm,roll_Nm,yaw_Nm,gear_N,profile_N,induced_N,shaft_hp");
    for (int stage=0;stage<6;++stage)
    {
        // Legacy control rotation mutates panel normals. Each model starts from
        // authored geometry, including the final external-elevator stage.
        auto stagePlane=create(Aircraft::SR22);
        auto& stageBody=static_cast<SR22RigidBody&>(stagePlane->body());
        FlightCalibrationAccess::sr22Stage(stageBody,stage);
        Evaluation stageEval(Aircraft::SR22,*stagePlane);
        for (std::size_t i=0;i<4;++i)
        {
            const auto& test=refs[i];
            const auto c=*conditionFor(test.input);
            for (const bool manual : {false,true})
            {
                if (manual && stage!=5) continue;
                const auto trim=solve(stageEval,c,0,{},manual);
                QStringList row{test.id,QString::number(stage),manual ? "Manual trim" : "Sustained elevator",
                    trim.converged ? "Converged" : "Unresolved"};
                if (trim.point)
                {
                    const auto p=*trim.point;
                    auto s=stageEval.sample(c,p,manual ? Controls{p.trimDeg,0} : Controls{0,p.elevatorDeg},{},true);
                    if (s)
                        numbers(row,{p.aoaDeg,manual ? p.trimDeg : 0,p.elevatorDeg,p.throttlePercent,s->cl,s->cd,s->cm,
                            s->point.liftN,s->point.dragN,s->point.thrustN,s->point.pitchNm,-s->loads.total.moment.z,
                            -s->loads.total.moment.y,s->gearDrag,s->profileDrag,s->inducedDrag,stageBody.propellerLoads().shaftPower/745.699872});
                }
                stages.row(row);
            }
        }
    }
    stages.finish();
    auto before=create(Aircraft::SR22);
    FlightCalibrationAccess::sr22Stage(static_cast<SR22RigidBody&>(before->body()),-1);
    Evaluation legacyEval(Aircraft::SR22,*before);
    ValidationTable polar(out,"SR22PolarSweeps","model,flow,flap_deg,IAS_proxy_kt,body_AoA_deg,CL,CD,Cm,wing_CL,wing_CD,"
        "wing_left_N,wing_right_N,tail_left_N,tail_right_N,profile_N,induced_N,control_N,gear_N,prop_N,wing_pitch_Nm,tail_pitch_Nm,status");
    for (const bool revised : {false,true})
    for (const bool powered : {false,true})
    {
        auto& evaluator=revised ? eval : legacyEval;
        FlightCalibrationAccess::sr22Propeller(static_cast<SR22RigidBody&>(evaluator.airframe.body()),PropMode::Running,!powered);
        for (double speed : {75.,85.,100.,140.})
            for (int config : {0,1,2})
            {
                auto c=*conditionFor({Aircraft::SR22,A320TrimCase::Approach,1400,1000,speed,config,-3.,true});
                c.flightPathDeg=0;
                for (int i=0;i<=72;++i)
                {
                    const double alpha=-10+.5*i;
                    const auto s=evaluator.sample(c,pointFor(c,{alpha,0,powered ? 65. : 0.},{}),{},{},true);
                    QStringList row{revised ? "Revised" : "Legacy force path",powered ? "Powered" : "Propeller isolated"};
                    numbers(row,{c.flapDeg,speed,alpha});
                    if (s)
                    {
                        const auto n=pathNormal(s->loads);
                        numbers(row,{s->cl,s->cd,s->cm,s->wingCl,s->wingCd,
                            load(s->loads,ForceGroup::LeftWing).wrench.force*n,load(s->loads,ForceGroup::RightWing).wrench.force*n,
                            load(s->loads,ForceGroup::LeftTail).wrench.force*n,load(s->loads,ForceGroup::RightTail).wrench.force*n,
                            s->profileDrag,s->inducedDrag,s->controlDrag,s->gearDrag,s->point.thrustN,
                            s->point.wingPitchNm[0]+s->point.wingPitchNm[1],s->point.tailPitchNm[0]+s->point.tailPitchNm[1]});
                    }
                    else for (int blank=0;blank<16;++blank) row<<QString();
                    row<<(s ? "Evaluated" : evaluator.rejection);
                    polar.row(row);
                }
            }
    }
    polar.finish();
    FlightCalibrationAccess::sr22Propeller(body,PropMode::Running);
    ValidationTable cruise(out,"CruisePerformanceMatrix","mass_kg,altitude_ft,TAS_kt,status,AoA_deg,trim_deg,throttle_pct,drag_N,"
        "rpm,pitch_deg,shaft_W,available_W,thrust_N,LD");
    for (const auto& input : FlightCalibration::presets(Aircraft::SR22,A320TrimCase::Cruise))
    {
        const auto c=*conditionFor(input);
        const ValidationCase test{"SR22_CRUISE","Cruise matrix",input};
        const auto trim=measureTrim(eval,test,c);
        QStringList row;
        numbers(row,{input.massKg,input.altitudeFt,input.speed});
        row<<trim.status;
        if (trim.sample)
        {
            const auto& s=*trim.sample;
            const auto& p=s.point;
            const auto& e=s.engines.front();
            numbers(row,{p.aoaDeg,p.trimDeg,p.throttlePercent,p.dragN,*e.rpm,*e.bladePitch,*e.shaftKw*1000,*e.availableKw*1000,
                e.thrust,p.liftN/p.dragN});
        }
        cruise.row(row);
    }
    cruise.finish();
    ValidationTable flightPath(out,"ClimbGlidePerformance","mode,mass_kg,IAS_proxy_kt,altitude_ft,status,AoA_deg,trim_deg,"
        "gamma_deg,vertical_mps,glide_ratio,drag_N,prop_N,rpm,shaft_W,prop_power_W,along_residual_N,normal_residual_N,pitch_residual_Nm");
    for (QString label : {"Climb","Idle descent","Windmill","Locked rotor"})
    {
        const bool climb=label=="Climb";
        const double lever=climb ? 100. : 0.;
        FlightCalibrationAccess::sr22Propeller(body,label=="Windmill" ? PropMode::Windmill :
            label=="Locked rotor" ? PropMode::Locked : PropMode::Running);
        for (double mass : {1250.,1600.})
            for (double speed : {75.,85.,92.,100.,110.,120.})
            {
                auto c=*conditionFor({Aircraft::SR22,A320TrimCase::Approach,mass,3000,speed,0,-3.,true});
                const TrimSearchBounds bounds{{-8,-SR22RigidBody::trimDown,-18},{23,SR22RigidBody::trimUp,18},{.05,.05,.05}};
                const auto solveLevel=[&](const TrimCoordinates& x) {
                    auto slope=c;
                    slope.flightPathDeg=x[2];
                    return eval.sample(slope,pointFor(slope,{x[0],x[1],lever},{}),{x[1],0});
                };
                const auto trim=solveLongitudinalTrim([&](const TrimCoordinates& x)->std::optional<A320TrimPoint>{
                    if (const auto s=solveLevel(x))
                        return s->point;
                    return {};
                },mass,bounds,{{5,0,climb ? 5. : -6.},{10,3,climb ? 10. : -10.},{2,-3,0}});
                QStringList row{label};
                numbers(row,{mass,speed,3000});
                row<<(trim.converged ? "Converged" : "Unresolved");
                if (trim.point)
                {
                    const auto& p=*trim.point;
                    const double gamma=p.pitchDeg-p.aoaDeg;
                    const auto s=solveLevel({p.aoaDeg,p.trimDeg,gamma});
                    if (s)
                        numbers(row,{p.aoaDeg,p.trimDeg,gamma,c.tasMps*std::sin(gamma*radians),
                            gamma<0 ? -1/std::tan(gamma*radians) : missing,p.dragN,p.thrustN,body.rpm(),
                            body.propellerLoads().shaftPower,body.propellerLoads().propPower,p.alongN,p.normalN,p.pitchNm});
                }
                flightPath.row(row);
            }
    }
    flightPath.finish();
}

void sr22Cost(const QDir& out,const ValidationCase& test)
{
    ValidationTable table(out,"PerformanceComparison","model,force_generators,main_panel_count,estimate_prop_state_bytes,"
        "aero_median_us,aero_p95_us,aero_p99_us,prop_median_us,prop_p95_us,prop_p99_us");
    for (const bool legacy : {true,false})
    {
        auto plane=create(Aircraft::SR22);
        auto& body=static_cast<SR22RigidBody&>(plane->body());
        FlightCalibrationAccess::sr22Stage(body,legacy ? -1 : 5);
        const auto c=*conditionFor(test.input);
        const auto pose=pointFor(c,{2,0,60},{});
        setPose(body,c,pose,GPSLocation(testOrigin,c.altitudeM),0,{},{});
        plane->configure(c,60);
        std::array<double,240> aero{},prop{};
        volatile double observed=0;
        for (std::size_t i=0;i<aero.size();++i)
        {
            setPose(body,c,pose,GPSLocation(testOrigin,c.altitudeM),0,{},{});
            const auto start=std::chrono::steady_clock::now();
            plane->step(0);
            const auto mid=std::chrono::steady_clock::now();
            const double density=AirProperties::Density(c.altitudeM);
            if (legacy)
                observed=SR22Reference::thrust(.6,density,c.tasMps);
            else
                observed=SR22Propeller::evaluate({2500/SR22Propeller::rpmPerRadSecond,26,.6},c.tasMps,density,PropMode::Running).thrust;
            const auto finish=std::chrono::steady_clock::now();
            aero[i]=std::chrono::duration<double,std::micro>(mid-start).count();
            prop[i]=std::chrono::duration<double,std::micro>(finish-mid).count();
        }
        std::sort(aero.begin(),aero.end());
        std::sort(prop.begin(),prop.end());
        QStringList row{legacy ? "Legacy force path" : "Revised"};
        numbers(row,{double(body.forceGeneratorMap().size())-(legacy ? 4. : 0.),double(inspectA380Panels(*plane,nullptr).size()),
            legacy ? 0. : double(sizeof(SR22Propeller::State)+sizeof(SR22Propeller::Loads)),
            aero[119],aero[227],aero[237],prop[119],prop[227],prop[237]});
        table.row(row);
    }
    table.finish();
}

void sr22GeometryAndStability(const QDir& out,const std::vector<ValidationCase>& refs)
{
    auto plane=create(Aircraft::SR22);
    auto& body=static_cast<SR22RigidBody&>(plane->body());
    Evaluation eval(Aircraft::SR22,*plane);
    ValidationTable geometry(out,"WingPanelGeometry","surface,panel,vertex,x_m,y_m,z_m,area_m2,projected_area_m2,"
        "chord_m,force_x_m,force_y_m,force_z_m,normal_x,normal_y,normal_z,control_area_m2");
    const auto ids=inspectA380Panels(*plane,nullptr);
    for (const auto& [panel,id] : ids)
        for (int k=0;k<4;++k)
        {
            QStringList row{id[0],id[2],QString::number(k)};
            vectorFields(row,(*panel)[k].toDouble());
            numbers(row,{panel->getArea(),panel->getArea()*std::abs(panel->getNormal().y),panel->getChord()});
            vectorFields(row,panel->getContactPoint());
            vectorFields(row,panel->getNormal().toDouble());
            numbers(row,{panel->controlArea()});
            geometry.row(row);
        }
    geometry.finish();
    ValidationTable neutral(out,"ControlSurfaceNeutralReturn","case,axis,normal_error,chord_error,position_error_m,"
        "force_error_N,moment_error_Nm,max_local_AoA_error_deg,status");
    ValidationTable lateral(out,"LateralEquilibrium","case,mode,status,AoA_deg,trim_deg,throttle_pct,beta_deg,aileron_deg,"
        "rudder_deg,bank_deg,gamma_deg,along_N,normal_N,pitch_Nm,side_N,roll_Nm,yaw_Nm,limiter_Nm");
    ValidationTable derivativesTable(out,"SR22NormalisedDerivatives","case,condition,variable,step,CY,Cl,Cn,CL,Cm,"
        "dY_N,dL_Nm,dN_Nm,dNormal_N,dAlong_N,dPitch_Nm,TAS_mps,q_Pa,alpha_deg,pitch_deg,mass_kg,status");
    auto controlsAndRates=[&](const ValidationCase& test,const A320TrimCondition& c,const A320TrimPoint& point) {
        const auto base=solutionControls(Aircraft::SR22,point);
        auto testPoint=point;
        for (const bool idle : {false,true})
        {
            if (idle) testPoint.throttlePercent=0;
            for (const QString variable : {"Sideslip","Roll rate","Yaw rate","Aileron","Rudder","AoA","Pitch rate","Elevator","Trim","Speed"})
                for (double step : {.25,.5})
                {
                    auto probe=[&](double change) {
                        auto pose=testPoint;
                        auto input=base;
                        auto condition=c;
                        Perturbation disturbance{};
                        if (variable=="Sideslip") disturbance.beta=change;
                        if (variable=="Roll rate") disturbance.rates.z=-change*radians;
                        if (variable=="Yaw rate") disturbance.rates.y=-change*radians;
                        if (variable=="Pitch rate") disturbance.rates.x=change*radians;
                        if (variable=="Aileron") input.aileron+=change;
                        if (variable=="Rudder") input.rudder+=change;
                        if (variable=="Elevator") input.elevator+=change;
                        if (variable=="Trim") input.trim+=change;
                        if (variable=="AoA") { pose.aoaDeg+=change; pose.pitchDeg+=change; }
                        if (variable=="Speed") condition.tasMps+=change;
                        return eval.sample(condition,pose,input,disturbance,true);
                    };
                    const auto lo=probe(-step),hi=probe(step);
                    QStringList row{test.id,idle ? "Idle" : "Trim power",variable,decimal(step)};
                    if (lo && hi)
                    {
                        const double denominator=2*step*(variable=="Speed" ? 1. : radians);
                        const auto df=(hi->loads.total.force-lo->loads.total.force)/denominator;
                        const auto dm=(hi->loads.total.moment-lo->loads.total.moment)/denominator;
                        const auto f=(hi->point.normalN-lo->point.normalN)/denominator;
                        const auto x=(hi->point.alongN-lo->point.alongN)/denominator;
                        const double q=.5*AirProperties::Density(c.altitudeM)*c.tasMps*c.tasMps;
                        const double qS=q*SR22Reference::area;
                        const bool rate=variable.endsWith("rate");
                        const double b=SR22Reference::span,chord=SR22Reference::area/b;
                        const double ratio=rate ? 2*c.tasMps/(variable=="Pitch rate" ? chord : b) : 1.;
                        numbers(row,{df.x*ratio/qS,-dm.z*ratio/(qS*b),-dm.y*ratio/(qS*b),f*ratio/qS,dm.x*ratio/(qS*chord),
                            df.x,-dm.z,-dm.y,f,x,dm.x,c.tasMps,q,point.aoaDeg,point.pitchDeg,c.massKg});
                    }
                    else for (int blank=0;blank<16;++blank) row<<QString();
                    row<<(lo && hi ? "Evaluated" : "Unavailable");
                    derivativesTable.row(row);
                }
        }
    };
    for (const auto& test : refs)
    {
        if (test.suite=="Approach matrix") continue;
        const auto c=*conditionFor(test.input);
        const auto trim=measureTrim(eval,test,c);
        if (!trim.sample) continue;
        const auto p=trim.sample->point;
        const auto base=solutionControls(Aircraft::SR22,p);
        controlsAndRates(test,c,p);
        lateralTrim(eval,test,c,p,&lateral);
        plane->captureSections(true);
        const auto start=eval.sample(c,p,base,{},{true});
        if (!start) continue;
        const auto baseline=captureA320ControlPanels(*plane);
        std::map<const AeroSectionSubElementForceGenerator*,double> angles;
        for (const auto& section : plane->sections())
            angles[section.panel]=section.aoa;
        for (const auto* flag : {"Aileron","Elevator","Rudder","Flap","Manual trim"})
        {
            const QString axis=QString::fromLatin1(flag);
            for (double sign : {-1.,1.,-1.,1.})
            {
                auto input=base;
                auto config=c;
                if (axis=="Aileron") input.aileron=sign*SR22RigidBody::aileronTravel;
                if (axis=="Elevator") input.elevator=sign*10;
                if (axis=="Rudder") input.rudder=sign*15;
                if (axis=="Manual trim") input.trim=sign*8;
                if (axis=="Flap") {config.flapDeg=16*(sign+1);config.configuration=sign>0 ? 2 : 0;}
                eval.sample(config,p,input,{},true);
            }
            const auto restored=eval.sample(c,p,base,{},true);
            if (!restored)
            {
                neutral.row({test.id,axis,{},{},{},{},{},{},"Unavailable"});
                continue;
            }
            double n=0,ch=0,pos=0,aoa=0;
            const auto panels=captureA320ControlPanels(*plane);
            for (const auto& [panel,initial] : baseline)
            {
                const auto& last=panels.at(panel);
                n=std::max(n,(last.normal-initial.normal).Magnitude());
                ch=std::max(ch,(last.chord-initial.chord).Magnitude());
                pos=std::max(pos,(last.point-initial.point).Magnitude());
            }
            for (const auto& section : plane->sections())
                aoa=std::max(aoa,std::abs(section.aoa-angles.at(section.panel)));
            const auto difference=restored->loads.beforeIntegration-start->loads.beforeIntegration;
            const double force=difference.force.Magnitude(),moment=difference.moment.Magnitude();
            QStringList row{test.id,axis};
            numbers(row,{n,ch,pos,force,moment,aoa});
            row<<(n<1e-6 && ch<1e-6 && pos<1e-6 && aoa<1e-5 && force<.01 && moment<.01 ? "Pass" : "Difference");
            neutral.row(row);
        }
    }
    for (auto* table : {&neutral,&lateral,&derivativesTable}) table->finish();
}

void sr22TimeHistories(const QDir& root,const std::vector<ValidationCase>& refs)
{
    QDir(root).mkdir("Telemetry");
    const QDir raw(root.filePath("Telemetry"));
    ValidationTable summary(root,"SR22DynamicSummary","case,reference,mode,status,duration_s,final_altitude_m,final_IAS_kt,"
        "max_bank_deg,max_roll_rate_deg_s,final_trim_deg,min_prop_force_N,max_wheel_load_N,limiter_peak_Nm");
    for (int index : {0,1,2,3})
    {
        const auto& test=refs[index];
        auto condition=*conditionFor(test.input);
        if (test.input.test==A320TrimCase::Approach)
        {
            condition.altitudeM=3500*foot;
            condition.tasMps=AirProperties::TAS(condition.iasKnots,condition.altitudeM,0)*knot;
            condition.mach=condition.tasMps/AirProperties::SpeedOfSound(condition.altitudeM,0);
        }
        auto plane=create(Aircraft::SR22);
        auto& body=static_cast<SR22RigidBody&>(plane->body());
        Evaluation eval(Aircraft::SR22,*plane);
        const auto trim=measureTrim(eval,test,condition);
        ValidationTable pulse(root,test.id+"_ControlPulseSummary",
            "case,mode,status,duration_s,peak_roll_rad_s,max_bank_deg,max_yaw_deg,max_beta_deg,limiter_Nm");
        for (const QString mode : {"Aileron L","Aileron R","Rudder L","Rudder R","Beta","Bank","Roll rate","Yaw rate"})
        {
            LateralMotion motion;
            motion.duration=60;
            if (mode.startsWith("Aileron")) motion.aileronPulse=mode.endsWith("L") ? -5 : 5;
            if (mode.startsWith("Rudder")) motion.rudderPulse=mode.endsWith("L") ? -5 : 5;
            if (mode=="Beta") motion.beta=2;
            if (mode=="Bank") motion.bank=5;
            if (mode=="Roll rate") motion.rollRate=2;
            if (mode=="Yaw rate") motion.yawRate=2;
            const auto id=test.id+"_"+QString(mode).replace(" ","_");
            const auto r=validateMotion(raw,test,id,condition,trim,ValidationMotion::Undisturbed,0,0,false,
                A380CleanAerodynamics::Stage::Final,{},false,0,&motion);
            QStringList row{test.id,mode,r.status};
            numbers(row,{r.seconds,r.peakRoll,r.maxBank,r.maxYaw,r.maxBeta,r.maxLimiter});
            pulse.row(row);
        }
        pulse.finish();
        for (const QString mode : {"Idle to partial","Idle to full","Power chop","Power reduction","Engine cutoff","Manual trim",
                                   "Flap reversal","Slow stall","Powered slow stall","Glide","Ground takeoff","Rollout",
                                   "Elevator pulse small","Elevator pulse medium","Combined right","Combined left",
                                   "Throttle increase","Idle glide","Locked rotor","Windmill recovery","Go around",
                                   "Flaps UP HALF","Flaps HALF FULL","Flaps FULL HALF","Flaps HALF UP"})
        {
            const auto id=test.id+"_"+QString(mode).replace(" ","_");
            if (!trim.usable || !trim.sample)
            {
                summary.row({id,test.id,mode,trim.status});
                continue;
            }
            const bool approach=test.input.test==A320TrimCase::Approach;
            if ((mode.startsWith("Flaps ") && !approach) || (mode=="Go around" && !approach))
            {
                summary.row({id,test.id,mode,"Skipped: requires an approach configuration"});
                continue;
            }
            if ((mode=="Ground takeoff" || mode=="Rollout") && (index==1 || index==3))
            {
                summary.row({id,test.id,mode,"Skipped: covered by original ground probes"});
                continue;
            }
            auto c=condition;
            if (mode.startsWith("Flaps "))
                configureCondition(c,Aircraft::SR22,mode.startsWith("Flaps UP") ? 0 : mode.startsWith("Flaps FULL") ? 2 : 1);
            const auto initialTrim=mode.startsWith("Flaps ") ? measureTrim(eval,test,c) : trim;
            if (!initialTrim.usable || !initialTrim.sample)
            {
                summary.row({id,test.id,mode,"Skipped: initial flap condition did not trim"});
                continue;
            }
            auto pose=initialTrim.sample->point;
            auto controls=solutionControls(Aircraft::SR22,pose);
            const bool ground=mode=="Ground takeoff" || mode=="Rollout";
            if (ground)
            {
                c.altitudeM=0;
                c.tasMps=mode=="Ground takeoff" ? 0 : 58*knot;
                c.flightPathDeg=0;
                pose.pitchDeg=pose.aoaDeg=1;
                controls.trim=0;
            }
            body.reset();
            FlightCalibrationAccess::sr22Propeller(body,PropMode::Running);
            const double startPower=mode.startsWith("Idle") || mode=="Rollout" ? 0 : pose.throttlePercent;
            setPose(body,c,pose,GPSLocation(testOrigin,c.altitudeM),0,{},{});
            plane->configure(c,startPower);
            plane->applyControls(controls,true);
            if (ground)
            {
                double low=0;
                for (const auto& [name,fg] : body.forceGeneratorMap())
                    if (auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(fg))
                        low=std::min(low,double(GPSLocation(body.toNonLocalTranslateFrame(
                            wheel->spring().equilibriumContactPosition(wheel->getContactPoint())))._height));
                setPose(body,c,pose,GPSLocation(testOrigin,-low+.02),0,{},{});
            }
            const auto header=QString("time_s,IAS_proxy_kt,TAS_kt,altitude_m,AoA_deg,beta_deg,pitch_deg,bank_deg,heading_deg,"
                "roll_rate_rad_s,yaw_rate_rad_s,pitch_rate_rad_s,gamma_deg,vertical_mps,flaps_deg,pilot_deg,trim_target_deg,"
                "actual_trim_deg,actual_elevator_deg,lift_N,drag_N,gear_drag_N,tail_lift_N,roll_Nm,pitch_Nm,yaw_Nm,"
                "specific_energy_J_kg,limiter_Nm,nose_normal_N,left_normal_N,right_normal_N,")+propHeader;
            ValidationTable trace(raw,id,header.toLatin1().constData());
            double last=0,bank=0,rate=0,minThrust=1e9,wheelPeak=0,maxLimiter=0;
            QString status="Completed";
            const int duration=mode.contains("stall") || mode=="Glide" ? 35 : ground ? 15 : 18;
            for (int tick=0;tick<=duration*validationHz;++tick)
            {
                const double t=tick*validationDt;
                if (tick==validationHz)
                {
                    if (mode=="Idle to full" || mode=="Ground takeoff") body.setPower(100);
                    if (mode=="Idle to partial" || mode=="Powered slow stall") body.setPower(45);
                    if (mode=="Power chop" || mode=="Slow stall") body.setPower(0);
                    if (mode=="Engine cutoff" || mode=="Glide")
                        FlightCalibrationAccess::sr22Propeller(body,PropMode::Windmill);
                    if (mode=="Manual trim") controls.trim+=2;
                    if (mode=="Elevator pulse small" || mode=="Elevator pulse medium")
                        controls.elevator=mode.endsWith("small") ? 2 : 6;
                    if (mode=="Combined right" || mode=="Combined left")
                    {
                        controls.aileron=mode.endsWith("right") ? 6 : -6;
                        controls.rudder=mode.endsWith("right") ? 4 : -4;
                    }
                    if (mode=="Throttle increase") body.setPower(static_cast<float>(std::min(100.,startPower+20)));
                    if (mode=="Idle glide" || mode=="Go around") body.setPower(0);
                    if (mode=="Locked rotor") FlightCalibrationAccess::sr22Propeller(body,PropMode::Locked);
                    if (mode=="Windmill recovery") FlightCalibrationAccess::sr22Propeller(body,PropMode::Windmill);
                    if (mode.startsWith("Flaps "))
                        body.airFlapIncr(mode.endsWith("FULL") || mode.startsWith("Flaps UP") ? 1 : -1);
                    if (mode=="Flap reversal") body.airFlapIncr(index==0 ? 2 : -2);
                }
                if (tick==2*validationHz && (mode.startsWith("Elevator pulse") || mode.startsWith("Combined")))
                    controls=solutionControls(Aircraft::SR22,pose);
                if (tick==6*validationHz && (mode=="Windmill recovery" || mode=="Go around"))
                {
                    FlightCalibrationAccess::sr22Propeller(body,PropMode::Running);
                    body.setPower(100);
                }
                if (tick==3*validationHz && mode=="Flap reversal") body.airFlapIncr(index==0 ? -1 : 1);
                if (tick==8*validationHz && mode=="Flap reversal") body.airFlapIncr(index==0 ? -2 : 2);
                if (tick==7*validationHz && mode=="Manual trim") controls.trim-=4;
                if (tick==13*validationHz && mode=="Manual trim")
                    body.clearMouseFlightCommands();
                if (mode=="Power reduction" && t>=1)
                    body.setPower(static_cast<float>(startPower*std::max(0.,(6-t)/5)));
                if (mode.contains("stall") && t>3)
                    controls.elevator=std::min(19.,(t-3)*1.25);
                plane->applyControls(controls,false);
                // Wheel damping uses the integration step, including the
                // first sample of an already contacting ground trajectory.
                plane->step(tick || ground ? validationDt : 0);
                const auto& l=plane->snapshot();
                const auto s=eval.assemble(pose);
                if (!finite(l.total.force) || !finite(l.total.moment) || !std::isfinite(l.altitude))
                {
                    status="Non-finite guard";
                    break;
                }
                if ((!ground && l.altitude<30) || (ground && l.altitude<-2) || std::abs(l.attitudeDeg.y)>65 || l.mach>=1)
                {
                    status="Altitude, bank or Mach guard";
                    break;
                }
                last=t;
                bank=std::max(bank,std::abs(l.attitudeDeg.y));
                rate=std::max(rate,std::abs(l.rates.z)/radians);
                minThrust=std::min(minThrust,body.propellerLoads().thrust);
                maxLimiter=std::max(maxLimiter,l.integrationAdjustment.moment.Magnitude());
                QStringList wheels;
                FlightCalibrationAccess::sr22WheelLoads(body,wheels);
                wheelPeak=std::max(wheelPeak,wheels[0].toDouble()+wheels[1].toDouble()+wheels[2].toDouble());
                if (tick%3) continue;
                QStringList row;
                const auto normal=pathNormal(l);
                const double tail=(load(l,ForceGroup::LeftTail).wrench.force+load(l,ForceGroup::RightTail).wrench.force)*normal;
                numbers(row,{t,l.ias/knot,l.tas/knot,l.altitude,l.aoa,l.sideslip,l.attitudeDeg.x,l.attitudeDeg.y,l.attitudeDeg.z,
                    -l.rates.z,-l.rates.y,l.rates.x,l.flightPathDeg,l.verticalSpeedMps,body.flapDegrees(),body.pilotPitchCommand(),
                    body.manualTrimCommand(),body.manualTrim(),l.elevatorLeft,s.point.liftN,s.point.dragN,s.gearDrag,tail,
                    -l.beforeIntegration.moment.z,l.beforeIntegration.moment.x,-l.beforeIntegration.moment.y,
                    gravity*l.altitude+.5*l.tas*l.tas,l.integrationAdjustment.moment.Magnitude()});
                row+=wheels;
                propFields(row,body.propellerLoads(),body.rpm(),body.bladePitch());
                trace.row(row);
            }
            trace.finish();
            QStringList row{id,test.id,mode,status};
            const auto& ending=plane->snapshot();
            numbers(row,{last,ending.altitude,ending.ias/knot,bank,rate,body.manualTrim(),minThrust,wheelPeak,maxLimiter});
            summary.row(row);
        }
    }
    summary.finish();
}

void sr22ReplayCheck(const QDir& out,const ValidationCase& test)
{
    auto source=create(Aircraft::SR22);
    auto target=create(Aircraft::SR22);
    auto& aircraft=static_cast<SR22RigidBody&>(source->body());
    auto& replay=static_cast<SR22RigidBody&>(target->body());
    const auto c=*conditionFor(test.input);
    const Controls input{3,0,4,2};
    const auto pose=pointFor(c,{2,3,65},input);
    setPose(aircraft,c,pose,GPSLocation(testOrigin,c.altitudeM),0,{},{});
    source->configure(c,pose.throttlePercent);
    source->applyControls(input,true);
    auto& recorder=aircraft.getFlightRecorder();
    recorder.reset();
    recorder.recordInitialSample();
    source->step(validationDt);
    source->record(validationDt);
    const auto expected=aircraft.exteriorPose();
    const double rpm=aircraft.rpm();
    QString error;
    const auto filename=out.filePath("SR22RecordingFixture.bin");
    if (!recorder.save(filename,&error))
        throw std::runtime_error(error.toStdString());
    const auto info=DataRecorder::inspect(filename);
    auto& reader=replay.getFlightRecorder();
    const bool loaded=info && reader.accepts(*info) && reader.load(filename.toStdString());
    if (loaded)
        replay.setState(JSONRigidBody::STATE::PLAYBACK);
    const bool sought=loaded && replay.seekPlayback(validationDt,true);
    const auto actual=replay.exteriorPose();
    const auto expectedPosition=recorder.worldPositionAt(validationDt),position=reader.worldPositionAt(validationDt);
    const double positionError=expectedPosition && position ? (*expectedPosition-*position).Magnitude() : missing;
    const auto rpmError=std::abs(replay.rpm()-rpm);
    const auto phaseError=std::abs(actual.propellerAngle-expected.propellerAngle);
    const auto elevatorError=std::abs(actual.elevatorLeft-expected.elevatorLeft);
    ValidationTable result(out,"SR22ReplayCompatibility","version,payload_bytes,loaded,seek_for_video,position_error_m,"
        "rpm_error,propeller_phase_error_deg,elevator_error_deg,status");
    QStringList row;
    numbers(row,{info ? double(info->version) : missing,info ? double(info->payloadBytes) : missing,double(loaded),
        double(sought),positionError,rpmError,phaseError,elevatorError});
    const bool passed=sought && positionError<1e-5 && rpmError<1e-3 && phaseError<1e-3 && elevatorError<1e-3;
    row<<(passed ? "Pass" : "Difference");
    result.row(row);
    result.finish();
    if (!passed)
        throw std::runtime_error("SR22 native replay state differs after round trip.");
}
}

int FlightCalibration::runSR22Calibration(const QString& directory)
{
    try
    {
        QDir out(directory);
        if (QFileInfo::exists(directory) || !QDir().mkpath(out.filePath("SR22")))
            throw std::runtime_error("A new SR22 calibration directory is required.");
        ValidationTable manifest(out,"TestManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
        ValidationTable summary(out,"Summary",(QString::fromLatin1(caseHeader)+",status,mode,detail,primary_iterations,primary_starts,CL_AoA_per_deg,"
            "aoa_deg,pitch_deg,trim_deg,elevator_deg,throttle_pct,thrust_N,lift_N,drag_N,CL,CD,Cm,parallel_residual_N,normal_residual_N,pitch_residual_Nm,"
            "side_N,roll_Nm,yaw_Nm,TAS_kt,Mach,density_kg_m3,pressure_Pa,temperature_lapse_K,temperature_turbofan_K,profile_N,induced_N,control_N,"
            "gear_N,limiter_Nm,actual_flap_deg,actual_slat_deg,local_sampled_peak_CL,local_sampled_peak_AoA_deg,margin_to_sampled_peak_deg").toLatin1().constData());
        validateAircraft(Aircraft::SR22,QDir(out.filePath("SR22")),manifest,summary);
        manifest.finish();
        summary.finish();
        const auto tests=validationCases(Aircraft::SR22);
        sr22PropellerGrid(out);
        sr22FixedTests(out,tests);
        sr22GeometryAndStability(out,tests);
        sr22TimeHistories(out,tests);
        sr22Cost(out,tests.front());
        sr22ReplayCheck(out,tests.front());
        sr22Stage2Audits(out,tests);
        return FlightCalibration::runSR22EquilibriumFollowup(out.filePath("EquilibriumFollowup"));
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"SR22 calibration: %s\n",error.what());
        return 2;
    }
}

int FlightCalibration::runSR22EquilibriumFollowup(const QString& directory)
{
    try
    {
        const QDir out(directory);
        if (QFileInfo::exists(directory) || !QDir().mkpath(out.filePath("Telemetry")))
            throw std::runtime_error("A new SR22 equilibrium follow-up directory is required.");
        const QDir raw(out.filePath("Telemetry"));
        ValidationTable summary(out,"EquilibriumTrajectories","case,mode,altitude_m,status,detail,duration_s,bank_max_deg,"
            "heading_max_deg,beta_max_deg,peak_roll_rad_s,final_IAS_proxy_kt,final_vertical_mps,beta_deg,aileron_deg,rudder_deg,"
            "launch_force_error_N,launch_moment_error_Nm,applied_aileron_deg,applied_rudder_deg,applied_elevator_deg");
        ValidationTable solved(out,"EquilibriumInitialisation","case,mode,status,AoA_deg,trim_deg,throttle_pct,beta_deg,aileron_deg,"
            "rudder_deg,bank_deg,gamma_deg,along_N,normal_N,pitch_Nm,side_N,roll_Nm,yaw_Nm,limiter_Nm");
        ValidationTable rateRuns(out,"RollRateDisturbances",
            "case,status,detail,initial_roll_rate_deg_s,duration_s,peak_roll_rate_rad_s,limiter_Nm");
        for (const auto& test : validationCases(Aircraft::SR22))
        {
            if (test.suite=="Approach matrix")
                continue;
            auto condition=*conditionFor(test.input);
            if (test.input.test==A320TrimCase::Approach)
            {
                condition.altitudeM=3500*foot;
                condition.tasMps=AirProperties::TAS(condition.iasKnots,condition.altitudeM,0)*knot;
                condition.mach=condition.tasMps/AirProperties::SpeedOfSound(condition.altitudeM,0);
            }
            auto model=create(Aircraft::SR22);
            Evaluation eval(Aircraft::SR22,*model);
            const auto trim=measureTrim(eval,test,condition);
            for (const bool full : {false,true})
            {
                const QString mode=full ? "Full lateral and longitudinal" : "Longitudinal only";
                auto initial=trim;
                auto conditions=condition;
                LateralMotion motion;
                motion.duration=test.input.test==A320TrimCase::Approach ? 60 : 180;
                if (full)
                {
                    const auto equilibrium=trim.sample ? lateralTrim(eval,test,condition,trim.sample->point,&solved) : std::nullopt;
                    if (!equilibrium)
                    {
                        summary.row({test.id,mode,decimal(conditions.altitudeM),"Skipped","Full lateral equilibrium did not converge."});
                        continue;
                    }
                    initial.sample=equilibrium->sample;
                    conditions.flightPathDeg=initial.sample->point.pitchDeg-initial.sample->point.aoaDeg;
                    motion.beta=equilibrium->state[3];
                    motion.heldAileron=equilibrium->state[4];
                    motion.heldRudder=equilibrium->state[5];
                    motion.verifySR22Launch=&*initial.sample;
                }
                const auto tag=test.id+(full ? "_FullEquilibrium" : "_LongitudinalEquilibrium");
                const auto run=validateMotion(raw,test,tag,conditions,initial,ValidationMotion::Undisturbed,0,0,false,
                    A380CleanAerodynamics::Stage::Final,{},false,0,&motion);
                QStringList row{test.id,mode,decimal(conditions.altitudeM),run.status,run.detail};
                numbers(row,{run.seconds,run.maxBank,run.maxYaw,run.maxBeta,run.peakRoll,run.finalIas,run.finalVertical,
                    motion.beta,motion.heldAileron,motion.heldRudder,run.initialForceError,run.initialMomentError,
                    run.initialAileron,run.initialRudder,run.initialElevator});
                summary.row(row);
                if (full && run.status=="Completed")
                {
                    motion.verifySR22Launch=nullptr;
                    motion.recordEveryStep=true;
                    motion.duration=3;
                    motion.rollRate=2.;
                    const auto pulse=validateMotion(raw,test,test.id+"_BalancedRollRate",conditions,initial,
                        ValidationMotion::Undisturbed,0,0,false,A380CleanAerodynamics::Stage::Final,{},false,0,&motion);
                    QStringList diagnostic{test.id,pulse.status,pulse.detail};
                    numbers(diagnostic,{motion.rollRate,pulse.seconds,pulse.peakRoll,pulse.maxLimiter});
                    rateRuns.row(diagnostic);
                }
            }
        }
        summary.finish();
        solved.finish();
        rateRuns.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"SR22 equilibrium follow-up: %s\n",error.what());
        return 2;
    }
}
