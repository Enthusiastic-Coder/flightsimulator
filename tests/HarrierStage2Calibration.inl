#include <list>

namespace
{
struct HarrierStage2Probe
{
    HarrierBaselineBody body;
    double area=0, span=0, chord=0;

    HarrierStage2Probe()
    {
        body.seed(1500,100,0,0,0,0,0);
        body.requestFlowFrame();
        body.advance(0);
        const auto frame=body.flowFrame();
        windRequire(frame && frame->panels.size()==60,"Missing Harrier geometry");
        double root=0,tip=0;
        for (std::size_t i=0;i<frame->panels.size();++i)
        {
            const auto& p=frame->panels[i];
            if (p.group>1) continue;
            const double projected=p.area*std::abs(p.normal.y);
            area+=projected;
            const auto chordLength=.5*((p.corners[2]-p.corners[1]).Magnitude()+(p.corners[3]-p.corners[0]).Magnitude());
            chord+=projected*chordLength;
            for (const auto& v:p.corners) { root=std::min(root,v.x); tip=std::max(tip,v.x); }
        }
        span=tip-root; chord/=area;
        windRequire(area>15 && span>8 && chord>1,"Invalid Harrier aerodynamic reference");
    }

    std::shared_ptr<const AeroFlow::Frame> sample(double height,double speed,double alpha,double beta,
        double gamma,int detent,double flap,double elevator,double throttle,double rate=0)
    {
        body.seed(height,speed,alpha+gamma,gamma,throttle,0,detent);
        if (flap>=0)
            for (auto* wing : {&body._left_wing,&body._right_wing})
            {
                auto* actuator=wing->element(1)->controlSurfaceN(0);
                actuator->setDeflection(float(flap));
                body.hydraulics().setDeflection(actuator,float(flap));
            }
        for (auto* tail : {&body._left_tail_wing,&body._right_tail_wing})
            tail->controlSurface0()->setDeflection(float(elevator));
        body.controls(float(elevator),0,0);
        const auto a=alpha*radians,b=beta*radians;
        body.setWorldFrame();
        body.setVelocity(QVRotate(body.getOrientation(),speed*Vector3D(std::sin(b),-std::sin(a)*std::cos(b),-std::cos(a)*std::cos(b))));
        body.setAngularVelocity(rate,0,0);
        body.GSRigidBody::update(0);
        body.capture.collectSections=true;
        body.requestFlowFrame();
        body.advance(0);
        return body.flowFrame();
    }
};

void harrierStage2Batch(const QDir& out)
{
    HarrierStage2Probe evaluator;
    ValidationTable reference(out,"AerodynamicReferenceQuantities","projected_area_m2,span_m,mac_m,aspect_ratio,mass_kg,cg_x_m,cg_y_m,cg_z_m");
    QStringList quantities;
    numbers(quantities,{evaluator.area,evaluator.span,evaluator.chord,evaluator.span*evaluator.span/evaluator.area,evaluator.body.getMass()});
    vectorFields(quantities,evaluator.body.cg());
    reference.row(quantities);
    reference.finish();

    ValidationTable write(out,"WholeAircraftPolars","series,alt_m,tas_mps,ias_proxy_mps,mach,density,mass_kg,alpha_deg,beta_deg,detent,flap_deg,stabilator_deg,pitch_rate_radps,wing_lift_n,tail_lift_n,lift_n,drag_n,profile_drag_n,induced_drag_n,control_drag_n,other_aero_drag_along_n,intrinsic_pitch_nm,arm_pitch_nm,pitch_nm,side_n,roll_nm,yaw_nm,thrust_n,cl,cd,cm,cy,cl_roll,cn,l_over_d,left_downwash_mps,right_downwash_mps,panel_min_profile_power_w,panel_max_profile_power_w,force_reconciliation_n,moment_reconciliation_nm");
    ValidationTable strips(out,"GeometryAndSectionLoads","series,alpha_deg,beta_deg,tas_mps,flap_deg,stabilator_deg,panel,group,area_m2,projected_m2,chord_m,x_m,y_m,z_m,nx,ny,nz,chord_x,chord_y,chord_z,local_alpha_deg,local_beta_deg,q_pa,cl,cd,cm,profile_drag_n,induced_drag_n,lift_x_n,lift_y_n,lift_z_n,drag_x_n,drag_y_n,drag_z_n,arm_x_nm,arm_y_nm,arm_z_nm,intrinsic_x_nm,intrinsic_y_nm,intrinsic_z_nm,downwash_y_mps,boundary_deg");
    const auto eval=[&](QString name,double h,double speed,double a,double b,int detent,double flap,double stab,
                       double rate=0,bool panels=false) {
        const auto frame=evaluator.sample(h,speed,a,b,0,detent,flap,stab,25,rate);
        windRequire(frame && !frame->panels.empty(),"Harrier section frame unavailable");
        const auto& capture=evaluator.body.capture;
        const auto alpha=a*radians, beta=b*radians;
        const Vector3D along(std::sin(beta),-std::sin(alpha)*std::cos(beta),-std::cos(alpha)*std::cos(beta));
        const Vector3D up(0,std::cos(alpha),-std::sin(alpha));
        Vector3D force,moment,intrinsic,arm;
        double wingLift=0, tailLift=0, profile=0, induced=0, control=0;
        double leftWake=0, rightWake=0, leftArea=0, rightArea=0;
        double minPower=0,maxPower=0;
        const double actualFlap=evaluator.body.flapDegrees();
        for (std::size_t i=0;i<frame->panels.size();++i)
        {
            const auto& p=frame->panels[i]; const auto& s=capture.sections[i];
            const auto f=p.lift+p.drag;
            force+=f; moment+=p.intrinsic+p.armMoment; intrinsic+=p.intrinsic; arm+=p.armMoment;
            if (p.group<=1) wingLift+=f*up;
            if (p.group==2) { tailLift+=f*up; leftWake+=p.downwash.y*p.area; leftArea+=p.area; }
            if (p.group==3) { tailLift+=f*up; rightWake+=p.downwash.y*p.area; rightArea+=p.area; }
            profile+=s.profileDrag; induced+=s.inducedDrag; control+=s.controlDrag;
            const auto power=p.profileDrag*p.relative;
            minPower=std::min(minPower,power); maxPower=std::max(maxPower,power);
            windRequire(finite(f) && finite(p.intrinsic+p.armMoment) && std::isfinite(p.cl) &&
                        std::isfinite(p.cd) && std::isfinite(p.cm) && power<=1.e-6,
                        "Harrier force or profile passivity invariant failed");
            if (panels)
            {
                QStringList row{name};
                numbers(row,{a,b,speed,actualFlap,stab,double(i),double(p.group),p.area,p.area*std::abs(p.normal.y),
                    .5*((p.corners[2]-p.corners[1]).Magnitude()+(p.corners[3]-p.corners[0]).Magnitude())});
                vectorFields(row,p.position); vectorFields(row,p.normal); vectorFields(row,p.chord);
                numbers(row,{p.aoa,p.beta,p.q,p.cl,p.cd,p.cm,s.profileDrag,s.inducedDrag});
                vectorFields(row,p.lift); vectorFields(row,p.drag); vectorFields(row,p.armMoment); vectorFields(row,p.intrinsic);
                numbers(row,{p.downwash.y,p.deflection});
                strips.row(row);
            }
        }
        const auto density=AirProperties::Density(h);
        const auto qS=.5*density*speed*speed*evaluator.area;
        const auto lift=frame->aerodynamicForce*up, drag=-(frame->aerodynamicForce*along);
        const double otherDrag=-((frame->aerodynamicForce-force)*along);
        arm += frame->aerodynamicMoment-moment;
        force=frame->aerodynamicForce;
        moment=frame->aerodynamicMoment;
        QStringList row{name};
        numbers(row,{h,speed,capture.snapshot.ias,speed/AirProperties::SpeedOfSound(h,0),density,evaluator.body.getMass(),
            a,b,double(detent),actualFlap,stab,rate,wingLift,tailLift,lift,drag,profile,induced,control,otherDrag,intrinsic.x,arm.x,
            moment.x,force.x,moment.z,moment.y,double(evaluator.body.engineState(false).thrustNewtons)});
        if(qS>0)
            numbers(row,{lift/qS,drag/qS,moment.x/(qS*evaluator.chord),force.x/qS,
                moment.z/(qS*evaluator.span),moment.y/(qS*evaluator.span)});
        else
            for (int i=0;i<6;++i) row<<QString();
        row<<(std::abs(drag)>1.e-8?decimal(lift/drag):QString());
        numbers(row,{leftWake/leftArea,rightWake/rightArea,minPower,maxPower,frame->forceResidual.Magnitude(),frame->momentResidual.Magnitude()});
        write.row(row);
        return frame;
    };
    eval("geometry",1500,100,0,0,0,0,0,0,true);
    for (int detent : {0,1,2})
        for (double speed : {40.,60.,80.,100.,150.,200.,250.})
            for (int deg=-10;deg<=24;++deg)
                eval("attached",speed>150?6000:1500,speed,deg,0,detent,detent==2?62.:-1.,0,0,speed==80);
    for (int deg=-180;deg<=180;deg+=2)
        eval("full_angle",300,40,deg,0,2,62,0,0,true);
    for (double flap : {0.,5.,12.5,25.,40.,62.})
        for (double a : {-3.,2.,8.,14.})
            eval("flap",1000,80,a,0,1,flap,0,0,true);
    for (double stab : {0.,-15.,-8.,-4.,0.,4.,8.,15.,0.})
        eval("stabilator",1500,100,3,0,0,-1,stab,0,true);
    for (double beta : {-20.,-4.,-.02,-.001,0.,.001,.02,4.,20.})
        eval("fin",1500,80,3,beta,0,-1,0,0,true);
    for (double anchor : {2.1933127381553152,2.1383156492061293})
        for (double step : {-1.,-.25,-.05,0.,.05,.25,1.})
        {
            const auto clean=anchor>2.15;
            const double speed=clean?100.:AirProperties::TAS(145.,1500.,0)*.514444;
            const int flap=clean?0:1;
            const auto st=clean?-5.3144890834669667:-5.0913614217371421;
            eval("derivative_alpha",1500,speed,anchor+step,0,flap,-1,st);
            eval("derivative_stabilator",1500,speed,anchor,0,flap,-1,st+step);
            eval("derivative_q",1500,speed,anchor,0,flap,-1,st,step*.1);
            eval("derivative_speed",1500,speed+step,anchor,0,flap,-1,st);
        }
    strips.finish();

    ValidationTable trim(out,"ExtendedTrimMatrix","case,alt_m,tas_mps,gamma_deg,detent,mass_kg,status,aoa_deg,pitch_deg,stabilator_deg,throttle_pct,along_residual_n,normal_residual_n,pitch_residual_nm,roll_residual_nm,yaw_residual_nm,required_thrust_n,idle_thrust_n,idle_along_residual_n,remaining_stabilator_deg");
    ValidationTable envelope(out,"TrimEnvelope","case,alpha_deg,status,stabilator_deg,throttle_pct,along_n,normal_n,pitch_nm");
    std::vector<BaselineCase> trajectories;
    bool approachTrajectory=false;
    std::list<std::string> trajectoryNames;
    const auto appendTrajectories=[&](BaselineCase seed,const std::string& prefix) {
        const auto add=[&](BaselineCase scenario,const char* suffix) {
            auto& label=trajectoryNames.emplace_back(prefix);
            label+=suffix;
            scenario.name=label.c_str();
            trajectories.push_back(scenario);
        };
        add(seed,"Undisturbed");
        auto disturbed=seed;
        disturbed.elevator=2; add(disturbed,"SmallStabilatorPulse");
        disturbed.elevator=5; add(disturbed,"ModerateStabilatorPulse");
        disturbed=seed; disturbed.targetThrottle=0; add(disturbed,"Idle");
        disturbed.targetThrottle=35; add(disturbed,"SpoolUp");
        disturbed=seed; disturbed.initialPitchRate=.08; add(disturbed,"PitchRate");
        disturbed=seed; disturbed.initialSpeedDelta=5; add(disturbed,"SpeedDisturbance");
        disturbed=seed; disturbed.initialAoADelta=2; add(disturbed,"AoADisturbance");
        disturbed=seed; disturbed.stepFlap=seed.flap==0?1:0; add(disturbed,"FlapStep");
        disturbed=seed; disturbed.gust=true; add(disturbed,"UpdraftGust");
        disturbed=seed; disturbed.hz=120; add(disturbed,"120Hz");
    };
    const double approach=AirProperties::TAS(145.,1500.,0)*.514444;
    // Accepted Stage 1 exact archived control states. The two builds use
    // these identical initial states for measured disturbance comparisons.
    BaselineCase matchedClean{"",1500,100,2.1933127381553152,0,9.5881409169852869,0,0,25};
    matchedClean.heldElevator=-5.3144890834669667f;
    appendTrajectories(matchedClean,"MatchedClean_");
    BaselineCase matchedApproach{"",1500,approach,-.86168435079387073,-3,12.010846037588847,0,1,25};
    matchedApproach.heldElevator=-5.0913614217371421f;
    appendTrajectories(matchedApproach,"MatchedApproach_");
    std::vector<BaselineCase> candidates{
        {"Forward_CleanTrim",1500,100,0,0,15,0,0,25},
        {"Forward_ApproachTrim",1500,approach,0,-3,15,0,1,25},
        {"Clean_60",1000,60,0,0,20,0,0,15},
        {"Clean_80",1000,80,0,0,20,0,0,15},
        {"Clean_150",3000,150,0,0,30,0,0,15},
        {"Clean_200",6000,200,0,0,40,0,0,15},
        {"Approach_60",1000,60,0,-3,20,0,1,15},
        {"Approach_70",1000,70,0,-3,20,0,1,15},
        {"Approach_90",1000,90,0,-3,20,0,1,15},
        {"Deploy_62_Approach",1000,65,0,-3,20,0,2,15},
    };
    for (auto c:candidates)
    {
        const auto sample=[&](const TrimCoordinates& x)->std::optional<A320TrimPoint> {
            const auto frame=evaluator.sample(c.height,c.tas,x[0],0,c.gamma,c.flap,c.flap==2?62.:-1.,x[1],x[2]);
            if (!frame) return {};
            A320TrimPoint p;
            p.aoaDeg=x[0]; p.elevatorDeg=p.trimDeg=x[1]; p.pitchDeg=x[0]+c.gamma; p.throttlePercent=x[2];
            const auto a=radians*x[0];
            p.alongN=frame->totalForce*Vector3D(0,-std::sin(a),-std::cos(a));
            p.normalN=frame->totalForce*Vector3D(0,std::cos(a),-std::sin(a));
            p.pitchNm=frame->totalMoment.x;
            return std::isfinite(p.alongN)&&std::isfinite(p.normalN)&&std::isfinite(p.pitchNm)?std::optional<A320TrimPoint>(p):std::nullopt;
        };
        const auto solution=solveLongitudinalTrim(sample,8000,{{-8,-15,0},{18,15,100},{.05,.05,.2}},
            {{1,0,15},{3,-5,20},{6,-10,10},{6,10,45},{-4,5,10}});
        QStringList row{QString::fromLatin1(c.name)};
        numbers(row,{c.height,c.tas,c.gamma,double(c.flap),8000.});
        QString status=solution.converged?"Converged":"Not converged";
        if (!solution.converged && solution.point)
        {
            const auto& p=*solution.point;
            if (p.throttlePercent<.1 || p.throttlePercent>99.9) status="Thrust bound";
            else if (std::abs(p.elevatorDeg)>14.9) status="Stabilator bound";
            else if (p.aoaDeg<-7.9 || p.aoaDeg>17.9) status="Incidence search bound";
        }
        row<<status;
        if (solution.point)
        {
            const auto p=*solution.point;
            sample({p.aoaDeg,p.elevatorDeg,p.throttlePercent});
            const auto state=evaluator.body.capture.snapshot;
            const double thrust=evaluator.body.engineState(false).thrustNewtons;
            const auto idle=sample({p.aoaDeg,p.elevatorDeg,0});
            numbers(row,{p.aoaDeg,p.pitchDeg,p.elevatorDeg,p.throttlePercent,p.alongN,p.normalN,p.pitchNm,
                state.beforeIntegration.moment.z,state.beforeIntegration.moment.y,thrust,
                double(evaluator.body.engineState(false).thrustNewtons),idle?idle->alongN:0.,15-std::abs(p.elevatorDeg)});
            const QString name=QString::fromLatin1(c.name);
            if (solution.converged && (name=="Forward_CleanTrim" || (!approachTrajectory &&
                                          (name=="Forward_ApproachTrim" || name=="Approach_90"))))
            {
                const bool clean=c.flap==0;
                approachTrajectory|=!clean;
                for (double step : {-.25,-.05,0.,.05,.25})
                {
                    eval(clean?"equilibrium_clean_alpha":"equilibrium_approach_alpha",c.height,c.tas,p.aoaDeg+step,
                        0,c.flap,-1,p.elevatorDeg);
                    eval(clean?"equilibrium_clean_stabilator":"equilibrium_approach_stabilator",c.height,c.tas,p.aoaDeg,
                        0,c.flap,-1,p.elevatorDeg+step);
                    eval(clean?"equilibrium_clean_q":"equilibrium_approach_q",c.height,c.tas,p.aoaDeg,
                        0,c.flap,-1,p.elevatorDeg,step*.1);
                }
                c.pitch=p.pitchDeg;c.throttle=p.throttlePercent;c.heldElevator=float(p.elevatorDeg);
                appendTrajectories(c,clean?"EquilibriumClean_":"EquilibriumApproach_");
            }
        }
        trim.row(row);
        if (!solution.converged && QString::fromLatin1(c.name)=="Forward_ApproachTrim")
        {
            for (int i=0;i<=104;++i)
            {
                const double alpha=-8+.25*i;
                const auto along=[&](double stab)->std::optional<A320TrimPoint> {
                    auto low=sample({alpha,stab,0}),high=sample({alpha,stab,100});
                    if (!low || !high || low->alongN>0 || high->alongN<0) return {};
                    double lo=0,hi=100;
                    for (int step=0;step<16;++step)
                    {
                        const double mid=(lo+hi)*.5;
                        const auto p=sample({alpha,stab,mid});
                        if (!p) return {};
                        if (p->alongN<0) lo=mid; else hi=mid;
                    }
                    return sample({alpha,stab,(lo+hi)*.5});
                };
                auto low=along(-15),high=along(15);
                QStringList line{QString::fromLatin1(c.name),decimal(alpha)};
                if (!low || !high || low->pitchNm*high->pitchNm>0)
                    line<< "Along/pitch bracket unavailable";
                else
                {
                    double lo=-15,hi=15;
                    std::optional<A320TrimPoint> point;
                    for (int step=0;step<16;++step)
                    {
                        const double mid=(lo+hi)*.5;
                        point=along(mid);
                        if (!point) break;
                        if (point->pitchNm*low->pitchNm>0) lo=mid; else hi=mid;
                    }
                    if (point)
                    {
                        line<<"Along and pitch balanced";
                        numbers(line,{point->trimDeg,point->throttlePercent,point->alongN,point->normalN,point->pitchNm});
                    }
                    else line<<"Invalid sample";
                }
                envelope.row(line);
            }
        }
    }
    envelope.finish();
    trim.finish();
    write.finish();
    ValidationTable stat(out,"LongitudinalDynamics","case,status,planned_s,actual_s,seed_alt_m,seed_tas_override_mps,seed_throttle_pct,seed_nozzle_deg,step_nozzle_deg,step_throttle_pct,end_alt_m,end_tas_mps,end_vertical_mps,end_pitch_deg,end_roll_deg,peak_abs_pitch_deg,peak_abs_roll_deg,peak_rate_radps,min_alt_m,max_alt_m,maximum_force_residual_n,first_wheel_contact_s,first_airborne_after_contact_s");
    for (const auto& c:trajectories)
        harrierDynamicBaseline(out,stat,c);
    stat.finish();

    // Keep elapsed timing separate from deterministic aerodynamic tables.
    ValidationTable timing(out,"EvaluationTiming","condition,repeat,physics_step_ns,flow_capture_step_ns");
    for (int repeat=0;repeat<5;++repeat)
        for (const auto& condition : {std::array<double,4>{100,4,0,0},{80,7,1,0},{40,70,2,0},{2.8846573407,-83.683153,2,90}})
        {
            evaluator.body.seed(300,condition[0],condition[1],0,25,float(condition[3]),int(condition[2]));
            evaluator.body.capture.collectSections=false;
            const auto measure=[&](bool capture) {
                constexpr int count=400;
                const auto start=std::chrono::steady_clock::now();
                for (int i=0;i<count;++i)
                {
                    if(capture) evaluator.body.requestFlowFrame();
                    evaluator.body.advance(0);
                }
                return std::chrono::duration<double,std::nano>(std::chrono::steady_clock::now()-start).count()/count;
            };
            const auto physics=measure(false), snapshot=measure(true);
            QStringList row;
            numbers(row,{condition[0],double(repeat),physics,snapshot});
            timing.row(row);
        }
    timing.finish();
}
}

int FlightCalibration::runHarrierStage2(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New Stage 2 result directory required");
        harrierStage2Batch(QDir(directory));
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 2: %s\n",error.what());
        return 1;
    }
}

#include "HarrierConventionalAerodynamics.h"

int FlightCalibration::testHarrierConventionalAerodynamics()
{
    try
    {
        namespace HA=HarrierConventionalAerodynamics;
        for (double a : {-179.,-120.,-90.,-30.,0.,20.,90.,120.,179.})
            windRequire(std::abs(HA::incidence(std::cos(a*radians),-std::sin(a*radians))-a)<1.e-10,
                        "Harrier section incidence sign or wrap");
        windRequire(HA::incidence(0,0)==0 && std::abs(HA::incidence(-1,0))==180.,"Harrier zero/reversed incidence");
        HarrierStage2Probe test;
        const auto sample=[&](double alpha,double beta=0,double flap=0,double stab=0) {
            const auto result=test.sample(300,80,alpha,beta,0,0,flap,stab,0);
            windRequire(result && result->panels.size()==60,"Harrier diagnostic frame");
            Vector3D totalForce,totalMoment;
            for (const auto& panel:result->panels)
            {
                windRequire(std::isfinite(panel.cl) && std::isfinite(panel.cd) && std::isfinite(panel.cm) &&
                    panel.cd>=0 && finite(panel.profileDrag) && panel.profileDrag*panel.relative<=1.e-6,
                            "Harrier non-finite or active profile drag");
                const auto expected=HA::incidence(panel.chord*panel.relative,panel.normal*panel.relative);
                const auto difference=std::remainder(expected-panel.aoa,360.);
                windRequire(std::abs(difference)<1.e-7,"Harrier exported incidence does not match the force geometry");
                totalForce+=panel.lift+panel.drag; totalMoment+=panel.armMoment+panel.intrinsic;
            }
            for (const auto group : {ForceGroup::GearDrag,ForceGroup::Parasite})
            {
                const auto& extra=test.body.capture.snapshot.components[static_cast<std::size_t>(group)].wrench;
                totalForce+=extra.force;
                totalMoment+=extra.moment;
            }
            windRequire((totalForce-result->aerodynamicForce).Magnitude()<1.e-5 &&
                        (totalMoment-result->aerodynamicMoment).Magnitude()<1.e-4,"Harrier aerodynamic force closure");
            return result;
        };
        const auto neutral=sample(0);
        const auto positive=sample(0,0,0,8);
        const auto negative=sample(0,0,0,-8);
        const auto returned=sample(0);
        int tails=0;
        for (std::size_t i=0;i<neutral->panels.size();++i)
        {
            const auto& n=neutral->panels[i];
            if (n.group!=2 && n.group!=3) continue;
            windRequire((n.normal-returned->panels[i].normal).Magnitude()<1.e-7,"Stabilator neutral-normal return");
            windRequire((positive->panels[i].normal-negative->panels[i].normal).Magnitude()>.2,
                        "Stabilator orientation does not change across its full planform");
            ++tails;
        }
        windRequire(tails>0,"Missing stabilator panels");
        const auto deploy=sample(4,0,25);
        const auto noFlap=sample(4,0,0);
        const auto almost=sample(4,0,.001);
        windRequire((almost->aerodynamicForce-noFlap->aerodynamicForce).Magnitude()<10 &&
                    (deploy->aerodynamicForce-noFlap->aerodynamicForce).Magnitude()>100,"Harrier flap response");
        for (double alpha : {-180.,-140.,-90.,-30.,-3.,0.,3.,30.,90.,140.,180.}) sample(alpha,15,62,0);
        const auto finA=sample(0,-.0001);
        const auto finB=sample(0,.0001);
        for (std::size_t i=0;i<finA->panels.size();++i)
            if (finA->panels[i].group==4)
                windRequire((finA->panels[i].intrinsic-finB->panels[i].intrinsic).Magnitude()<1.,
                            "Fin intrinsic moment discontinuity through zero sideslip");
        const auto difference=[&](double h) {
            const auto low=sample(4-h), high=sample(4+h);
            return (high->aerodynamicMoment.x-low->aerodynamicMoment.x)/(2*h);
        };
        const auto coarse=difference(.25), fine=difference(.05);
        windRequire(std::isfinite(coarse) && std::isfinite(fine) && std::abs(coarse-fine)<.2*std::max(100.,std::abs(fine)),
                    "Harrier longitudinal derivative step sensitivity");
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier conventional test: %s\n",error.what());
        return 1;
    }
}
