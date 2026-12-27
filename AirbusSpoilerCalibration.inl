namespace
{
const char* spoilerModeName(AirbusSpoilers::Mode mode)
{
    switch (mode)
    {
    case AirbusSpoilers::Mode::Left: return "Left";
    case AirbusSpoilers::Mode::Right: return "Right";
    case AirbusSpoilers::Mode::Speedbrake: return "Symmetric";
    case AirbusSpoilers::Mode::GroundDump: return "Ground";
    }
    return "";
}

TrackerAirbusRigidBody& spoilerAirframe(TestAirframe& plane)
{
    return static_cast<TrackerAirbusRigidBody&>(plane.body());
}

void setSpoilerTest(TestAirframe& plane,AirbusSpoilers::Mode mode,double fraction,int group=-1,bool immediate=true)
{
    auto& body=spoilerAirframe(plane);
    for (std::size_t i=0;i<body.spoilerCount();++i)
    {
        const bool left=i<body.spoilerCount()/2;
        const bool active=group>=0 ? std::size_t(group)==i :
            mode==AirbusSpoilers::Mode::Left ? left : mode==AirbusSpoilers::Mode::Right ? !left : true;
        FlightCalibrationAccess::setSpoilerTest(body,i,active ? fraction : 0,immediate);
    }
}

std::unique_ptr<TestAirframe> spoilerTestAircraft(Aircraft aircraft,bool legacy)
{
    auto plane=create(aircraft);
    if (!plane || !plane->ready())
        throw std::runtime_error("Airbus spoiler test geometry could not be initialised.");
    FlightCalibrationAccess::setLegacySpoilerTest(spoilerAirframe(*plane),legacy);
    return plane;
}

double spoilerPressureDrag(const TestAirframe& plane,const Sample& sample)
{
    double result=0;
    const auto along=pathAlong(sample.loads);
    for (const auto& panel : plane.sections())
        result+=panel.spoilerPressureDrag*(panel.flow.Unit()*along);
    return result;
}

constexpr const char* spoilerFixedHeader="aircraft,case_id,test_id,mode,group,fraction,AoA_deg,beta_deg,"
    "standard_p_rad_s,standard_r_rad_s,aileron_deg,status,CL,CD,lift_N,total_drag_N,delta_lift_N,"
    "delta_total_drag_N,spoiler_profile_N,spoiler_profile_CD,delta_total_CD,delta_profile_N,delta_induced_N,delta_control_N,"
    "delta_side_N,delta_pitch_Nm,delta_roll_Nm,delta_yaw_Nm,delta_body_My_Nm,delta_body_Mz_Nm,"
    "delta_wing_left_lift_N,delta_wing_right_lift_N,delta_tail_left_lift_N,delta_tail_right_lift_N,"
    "delta_wing_intrinsic_pitch_Nm,delta_wing_arm_pitch_Nm,tail_left_wake_x,tail_left_wake_y,tail_left_wake_z,"
    "tail_right_wake_x,tail_right_wake_y,tail_right_wake_z,reconcile_force_N,reconcile_moment_Nm,limiter_Nm";

struct SpoilerFixedTables
{
    ValidationTable cases,components,panels,parity,neutral;
    explicit SpoilerFixedTables(const QDir& out) :
        cases(out,"SpoilerFixedStateTests",spoilerFixedHeader),
        components(out,"SpoilerForceBreakdown","aircraft,case_id,test_id,component,Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm,"
                   "delta_Fx_N,delta_Fy_N,delta_Fz_N,delta_Mx_Nm,delta_My_Nm,delta_Mz_Nm,intrinsic_Mx_Nm,"
                   "intrinsic_My_Nm,intrinsic_Mz_Nm,centre_x_m,centre_y_m,centre_z_m"),
        panels(out,"SpoilerPanelContributions","aircraft,case_id,test_id,panel_id,group,angle_deg,span_coverage,spoiler_chord_fraction,"
               "panel_area_m2,affected_wing_area_m2,exposed_spoiler_area_m2,q_Pa,base_CL,delta_CL,final_CL,delta_profile_CD,"
               "delta_induced_N,added_pressure_drag_N,delta_Cm,local_AoA_deg,flow_x,flow_y,flow_z,base_section_lift_N,"
               "final_section_lift_N,delta_force_x_N,delta_force_y_N,delta_force_z_N,delta_arm_Mx_Nm,delta_arm_My_Nm,delta_arm_Mz_Nm"),
        parity(out,"SpoilerMirrorParity","aircraft,case_id,AoA_deg,fraction,left_minus_right_lift_loss_N,"
               "left_minus_right_pressure_N,mirrored_roll_residual_Nm,mirrored_yaw_residual_Nm,"
               "left_minus_right_pitch_Nm,symmetric_roll_increment_Nm,symmetric_yaw_increment_Nm"),
        neutral(out,"SpoilerNeutralReturn","aircraft,case_id,cycle,mode,max_normal_error,max_chord_error,max_point_error_m,"
                "max_AoA_error_deg,delta_Fx_N,delta_Fy_N,delta_Fz_N,delta_Mx_Nm,delta_My_Nm,delta_Mz_Nm,"
                "delta_lift_N,delta_drag_N,status")
    {}
    void finish() { for (auto* table : {&cases,&components,&panels,&parity,&neutral}) table->finish(); }
};

void writeSpoilerFixed(SpoilerFixedTables& tables,TestAirframe& plane,const ValidationCase& test,const QString& id,
    const QString& mode,int group,double fraction,double alpha,const Vector3D& flow,double aileron,
    const Sample& baseline,const std::optional<Sample>& observed,const QString& rejection,
    const PanelIds& ids,bool detail)
{
    const auto name=QString::fromLatin1(profile(test.input.aircraft).name);
    QStringList row{name,test.id,id,mode,group<0 ? QString() : QString::number(group+1)};
    numbers(row,{fraction,alpha,flow.x,flow.y,flow.z,aileron});
    row<<(observed ? "Evaluated" : rejection);
    if (!observed)
    {
        tables.cases.row(row);
        return;
    }
    const auto& s=*observed;
    const auto delta=s.loads.beforeIntegration-baseline.loads.beforeIntegration;
    const double pressure=spoilerPressureDrag(plane,s);
    const auto normal=pathNormal(s.loads);
    const auto loadDelta=[&](ForceGroup component) {
        return (load(s.loads,component).wrench.force-load(baseline.loads,component).wrench.force)*normal;
    };
    const auto& left=load(s.loads,ForceGroup::LeftWing);
    const auto& right=load(s.loads,ForceGroup::RightWing);
    const double intrinsic=left.intrinsicMoment.x+right.intrinsicMoment.x-
        load(baseline.loads,ForceGroup::LeftWing).intrinsicMoment.x-load(baseline.loads,ForceGroup::RightWing).intrinsicMoment.x;
    const double wingPitch=s.point.wingPitchNm[0]+s.point.wingPitchNm[1]-
        baseline.point.wingPitchNm[0]-baseline.point.wingPitchNm[1];
    numbers(row,{s.cl,s.cd,s.point.liftN,s.point.dragN,s.point.liftN-baseline.point.liftN,s.point.dragN-baseline.point.dragN,
        pressure,pressure/(s.loads.dynamicPressure*profile(test.input.aircraft).referenceArea),s.cd-baseline.cd,
        s.profileDrag-baseline.profileDrag,s.inducedDrag-baseline.inducedDrag,s.controlDrag-baseline.controlDrag,
        delta.force.x,delta.moment.x,-delta.moment.z,-delta.moment.y,delta.moment.y,delta.moment.z,
        loadDelta(ForceGroup::LeftWing),loadDelta(ForceGroup::RightWing),loadDelta(ForceGroup::LeftTail),loadDelta(ForceGroup::RightTail),
        intrinsic,wingPitch-intrinsic});
    for (const auto tail : {ForceGroup::LeftTail,ForceGroup::RightTail})
    {
        const auto& t=load(s.loads,tail);
        vectorFields(row,t.area>0 ? t.wakeSum/t.area : Vector3D{});
    }
    numbers(row,{s.loads.residual.force.Magnitude(),s.loads.residual.moment.Magnitude(),s.loads.integrationAdjustment.moment.Magnitude()});
    tables.cases.row(row);
    if (!detail)
        return;
    for (std::size_t i=0;i<forceGroupNames.size();++i)
    {
        const auto& current=s.loads.components[i];
        const auto change=current.wrench-baseline.loads.components[i].wrench;
        QStringList part{name,test.id,id,QString::fromLatin1(forceGroupNames[i])};
        vectorFields(part,current.wrench.force); vectorFields(part,current.wrench.moment);
        vectorFields(part,change.force); vectorFields(part,change.moment); vectorFields(part,current.intrinsicMoment);
        vectorFields(part,current.positionWeight>0 ? current.positionSum/current.positionWeight : Vector3D{});
        tables.components.row(part);
    }
    for (const auto& p : plane.sections())
    {
        const auto panelId=ids.find(p.panel);
        if (panelId==ids.end()) continue;
        const auto flowUnit=p.flow.Unit();
        const auto liftDir=((-flowUnit ^ p.panel->getNormal().toDouble()) ^ -flowUnit);
        const double area=p.panel->getArea(),qA=p.pressure*area;
        for (const auto& binding : p.panel->spoilerBindings())
        {
            const auto increment=p.panel->spoilerIncrement(binding,p.unspoiledCl);
            if (increment.liftLoss==0 && increment.profileCd==0) continue;
            const double weight=(p.unspoiledCl-p.cl)>0 ? increment.liftLoss/(p.unspoiledCl-p.cl) :
                p.spoilerPressureDrag>0 ? qA*increment.profileCd/p.spoilerPressureDrag : 0;
            const double induced=(p.inducedDrag-p.unspoiledInducedDrag)*weight;
            const auto change=-qA*increment.liftLoss*liftDir-(qA*increment.profileCd+induced)*flowUnit;
            const auto arm=p.panel->getContactPoint()-s.loads.cg;
            QStringList panel{name,test.id,id,panelId->second[2],QString::number(binding.group+1)};
            numbers(panel,{-binding.surface->getDeflection(),binding.spanFraction,binding.chordFraction,area,
                area*binding.spanFraction*std::clamp(spoilerAirframe(plane).spoilerModel().affectedChord-(binding.chordStation-.65),.15,.90),
                area*binding.spanFraction*binding.chordFraction,p.pressure,p.unspoiledCl,-increment.liftLoss,p.cl,
                increment.profileCd,induced,qA*increment.profileCd,0,p.aoa,p.flow.x,p.flow.y,p.flow.z,
                qA*p.unspoiledCl*liftDir.Magnitude(),p.lift});
            vectorFields(panel,change);
            vectorFields(panel,arm^change);
            tables.panels.row(panel);
        }
    }
}

void spoilerFixedTests(const QDir& out,bool legacy)
{
    SpoilerFixedTables tables(out);
    for (const auto aircraft : {Aircraft::A320,Aircraft::A380})
        for (const auto& test : lateralReferences(aircraft))
        {
            const auto c=*conditionFor(test.input);
            auto plane=spoilerTestAircraft(aircraft,legacy);
            Evaluation eval(aircraft,*plane);
            const auto trim=measureTrim(eval,test,c);
            if (!trim.sample) continue;
            const auto point=trim.sample->point;
            const auto controls=solutionControls(aircraft,point);
            auto ids=inspectA380Panels(*plane,nullptr);
            auto sample=[&](double alpha,const Vector3D& flow,double aileron=0.) {
                auto pose=point;
                pose.aoaDeg=alpha;
                pose.pitchDeg=alpha+c.flightPathDeg;
                plane->captureSections(true);
                return lateralSample(eval,c,pose,controls,flow,aileron);
            };
            const auto name=QString::fromLatin1(profile(aircraft).name);
            using Mode=AirbusSpoilers::Mode;
            for (const double a : {-4.,0.,point.aoaDeg,trim.peakAngle.value_or(12.)})
            {
                setSpoilerTest(*plane,Mode::Speedbrake,0);
                const auto reference=sample(a,{});
                if (!reference) continue;
                for (const double fraction : {0.,.1,.25,.5,.75,1.})
                {
                    std::array<std::optional<Sample>,3> comparison;
                    const std::array modes{Mode::Left,Mode::Right,Mode::Speedbrake};
                    for (std::size_t i=0;i<modes.size();++i)
                    {
                        const auto mode=modes[i];
                        setSpoilerTest(*plane,mode,fraction);
                        comparison[i]=sample(a,{});
                        const auto id=QStringLiteral("A%1_%2_%3").arg(a,0,'g',8).arg(spoilerModeName(mode)).arg(fraction);
                        writeSpoilerFixed(tables,*plane,test,id,spoilerModeName(mode),-1,fraction,a,{},0,*reference,
                                          comparison[i],eval.rejection,ids,a==point.aoaDeg || fraction==1);
                    }
                    if (comparison[0] && comparison[1] && comparison[2])
                    {
                        const auto l=comparison[0]->loads.beforeIntegration-reference->loads.beforeIntegration;
                        const auto r=comparison[1]->loads.beforeIntegration-reference->loads.beforeIntegration;
                        const auto sym=comparison[2]->loads.beforeIntegration-reference->loads.beforeIntegration;
                        // Re-evaluate the two sides so their direct profile work is available.
                        setSpoilerTest(*plane,Mode::Left,fraction);
                        sample(a,{});
                        const double pressureLeft=spoilerPressureDrag(*plane,*comparison[0]);
                        setSpoilerTest(*plane,Mode::Right,fraction);
                        sample(a,{});
                        const double pressureRight=spoilerPressureDrag(*plane,*comparison[1]);
                        QStringList row{name,test.id};
                        numbers(row,{a,fraction,comparison[0]->point.liftN-comparison[1]->point.liftN,
                            pressureLeft-pressureRight,-l.moment.z-r.moment.z,-l.moment.y-r.moment.y,
                            l.moment.x-r.moment.x,-sym.moment.z,-sym.moment.y});
                        tables.parity.row(row);
                    }
                }
            }
            const double alpha=point.aoaDeg;
            for (const int direction : {-1,1})
                for (double angle : {12.5,25.})
                {
                    setSpoilerTest(*plane,Mode::Speedbrake,0);
                    const auto reference=sample(alpha,{});
                    if (!reference) continue;
                    const auto mode=direction>0 ? Mode::Right : Mode::Left;
                    for (double fraction : {0.,.25,.5,.75,1.})
                    {
                        setSpoilerTest(*plane,mode,fraction);
                        const auto observed=sample(alpha,{},angle*direction);
                        writeSpoilerFixed(tables,*plane,test,QStringLiteral("Combined_%1_%2").arg(angle*direction).arg(fraction),
                            "Combined",-1,fraction,alpha,{},angle*direction,*reference,observed,eval.rejection,ids,true);
                    }
                }
            setSpoilerTest(*plane,Mode::Speedbrake,0);
            const auto reference=sample(alpha,{});
            if (!reference) continue;
            for (std::size_t group=0;group<spoilerAirframe(*plane).spoilerCount();++group)
            {
                setSpoilerTest(*plane,Mode::Left,1,int(group));
                const auto observed=sample(alpha,{});
                writeSpoilerFixed(tables,*plane,test,QStringLiteral("Group_%1").arg(group+1),"Group",int(group),1,
                    alpha,{},0,*reference,observed,eval.rejection,ids,true);
            }
            setSpoilerTest(*plane,Mode::Speedbrake,0);
            const auto initial=sample(alpha,{});
            if (!initial) continue;
            const auto panels=captureA320ControlPanels(*plane);
            for (int cycle=0;cycle<6;++cycle)
            {
                const Mode mode=cycle%3==0 ? Mode::Left : cycle%3==1 ? Mode::Right : Mode::Speedbrake;
                setSpoilerTest(*plane,mode,cycle<3 ? .35 : 1);
                sample(alpha,{},cycle%2 ? 12.5 : -12.5);
                setSpoilerTest(*plane,Mode::Speedbrake,0);
                const auto returned=sample(alpha,{});
                if (!returned) continue;
                const auto after=captureA320ControlPanels(*plane);
                double normal=0,chord=0,pointError=0,aoa=0;
                for (const auto& [panel,b] : panels)
                {
                    const auto& r=after.at(panel);
                    normal=std::max(normal,(r.normal-b.normal).Magnitude());
                    chord=std::max(chord,(r.chord-b.chord).Magnitude());
                    pointError=std::max(pointError,(r.point-b.point).Magnitude());
                    aoa=std::max(aoa,std::abs(r.aoa-b.aoa));
                }
                const auto delta=returned->loads.beforeIntegration-initial->loads.beforeIntegration;
                QStringList row{name,test.id,QString::number(cycle+1),QString::fromLatin1(spoilerModeName(mode))};
                numbers(row,{normal,chord,pointError,aoa});
                vectorFields(row,delta.force); vectorFields(row,delta.moment);
                numbers(row,{returned->point.liftN-initial->point.liftN,returned->point.dragN-initial->point.dragN});
                const bool passed=normal<1e-6 && chord<1e-6 && pointError<1e-6 && aoa<1e-5 &&
                    delta.force.Magnitude()<.01 && delta.moment.Magnitude()<.01;
                row<<(passed ? "Pass" : "Difference");
                tables.neutral.row(row);
            }
        }
    tables.finish();
}

void spoilerTrimAndDerivatives(const QDir& out,bool legacy)
{
    using Mode=AirbusSpoilers::Mode;
    ValidationTable trimTable(out,"SpeedbrakeTrimResults","aircraft,case_id,candidate,fraction,trim_status,fixed_delta_lift_N,"
        "fixed_delta_drag_N,added_profile_N,fixed_delta_induced_N,fixed_delta_pitch_Nm,fixed_delta_roll_Nm,"
        "matched_lift_status,matched_aoa_deg,matched_lift_N,matched_drag_N,matched_delta_drag_N,"
        "trim_lift_N,trim_drag_N,trim_L_D,trim_aoa_deg,trim_pitch_deg,stabiliser_deg,throttle_pct,N1_engine1_pct,"
        "required_thrust_N,settled_idle_margin_N,maximum_thrust_margin_N,remaining_sampled_lift_angle_deg,"
        "left_tail_lift_N,right_tail_lift_N,lift_loss_gain,pressure_drag_gain,affected_chord,angle_exponent");
    ValidationTable candidates(out,"SpoilerCandidateComparison","aircraft,case_id,candidate,fraction,trim_status,fixed_delta_lift_N,"
        "fixed_delta_drag_N,added_profile_N,fixed_delta_induced_N,fixed_delta_pitch_Nm,fixed_delta_roll_Nm,"
        "matched_lift_status,matched_aoa_deg,matched_lift_N,matched_drag_N,matched_delta_drag_N,"
        "trim_lift_N,trim_drag_N,trim_L_D,trim_aoa_deg,trim_pitch_deg,stabiliser_deg,throttle_pct,N1_engine1_pct,"
        "required_thrust_N,settled_idle_margin_N,maximum_thrust_margin_N,remaining_sampled_lift_angle_deg,"
        "left_tail_lift_N,right_tail_lift_N,lift_loss_gain,pressure_drag_gain,affected_chord,angle_exponent");
    ValidationTable derivatives(out,"SpoilerStabilityDerivatives","aircraft,case_id,deployment,fraction,variable,step,delta_CY_per_unit,"
        "delta_Cl_per_unit,delta_Cn_per_unit,status");
    ValidationTable polars(out,"SpoilerPolarComparison","aircraft,case_id,fraction,body_AoA_deg,CL,CD,Cm,pressure_N,induced_N,status");
    for (const auto aircraft : {Aircraft::A320,Aircraft::A380})
        for (const auto& test : lateralReferences(aircraft))
        {
            const auto c=*conditionFor(test.input);
            auto plane=spoilerTestAircraft(aircraft,legacy);
            Evaluation eval(aircraft,*plane);
            const auto original=spoilerAirframe(*plane).spoilerModel();
            const auto baseline=measureTrim(eval,test,c);
            if (!baseline.sample) continue;
            const auto point=baseline.sample->point;
            const auto controls=solutionControls(aircraft,point);
            const auto name=QString::fromLatin1(profile(aircraft).name);
            const auto sample=[&](double alpha,const Vector3D& flow) {
                auto pose=point;
                pose.aoaDeg=alpha;
                pose.pitchDeg=alpha+c.flightPathDeg;
                return lateralSample(eval,c,pose,controls,flow);
            };
            for (const auto& candidate : {QStringLiteral("Provisional"),QStringLiteral("Lower loss and pressure"),
                                          QStringLiteral("Higher loss and pressure"),QStringLiteral("Shorter affected chord"),
                                          QStringLiteral("Delayed angular response")})
            {
                auto model=original;
                if (candidate=="Lower loss and pressure") { model.liftLoss*=.8; model.pressureDrag*=.8; }
                if (candidate=="Higher loss and pressure") { model.liftLoss*=1.2; model.pressureDrag*=1.2; }
                if (candidate=="Shorter affected chord") model.affectedChord-=.12;
                if (candidate=="Delayed angular response") model.angleExponent+=.45;
                FlightCalibrationAccess::setSpoilerParameters(spoilerAirframe(*plane),model);
                const auto fractions=candidate=="Provisional" ? std::vector<double>{0,.25,.5,.75,1} : std::vector<double>{.5,1};
                for (const double fraction : fractions)
                {
                    setSpoilerTest(*plane,Mode::Speedbrake,fraction);
                    plane->captureSections(true);
                    const auto fixed=sample(point.aoaDeg,{});
                    const double pressure=fixed ? spoilerPressureDrag(*plane,*fixed) : missing;
                    plane->captureSections(false);
                    double lo=-7,hi=baseline.peakAngle.value_or(14.);
                    auto lower=sample(lo,{}),upper=sample(hi,{});
                    std::optional<Sample> matched;
                    const double target=baseline.sample->point.liftN;
                    if (lower && upper && lower->point.liftN<=target && upper->point.liftN>=target)
                        for (int i=0;i<32;++i)
                        {
                            auto probe=sample((lo+hi)*.5,{});
                            if (!probe) break;
                            if (probe->point.liftN<target) lo=probe->point.aoaDeg;
                            else hi=probe->point.aoaDeg;
                            matched=std::move(probe);
                        }
                    const auto trim=measureTrim(eval,test,c);
                    QStringList row{name,test.id,candidate,decimal(fraction),trim.status};
                    numbers(row,{fixed ? fixed->point.liftN-target : missing,
                        fixed ? fixed->point.dragN-baseline.sample->point.dragN : missing,pressure,
                        fixed ? fixed->inducedDrag-baseline.sample->inducedDrag : missing,
                        fixed ? fixed->point.pitchNm-point.pitchNm : missing,
                        fixed ? -(fixed->loads.beforeIntegration.moment.z-baseline.sample->loads.beforeIntegration.moment.z) : missing});
                    row<<(matched ? "Matched" : "Lift target outside sampled bracket");
                    if (matched)
                        numbers(row,{matched->point.aoaDeg,matched->point.liftN,matched->point.dragN,
                            matched->point.dragN-baseline.sample->point.dragN});
                    else for (int i=0;i<4;++i) row<<QString();
                    if (trim.sample)
                    {
                        const auto& s=*trim.sample;
                        const auto n=pathNormal(s.loads),along=pathAlong(s.loads);
                        numbers(row,{s.point.liftN,s.point.dragN,s.point.liftN/s.point.dragN,s.point.aoaDeg,s.point.pitchDeg,
                            s.point.trimDeg,s.point.throttlePercent,s.engines[0].n1.value_or(missing),s.point.thrustN,
                            trim.idle ? (propulsion(s.loads)-propulsion(trim.idle->loads))*along : missing,
                            trim.maximum ? (propulsion(trim.maximum->loads)-propulsion(s.loads))*along : missing,
                            trim.peakAngle ? *trim.peakAngle-s.point.aoaDeg : missing,
                            load(s.loads,ForceGroup::LeftTail).wrench.force*n,load(s.loads,ForceGroup::RightTail).wrench.force*n});
                    }
                    else for (int i=0;i<13;++i) row<<QString();
                    numbers(row,{model.liftLoss,model.pressureDrag,model.affectedChord,model.angleExponent});
                    (candidate=="Provisional" ? trimTable : candidates).row(row);
                }
            }
            FlightCalibrationAccess::setSpoilerParameters(spoilerAirframe(*plane),original);
            for (const auto mode : {Mode::Speedbrake,Mode::Right})
                for (const double fraction : {0.,.5})
                {
                    setSpoilerTest(*plane,mode,fraction);
                    for (const QString variable : {"Beta","Roll rate","Yaw rate","Spoiler command"})
                    {
                        if (variable=="Spoiler command" && fraction==0) continue;
                        const bool rate=variable.endsWith("rate");
                        const double step=variable=="Spoiler command" ? .05 : .5;
                        const auto probe=[&](double sign) {
                            const double x=sign*step;
                            if (variable=="Spoiler command") setSpoilerTest(*plane,mode,fraction+x);
                            return sample(point.aoaDeg,{variable=="Beta" ? x : 0,variable=="Roll rate" ? x*radians : 0,
                                variable=="Yaw rate" ? x*radians : 0});
                        };
                        const auto a=probe(-1),b=probe(1);
                        const double unit=variable=="Spoiler command" ? 1 :
                            radians*(rate ? lateralSpan(aircraft)/(2*c.tasMps) : 1);
                        QStringList row{name,test.id,QString::fromLatin1(spoilerModeName(mode)),decimal(fraction),variable,decimal(step)};
                        if (a && b)
                            vectorFields(row,(lateralCoefficients(*b,aircraft)-lateralCoefficients(*a,aircraft))/(2*step*unit));
                        else for (int i=0;i<3;++i) row<<QString();
                        row<<(a && b ? "Evaluated" : "Unavailable");
                        derivatives.row(row);
                    }
                }
            for (double fraction : {0.,.5,1.})
            {
                setSpoilerTest(*plane,Mode::Speedbrake,fraction);
                plane->captureSections(true);
                for (int i=0;i<=44;++i)
                {
                    const double a=-6+.5*i;
                    const auto s=sample(a,{});
                    QStringList row{name,test.id,decimal(fraction),decimal(a)};
                    if (s) numbers(row,{s->cl,s->cd,s->cm,spoilerPressureDrag(*plane,*s),s->inducedDrag});
                    else for (int j=0;j<5;++j) row<<QString();
                    row<<(s ? "Evaluated" : eval.rejection);
                    polars.row(row);
                }
            }
        }
    for (auto* table : {&trimTable,&candidates,&derivatives,&polars})
        table->finish();
}

struct SpoilerMotion
{
    QString name;
    double fraction=0,aileron=0;
    bool idle=false,ground=false;
    double groundSpeedKt=0,groundPitch=0;
};

std::vector<AeroWheelSpringForceGenerator*> spoilerWheels(JSONRigidBody& body)
{
    std::vector<AeroWheelSpringForceGenerator*> wheels;
    for (auto& [name,force] : body.forceGeneratorMap())
        if (auto* wheel=dynamic_cast<AeroWheelSpringForceGenerator*>(force))
            wheels.push_back(wheel);
    return wheels;
}

void spoilerMotion(const QDir& telemetry,ValidationTable& summary,ValidationTable& wheelsTable,
                   const ValidationCase& test,const SpoilerMotion& motion,bool legacy)
{
    using Mode=AirbusSpoilers::Mode;
    const auto name=QString::fromLatin1(profile(test.input.aircraft).name);
    const QString id=test.id+"_"+motion.name;
    auto plane=spoilerTestAircraft(test.input.aircraft,legacy);
    auto& aircraft=spoilerAirframe(*plane);
    Evaluation eval(test.input.aircraft,*plane);
    auto c=*conditionFor(test.input);
    if (test.input.test==A320TrimCase::Approach && !motion.ground)
    {
        auto high=test.input;
        high.altitudeFt=5000;
        c=*conditionFor(high);
    }
    const auto trim=measureTrim(eval,test,c);
    if (!trim.sample || (!motion.ground && trim.status!="Converged"))
    {
        summary.row({name,test.id,id,motion.name,trim.status});
        return;
    }
    auto pose=trim.sample->point;
    auto controls=solutionControls(test.input.aircraft,pose);
    auto wheels=spoilerWheels(aircraft);
    if (motion.ground)
    {
        c.gearDown=true;
        c.tasMps=motion.groundSpeedKt*knot;
        c.flightPathDeg=0;
        pose.pitchDeg=pose.aoaDeg=motion.groundPitch;
        pose.throttlePercent=0;
        c.altitudeM=0;
    }
    aircraft.reset();
    setPose(aircraft,c,pose,GPSLocation(testOrigin,c.altitudeM),0,{},{});
    if (!plane->configure(c,pose.throttlePercent))
    {
        summary.row({name,test.id,id,motion.name,"Initialisation failed"});
        return;
    }
    plane->applyControls(controls,true);
    if (motion.ground)
    {
        double minClearance=0;
        for (auto* wheel : wheels)
        {
            const auto point=wheel->spring().equilibriumContactPosition(wheel->getContactPoint());
            const GPSLocation position(aircraft.toNonLocalTranslateFrame(point));
            minClearance=std::min(minClearance,double(position._height));
        }
        setPose(aircraft,c,pose,GPSLocation(testOrigin,-minClearance+.03),0,{},{});
    }
    QString header="aircraft,case_id,test_id,mode,time_s,ground_contact_count,max_target_deg,max_actual_deg,"
        "IAS_kt,TAS_kt,altitude_m,vertical_mps,gamma_deg,pitch_deg,bank_deg,heading_deg,beta_deg,pitch_rate_rad_s,"
        "p_rad_s,r_rad_s,stabiliser_deg,aileron_left_deg,aileron_right_deg,lift_N,drag_N,profile_N,induced_N,spoiler_pressure_N,"
        "wing_left_lift_N,wing_right_lift_N,pitch_Nm,roll_Nm,yaw_Nm,thrust_N,limiter_Nm,energy_J_kg,drag_power_W,"
        "total_wheel_normal_N,ground_braking_N,wheel_contacts,distance_m";
    for (std::size_t i=0;i<aircraft.spoilerCount();++i)
        header+=QStringLiteral(",spoiler_%1_target_deg,spoiler_%1_actual_deg").arg(i+1);
    ValidationTable table(telemetry,id,header.toLatin1().constData());
    double energy0=missing,energyEnd=missing,peakRoll=0,peakBank=0,maxAngle=0,distance=0,last=0,
        maxForceDelta=0,oldPressure=0,peakLoad=0,meanLoad=0,meanLift=0,meanDrag=0,peakLimiter=0;
    int loadedSteps=0;
    QString status="Completed";
    const int duration=motion.aileron!=0 ? 4 : motion.ground ? 14 : motion.idle ? 45 : 26;
    const Mode mode=motion.aileron>0 ? Mode::Right : motion.aileron<0 ? Mode::Left : Mode::Speedbrake;
    for (int step=0;step<=duration*validationHz;++step)
    {
        const double t=step*validationDt;
        if (motion.idle && step==1) aircraft.setPower(0);
        if (motion.aileron!=0 && step>=validationHz/2) controls.aileron=motion.aileron;
        double request=0;
        if (motion.aileron!=0) request=t>=.5 ? motion.fraction : 0;
        else if (motion.name=="Reversal") request=t>=2 && t<2.55 ? 1 : t>=2.8 && t<10 ? .65 : 0;
        else request=t>=2 && (motion.ground || motion.idle || t<14) ? motion.fraction : 0;
        if (!motion.ground || aircraft.spoilerTarget(0)>0 ||
            std::any_of(wheels.begin(),wheels.end(),[](auto* w){return w->spring().isGroundContact();}))
            setSpoilerTest(*plane,mode,request,-1,false);
        plane->applyControls(controls,false);
        plane->captureSections(true);
        plane->step(step ? validationDt : 0);
        const auto s=eval.assemble(pose);
        if (!finite(s.loads.beforeIntegration.force) || !finite(s.loads.beforeIntegration.moment) ||
            !std::isfinite(s.loads.tas) || !std::isfinite(s.loads.altitude))
        {
            status="Non-finite state guard";
            break;
        }
        if ((!motion.ground && s.loads.altitude<30) || (motion.ground && s.loads.altitude < -2) ||
            std::abs(s.loads.attitudeDeg.y)>65 || s.loads.mach>=1)
        {
            status="Contact, altitude, bank or Mach guard";
            break;
        }
        last=t;
        const auto normal=pathNormal(s.loads),along=pathAlong(s.loads);
        const auto groundUp=aircraft.toLocalFrame(QVRotate(aircraft.getQGps(),Vector3D(0,1,0)));
        double wheelLoad=0;
        int contacts=0;
        std::vector<double> tyreLoads;
        if (motion.ground)
            for (auto* wheel : wheels)
            {
                const bool contact=wheel->spring().isGroundContact();
                const double force=contact ? std::max(0.,wheel->spring().getBodyForce()*groundUp) : 0;
                tyreLoads.push_back(force);
                contacts+=contact;
                wheelLoad+=force;
            }
        if (motion.ground && t>=3 && contacts)
        {
            ++loadedSteps;
            meanLoad+=wheelLoad;
            meanLift+=s.point.liftN;
            meanDrag+=s.point.dragN;
        }
        maxAngle=std::max(maxAngle,aircraft.spoilerAngle(0));
        double target=0,actual=0;
        for (std::size_t i=0;i<aircraft.spoilerCount();++i)
        {
            actual=std::max(actual,aircraft.spoilerAngle(i));
            target=std::max(target,aircraft.spoilerTarget(i));
        }
        maxAngle=std::max(maxAngle,actual);
        const double pressure=spoilerPressureDrag(*plane,s);
        maxForceDelta=std::max(maxForceDelta,std::abs(pressure-oldPressure));
        oldPressure=pressure;
        peakRoll=std::max(peakRoll,std::abs(s.loads.rates.z));
        peakBank=std::max(peakBank,std::abs(s.loads.attitudeDeg.y));
        peakLoad=std::max(peakLoad,wheelLoad);
        peakLimiter=std::max(peakLimiter,s.loads.integrationAdjustment.moment.Magnitude());
        if (step) distance+=s.loads.groundSpeed*validationDt;
        energyEnd=gravity*s.loads.altitude+.5*s.loads.tas*s.loads.tas;
        if (!step) energy0=energyEnd;
        if (step%3) continue;
        QStringList row{name,test.id,id,motion.name};
        numbers(row,{t,double(contacts),target,actual,s.loads.ias/knot,s.loads.tas/knot,s.loads.altitude,
            s.loads.verticalSpeedMps,s.loads.flightPathDeg,s.loads.attitudeDeg.x,s.loads.attitudeDeg.y,
            s.loads.attitudeDeg.z,s.loads.sideslip,s.loads.rates.x,-s.loads.rates.z,-s.loads.rates.y,s.loads.trimLeft,
            plane->surfaces().aileronL->getDeflection(),plane->surfaces().aileronR->getDeflection(),s.point.liftN,
            s.point.dragN,s.profileDrag,s.inducedDrag,pressure,load(s.loads,ForceGroup::LeftWing).wrench.force*normal,
            load(s.loads,ForceGroup::RightWing).wrench.force*normal,s.loads.total.moment.x,-s.loads.total.moment.z,
            -s.loads.total.moment.y,s.point.thrustN,s.loads.integrationAdjustment.moment.Magnitude(),energyEnd,
            s.point.dragN*s.loads.tas,wheelLoad,-load(s.loads,ForceGroup::Ground).wrench.force*along,double(contacts),distance});
        for (std::size_t i=0;i<aircraft.spoilerCount();++i)
            numbers(row,{aircraft.spoilerTarget(i),aircraft.spoilerAngle(i)});
        table.row(row);
        if (motion.ground)
            for (std::size_t i=0;i<tyreLoads.size();++i)
            {
                QStringList wheelRow{name,id,decimal(t),QString::number(i+1)};
                numbers(wheelRow,{tyreLoads[i],wheels[i]->spring().getHeightData().Height(),wheels[i]->spring().getWheelSpeed()});
                wheelsTable.row(wheelRow);
            }
    }
    table.finish();
    if (motion.ground && loadedSteps==0 && status=="Completed") status="No resolved contact after deployment";
    QStringList row{name,test.id,id,motion.name,status};
    numbers(row,{motion.fraction,motion.aileron,motion.groundSpeedKt,motion.groundPitch,last,maxAngle,peakRoll/radians,
        peakBank,energyEnd-energy0,distance,maxForceDelta,peakLoad,loadedSteps ? meanLoad/loadedSteps : missing,
        loadedSteps ? meanLift/loadedSteps : missing,loadedSteps ? meanDrag/loadedSteps : missing,peakLimiter,double(loadedSteps)});
    summary.row(row);
}

void spoilerMotions(const QDir& out,bool legacy)
{
    const auto path=out.filePath("Telemetry");
    if (!QDir().mkdir(path)) throw std::runtime_error("Could not create spoiler telemetry directory.");
    ValidationTable summary(out,"SpoilerDynamicSummary","aircraft,case_id,test_id,mode,status,command_fraction,aileron_deg,"
        "initial_ground_kt,initial_ground_pitch_deg,duration_s,max_spoiler_deg,peak_roll_deg_s,peak_bank_deg,"
        "delta_energy_J_kg,distance_m,max_single_step_spoiler_pressure_delta_N,peak_wheel_normal_N,mean_loaded_wheel_normal_N,"
        "mean_loaded_lift_N,mean_loaded_drag_N,max_limiter_Nm,loaded_steps");
    ValidationTable wheels(out,"GroundWheelLoadComparison","aircraft,test_id,time_s,wheel_index,normal_load_N,clearance_m,wheel_speed");
    for (const auto aircraft : {Aircraft::A320,Aircraft::A380})
    {
        const auto refs=lateralReferences(aircraft);
        for (const auto& test : refs)
        {
            if (test.id.endsWith("_BASE_A") || test.id.endsWith("_ROLL_LOW"))
                for (const auto& motion : {SpoilerMotion{"Retracted"},SpoilerMotion{"HalfSpeedbrake",.5},
                                           SpoilerMotion{"FullSpeedbrake",1},SpoilerMotion{"Reversal",1}})
                    spoilerMotion(QDir(path),summary,wheels,test,motion,legacy);
            if (test.id.endsWith("_BASE_A") || test.id.endsWith("_BASE_C"))
            {
                for (const double fraction : {0.,.25,.5,.75})
                    for (const double command : {-25.,25.})
                        spoilerMotion(QDir(path),summary,wheels,test,
                            {QStringLiteral("Assist_%1_%2").arg(command).arg(fraction),fraction,command},legacy);
                for (const double fraction : {0.,.5,1.})
                    spoilerMotion(QDir(path),summary,wheels,test,
                        {QStringLiteral("Idle_%1").arg(fraction),fraction,0,true},legacy);
            }
            if (test.id.endsWith("_BASE_C"))
                for (const double speed : {45.,80.,115.})
                    for (const double pitch : {0.,2.})
                        for (const double fraction : {0.,.5,1.})
                            spoilerMotion(QDir(path),summary,wheels,test,
                                {QStringLiteral("Ground_%1_%2_%3").arg(speed).arg(pitch).arg(fraction),
                                 fraction,0,false,true,speed,pitch},legacy);
        }
    }
    summary.finish();
    wheels.finish();
}

void spoilerReplayCompatibility(const QDir& out)
{
    ValidationTable table(out,"SpoilerReplayCompatibility","aircraft,version,payload_bytes,accepted,loaded,seek_ok");
    for (const auto type : {Aircraft::A320,Aircraft::A380})
    {
        const auto model=QString::fromLatin1(profile(type).name);
        const auto file=qEnvironmentVariable(type==Aircraft::A320 ?
            "FLIGHTSIM_SPOILER_EXISTING_A320_BIN" : "FLIGHTSIM_SPOILER_EXISTING_A380_BIN");
        if (file.isEmpty()) continue;
        const auto info=DataRecorder::inspect(file);
        auto plane=create(type);
        auto& reader=plane->body().getFlightRecorder();
        const bool accepted=info && reader.accepts(*info);
        const bool loaded=accepted && reader.load(file.toStdString());
        const bool sought=loaded && reader.seek(info->duration);
        QStringList row{model};
        numbers(row,{info ? double(info->version) : missing,info ? double(info->payloadBytes) : missing,
            double(accepted),double(loaded),double(sought)});
        table.row(row);
        if (!sought)
            throw std::runtime_error("An accepted Airbus native replay failed to load and seek.");
    }
    table.finish();
}

void spoilerEvaluationCost(const QDir& out)
{
    ValidationTable table(out,"SpoilerEvaluationCost",
        "aircraft,model,fraction,aero_panel_count,bound_panel_count,binding_count,body_force_generators,"
        "binding_storage_bytes,new_actuator_object_bytes,median_us,p95_us,p99_us");
    for (const auto aircraft : {Aircraft::A320,Aircraft::A380})
        for (const bool legacy : {true,false})
        {
            auto plane=spoilerTestAircraft(aircraft,legacy);
            auto& body=spoilerAirframe(*plane);
            const auto test=lateralReferences(aircraft).front();
            const auto condition=*conditionFor(test.input);
            Evaluation eval(aircraft,*plane);
            const auto trim=measureTrim(eval,test,condition);
            if (!trim.sample || !plane->configure(condition,trim.sample->point.throttlePercent))
                continue;
            const auto pose=trim.sample->point;
            plane->applyControls(solutionControls(aircraft,pose),true);
            plane->captureSections(false);
            const auto ids=inspectA380Panels(*plane,nullptr);
            std::size_t bound=0,bindings=0,storage=0;
            for (const auto& [panel,id] : ids)
            {
                const auto& panelBindings=panel->spoilerBindings();
                bound+=!panelBindings.empty();
                bindings+=panelBindings.size();
                storage+=sizeof(panelBindings)+panelBindings.capacity()*sizeof(AeroSectionSubElementForceGenerator::SpoilerBinding);
            }
            for (const double fraction : {0.,.5})
            {
                setSpoilerTest(*plane,AirbusSpoilers::Mode::Speedbrake,fraction);
                std::array<double,200> times{};
                using Clock=std::chrono::steady_clock;
                for (int sample=-20;sample<int(times.size());++sample)
                {
                    setPose(body,condition,pose,GPSLocation(testOrigin,condition.altitudeM),0,{},{});
                    const auto start=Clock::now();
                    plane->step(0);
                    if (sample>=0)
                        times[sample]=std::chrono::duration<double,std::micro>(Clock::now()-start).count();
                }
                std::sort(times.begin(),times.end());
                QStringList row{QString::fromLatin1(profile(aircraft).name),legacy ? "Legacy force path" : "Revised force path"};
                const auto actuatorBytes=aircraft==Aircraft::A380 ? body.spoilerCount()*sizeof(AeroControlSurface) : 0;
                numbers(row,{fraction,double(ids.size()),double(bound),double(bindings),
                    double(body.forceGeneratorMap().size()),double(storage),double(actuatorBytes),
                    times[99],times[189],times[197]});
                table.row(row);
            }
        }
    table.finish();
}
}

int FlightCalibration::runAirbusSpoilerBatch(const QString& directory,bool legacy)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new spoiler calibration output directory is required.");
        const QDir out(directory);
        spoilerReplayCompatibility(out);
        spoilerFixedTests(out,legacy);
        spoilerTrimAndDerivatives(out,legacy);
        spoilerMotions(out,legacy);
        if (!legacy)
            spoilerEvaluationCost(out);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Airbus spoiler calibration: %s\n",error.what());
        return 2;
    }
}
