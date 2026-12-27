#include <map>

namespace
{
using CleanStage = A380CleanAerodynamics::Stage;
constexpr std::array<const char*,5> cleanStageNames{"A_Original","B_Tabulated","C_FiniteWing","D_BoundedMach","F_Final"};
constexpr std::array<CleanStage,5> cleanStages{CleanStage::Original,CleanStage::Tabulated,CleanStage::FiniteWing,
                                               CleanStage::BoundedMach,CleanStage::Final};

using PanelIds = std::map<const AeroSectionSubElementForceGenerator*, QStringList>;

PanelIds inspectA380Panels(const TestAirframe& aircraft, ValidationTable* report)
{
    PanelIds ids;
    const auto geometry=aircraft.geometry();
    for (std::size_t side=0;side<geometry.size();++side)
    {
        const auto* wing=geometry[side];
        for (std::size_t section=0;section<wing->size();++section)
        {
            const auto* segment=wing->element(section);
            for (std::size_t strip=0;strip<segment->size();++strip)
            {
                const auto* element=segment->element(strip);
                const auto surface=QString::fromLatin1(forceGroupNames[side]);
                const auto id=QStringLiteral("%1_%2_%3").arg(surface).arg(section+1).arg(strip+1);
                for (std::size_t index=0;index<element->size();++index)
                {
                    const auto* p=element->element(index);
                    const QString panel=id+QStringLiteral("_%1").arg(index+1);
                    ids.emplace(p,QStringList{surface,id,panel});
                    if (!report) continue;
                    const auto n=p->getNormal().toDouble();
                    const auto centre1=((*p)[0]+(*p)[3]).toDouble()*.5;
                    const auto centre2=((*p)[1]+(*p)[2]).toDouble()*.5;
                    const auto projected=[](const Vector3F& a, const Vector3F& b, const Vector3F& c) {
                        return .5*std::abs(((b-a)^(c-a)).y);
                    };
                    const double area=p->getArea();
                    const double incidence=std::asin(std::clamp(n.z,-1.0,1.0))/radians;
                    const double sectionIncidence=std::asin(std::clamp(double(segment->getNormal().z),-1.0,1.0))/radians;
                    QStringList row{surface,id,panel};
                    numbers(row,{p->getContactPoint().x,p->getChord(),area,
                        projected((*p)[0],(*p)[1],(*p)[2])+projected((*p)[0],(*p)[2],(*p)[3]),
                        incidence,incidence-sectionIncidence,
                        std::atan2(std::abs(centre2.z-centre1.z),std::abs(centre2.x-centre1.x))/radians,
                        area>0 ? p->controlArea()/area : 0});
                    vectorFields(row,n);
                    vectorFields(row,p->getNormalFlow());
                    report->row(row);
                }
            }
        }
    }
    return ids;
}

void recordA380Sections(ValidationTable& table, const TestAirframe& aircraft, const PanelIds& ids,
                       const QString& stage, const QString& condition, double bodyAoA, Aircraft model=Aircraft::A380)
{
    for (const auto& p:aircraft.sections())
    {
        auto id=ids.find(p.panel);
        QStringList row{stage,condition};
        if (id!=ids.end()) row+=id->second;
        else row+=QStringList{QString::fromLatin1(forceGroupNames[static_cast<std::size_t>(p.group)]),{}, {}};
        const auto n=p.panel->getNormal().toDouble();
        const auto noWake=-(p.flow+p.wake).Unit();
        const double uninduced=std::asin(std::clamp(n*noWake,-1.0,1.0))/radians;
        const bool wing=p.group==ForceGroup::LeftWing || p.group==ForceGroup::RightWing;
        numbers(row,{bodyAoA,p.aoa,std::asin(std::clamp(n.z,-1.0,1.0))/radians,p.aoa-uninduced,
            wing ? (model==Aircraft::A380 ? A380CleanAerodynamics::zeroLiftAoADeg : missing) : 0,p.pressure,p.mach,
            p.legacyPrandtlGlauert,std::abs(p.rawCl)>1e-9 ? p.cl/p.rawCl : missing,
            p.rawCl,p.cl,p.rawCd,p.cd,p.rawCm,p.cm,p.lift,p.profileDrag,p.inducedDrag,p.controlDrag});
        vectorFields(row,p.flow);
        vectorFields(row,p.wake);
        vectorFields(row,p.force);
        vectorFields(row,p.intrinsic);
        vectorFields(row,p.armMoment);
        table.row(row);
    }
}

struct CleanPolarCondition { QString id; double altitudeFt, mach, ias; };

A320TrimCondition cleanCondition(const CleanPolarCondition& polar)
{
    A320TrimCondition c;
    c.massKg=400000;
    c.altitudeM=polar.altitudeFt*foot;
    const double sound=AirProperties::SpeedOfSound(c.altitudeM,0);
    c.tasMps=polar.ias>0 ? AirProperties::TAS(polar.ias,c.altitudeM,0)*knot : polar.mach*sound;
    c.iasKnots=AirProperties::Airspeed(c.tasMps/knot,c.altitudeM,0);
    c.mach=c.tasMps/sound;
    configureCondition(c,Aircraft::A380,0);
    return c;
}

std::vector<std::optional<Sample>> a380Polar(Evaluation& eval, const A320TrimCondition& c,
    const QString& name, ValidationTable* polar, ValidationTable* sections, const PanelIds& ids, const QString& stage,
    ValidationTable* validity = nullptr)
{
    std::vector<std::optional<Sample>> samples;
    for (int i=0;i<=64;++i)
    {
        const double alpha=-12+.5*i;
        const bool detail=sections && (i==12 || i==18 || i==24 || i==30 || i==36);
        eval.airframe.captureSections(detail);
        auto sample=eval.sample(c,pointFor(c,{alpha,0,0},{}),{},{},validity!=nullptr);
        if (polar)
        {
            QStringList row{name};
            numbers(row,{c.altitudeM,c.iasKnots,c.tasMps/knot,c.mach,alpha});
            row<<(sample ? "Evaluated" : "Numerically failed");
            if (sample)
            {
                const auto& s=*sample;
                const auto n=pathNormal(s.loads), a=pathAlong(s.loads);
                const auto qS=s.loads.dynamicPressure*A380CleanAerodynamics::referenceArea;
                Vector3D aeroMoment;
                for (const auto group:{ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,
                                      ForceGroup::RightTail,ForceGroup::Fin})
                    aeroMoment+=load(s.loads,group).wrench.moment;
                numbers(row,{s.cl,s.cd,s.cm,s.cd>0?s.cl/s.cd:missing,
                    aeroMoment.z/(qS*A380CleanAerodynamics::span),aeroMoment.y/(qS*A380CleanAerodynamics::span),
                    s.profileDrag,s.inducedDrag,s.controlDrag});
                for (const auto group:{ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,ForceGroup::RightTail})
                {
                    const auto& component=load(s.loads,group);
                    numbers(row,{component.wrench.force*n,-component.wrench.force*a,component.wrench.moment.x,
                        component.area>0 ? component.aoaSum/component.area : missing});
                    vectorFields(row,component.area>0 ? component.wakeSum/component.area : Vector3D{});
                }
                if (validity) row<<decimal(-(load(s.loads,ForceGroup::Parasite).wrench.force*a));
            }
            polar->row(row);
        }
        if (validity)
        {
            const auto& s=eval.airframe.snapshot();
            const auto adjustment=s.integrationAdjustment.moment.Magnitude();
            QStringList row{stage,name};
            numbers(row,{c.mach,alpha});
            row<<(sample ? (adjustment>1 ? "Finite pre-limit wrench" : "Evaluated") : "Numerically failed");
            row<<(sample && adjustment>1 ? "RigidBody::update clamps torque above 100 MN m" : eval.rejection);
            numbers(row,{adjustment,s.residual.moment.Magnitude()});
            vectorFields(row,s.beforeIntegration.moment);
            vectorFields(row,s.total.moment);
            validity->row(row);
        }
        if (detail && sample) recordA380Sections(*sections,eval.airframe,ids,stage,name,alpha);
        samples.push_back(std::move(sample));
    }
    eval.airframe.captureSections(false);
    return samples;
}

void writeA380CleanDiagnostics(const QDir& dir, ValidationTable& manifest)
{
    ValidationTable geometry(dir,"WingGeometryAudit","surface,strip_id,panel_id,body_x_m,chord_m,area_m2,projected_area_m2,"
        "incidence_deg,twist_from_segment_normal_deg,half_chord_sweep_deg,control_area_fraction,normal_x,normal_y,normal_z,chord_x,chord_y,chord_z");
    ValidationTable sections(dir,"SectionAerodynamics",
        "stage,condition_id,surface,strip_id,panel_id,body_AoA_deg,local_AoA_deg,local_incidence_deg,induced_AoA_deg,section_zero_lift_AoA_deg,"
        "q_Pa,local_Mach,legacy_PG,applied_CL_over_raw_CL,raw_CL,CL,raw_CD,CD,raw_Cm,Cm,lift_N,profile_drag_N,induced_drag_N,control_drag_N,"
        "velocity_x_mps,velocity_y_mps,velocity_z_mps,wake_x_mps,wake_y_mps,wake_z_mps,Fx_N,Fy_N,Fz_N,intrinsic_pitch_Nm,intrinsic_yaw_Nm,intrinsic_roll_Nm,"
        "arm_pitch_Nm,arm_yaw_Nm,arm_roll_Nm");
    ValidationTable factors(dir,"MachCorrectionFactors","Mach,legacy_PG,normal_Mach_half_chord,attached_slope_per_deg,attached_growth,section_peak_bound");
    ValidationTable deployment(dir,"HighLiftContinuity","stage,body_AoA_deg,device_fraction,flap_deg,slat_deg,CL,CD,Cm,status");
    ValidationTable stages(dir,"AerodynamicCorrectionStages","stage,case_id,status,CL_at_zero,zero_lift_AoA_deg,slope_at_zero_per_deg,peak_CL,peak_AoA_deg,"
        "trim_AoA_deg,pitch_deg,stabiliser_deg,elevator_deg,throttle_pct,thrust_N,drag_N,L_D");
    QString polarHeader="condition_id,altitude_m,IAS_proxy_kt,TAS_kt,Mach,AoA_deg,status,CL,CD,Cm,L_D,Cl_roll,Cn_yaw,profile_N,induced_N,control_N";
    for (const QString group:{"L_wing","R_wing","L_tail","R_tail"})
        for (const QString metric:{"lift_N","drag_N","pitch_Nm","AoA_deg","wake_x_mps","wake_y_mps","wake_z_mps"})
            polarHeader+=QStringLiteral(",")+group+QLatin1Char('_')+metric;
    ValidationTable before(dir,"CleanPolarBefore",polarHeader.toLatin1().constData());
    ValidationTable after(dir,"CleanPolarAfter",polarHeader.toLatin1().constData());
    const std::array conditions{CleanPolarCondition{"Low180",1000,0,180},CleanPolarCondition{"M030",35000,.30,0},
        CleanPolarCondition{"M050",35000,.50,0},CleanPolarCondition{"M070",35000,.70,0},CleanPolarCondition{"M078",35000,.78,0},
        CleanPolarCondition{"M082",35000,.82,0},CleanPolarCondition{"M085",35000,.85,0},CleanPolarCondition{"M088",35000,.88,0}};
    const auto reference=validationCases(Aircraft::A380);
    for (const auto& condition:conditions)
    {
        using namespace A380CleanAerodynamics;
        const double mach=cleanCondition(condition).mach;
        const double slope=SweptWingAerodynamics::attachedSlope(liftModel,mach);
        QStringList row;
        numbers(row,{mach,1/std::sqrt(1-mach*mach),mach*std::cos(halfChordSweepDeg*radians),
            slope,slope/SweptWingAerodynamics::attachedSlope(liftModel,0),peakLimit});
        factors.row(row);
    }
    for (std::size_t i=0;i<cleanStages.size();++i)
    {
        const auto stage=cleanStages[i];
        const QString name=QString::fromLatin1(cleanStageNames[i]);
        auto aircraft=create(Aircraft::A380,stage,A380CleanAerodynamics::stage1Effects);
        if (!aircraft || !aircraft->ready()) throw std::runtime_error("A380 aerodynamic geometry unavailable");
        const auto ids=inspectA380Panels(*aircraft,stage==CleanStage::Final ? &geometry : nullptr);
        Evaluation eval(Aircraft::A380,*aircraft);
        for (auto j:{0,1})
        {
            const auto c=*conditionFor(reference[j].input);
            auto sweep=a380Polar(eval,c,reference[j].id,nullptr,nullptr,ids,name);
            double peak=-100, peakAngle=missing, zero=missing;
            for (std::size_t k=0;k<sweep.size();++k)
                if (sweep[k])
                {
                    const double alpha=-12+.5*k;
                    if (sweep[k]->cl>peak) { peak=sweep[k]->cl; peakAngle=alpha; }
                    if (k && sweep[k-1] && sweep[k-1]->cl<0 && sweep[k]->cl>=0)
                        zero=alpha-.5*sweep[k]->cl/(sweep[k]->cl-sweep[k-1]->cl);
                }
            const auto trim=measureTrim(eval,reference[j],c);
            QStringList row{name,reference[j].id,trim.status};
            numbers(row,{sweep[24] ? sweep[24]->cl : missing,zero,
                sweep[23] && sweep[25] ? sweep[25]->cl-sweep[23]->cl : missing,std::isfinite(peakAngle)?peak:missing,peakAngle});
            if (trim.sample)
            {
                const auto& p=trim.sample->point;
                numbers(row,{p.aoaDeg,p.pitchDeg,p.trimDeg,p.elevatorDeg,p.throttlePercent,p.thrustN,p.dragN,
                    p.dragN>0?p.liftN/p.dragN:missing});
            }
            stages.row(row);
            auto fields=caseFields(reference[j]);
            fields[0]=name+"_"+reference[j].id;
            fields[1]="Correction attribution";
            manifest.row(fields+QStringList{trim.status,trim.note});
        }
        if (stage!=CleanStage::Original && stage!=CleanStage::Final) continue;
        for (const double alpha:{-3.,0.,6.,12.,16.})
            for (const double fraction:{0.,.000001,.001,.01,.10,.25,.5,.75,1.})
            {
                auto c=cleanCondition(conditions[0]);
                configureCondition(c,Aircraft::A380,5);
                c.flapDeg*=fraction;
                c.slatDeg*=fraction;
                const auto s=eval.sample(c,pointFor(c,{alpha,0,0},{}),{});
                QStringList row{name};
                numbers(row,{alpha,fraction,c.flapDeg,c.slatDeg,s ? s->cl : missing,s ? s->cd : missing,s ? s->cm : missing});
                row<<(s ? "Evaluated" : "Numerically failed");
                deployment.row(row);
            }
        for (const auto& condition:conditions)
        {
            const auto c=cleanCondition(condition);
            const auto samples=a380Polar(eval,c,condition.id,stage==CleanStage::Original ? &before : &after,&sections,ids,name);
            const auto passed=std::count_if(samples.begin(),samples.end(),[](const auto& s){ return s.has_value(); });
            ValidationCase test{name+"_POLAR_"+condition.id,"Clean polar",
                {Aircraft::A380,A320TrimCase::Cruise,c.massKg,condition.altitudeFt,c.mach,0,0,false}};
            manifest.row(caseFields(test)+QStringList{passed==65?"Completed":passed?"Partial":"Numerically failed",
                QStringLiteral("%1/65 finite samples").arg(passed)});
        }
    }
    stages.row({"E_ProfileDragAndCm","See F_Final","Measured in the final stage after D_BoundedMach"});
    for (auto* table:{&geometry,&sections,&factors,&deployment,&stages,&before,&after}) table->finish();
}
}
