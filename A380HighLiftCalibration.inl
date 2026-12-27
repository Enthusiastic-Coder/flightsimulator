#include "FlightEnvelopeSpeeds.h"

namespace
{
const QString highLiftPolarHeader="case_id,configuration_index,configuration,IAS_proxy_kt,body_AoA_deg,status,detail,CL,CD,Cm,L_D,Cl_roll,Cn_yaw,"
    "wing_lift_N,wing_profile_N,total_profile_N,induced_N,control_N,parasite_N,wing_intrinsic_pitch_Nm,wing_arm_pitch_Nm,"
    "left_tail_lift_N,right_tail_lift_N,left_tail_AoA_deg,right_tail_AoA_deg,left_tail_wake_y_mps,right_tail_wake_y_mps,torque_adjustment_Nm";

void highLiftPolarRow(ValidationTable& table, Evaluation& eval, const A320TrimCondition& c, QString id, double alpha,
                      bool devices=false, bool gearLoads=false)
{
    const auto s=eval.sample(c,pointFor(c,{alpha,0,0},{}),{},{},true);
    QStringList row{id,QString::number(c.configuration),QString::fromLatin1(a380.configurations[c.configuration].label),
        decimal(c.iasKnots),decimal(alpha),s?"Evaluated":"Numerically failed",eval.rejection};
    if (s)
    {
        const auto& state=s->loads;
        const auto normal=pathNormal(state), along=pathAlong(state);
        const auto& left=load(state,ForceGroup::LeftWing);
        const auto& right=load(state,ForceGroup::RightWing);
        const auto& lt=load(state,ForceGroup::LeftTail);
        const auto& rt=load(state,ForceGroup::RightTail);
        Vector3D moment;
        for (const auto group:{ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,ForceGroup::RightTail,ForceGroup::Fin})
            moment+=load(state,group).wrench.moment;
        const double qSb=state.dynamicPressure*A380CleanAerodynamics::referenceArea*A380CleanAerodynamics::span;
        const auto intrinsic=left.intrinsicMoment.x+right.intrinsicMoment.x;
        numbers(row,{s->cl,s->cd,s->cm,s->cl/s->cd,moment.z/qSb,moment.y/qSb,
            (left.wrench.force+right.wrench.force)*normal,-((left.profileDragForce+right.profileDragForce)*along),
            s->profileDrag,s->inducedDrag,s->controlDrag,-(load(state,ForceGroup::Parasite).wrench.force*along),
            intrinsic,left.wrench.moment.x+right.wrench.moment.x-intrinsic,lt.wrench.force*normal,rt.wrench.force*normal,
            lt.aoaSum/lt.area,rt.aoaSum/rt.area,lt.wakeSum.y/lt.area,rt.wakeSum.y/rt.area,state.integrationAdjustment.moment.Magnitude()});
        if (devices)
        {
            const auto terms=highLiftLoads(eval.airframe,state);
            numbers(row,{s->point.liftN-terms.flapLift-terms.slatLift,terms.flapLift,terms.slatLift,
                s->profileDrag-terms.flapDrag-terms.slatDrag,terms.flapDrag,terms.slatDrag,terms.flapMoment,terms.slatMoment});
        }
        if (gearLoads)
        {
            const auto& gear=load(state,ForceGroup::GearDrag).wrench;
            numbers(row,{s->gearDrag,gear.moment.x,gear.moment.z,gear.moment.y});
        }
    }
    table.row(row);
}

void highLiftPolars(const QDir& folder, TestAirframe& plane, const QString& file, bool devices=false)
{
    const auto header=devices ? highLiftPolarHeader+",lift_minus_device_N,flap_lift_N,slat_lift_N,clean_profile_N,flap_profile_N,slat_profile_N,flap_intrinsic_pitch_Nm,slat_intrinsic_pitch_Nm" : highLiftPolarHeader;
    ValidationTable output(folder,file,header.toLatin1().constData());
    Evaluation eval(Aircraft::A380,plane);
    plane.captureSections(devices);
    for (const int speed:{150,180})
        for (int config=0;config<6;++config)
        {
            auto c=cleanCondition({"",1000,0,double(speed)});
            configureCondition(c,Aircraft::A380,config);
            for (int j=0;j<73;++j)
                highLiftPolarRow(output,eval,c,QStringLiteral("HL_%1_%2_%3").arg(speed).arg(config).arg(j),-12+.5*j,devices);
        }
    output.finish();
    plane.captureSections(false);
    ValidationTable cruise(folder,file+QStringLiteral("_Cruise"),highLiftPolarHeader.toLatin1().constData());
    auto c=cleanCondition({"",35000,.85,0});
    for (int j=0;j<65;++j) highLiftPolarRow(cruise,eval,c,QStringLiteral("CLEAN_M085_%1").arg(j),-12+.5*j);
    cruise.finish();
}
}

#include "A380HighLiftProbes.inl"

int FlightCalibration::runA380HighLiftBatch(const QString& directory, bool baselineOnly)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new calibration output directory is required.");
        const QDir folder(directory);
        const auto effects=baselineOnly ? A380CleanAerodynamics::AirframeEffects{} : A380CleanAerodynamics::productionEffects;
        auto plane=create(Aircraft::A380,CleanStage::Final,effects);
        if (!plane || !plane->ready()) throw std::runtime_error("A380 geometry unavailable.");
        highLiftPolars(folder,*plane,baselineOnly?"HighLiftPolarBefore":"HighLiftPolarAfter",!baselineOnly);
        if (!baselineOnly) runHighLiftProbes(folder);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A380 high lift: %s\n",error.what());
        return 2;
    }
}
